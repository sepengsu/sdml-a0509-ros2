"""Operator-controlled GUI for real A0509 F1-F4 RT data collection."""

from __future__ import annotations

import argparse
from datetime import date
import json
import os
from pathlib import Path
import queue
import sys
import threading

from .front_gripper_audit import MAX_LATERAL_SPAN_MM, _default_trajectory_dir
from .front_real_batch import (F2_PROFILE, F2_SPEED_SCALES, REAL_COLLECTIONS, initialize_real_session,
                               prepare_front_real_batch, run_prepared_real_batch)
from .front_trajectory import PROFILE_NAMES
from .lr_trajectory import _scene_path


LABELS = {"Bare": "none", "AG145": "ag145", "mDPG": "mdpg_1s1"}


def _workspace_defaults(trajectory_dir: Path) -> tuple[str, str, str]:
    config_path = trajectory_dir / "a0509_front_run_config.json"
    try:
        config = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return "", "", ""
    if not isinstance(config, dict):
        return "", "", ""
    corridor = config.get("physical_corridor_y_mm")
    if not isinstance(corridor, list) or len(corridor) != 2:
        corridor = [None, None]
    values = (*corridor, config.get("lower_obstacle_top_z_mm"))
    return tuple("" if value is None else str(value) for value in values)


class FrontRealGui:
    def __init__(self, *, initial_tool: str = "mdpg_1s1", lock_tool: bool = False,
                 initial_mount_xyz: str = "0 0 0", initial_mount_rpy: str = "0 0 0",
                 parent=None, initial_domain: int | None = None):
        import tkinter as tk
        from tkinter import filedialog, ttk

        self.tk, self.ttk = tk, ttk
        self.filedialog = filedialog
        self.root = tk.Tk() if parent is None else parent.winfo_toplevel()
        if parent is None:
            self.root.title("Data Getter · Real")
            self.root.geometry("1020x850")
        self.events: queue.Queue = queue.Queue()
        self.stop_event = threading.Event()
        self.worker: threading.Thread | None = None
        self.preflight: Path | None = None
        self.preflight_ready = False
        self.lock_tool = lock_tool

        frame = ttk.Frame(parent if parent is not None else self.root, padding=15)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="실제 A0509 · F1~F4 데이터 수집",
                  font=("Malgun Gothic", 19, "bold")).pack(anchor="w")
        ttk.Label(frame, text="모델 검증 → 준비 이동 1회 → 선택 경로 반복 → RT 데이터 저장",
                  foreground="#a42b1e").pack(anchor="w", pady=(0, 12))

        def row(label, variable, browse=None, *, parent=frame):
            box = ttk.Frame(parent)
            box.pack(fill="x", pady=(0, 6))
            ttk.Label(box, text=label, width=20).pack(side="left")
            entry = ttk.Entry(box, textvariable=variable)
            entry.pack(side="left", fill="x", expand=True, padx=(0, 8))
            button = None
            if browse is not None:
                button = ttk.Button(box, text="선택", command=browse)
                button.pack(side="left")
            return entry, button

        source_dir = _default_trajectory_dir()
        self.source_var = tk.StringVar(value=str(source_dir))
        try:
            scene = str(_scene_path())
        except FileNotFoundError:
            scene = ""
        self.scene_var = tk.StringVar(value=scene)
        self.source_entry, self.source_button = row("F1~F4 궤적 폴더", self.source_var,
                                                     lambda: self._browse_dir(self.source_var))
        self.scene_entry, self.scene_button = row("충돌 검사 MuJoCo 장면", self.scene_var,
                                                   self._browse_scene)

        options = ttk.Frame(frame)
        options.pack(fill="x", pady=(6, 8))
        ttk.Label(options, text="장착 구성", width=20).pack(side="left")
        label = next((key for key, value in LABELS.items() if value == initial_tool), "mDPG")
        self.tool_var = tk.StringVar(value=label)
        self.tool_combo = ttk.Combobox(options, textvariable=self.tool_var,
                                       values=list(LABELS),
                                       state="disabled" if lock_tool else "readonly", width=13)
        self.tool_combo.pack(side="left", padx=(0, 22))
        ttk.Label(options, text="경로별 반복").pack(side="left", padx=(0, 6))
        self.repeats_var = tk.StringVar(value="1")
        self.repeat_box = ttk.Spinbox(options, from_=1, to=10, textvariable=self.repeats_var, width=5)
        self.repeat_box.pack(side="left", padx=(0, 22))
        domain_row = ttk.Frame(frame)
        domain_row.pack(fill="x", pady=(0, 8))
        ttk.Label(domain_row, text="Real ROS 도메인", width=20).pack(side="left")
        self.domain_var = tk.StringVar(value=(
            os.environ.get("ROS_DOMAIN_ID", "0") if initial_domain is None else str(initial_domain)
        ))
        self.domain_entry = ttk.Entry(domain_row, textvariable=self.domain_var, width=5)
        self.domain_entry.pack(side="left")

        profiles = ttk.Frame(frame)
        profiles.pack(fill="x", pady=(0, 8))
        ttk.Label(profiles, text="실행할 경로", width=20).pack(side="left")
        self.profile_vars = {name: tk.BooleanVar(value=True) for name in PROFILE_NAMES}
        self.profile_checks = []
        for name in PROFILE_NAMES:
            check = ttk.Checkbutton(profiles, text=name.split("_", 1)[0].upper(),
                                    variable=self.profile_vars[name])
            check.pack(side="left", padx=(0, 18))
            self.profile_checks.append(check)
        ttk.Label(profiles, text="F2 배속").pack(side="left", padx=(0, 6))
        speed_labels = [f"{scale:.2f}×" for scale in F2_SPEED_SCALES]
        self.f2_speed_var = tk.StringVar(value=speed_labels[0])
        self.f2_speed_combo = ttk.Combobox(profiles, textvariable=self.f2_speed_var,
                                           values=speed_labels, state="readonly", width=7)
        self.f2_speed_combo.pack(side="left")
        self.profile_vars[F2_PROFILE].trace_add("write", lambda *_args: self._set_f2_speed_field())

        geometry = ttk.LabelFrame(frame, text="공간 설정 · DR_BASE 좌표계", padding=8)
        geometry.pack(fill="x", pady=(0, 8))
        measures = ttk.Frame(geometry)
        measures.pack(fill="x")
        y_min, y_max, table_z = _workspace_defaults(source_dir)
        self.y_min_var = tk.StringVar(value=y_min)
        self.y_max_var = tk.StringVar(value=y_max)
        self.z_var = tk.StringVar(value=table_z)
        self.geometry_entries = []
        for title, var in (("Y 최소 mm", self.y_min_var), ("Y 최대 mm", self.y_max_var),
                           ("작업대 상면 Z mm", self.z_var)):
            ttk.Label(measures, text=title).pack(side="left", padx=(0, 5))
            entry = ttk.Entry(measures, textvariable=var, width=11)
            entry.pack(side="left", padx=(0, 17))
            self.geometry_entries.append(entry)
        ttk.Label(geometry, text=f"Y 경계를 한쪽만 지정하면 폭 {MAX_LATERAL_SPAN_MM:g} mm로 반대쪽을 계산합니다.",
                  foreground="#7d4b13").pack(anchor="w", pady=(5, 0))

        mount = ttk.Frame(frame)
        mount.pack(fill="x", pady=(0, 8))
        ttk.Label(mount, text="mDPG 장착 변환", width=20).pack(side="left")
        self.mount_xyz_var = tk.StringVar(value=initial_mount_xyz)
        self.mount_rpy_var = tk.StringVar(value=initial_mount_rpy)
        ttk.Label(mount, text="XYZ m").pack(side="left")
        self.mount_xyz_entry = ttk.Entry(mount, textvariable=self.mount_xyz_var, width=18)
        self.mount_xyz_entry.pack(side="left", padx=(5, 18))
        ttk.Label(mount, text="RPY rad").pack(side="left")
        self.mount_rpy_entry = ttk.Entry(mount, textvariable=self.mount_rpy_var, width=18)
        self.mount_rpy_entry.pack(side="left", padx=(5, 10))
        ttk.Label(frame, text="mDPG 모델 기본값은 XYZ와 RPY 각각 0 0 0입니다.", foreground="#7d4b13").pack(
            anchor="w", pady=(0, 7))

        self._set_mount_fields()
        self.tool_var.trace_add("write", lambda *_args: self._set_mount_fields())

        actions = ttk.Frame(frame)
        actions.pack(fill="x", pady=(0, 8))
        self.validate_button = ttk.Button(actions, text="1. 실기 경로 검증", command=self._validate)
        self.validate_button.pack(side="left")
        self.start_button = ttk.Button(actions, text="2. 실제 로봇 실행·저장", command=self._start,
                                       state="disabled")
        self.start_button.pack(side="left", padx=(8, 0))
        self.stop_button = ttk.Button(actions, text="실기 중지", command=self._stop, state="disabled")
        self.stop_button.pack(side="left", padx=(8, 0))
        self.progress_var = tk.DoubleVar(value=0)
        ttk.Progressbar(actions, variable=self.progress_var, maximum=100).pack(
            side="left", fill="x", expand=True, padx=(15, 8))
        self.progress_label = ttk.Label(actions, text="0 / 0")
        self.progress_label.pack(side="left")

        storage = ttk.LabelFrame(frame, text="데이터 저장", padding=8)
        storage.pack(fill="x", pady=(0, 8))
        default_output = Path.cwd() / "results" / f"{date.today():%Y%m%d}_A0509_Real"
        self.output_var = tk.StringVar(value=str(default_output))
        self.output_entry, self.output_button = row(
            "세션 폴더", self.output_var, lambda: self._browse_dir(self.output_var), parent=storage)
        destination = ttk.Frame(storage)
        destination.pack(fill="x")
        ttk.Label(destination, text="수집 블록", width=20).pack(side="left")
        self.collection_var = tk.StringVar(value=REAL_COLLECTIONS[0])
        self.collection_combo = ttk.Combobox(destination, textvariable=self.collection_var,
                                             values=REAL_COLLECTIONS, state="readonly", width=13)
        self.collection_combo.pack(side="left")
        self.initialize_button = ttk.Button(destination, text="폴더 구조 만들기", command=self._initialize_session)
        self.initialize_button.pack(side="right")
        ttk.Label(storage, text="100 Hz 저장 · 관절 위치·속도, 관절 추정·모터·중력 토크").pack(
            anchor="w", pady=(5, 0))

        self.status_var = tk.StringVar(value=(
            "실제 측정값을 입력하고 1. 실기 경로 검증을 누르세요."
            if scene else "현장 환경을 반영한 충돌 검사 장면 XML을 먼저 선택하세요."
        ))
        ttk.Label(frame, textvariable=self.status_var, wraplength=980).pack(anchor="w", pady=(0, 7))
        self.table = ttk.Treeview(frame, columns=("profile", "state", "y", "z"),
                                   show="headings", height=6)
        for key, title, width in (("profile", "경로", 290), ("state", "판정", 330),
                                  ("y", "모델 Y 범위 mm", 190), ("z", "최저 Z mm", 130)):
            self.table.heading(key, text=title)
            self.table.column(key, width=width, stretch=(key == "state"))
        self.table.pack(fill="x", pady=(0, 8))
        for name in ("setup_10cm", *PROFILE_NAMES):
            self.table.insert("", "end", iid=name, values=(name, "미검증", "—", "—"))
        ttk.Label(frame, text="실행 로그 / 저장 위치").pack(anchor="w")
        self.log = tk.Text(frame, height=7, state="disabled", wrap="word")
        self.log.pack(fill="both", expand=True)
        self._append("이 창은 실제 로봇을 움직입니다. 준비 이동은 전체 배치에서 한 번만 실행합니다.\n")
        for variable in (self.source_var, self.scene_var, self.output_var, self.collection_var, self.f2_speed_var,
                         self.tool_var, self.repeats_var, self.domain_var,
                         self.y_min_var, self.y_max_var, self.z_var,
                         self.mount_xyz_var, self.mount_rpy_var,
                         *self.profile_vars.values()):
            variable.trace_add("write", lambda *_args: self._invalidate())
        if parent is None:
            self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.after(100, self._poll)

    def _append(self, value: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", value)
        self.log.see("end")
        self.log.configure(state="disabled")

    def _browse_dir(self, variable) -> None:
        try:
            current = Path(variable.get()).expanduser()
        except RuntimeError:
            current = Path.cwd()
        initial_dir = next((folder for folder in (current, *current.parents) if folder.is_dir()), Path.cwd())
        path = self.filedialog.askdirectory(parent=self.root, initialdir=initial_dir)
        if path:
            variable.set(path)

    def _output_path(self) -> Path:
        path = self.output_var.get().strip()
        if not path:
            raise ValueError("데이터를 저장할 세션 폴더를 지정하세요.")
        return Path(path).expanduser().resolve()

    def _initialize_session(self) -> None:
        try:
            path = initialize_real_session(self._output_path())
        except (OSError, RuntimeError, ValueError) as error:
            self.status_var.set(f"저장 폴더 확인 · {error}")
            return
        self.status_var.set(f"세션 폴더 준비 완료 · {path}")

    def _browse_scene(self) -> None:
        path = self.filedialog.askopenfilename(
            initialdir=str(Path(self.scene_var.get()).parent),
            filetypes=[("MuJoCo XML", "*.xml"), ("모든 파일", "*.*")])
        if path:
            self.scene_var.set(path)
            self._invalidate()

    def _invalidate(self) -> None:
        self.preflight_ready = False
        self.start_button.configure(state="disabled")

    @staticmethod
    def _triple(text: str) -> tuple[float, float, float]:
        values = tuple(float(item) for item in text.split())
        if len(values) != 3:
            raise ValueError("장착 변환은 공백으로 구분한 숫자 3개여야 합니다")
        return values

    def _set_mount_fields(self, *, busy: bool = False) -> None:
        state = "normal" if not busy and LABELS.get(self.tool_var.get()) == "mdpg_1s1" else "disabled"
        self.mount_xyz_entry.configure(state=state)
        self.mount_rpy_entry.configure(state=state)

    def _set_f2_speed_field(self, *, busy: bool = False) -> None:
        state = "disabled" if busy or not self.profile_vars[F2_PROFILE].get() else "readonly"
        self.f2_speed_combo.configure(state=state)

    def _workspace_geometry(self) -> tuple[float, float, float]:
        y_min = self.y_min_var.get().strip()
        y_max = self.y_max_var.get().strip()
        table_z = self.z_var.get().strip()
        if not (y_min or y_max) or not table_z:
            raise ValueError("DR_BASE 기준 Y 경계 한쪽 이상과 작업대 상면 Z를 입력하세요.")
        low = float(y_min) if y_min else float(y_max) - MAX_LATERAL_SPAN_MM
        high = float(y_max) if y_max else low + MAX_LATERAL_SPAN_MM
        return low, high, float(table_z)

    def _set_busy(self, busy: bool, *, executing: bool = False) -> None:
        state = "disabled" if busy else "normal"
        for widget in (self.source_entry, self.source_button, self.scene_entry,
                       self.scene_button, self.output_entry, self.output_button,
                       self.initialize_button,
                       self.repeat_box, self.domain_entry, *self.geometry_entries,
                       *self.profile_checks, self.validate_button):
            widget.configure(state=state)
        self._set_mount_fields(busy=busy)
        self._set_f2_speed_field(busy=busy)
        self.tool_combo.configure(state="disabled" if busy or self.lock_tool else "readonly")
        self.collection_combo.configure(state="disabled" if busy else "readonly")
        self.stop_button.configure(state="normal" if executing else "disabled")
        self.start_button.configure(state="disabled" if busy or not self.preflight_ready else "normal")

    def _validate(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            return
        self._invalidate()
        try:
            scene = Path(self.scene_var.get()).expanduser()
            if not scene.is_file():
                raise ValueError("현장 환경을 반영한 충돌 검사 장면 XML을 선택하세요.")
            y_min, y_max, table_z = self._workspace_geometry()
            tool = LABELS[self.tool_var.get()]
            mount_xyz = mount_rpy = (0.0, 0.0, 0.0)
            if tool == "mdpg_1s1":
                mount_xyz = self._triple(self.mount_xyz_var.get())
                mount_rpy = self._triple(self.mount_rpy_var.get())
            arguments = {
                "source_dir": Path(self.source_var.get()),
                "arm_scene": scene,
                "output_dir": self._output_path(),
                "collection": self.collection_var.get(),
                "tool": tool,
                "profiles": tuple(name for name in PROFILE_NAMES if self.profile_vars[name].get()),
                "f2_speed_scale": float(self.f2_speed_var.get().removesuffix("×")),
                "repeats": int(self.repeats_var.get()),
                "corridor_y_min_mm": y_min,
                "corridor_y_max_mm": y_max,
                "lower_obstacle_top_z_mm": table_z,
                "mdpg_mount_xyz_m": mount_xyz,
                "mdpg_mount_rpy_rad": mount_rpy,
                "physical_tool_confirmed": None,
                "other_obstacles_clear_confirmed": None,
            }
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            self.status_var.set(f"입력값 확인: {error}")
            return
        self._set_busy(True)
        self.status_var.set("MuJoCo 모델에서 지정한 작업 공간과 경로를 검증 중…")

        def work():
            try:
                path = prepare_front_real_batch(**arguments)
                self.events.put(("prepared", str(path)))
            except Exception as error:
                self.events.put(("error", str(error)))

        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def _start(self) -> None:
        if not self.preflight_ready or self.preflight is None:
            return
        try:
            domain = int(self.domain_var.get())
            if domain < 0:
                raise ValueError("Real ROS_DOMAIN_ID는 0 이상이어야 합니다")
            report = json.loads(self.preflight.read_text(encoding="utf-8"))
            destination = Path(report["session_dir"]) / report["collection"]
        except (OSError, ValueError, KeyError) as error:
            self.status_var.set(str(error))
            return
        self.stop_event.clear()
        self.progress_var.set(0)
        self.progress_label.configure(text=f"0 / {1 + len(report['profiles']) * report['repeats_per_profile']}")
        self._set_busy(True, executing=True)
        self.status_var.set("실제 로봇 실행 중. 각 구간의 RT 데이터를 저장합니다.")
        self._append(f"수집 위치 · {destination}\n")
        path = self.preflight

        def work():
            try:
                result = run_prepared_real_batch(
                    path, real_domain_id=domain,
                    stop_requested=self.stop_event.is_set,
                    progress=lambda event: self.events.put(("progress", event)))
                self.events.put(("completed", str(result)))
            except Exception as error:
                self.events.put(("error", str(error)))

        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def _stop(self) -> None:
        self.stop_event.set()
        self.status_var.set("실기 중지 요청 중… 현재 실행기에 정지 신호를 보냈습니다.")

    def _poll(self) -> None:
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == "prepared":
                    self.preflight = Path(value)
                    report = json.loads(self.preflight.read_text(encoding="utf-8"))
                    self.preflight_ready = report["ready_for_supervised_trial"]
                    for name, check in report["model_checks"].items():
                        state = "통과" if check["passed"] else "차단: " + "; ".join(check["reasons"])
                        self.table.set(name, "state", state)
                        self.table.set(name, "y", str(check["model_y_mm"]))
                        self.table.set(name, "z", f"{check['minimum_model_z_mm']:.1f}")
                    self._append(f"검증 보고서: {self.preflight}\n")
                    y_min, y_max = report["corridor_y_mm"]
                    self._append(f"DR_BASE 작업 공간 · Y {y_min:g}~{y_max:g} mm · 작업대 Z {report['lower_obstacle_top_z_mm']:g} mm\n")
                    if speed := report.get("f2_speed"):
                        self._append(f"F2 · {speed['applied_scale']:.2f}× · {speed['duration_s']:g}초/회\n")
                    self._append(f"필요한 시작 관절각 (deg): {report['required_start_joint_deg']}\n")
                    self.status_var.set("실기 실행 준비됨" if self.preflight_ready else "실기 차단: 보고서의 경로별 이유를 확인하세요.")
                    self._set_busy(False)
                elif kind == "progress":
                    if value["event"] == "segment_start":
                        label = value["name"] + (f" #{value['repeat_index']}" if value["repeat_index"] else "")
                        self.status_var.set(f"실기 실행 중: {label} ({value['index']}/{value['total']})")
                        self._append(f"시작 {value['index']}/{value['total']}: {label}\n")
                    elif value["event"] == "segment_done":
                        self.progress_var.set(value["index"] / value["total"] * 100)
                        self.progress_label.configure(text=f"{value['index']} / {value['total']}")
                        self._append(f"{value['name']}: {value['result']} · {value['record_file']}\n")
                elif kind == "completed":
                    self.status_var.set(f"실기 수집 완료: {value}")
                    self._append(f"배치 결과: {value}\n")
                    self.preflight_ready = False
                    self._set_busy(False)
                elif kind == "error":
                    self.status_var.set(f"중지 또는 오류: {value}")
                    self._append(f"중지 또는 오류: {value}\n")
                    self.preflight_ready = False
                    self._set_busy(False)
        except queue.Empty:
            pass
        self.root.after(100, self._poll)

    def _close(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            self._stop()
            self.status_var.set("실행기가 정지하고 기록을 닫을 때까지 기다리는 중…")
            return
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main(argv=None) -> int:
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tool", choices=LABELS.values(), default="mdpg_1s1")
    parser.add_argument("--lock-tool", action="store_true")
    parser.add_argument("--mount-xyz", default="0 0 0")
    parser.add_argument("--mount-rpy", default="0 0 0")
    arguments = sys.argv if argv is None else [parser.prog, *argv]
    args = parser.parse_args(remove_ros_args(args=arguments)[1:])
    FrontRealGui(initial_tool=args.tool, lock_tool=args.lock_tool,
                 initial_mount_xyz=args.mount_xyz if args.tool == "mdpg_1s1" else "0 0 0",
                 initial_mount_rpy=args.mount_rpy if args.tool == "mdpg_1s1" else "0 0 0").run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
