"""Operator-controlled GUI for real A0509 F1-F4 RT data collection."""

from __future__ import annotations

import argparse
from datetime import date
import json
import math
import os
from pathlib import Path
import queue
import sys
import threading

from .front_gripper_audit import MAX_LATERAL_SPAN_MM, _default_trajectory_dir
from .front_real_batch import (F2_SPEED_SCALES, HOME, PROFILE_FOLDERS, SETUP, TOOL_COLLECTIONS,
                               batch_segments, initialize_real_session, prepare_front_real_batch,
                               run_prepared_real_batch)
from .front_trajectory import PROFILE_NAMES
from .real_execute import STATIONARY_SPEED_RAD_S
from .rt_check import inspect_topics


LABELS = {"Bare": "none", "AG145": "ag145", "mDPG": "mdpg_1s1"}
PATH_LABELS = {SETUP: "준비 이동", HOME: "Home 복귀", **PROFILE_FOLDERS}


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
        self.busy = False
        self.lock_tool = lock_tool

        frame = ttk.Frame(parent if parent is not None else self.root, padding=15)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="실제 A0509 · F1~F4 데이터 수집",
                  font=("Malgun Gothic", 19, "bold")).pack(anchor="w")
        ttk.Label(frame, text="실제 로봇 동작 · 경로 버튼을 누르면 실행을 요청합니다.",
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
        self.source_entry, self.source_button = row("F1~F4 궤적 폴더", self.source_var,
                                                     lambda: self._browse_dir(self.source_var))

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
        ttk.Label(profiles, text="일괄 실행할 경로", width=20).pack(side="left")
        self.profile_vars = {name: tk.BooleanVar(value=True) for name in PROFILE_NAMES}
        self.profile_checks = []
        for name in PROFILE_NAMES:
            check = ttk.Checkbutton(profiles, text=PROFILE_FOLDERS[name],
                                    variable=self.profile_vars[name])
            check.pack(side="left", padx=(0, 18))
            self.profile_checks.append(check)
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

        individual = ttk.LabelFrame(frame, text="개별 실행", padding=8)
        individual.pack(fill="x", pady=(0, 8))
        controls = ttk.Frame(individual)
        controls.pack(fill="x")
        self.individual_buttons = {}
        for name in (HOME, *PROFILE_NAMES):
            text = "Home으로 가기" if name == HOME else f"{PROFILE_FOLDERS[name]} 수집"
            button = ttk.Button(controls, text=text, command=lambda path=name: self._start(profile=path))
            button.pack(side="left", padx=(0, 6))
            self.individual_buttons[name] = button
        ttk.Label(controls, text="F2 배속").pack(side="left", padx=(10, 6))
        speed_labels = [f"{scale:.2f}×" for scale in F2_SPEED_SCALES]
        self.f2_speed_var = tk.StringVar(value=speed_labels[0])
        self.f2_speed_combo = ttk.Combobox(controls, textvariable=self.f2_speed_var,
                                           values=speed_labels, state="readonly", width=7)
        self.f2_speed_combo.pack(side="left")
        actions = ttk.Frame(frame)
        actions.pack(fill="x", pady=(0, 8))
        self.start_button = ttk.Button(actions, text="일괄 실행·저장", command=self._start)
        self.start_button.pack(side="left")
        self.all_button = ttk.Button(actions, text="all 수집", command=lambda: self._start(collect_all=True))
        self.all_button.pack(side="left", padx=(8, 0))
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
        self.pilot_var = tk.BooleanVar(value=False)
        self.collection_label = ttk.Label(destination, text=self._collection(), width=13)
        self.collection_label.pack(side="left")
        self.pilot_check = ttk.Checkbutton(destination, text="Pilot 수집", variable=self.pilot_var)
        self.pilot_check.pack(side="left")
        for variable in (self.tool_var, self.pilot_var):
            variable.trace_add("write", lambda *_args: self.collection_label.configure(text=self._collection()))
        self.initialize_button = ttk.Button(destination, text="폴더 구조 만들기", command=self._initialize_session)
        self.initialize_button.pack(side="right")
        ttk.Label(storage, text="100 Hz 저장 · 관절 위치·속도, 관절 추정·모터·중력 토크").pack(
            anchor="w", pady=(5, 0))

        self.status_var = tk.StringVar(value="장착 구성과 저장 위치를 선택하고 실행할 버튼을 누르세요.")
        ttk.Label(frame, textvariable=self.status_var, wraplength=980).pack(anchor="w", pady=(0, 7))
        self.table = ttk.Treeview(frame, columns=("profile", "state", "y", "z"),
                                   show="headings", height=7)
        for key, title, width in (("profile", "경로", 290), ("state", "판정", 330),
                                  ("y", "모델 Y 범위 mm", 190), ("z", "최저 Z mm", 130)):
            self.table.heading(key, text=title)
            self.table.column(key, width=width, stretch=(key == "state"))
        self.table.pack(fill="x", pady=(0, 8))
        for name, label in PATH_LABELS.items():
            self.table.insert("", "end", iid=name, values=(label, "—", "—", "—"))
        ttk.Label(frame, text="실행 로그 / 저장 위치").pack(anchor="w")
        self.log = tk.Text(frame, height=7, state="disabled", wrap="word")
        self.log.pack(fill="both", expand=True)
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

    def _collection(self) -> str:
        return "pilot" if self.pilot_var.get() else TOOL_COLLECTIONS[LABELS[self.tool_var.get()]]

    def _initialize_session(self) -> None:
        try:
            path = initialize_real_session(self._output_path())
        except (OSError, RuntimeError, ValueError) as error:
            self.status_var.set(f"저장 폴더 확인 · {error}")
            return
        self.status_var.set(f"세션 폴더 준비 완료 · {path}")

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

    def _workspace_geometry(self) -> tuple[float, float, float]:
        y_min = self.y_min_var.get().strip()
        y_max = self.y_max_var.get().strip()
        table_z = self.z_var.get().strip()
        if not (y_min or y_max) or not table_z:
            raise ValueError("DR_BASE 기준 Y 경계 한쪽 이상과 작업대 상면 Z를 입력하세요.")
        low = float(y_min) if y_min else float(y_max) - MAX_LATERAL_SPAN_MM
        high = float(y_max) if y_max else low + MAX_LATERAL_SPAN_MM
        return low, high, float(table_z)

    def _set_busy(self, busy: bool) -> None:
        self.busy = busy
        state = "disabled" if busy else "normal"
        for widget in (self.source_entry, self.source_button, self.output_entry, self.output_button,
                       self.initialize_button, self.pilot_check,
                       self.repeat_box, self.domain_entry, *self.geometry_entries,
                       *self.profile_checks, self.start_button, self.all_button, *self.individual_buttons.values()):
            widget.configure(state=state)
        self._set_mount_fields(busy=busy)
        self.f2_speed_combo.configure(state="disabled" if busy else "readonly")
        self.tool_combo.configure(state="disabled" if busy or self.lock_tool else "readonly")
        self.stop_button.configure(state="normal" if busy else "disabled")

    def _start(self, *, profile: str | None = None, collect_all: bool = False) -> None:
        if self.busy:
            return
        try:
            domain = int(self.domain_var.get())
            if domain < 0:
                raise ValueError("Real ROS_DOMAIN_ID는 0 이상이어야 합니다")
            y_min, y_max, table_z = self._workspace_geometry()
            tool = LABELS[self.tool_var.get()]
            mount_xyz = mount_rpy = (0.0, 0.0, 0.0)
            if tool == "mdpg_1s1":
                mount_xyz = self._triple(self.mount_xyz_var.get())
                mount_rpy = self._triple(self.mount_rpy_var.get())
            if collect_all:
                profiles = PROFILE_NAMES
            elif profile is not None:
                profiles = (profile,)
            else:
                profiles = tuple(name for name in PROFILE_NAMES if self.profile_vars[name].get())
            home_only = profile == HOME
            repeats = 1 if home_only else int(self.repeats_var.get())
            arguments = {
                "source_dir": Path(self.source_var.get()),
                "arm_scene": None,
                "output_dir": self._output_path(),
                "collection": self._collection(),
                "tool": tool,
                "profiles": profiles,
                "f2_speed_scale": float(self.f2_speed_var.get().removesuffix("×")),
                "repeats": repeats,
                "corridor_y_min_mm": y_min,
                "corridor_y_max_mm": y_max,
                "lower_obstacle_top_z_mm": table_z,
                "mdpg_mount_xyz_m": mount_xyz,
                "mdpg_mount_rpy_rad": mount_rpy,
                "physical_tool_confirmed": None,
                "other_obstacles_clear_confirmed": None,
                "return_home_between_profiles": collect_all,
            }
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            self.status_var.set(f"입력값 확인: {error}")
            return
        self.stop_event.clear()
        self._set_busy(True)
        self.progress_var.set(0)
        segments = batch_segments(profiles, repeats, return_home_between_profiles=collect_all)
        self.progress_label.configure(text=f"0 / {len(segments)}")
        for name, label in PATH_LABELS.items():
            self.table.item(name, values=(label, "—", "—", "—"))
        label = "all 수집" if collect_all else PATH_LABELS.get(profile, "선택 경로")
        self.status_var.set(f"{label} · 실행 준비 중…")

        def work():
            try:
                if home_only:
                    fields = inspect_topics(timeout_s=3.0, domain_id=domain)["fields"]
                    position = fields["actual_joint_position"]["values"]
                    velocity = fields["actual_joint_velocity"]["values"]
                    if position is None or velocity is None:
                        raise RuntimeError("Home 복귀에 필요한 실기 관절 위치와 속도를 받지 못했습니다.")
                    if max(abs(math.radians(value)) for value in velocity) > STATIONARY_SPEED_RAD_S:
                        raise RuntimeError("로봇이 정지한 상태에서 Home 복귀를 실행하세요.")
                    arguments["home_start_position_deg"] = position
                    if self.stop_event.is_set():
                        self.events.put(("status", "실행 요청을 취소했습니다."))
                        return
                path = prepare_front_real_batch(**arguments)
                report = json.loads(path.read_text(encoding="utf-8"))
                self.events.put(("plan", (path, report)))
                if self.stop_event.is_set():
                    self.events.put(("status", "실행 요청을 취소했습니다."))
                    return
                if not report["ready_for_supervised_trial"]:
                    reason = next(
                        (f"{PATH_LABELS[name]} · {', '.join(check['reasons'])}"
                         for name, check in report["model_checks"].items() if not check["passed"]),
                        report.get("operator_blocker") or "실기 경로를 준비할 수 없습니다.")
                    self.events.put(("status", reason))
                    return
                result = run_prepared_real_batch(
                    path, real_domain_id=domain,
                    stop_requested=self.stop_event.is_set,
                    progress=lambda event: self.events.put(("progress", event)),
                    skip_setup_if_at_goal=collect_all or profile is not None)
                self.events.put(("completed", (result, home_only)))
            except Exception as error:
                self.events.put(("error", str(error)))

        threading.Thread(target=work, daemon=True).start()

    def _stop(self) -> None:
        self.stop_event.set()
        self.status_var.set("중지 요청 중…")

    def _poll(self) -> None:
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == "plan":
                    path, report = value
                    for name, check in report["model_checks"].items():
                        state = "통과" if check["passed"] else "차단: " + "; ".join(check["reasons"])
                        self.table.set(name, "state", state)
                        self.table.set(name, "y", str(check["model_y_mm"]))
                        self.table.set(name, "z", f"{check['minimum_model_z_mm']:.1f}")
                    self._append(f"실행 계획 · {path}\n")
                    y_min, y_max = report["corridor_y_mm"]
                    self._append(f"DR_BASE 작업 공간 · Y {y_min:g}~{y_max:g} mm · 작업대 Z {report['lower_obstacle_top_z_mm']:g} mm\n")
                    if speed := report.get("f2_speed"):
                        self._append(f"F2 · {speed['applied_scale']:.2f}× · {speed['duration_s']:g}초/회\n")
                    self._append(f"필요한 시작 관절각 (deg): {report['required_start_joint_deg']}\n")
                    if report["ready_for_supervised_trial"] and not self.stop_event.is_set():
                        destination = (path.parent / HOME if report["profiles"] == [HOME] else
                                       Path(report["session_dir"]) / report["collection"])
                        self._append(f"수집 위치 · {destination}\n")
                        self.status_var.set("실기 상태 확인 중…")
                elif kind == "progress":
                    label = PATH_LABELS[value["name"]]
                    if value["event"] == "segment_start":
                        if value["repeat_index"]:
                            label += f" #{value['repeat_index']}"
                        self.status_var.set(f"실기 실행 중: {label} ({value['index']}/{value['total']})")
                        self._append(f"시작 {value['index']}/{value['total']}: {label}\n")
                    elif value["event"] == "segment_done":
                        self.progress_var.set(value["index"] / value["total"] * 100)
                        self.progress_label.configure(text=f"{value['index']} / {value['total']}")
                        result = "이미 목표 자세" if value.get("motion_skipped") else value["result"]
                        self._append(f"{label} · {result} · {value['record_file']}\n")
                elif kind == "completed":
                    result, home_only = value
                    label = "Home 복귀 완료" if home_only else "실기 수집 완료"
                    self.status_var.set(f"{label} · {result}")
                    self._append(f"배치 결과: {result}\n")
                    self._set_busy(False)
                elif kind == "status":
                    self.status_var.set(value)
                    self._set_busy(False)
                elif kind == "error":
                    self.status_var.set(f"중지 또는 오류: {value}")
                    self._append(f"중지 또는 오류: {value}\n")
                    self._set_busy(False)
        except queue.Empty:
            pass
        self.root.after(100, self._poll)

    def _close(self) -> None:
        if self.busy:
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
