"""Run the bundled F1–F4 waypoints on a Doosan Virtual controller."""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk

from ament_index_python.packages import get_package_share_directory
from dsr_msgs2.srv import GetRobotState, GetRobotSystem, MoveJoint, MoveStop
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from . import DEFAULT_VIRTUAL_DOMAIN_ID
from .front_trajectory import PROFILE_NAMES
from .trajectory import JOINT_NAMES, load_trajectory

# Doosan GetRobotSystem, GetRobotState and MoveStop values.
VIRTUAL_SYSTEM = 1
STANDBY_STATE = 1
QUICK_STOP = 1
POSE_TOLERANCE_RAD = 0.05


@dataclass(frozen=True)
class Segment:
    target_rad: tuple[float, ...]
    duration_s: float
    hold: bool = False


@dataclass(frozen=True)
class VirtualPath:
    start_rad: tuple[float, ...]
    segments: tuple[Segment, ...]
    duration_s: float


def _load_virtual_path(folder, metadata):
    trajectory = load_trajectory(folder / metadata["json"])
    points = {point.time_s: point for point in trajectory.points}
    previous_end = 0.0
    segments = []
    for interval in metadata["intervals"]:
        start, end = interval["start_s"], interval["end_s"]
        if start != previous_end or not start < end or start not in points or end not in points:
            raise ValueError(f"{trajectory.name}의 구간과 저장된 궤적 시간이 일치하지 않습니다.")
        hold = interval["kind"] == "hold"
        if hold and points[start].q_rad != points[end].q_rad:
            raise ValueError(f"{trajectory.name}의 정지 구간에 서로 다른 자세가 있습니다.")
        segments.append(Segment(points[end].q_rad, end - start, hold))
        previous_end = end
    if not segments or previous_end != trajectory.duration_s:
        raise ValueError(f"{trajectory.name}의 마지막 이동 구간을 찾을 수 없습니다.")
    return VirtualPath(trajectory.points[0].q_rad, tuple(segments), trajectory.duration_s)


def _at_pose(current, target):
    return all(abs(actual - planned) <= POSE_TOLERANCE_RAD
               for actual, planned in zip(current, target))


class VirtualTrajectoryGui:
    def __init__(self, root, node, executor, setup, cycles, *, parent=None):
        self.root = root
        self.node = node
        self.executor = executor
        self.setup = setup
        self.cycles = cycles
        self.latest_position = None
        self.active = None
        self.segments = deque()
        self.checks = ()
        self.motion = None
        self.expected_position = None
        self.hold_until = None
        self.stop_request = None
        self.deadline = 0.0
        self.failure = None
        self.closing = False
        self.standalone = parent is None
        self.next_connection_check = 0.0

        services = {
            "system/get_robot_system": GetRobotSystem,
            "system/get_robot_state": GetRobotState,
            "motion/move_joint": MoveJoint,
            "motion/move_stop": MoveStop,
        }
        self.system, self.robot_state, self.move_joint, self.move_stop = (
            node.create_client(message_type, name) for name, message_type in services.items()
        )
        self.clients = (self.system, self.robot_state, self.move_joint, self.move_stop)
        self.service_names = {node.resolve_service_name(name) for name in services}
        self.joint_states = node.create_subscription(
            JointState, "joint_states", self._on_joint_state, qos_profile_sensor_data)

        if self.standalone:
            root.title("Data Getter · Virtual")
            root.minsize(480, 245)
            root.protocol("WM_DELETE_WINDOW", self._close)
        frame = ttk.Frame(parent if parent is not None else root, padding=20)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="A0509 Virtual 궤적", font=("TkDefaultFont", 17, "bold")).pack(anchor="w")
        domain = node.context.get_domain_id()
        ttk.Label(frame, text=f"ROS 도메인 {domain}  ·  네임스페이스 {node.get_namespace()}").pack(
            anchor="w", pady=(4, 3))
        self.connection = tk.StringVar(master=root, value="제어기 검색 중")
        ttk.Label(frame, textvariable=self.connection).pack(anchor="w", pady=(0, 14))

        controls = ttk.Frame(frame)
        controls.pack(fill="x")
        home = ttk.Button(controls, text="Home으로 이동", command=lambda: self._request("Home"))
        home.pack(side="left")
        self.stop_button = ttk.Button(controls, text="실행 취소", command=self._stop)
        self.stop_button.pack(side="right")

        profiles = ttk.Frame(frame)
        profiles.pack(fill="x", pady=(12, 14))
        self.run_buttons = [home]
        for column, (name, path) in enumerate(cycles.items()):
            profiles.columnconfigure(column, weight=1)
            button = ttk.Button(
                profiles, text=f"{name} 실행 · {path.duration_s:g}초",
                command=lambda selected=name: self._request(selected),
            )
            button.grid(row=0, column=column, sticky="ew", padx=(0, 4) if column < 3 else 0)
            self.run_buttons.append(button)

        ttk.Separator(frame).pack(fill="x", pady=(0, 11))
        self.status = tk.StringVar(
            master=root, value="Home으로 이동한 뒤 실행할 궤적 번호를 누르세요.")
        ttk.Label(frame, textvariable=self.status, wraplength=440).pack(anchor="w")
        self._update_buttons()
        root.after(10, self._poll)

    def _on_joint_state(self, message):
        indices = {name: index for index, name in enumerate(message.name)}
        try:
            position = tuple(message.position[indices[name]] for name in JOINT_NAMES)
        except (KeyError, IndexError):
            return
        if all(math.isfinite(value) for value in position):
            self.latest_position = (time.monotonic(), position)

    def _position(self):
        if self.latest_position is None or time.monotonic() - self.latest_position[0] > 0.5:
            return None
        return self.latest_position[1]

    def _unique_endpoints(self):
        counts = dict.fromkeys(self.service_names, 0)
        for name, namespace in self.node.get_node_names_and_namespaces():
            if namespace != self.node.get_namespace():
                continue
            for service, _ in self.node.get_service_names_and_types_by_node(name, namespace):
                if service in counts:
                    counts[service] += 1
        return all(count == 1 for count in counts.values())

    def _update_buttons(self):
        for button in self.run_buttons:
            button.configure(state="disabled" if self.active else "normal")
        can_cancel = self.active and self.stop_request is None
        self.stop_button.configure(state="normal" if can_cancel else "disabled")

    def _request(self, name):
        if self.active:
            return
        if not all(client.service_is_ready() for client in self.clients):
            self.status.set("Virtual 제어기를 찾을 수 없습니다. ROS 도메인과 네임스페이스를 확인하세요.")
            return
        try:
            if not self._unique_endpoints():
                self.status.set("제어기 연결을 하나로 확인할 수 없습니다. 같은 네임스페이스의 제어기를 확인하세요.")
                return
            self.checks = (
                self.system.call_async(GetRobotSystem.Request()),
                self.robot_state.call_async(GetRobotState.Request()),
            )
        except (RuntimeError, ValueError) as error:
            self.status.set(f"제어기 확인 실패 · {error}")
            return
        self.active = name
        self.deadline = time.monotonic() + 3.0
        self.status.set(f"{name} 실행 전 Virtual 모드와 현재 자세를 확인 중입니다.")
        self._update_buttons()

    def _poll(self):
        try:
            self.executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            if self.standalone:
                self.root.destroy()
            else:
                self.connection.set("Virtual ROS 연결 종료")
                for button in (*self.run_buttons, self.stop_button):
                    button.configure(state="disabled")
            return
        try:
            now = time.monotonic()
            if now >= self.next_connection_check:
                present = all(client.service_is_ready() for client in self.clients)
                self.connection.set("제어기 서비스 연결됨" if present else "제어기 연결 대기 중")
                self.next_connection_check = now + 0.5
            self._advance(now)
        except (RuntimeError, ValueError) as error:
            self._finish(f"{self.active} 실행 실패 · {error}")
        self.root.after(10, self._poll)

    def _advance(self, now):
        if self.stop_request is not None:
            if self.stop_request.done():
                if self.stop_request.result().success:
                    self._finish(self.failure or f"{self.active} 취소 완료")
                else:
                    self._stop_failed("제어기가 취소를 승인하지 않았습니다.")
            elif now > self.deadline:
                self._stop_failed("취소 응답 시간이 초과됐습니다.")
        elif self.checks:
            if all(future.done() for future in self.checks):
                self._start_checked()
            elif now > self.deadline:
                self._finish("제어기 응답 시간이 초과됐습니다.")
        elif self.motion is not None:
            if self.motion.done():
                response = self.motion.result()
                self.motion = None
                if response.success:
                    self.deadline = now + 3.0
                else:
                    self._finish(f"{self.active} 실행 실패 · 제어기가 관절 이동을 완료하지 못했습니다.")
            elif now > self.deadline:
                self.failure = f"{self.active} 실행 실패 · 관절 이동 응답 시간이 초과됐습니다."
                self._stop()
        elif self.expected_position is not None:
            position = self._position()
            if position is not None and _at_pose(position, self.expected_position):
                self.expected_position = None
                self._next_segment()
            elif now > self.deadline:
                self._finish(f"{self.active} 실행 실패 · 다음 구간에 필요한 관절 자세가 확인되지 않았습니다.")
        elif self.hold_until is not None and now >= self.hold_until:
            self.hold_until = None
            self._next_segment()

    def _start_checked(self):
        system, state = self.checks
        self.checks = ()
        mode = system.result()
        if not mode.success or mode.robot_system != VIRTUAL_SYSTEM:
            self._finish("Doosan Virtual 모드에서만 실행할 수 있습니다.")
            return
        # The driver populates robot_state even when success is left at its default.
        if state.result().robot_state != STANDBY_STATE:
            self._finish("Virtual 제어기가 정지 대기 상태일 때 다시 실행하세요.")
            return
        position = self._position()
        if position is None:
            self._finish("현재 관절 위치를 받지 못했습니다. Virtual의 joint_states를 확인하세요.")
            return
        if self.active == "Home":
            segments = (Segment(self.setup.start_rad, 0.0),)
        else:
            cycle = self.cycles[self.active]
            if _at_pose(position, self.setup.start_rad):
                segments = self.setup.segments + cycle.segments
            elif _at_pose(position, cycle.start_rad):
                segments = cycle.segments
            else:
                self._finish("먼저 Home으로 이동한 뒤 궤적 번호를 누르세요.")
                return
        self.segments.extend(segments)
        self._next_segment()

    def _next_segment(self):
        if not self.segments:
            self._finish(f"{self.active} 완료")
            return
        segment = self.segments.popleft()
        if segment.hold:
            self.hold_until = time.monotonic() + segment.duration_s
            self.status.set(f"{self.active} 실행 중 · {segment.duration_s:g}초 정지")
            return
        self.motion = self.move_joint.call_async(MoveJoint.Request(
            pos=[math.degrees(angle) for angle in segment.target_rad],
            vel=10.0, acc=10.0, time=segment.duration_s, mode=0, sync_type=0,
        ))
        self.expected_position = segment.target_rad
        self.deadline = time.monotonic() + (segment.duration_s + 15 if segment.duration_s else 60)
        self.status.set(f"{self.active} 실행 중 · 남은 구간 {len(self.segments)}개")

    def _stop(self):
        if self.active is None or self.stop_request is not None:
            return
        if self.motion is None and self.expected_position is None:
            self._finish(f"{self.active} 요청을 취소했습니다.")
            return
        try:
            self.stop_request = self.move_stop.call_async(MoveStop.Request(stop_mode=QUICK_STOP))
        except (RuntimeError, ValueError) as error:
            self._stop_failed(str(error))
            return
        self.deadline = time.monotonic() + 4.0
        self.status.set(f"{self.active} 취소 요청 중")
        self._update_buttons()

    def _stop_failed(self, message):
        # Do not dispatch any later segment after a cancel request.
        self._finish(f"{self.failure or '실행 취소 실패'} · {message}")

    def _finish(self, message):
        for future in (*self.checks, self.motion, self.stop_request):
            if future is not None and not future.done():
                future.cancel()
        self.checks = ()
        self.motion = self.stop_request = None
        self.expected_position = self.hold_until = None
        self.segments.clear()
        self.active = self.failure = None
        self.status.set(message)
        self._update_buttons()
        if self.closing:
            self.root.after_idle(self.root.destroy)

    def _close(self):
        if self.active is None:
            self.root.destroy()
        elif not self.closing:
            self.closing = True
            self._stop()
            self.root.after(5000, self.root.destroy)


def load_front_paths():
    folder = Path(get_package_share_directory("sim_real_gap_getting")) / "examples" / "front"
    report = json.loads((folder / "a0509_front_validation.json").read_text(encoding="utf-8"))
    setup = _load_virtual_path(folder, report["setup"])
    cycles = {
        f"F{index}": _load_virtual_path(folder, report["paths"][profile])
        for index, profile in enumerate(PROFILE_NAMES, 1)
    }
    if any(setup.segments[-1].target_rad != cycle.start_rad for cycle in cycles.values()):
        raise ValueError("준비 이동과 F1–F4의 시작 자세가 일치해야 합니다.")
    return setup, cycles


def main(argv=None):
    parser = argparse.ArgumentParser(description="Run A0509 F1–F4 in Doosan Virtual")
    parser.add_argument("--namespace", default="/", help="namespace used by the Virtual launch")
    arguments = sys.argv if argv is None else [parser.prog, *argv]
    options = parser.parse_args(remove_ros_args(args=arguments)[1:])

    try:
        setup, cycles = load_front_paths()
        root = tk.Tk()
    except (OSError, KeyError, ValueError, tk.TclError) as error:
        parser.exit(2, f"Virtual GUI 시작 실패 · {error}\n")
    domain = None if os.environ.get("ROS_DOMAIN_ID") else DEFAULT_VIRTUAL_DOMAIN_ID
    rclpy.init(args=arguments, domain_id=domain)
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = rclpy.create_node("a0509_virtual_trajectory_gui", namespace=options.namespace)
        executor.add_node(node)
        VirtualTrajectoryGui(root, node, executor, setup, cycles)
        root.mainloop()
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
