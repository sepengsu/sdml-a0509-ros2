"""Render the saved A0509 F1–F4 plans in robot-base coordinates."""

import argparse
import json
from pathlib import Path
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
from matplotlib.patches import FancyBboxPatch


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/a0509_dynamics_experiment"))
from a0509_dynamics_experiment.urdf_kinematics import A0509Urdf  # noqa: E402

TRAJECTORIES = ROOT / "src/sim_real_gap_getting/examples/front"
URDF = ROOT / "src/doosan-robot2/dsr_description2/urdf/a0509.urdf"
OUTPUT = ROOT / "results/sim_real_gap_getting/a0509_front_trajectories_3d.png"
JOINTS = [f"joint_{index}" for index in range(1, 7)]
PROFILES = ("f1_slow_forward", "f2_medium_forward", "f3_front_postures", "f4_wrist_and_holds")
COLORS = ("#A34F16", "#265FCA", "#097E76", "#823CB0")
INK = "#15283E"
SECONDARY = "#496079"


def read_path(filename, robot):
    record = json.loads((TRAJECTORIES / filename).read_text(encoding="utf-8"))
    if record["joint_names"] != JOINTS or record["units"] != "rad":
        raise ValueError(f"{filename} must contain joint_1 through joint_6 in radians")
    times = np.array([point["time_s"] for point in record["points"]])
    joints = [point["q_rad"] for point in record["points"]]
    xyz = np.array([robot.links_mm(q)[-1] for q in joints])
    return times, joints, xyz


def hold_indices(times, intervals):
    hold_midpoints = [(entry["start_s"] + entry["end_s"]) / 2
                      for entry in intervals if entry["kind"] == "hold"]
    return np.searchsorted(times, hold_midpoints)


def font(size, bold=False):
    weight = "Bold" if bold else "Regular"
    path = Path(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc")
    return FontProperties(fname=path if path.is_file() else None, size=size)


def axis(fig, rect, limits, ticks, elevation, azimuth):
    ax = fig.add_axes(rect, projection="3d", proj_type="ortho", facecolor="none")
    ax.view_init(elev=elevation, azim=azimuth)
    ax.set_box_aspect([high - low for low, high in limits])
    for name, dimension, bounds, marks in zip(
            "XYZ", (ax.xaxis, ax.yaxis, ax.zaxis), limits, ticks):
        ax.set(**{f"{name.lower()}lim": bounds, f"{name.lower()}ticks": marks})
        dimension.set_pane_color((0.96, 0.973, 0.988, 0.88))
        dimension.line.set_color("#8CA0B5")
        dimension.set_label_text(f"{name} (mm)", fontsize=10, color=SECONDARY)
        dimension.labelpad = 4
    ax.tick_params(labelsize=9, colors=SECONDARY, pad=0)
    return ax


def render(output):
    robot = A0509Urdf(URDF)
    report = json.loads((TRAJECTORIES / "a0509_front_validation.json").read_text(encoding="utf-8"))
    setup_time, _, setup = read_path(report["setup"]["json"], robot)
    f1_plan, f2_plan, f3_plan, f4_plan = (report["paths"][name] for name in PROFILES)
    f1_time, _, f1 = read_path(f1_plan["json"], robot)
    f3_time, _, f3 = read_path(f3_plan["json"], robot)
    f4_time, f4_q, f4 = read_path(f4_plan["json"], robot)
    f3_holds = hold_indices(f3_time, f3_plan["intervals"])
    f4_holds = hold_indices(f4_time, f4_plan["intervals"])
    wrist_start = f4_plan["intervals"][0]["end_s"]
    wrist_end = f4_plan["intervals"][-1]["start_s"]
    wrist = f4[(f4_time >= wrist_start) & (f4_time <= wrist_end)]
    _, f3_y_span, f3_z_span = np.ptp(f3, axis=0)

    plt.rcParams.update({"axes.unicode_minus": False,
                         "grid.color": "#DFE6EF", "grid.linewidth": 0.75})
    fig = plt.figure(figsize=(15.8, 9.4), facecolor="#F4F6FA")

    def label(x, y, text, size, *, bold=False, color=INK):
        fig.text(x, y, text, fontproperties=font(size, bold), color=color, va="center")

    def card(x, y, width, height):
        fig.add_artist(FancyBboxPatch(
            (x, y), width, height, boxstyle="round,pad=0.008,rounding_size=0.018",
            transform=fig.transFigure, facecolor="white", edgecolor="#DDE5EF",
            linewidth=0.9, zorder=-10,
        ))

    setup_color, forward_color, f3_color, f4_color = COLORS
    label(.050, .944, "A0509 sim-to-real 설계 궤적", 28, bold=True)
    label(.051, .899, "로봇 베이스 좌표계 · 플랜지 중심(link_6) · 공통 준비 이동과 F1–F4 각 1회",
          12, color=SECONDARY)
    card(.052, .085, .529, .765)
    card(.610, .478, .338, .372)
    card(.610, .085, .338, .365)

    label(.069, .820, "전체 경로", 16, bold=True)
    label(.069, .788, "준비 이동 후 네 경로가 같은 위치에서 시작해 복귀합니다.", 10, color=SECONDARY)
    overview = axis(fig, [.062, .226, .508, .560],
                    [(175, 530), (-40, 55), (600, 715)],
                    [[200, 300, 400, 500], [-25, 0, 25, 50], [620, 660, 700]], 29, -62)
    dashed = (0, (5, 3))
    overview.plot(*setup.T, color=setup_color, linewidth=3, linestyle=dashed)
    overview.plot(*f1.T, color=forward_color, linewidth=3.1)
    overview.plot(*f3.T, color=f3_color, linewidth=2.65)
    overview.plot(*wrist.T, color=f4_color, linewidth=3.2)
    overview.scatter(*setup[0], s=53, facecolors="white", edgecolors=setup_color)
    overview.scatter(*setup[-1], s=55, marker="D", facecolors=INK, edgecolors="white")
    legend = (
        Line2D([0], [0], color=setup_color, lw=2.7, ls=dashed,
               label=f"준비 이동 · {setup_time[-1]:g} s"),
        Line2D([0], [0], color=forward_color, lw=2.8,
               label=f"F1/F2 공통 경로 · {f1_time[-1]:g} s / {f2_plan['duration_s']:g} s"),
        Line2D([0], [0], color=f3_color, lw=2.6, label=f"F3 전방 자세 변경 · {f3_time[-1]:g} s"),
        Line2D([0], [0], color=f4_color, lw=2.8, label=f"F4 손목 구간 · 전체 {f4_time[-1]:g} s"),
        Line2D([0], [0], color=setup_color, marker="o", markerfacecolor="white", ls="None", label="준비 시작"),
        Line2D([0], [0], color=INK, marker="D", ls="None", label="반복 시작·복귀"),
    )
    fig.legend(handles=legend, loc="upper left", bbox_to_anchor=(.069, .223), ncol=2,
               frameon=False, borderaxespad=0, labelcolor=INK, prop=font(10),
               labelspacing=.80, handletextpad=.57, handlelength=2.6, columnspacing=1.85)
    label(.069, .110, "F1과 F2는 공간 경로가 같고 한 사이클의 소요 시간이 다릅니다.", 10, color=SECONDARY)

    label(.627, .820, "F3  전방 자세 변경", 15, bold=True, color=f3_color)
    label(.627, .790, f"전방 확대 · 전체 Y 변화 {f3_y_span:.1f} mm · Z 변화 {f3_z_span:.1f} mm",
          9.5, color=SECONDARY)
    detail = axis(fig, [.631, .514, .292, .272],
                  [(387, 502), (-17, 22), (669, 707)],
                  [[400, 440, 480], [-10, 0, 10, 20], [675, 685, 695, 705]], 32, -48)
    detail.plot(*f3[f3[:, 0] >= 390].T, color=f3_color, linewidth=2.7)
    detail.scatter(*f3[f3_holds].T, s=40, facecolors="white", edgecolors=f3_color, depthshade=False)
    label(.627, .494, "원으로 표시한 두 자세에서 각각 1초 정지", 9.5, color=SECONDARY)

    label(.627, .421, "F4  손목 자세 변경", 15, bold=True, color=f4_color)
    label(.627, .391, f"전방 확대 · 손목을 움직이는 {wrist_start:g}–{wrist_end:g} s 구간", 9.5, color=SECONDARY)
    orientation = axis(fig, [.631, .122, .292, .268],
                       [(476, 523), (-15, 63), (665, 703)],
                       [[480, 500, 520], [-10, 10, 30, 50], [670, 680, 690, 700]], 29, -51)
    orientation.plot(*wrist.T, color=f4_color, linewidth=2.8)
    for index, color in zip(f4_holds, (f4_color, "#BA3A65")):
        position, rotation = robot.flange_pose_mm(f4_q[index])
        orientation.scatter(*position, s=42, facecolors="white", edgecolors=color)
        orientation.quiver(*position, *rotation[:, 0], length=34, normalize=True,
                           color=color, linewidth=1.55, arrow_length_ratio=.23)
    label(.627, .101, "화살표는 두 정지 자세에서의 플랜지 +X 방향", 9.5, color=SECONDARY)
    label(.051, .041, "100 Hz 관절각 JSON에서 순기구학으로 계산한 계획 경로 · 그리퍼 미장착 모델",
          10, color=SECONDARY)

    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=225)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT, help="PNG output path")
    args = parser.parse_args()
    render(args.output)
    print(args.output.resolve())


if __name__ == "__main__":
    main()
