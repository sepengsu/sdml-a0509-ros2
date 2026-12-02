"""Open A0509 Virtual playback and supervised Real data collection in one window."""

import argparse
import sys
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.utilities import remove_ros_args

from . import DEFAULT_REAL_DOMAIN_ID, DEFAULT_VIRTUAL_DOMAIN_ID
from .front_real_gui import FrontRealGui
from .virtual_trajectory_gui import VirtualTrajectoryGui, load_front_paths


def _domain(value: str) -> int:
    try:
        domain = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("ROS domain must be an integer from 0 to 232") from error
    if not 0 <= domain <= 232:
        raise argparse.ArgumentTypeError("ROS domain must be an integer from 0 to 232")
    return domain


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("--virtual-domain", type=_domain,
                        default=DEFAULT_VIRTUAL_DOMAIN_ID, help="Virtual ROS domain")
    parser.add_argument("--real-domain", type=_domain, default=DEFAULT_REAL_DOMAIN_ID,
                        help="initial Real ROS domain")
    parser.add_argument("--tab", choices=("virtual", "real"), default="virtual",
                        help="tab selected on startup")
    parser.add_argument("--namespace", default="/", help="namespace used by the Virtual launch")
    arguments = sys.argv if argv is None else [parser.prog, *argv]
    options = parser.parse_args(remove_ros_args(args=arguments)[1:])

    try:
        setup, cycles = load_front_paths()
        root = tk.Tk()
    except (OSError, KeyError, ValueError, tk.TclError) as error:
        parser.exit(2, f"Data Getter 시작 실패 · {error}\n")
    rclpy.init(args=arguments, domain_id=options.virtual_domain)
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = rclpy.create_node("a0509_data_getter", namespace=options.namespace or "/")
        executor.add_node(node)
        root.title("Data Getter")
        root.geometry("1100x860")
        root.minsize(900, 660)
        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True)
        virtual_tab = ttk.Frame(tabs)
        real_tab = ttk.Frame(tabs)
        tabs.add(virtual_tab, text="Virtual")
        tabs.add(real_tab, text="Real")

        virtual = VirtualTrajectoryGui(root, node, executor, setup, cycles, parent=virtual_tab)
        canvas = tk.Canvas(real_tab, borderwidth=0, highlightthickness=0)
        scroll = ttk.Scrollbar(real_tab, orient="vertical", command=canvas.yview)
        scroll.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        canvas.configure(yscrollcommand=scroll.set)
        real_content = ttk.Frame(canvas)
        content_id = canvas.create_window(0, 0, window=real_content, anchor="nw")
        real_content.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(content_id, width=event.width))
        real = FrontRealGui(
            parent=real_content, initial_domain=options.real_domain,
            initial_mount_xyz="", initial_mount_rpy="",
        )
        tabs.select(real_tab if options.tab == "real" else virtual_tab)

        def close():
            if real.worker is not None and real.worker.is_alive():
                tabs.select(real_tab)
                real._close()
            else:
                virtual._close()

        root.protocol("WM_DELETE_WINDOW", close)
        root.mainloop()
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
