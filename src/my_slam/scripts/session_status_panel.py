#!/usr/bin/env python3

import argparse
import json
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node

from my_slam.msg import FrontendDebug


RESET = '\033[0m'
BOLD = '\033[1m'
GREEN = '\033[38;5;82m'
YELLOW = '\033[38;5;214m'
RED = '\033[38;5;203m'
CYAN = '\033[38;5;51m'
WHITE = '\033[38;5;255m'
DIM = '\033[2m'


def colorize(text: str, color: str) -> str:
    return f'{color}{text}{RESET}'


def badge(ok: bool, label: str) -> str:
    if ok:
      return colorize(f' {label} ', GREEN)
    return colorize(f' {label} ', RED)


def soft_badge(label: str, color: str) -> str:
    return colorize(f' {label} ', color)


def box(title: str, rows: list[str], color: str) -> list[str]:
    width = max(len(_strip_ansi(title)) + 4, *(len(_strip_ansi(row)) + 4 for row in rows), 24)
    top = f'{color}+{"-" * (width - 2)}{RESET}'
    title_row = f'{color}|{RESET} {BOLD}{title}{RESET}' + ' ' * (width - len(_strip_ansi(title)) - 4) + f'{color}|{RESET}'
    output = [top, title_row, top]
    for row in rows:
        padding = width - len(_strip_ansi(row)) - 4
        output.append(f'{color}|{RESET} {row}{" " * padding} {color}|{RESET}')
    output.append(top)
    return output


def _strip_ansi(text: str) -> str:
    output = []
    index = 0
    while index < len(text):
        if text[index] == '\033':
            while index < len(text) and text[index] != 'm':
                index += 1
            index += 1
            continue
        output.append(text[index])
        index += 1
    return ''.join(output)


def run_cli(command: list[str]) -> list[str]:
    result = subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        return []
    return [line.strip() for line in result.stdout.splitlines() if line.strip()]


class SessionStatusPanel(Node):
    def __init__(self, control_state_path: Path, run_dir: Path) -> None:
        super().__init__('session_status_panel')
        self._control_state_path = control_state_path
        self._run_dir = run_dir
        self._latest_debug = None
        self._latest_debug_received_at = 0.0
        self._status_log_path = self._run_dir / 'status_panel.log'

        self.create_subscription(
            FrontendDebug,
            '/my_slam/frontend_debug',
            self._handle_debug,
            10,
        )
        self.create_timer(1.0, self._render)

    def _handle_debug(self, message: FrontendDebug) -> None:
        self._latest_debug = message
        self._latest_debug_received_at = time.monotonic()

    def _read_control_state(self) -> dict:
        if not self._control_state_path.exists():
            return {}
        try:
            return json.loads(self._control_state_path.read_text(encoding='utf-8'))
        except Exception:
            return {}

    def _render(self) -> None:
        node_names = set(run_cli(['ros2', 'node', 'list']))
        topic_names = set(run_cli(['ros2', 'topic', 'list']))
        action_names = set(run_cli(['ros2', 'action', 'list']))
        service_names = set(run_cli(['ros2', 'service', 'list']))
        control_state = self._read_control_state()

        clock_ok = '/clock' in topic_names
        scan_ok = '/scan' in topic_names
        slam_ok = '/my_slam' in node_names
        debug_ok = (
            self._latest_debug is not None and
            time.monotonic() - self._latest_debug_received_at < 3.0
        )

        lines = ['\033[2J\033[H', f'{BOLD}{WHITE}Session Status Panel{RESET}', '']

        lines.extend(box(
            'Core Health',
            [
                f'ROS clock       {badge(clock_ok, "UP" if clock_ok else "DOWN")}',
                f'/scan topic     {badge(scan_ok, "UP" if scan_ok else "DOWN")}',
                f'my_slam node    {badge(slam_ok, "UP" if slam_ok else "DOWN")}',
                f'frontend_debug  {soft_badge("FRESH", GREEN) if debug_ok else soft_badge("STALE", YELLOW)}',
            ],
            CYAN,
        ))
        lines.append('')
        lines.extend(box(
            'Control',
            [
                f'active mode     {color_state_value(control_state.get("active_mode", "idle"))}',
                f'last action     {control_state.get("last_action", "none")}',
                f'scripted pid    {control_state.get("scripted_pid", "-")}',
            ],
            GREEN,
        ))
        lines.append('')
        lines.extend(box(
            'Features',
            [
                f'reset service   {soft_badge("YES", GREEN) if ("/reset_world" in service_names or "/reset_simulation" in service_names) else soft_badge("NO", RED)}',
                f'nav2 action     {soft_badge("YES", GREEN) if "/navigate_to_pose" in action_names else soft_badge("NO", YELLOW)}',
            ],
            YELLOW,
        ))

        if self._latest_debug is not None:
            debug = self._latest_debug
            lines.append('')
            lines.extend(box(
                'Frontend',
                [
                    f'keyframes       {debug.keyframe_count}',
                    f'submaps         total={debug.submap_count} frozen={debug.frozen_submap_count} active={debug.active_submap_id}',
                    f'pose graph      nodes={debug.pose_graph_node_count} edges={debug.pose_graph_edge_count}',
                    f'loop closure    cand={debug.loop_closure_candidate_count} valid={debug.loop_closure_validation_count} accept={debug.accepted_loop_closures}',
                    f'matcher         ran={int(debug.matcher_ran)} accepted={int(debug.accepted)} score={debug.score:.3f}',
                    f'correction      trans={debug.correction_translation:.3f}m theta={debug.correction_theta:.3f}rad',
                ],
                WHITE,
            ))

        lines.append('')
        lines.extend(box(
            'Artifacts',
            [
                f'run dir         {self._run_dir}',
                f'control state   {self._control_state_path}',
            ],
            '\033[38;5;141m',
        ))

        output = '\n'.join(lines)
        print(output, end='', flush=True)
        self._status_log_path.parent.mkdir(parents=True, exist_ok=True)
        self._status_log_path.write_text(
            output.replace('\033[2J\033[H', ''),
            encoding='utf-8',
        )


def color_state_value(value: str) -> str:
    if value == 'manual':
        return colorize(value, YELLOW)
    if value == 'scripted':
        return colorize(value, GREEN)
    if value == 'idle':
        return colorize(value, WHITE)
    return colorize(value, CYAN)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Render a colored runtime status panel.')
    parser.add_argument('--control-state-path', required=True)
    parser.add_argument('--run-dir', required=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = SessionStatusPanel(
        control_state_path=Path(args.control_state_path),
        run_dir=Path(args.run_dir),
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
