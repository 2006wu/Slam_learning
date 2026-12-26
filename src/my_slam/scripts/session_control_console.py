#!/usr/bin/env python3

import argparse
import json
import select
import subprocess
import sys
import termios
import threading
import time
import tty
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


RESET = '\033[0m'
BOLD = '\033[1m'
GREEN = '\033[38;5;82m'
YELLOW = '\033[38;5;214m'
RED = '\033[38;5;203m'
CYAN = '\033[38;5;51m'
WHITE = '\033[38;5;255m'


def colorize(text: str, color: str) -> str:
    return f'{color}{text}{RESET}'


class SessionControlConsole(Node):
    def __init__(self, control_state_path: Path, run_dir: Path, workspace_dir: Path) -> None:
        super().__init__('session_control_console')
        self._control_state_path = control_state_path
        self._run_dir = run_dir
        self._workspace_dir = workspace_dir
        self._publisher = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self._scripted_process: subprocess.Popen | None = None
        self._manual_linear = 0.0
        self._manual_angular = 0.0
        self._velocity_lock = threading.Lock()
        self._log_path = run_dir / 'control_console.log'
        self.create_timer(0.1, self._publish_velocity)
        self._write_state(active_mode='idle', last_action='console_started')

    def _append_log(self, message: str) -> None:
        timestamp = time.strftime('%H:%M:%S')
        line = f'[{timestamp}] {message}'
        self._log_path.parent.mkdir(parents=True, exist_ok=True)
        with self._log_path.open('a', encoding='utf-8') as handle:
            handle.write(line + '\n')
        print(colorize(line, CYAN))

    def _write_state(self, **fields: object) -> None:
        state = {}
        if self._control_state_path.exists():
            try:
                state = json.loads(self._control_state_path.read_text(encoding='utf-8'))
            except Exception:
                state = {}
        state.update(fields)
        self._control_state_path.parent.mkdir(parents=True, exist_ok=True)
        self._control_state_path.write_text(
            json.dumps(state, indent=2, sort_keys=True),
            encoding='utf-8',
        )

    def _publish_velocity(self) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        with self._velocity_lock:
            message.twist.linear.x = self._manual_linear
            message.twist.angular.z = self._manual_angular
        self._publisher.publish(message)

    def _set_manual_velocity(self, linear_x: float, angular_z: float) -> None:
        with self._velocity_lock:
            self._manual_linear = linear_x
            self._manual_angular = angular_z

    def stop_robot(self) -> None:
        self._set_manual_velocity(0.0, 0.0)
        if self._scripted_process is not None and self._scripted_process.poll() is None:
            self._scripted_process.terminate()
            try:
                self._scripted_process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._scripted_process.kill()
        self._scripted_process = None
        self._write_state(active_mode='idle', scripted_pid='-', last_action='stop_robot')
        self._append_log('robot stop requested')

    def run_reset(self) -> None:
        self.stop_robot()
        reset_candidates = (
            ['/reset_world', 'std_srvs/srv/Empty', '{}'],
            ['/reset_simulation', 'std_srvs/srv/Empty', '{}'],
        )
        for service_name, service_type, payload in reset_candidates:
            result = subprocess.run(
                ['ros2', 'service', 'call', service_name, service_type, payload],
                check=False,
                capture_output=True,
                text=True,
            )
            if result.returncode == 0:
                self._write_state(active_mode='idle', last_action=f'reset:{service_name}')
                self._append_log(f'reset requested via {service_name}')
                return
        self._append_log('reset service not available')

    def run_scripted(self) -> None:
        self.stop_robot()
        log_handle = (self._run_dir / 'scripted_controller.log').open('a', encoding='utf-8')
        self._scripted_process = subprocess.Popen(
            ['ros2', 'run', 'turtlebot_keyboard', 'scripted_controller'],
            cwd=self._workspace_dir,
            stdout=log_handle,
            stderr=subprocess.STDOUT,
        )
        self._write_state(
            active_mode='scripted',
            scripted_pid=self._scripted_process.pid,
            last_action='start_scripted',
        )
        self._append_log(f'started scripted controller pid={self._scripted_process.pid}')

    def run_manual(self) -> None:
        self.stop_robot()
        self._write_state(active_mode='manual', scripted_pid='-', last_action='start_manual')
        self._append_log('entered manual teleop mode')
        print(colorize(
            'Manual teleop: W/S forward-backward, A/D rotate, Space/X stop, Q leave manual mode',
            YELLOW,
        ))

        settings = termios.tcgetattr(sys.stdin)
        try:
            while rclpy.ok():
                tty.setraw(sys.stdin.fileno())
                select.select([sys.stdin], [], [], None)
                key = sys.stdin.read(1)
                if key.lower() == 'q' or key == '\x03':
                    break
                if key.lower() == 'w':
                    self._set_manual_velocity(0.12, 0.0)
                elif key.lower() == 's':
                    self._set_manual_velocity(-0.12, 0.0)
                elif key.lower() == 'a':
                    self._set_manual_velocity(0.0, 0.6)
                elif key.lower() == 'd':
                    self._set_manual_velocity(0.0, -0.6)
                elif key in (' ', 'x', 'X'):
                    self._set_manual_velocity(0.0, 0.0)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            self._set_manual_velocity(0.0, 0.0)
            self._write_state(active_mode='idle', scripted_pid='-', last_action='leave_manual')
            self._append_log('left manual teleop mode')

    def show_discovery(self) -> None:
        topics = subprocess.run(
            ['ros2', 'topic', 'list'],
            check=False,
            capture_output=True,
            text=True,
        ).stdout.strip()
        actions = subprocess.run(
            ['ros2', 'action', 'list'],
            check=False,
            capture_output=True,
            text=True,
        ).stdout.strip()
        services = subprocess.run(
            ['ros2', 'service', 'list'],
            check=False,
            capture_output=True,
            text=True,
        ).stdout.strip()
        print(colorize('\nDiscovered topics:', GREEN))
        print(topics or '(none)')
        print(colorize('\nDiscovered actions:', GREEN))
        print(actions or '(none)')
        print(colorize('\nDiscovered services:', GREEN))
        print(services or '(none)')
        print('')
        self._append_log('printed ROS interface discovery')

    def show_artifacts(self) -> None:
        print(colorize('\nSession Artifacts', GREEN))
        print(f'run_dir: {self._run_dir}')
        print(f'control_state: {self._control_state_path}')
        print(f'frontend_csv: {self._run_dir / "frontend_debug.csv"}')
        print(f'rosbag: {self._run_dir / "rosbag"}')
        print(f'logs: {self._run_dir}')
        print('')
        self._append_log('printed artifact paths')


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Interactive control console for the tmux session.')
    parser.add_argument('--control-state-path', required=True)
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--workspace-dir', required=True)
    return parser.parse_args()


def print_menu() -> None:
    print(colorize('\nSession Control Console', WHITE))
    print(colorize('1', GREEN) + ' reset world / robot pose')
    print(colorize('2', GREEN) + ' control robot')
    print(colorize('3', GREEN) + ' stop active controller')
    print(colorize('4', GREEN) + ' show discovered ROS interfaces')
    print(colorize('5', GREEN) + ' show artifact paths')
    print(colorize('q', RED) + ' quit console')


def print_control_submenu() -> None:
    print(colorize('\nControl Mode', WHITE))
    print(colorize('1', GREEN) + ' manual teleop')
    print(colorize('2', GREEN) + ' scripted controller')
    print(colorize('b', YELLOW) + ' back')


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = SessionControlConsole(
        control_state_path=Path(args.control_state_path),
        run_dir=Path(args.run_dir),
        workspace_dir=Path(args.workspace_dir),
    )

    executor_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    executor_thread.start()
    try:
        while True:
            print_menu()
            choice = input(colorize('select> ', CYAN)).strip().lower()
            if choice == '1':
                node.run_reset()
            elif choice == '2':
                while True:
                    print_control_submenu()
                    control_choice = input(colorize('control> ', CYAN)).strip().lower()
                    if control_choice == '1':
                        node.run_manual()
                        break
                    if control_choice == '2':
                        node.run_scripted()
                        break
                    if control_choice == 'b':
                        break
                    print(colorize('unknown control choice', RED))
            elif choice == '3':
                node.stop_robot()
            elif choice == '4':
                node.show_discovery()
            elif choice == '5':
                node.show_artifacts()
            elif choice == 'q':
                break
            else:
                print(colorize('unknown choice', RED))
    except (KeyboardInterrupt, EOFError, ExternalShutdownException):
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        executor_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
