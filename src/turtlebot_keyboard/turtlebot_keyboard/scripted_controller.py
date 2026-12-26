#!/usr/bin/env python3

import time
from dataclasses import dataclass
from typing import Sequence

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node


@dataclass(frozen=True)
class MotionStep:
    duration_sec: float
    linear_x: float
    angular_z: float
    label: str


def default_square_plan() -> tuple[MotionStep, ...]:
    """Return a repeatable square-like trajectory for frontend evaluation."""
    return (
        MotionStep(2.5, 0.12, 0.0, 'forward_1'),
        MotionStep(2.8, 0.0, 0.55, 'turn_left_1'),
        MotionStep(2.5, 0.12, 0.0, 'forward_2'),
        MotionStep(2.8, 0.0, 0.55, 'turn_left_2'),
        MotionStep(2.5, 0.12, 0.0, 'forward_3'),
        MotionStep(2.8, 0.0, 0.55, 'turn_left_3'),
        MotionStep(2.5, 0.12, 0.0, 'forward_4'),
        MotionStep(2.8, 0.0, 0.55, 'turn_left_4'),
        MotionStep(1.0, 0.0, 0.0, 'settle'),
    )


def total_duration_sec(plan: Sequence[MotionStep]) -> float:
    """Return the total duration of the scripted motion plan."""
    return sum(step.duration_sec for step in plan)


class ScriptedController(Node):
    """Publish a deterministic velocity sequence for repeatable SLAM tests."""

    def __init__(self) -> None:
        super().__init__('scripted_controller')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('start_delay_sec', 2.0)
        self.declare_parameter('repeat', False)
        self.declare_parameter('shutdown_on_complete', True)

        publish_rate = float(self.get_parameter('publish_rate').value)
        self._start_delay_sec = float(self.get_parameter('start_delay_sec').value)
        self._repeat = bool(self.get_parameter('repeat').value)
        self._shutdown_on_complete = bool(
            self.get_parameter('shutdown_on_complete').value)

        if publish_rate <= 0.0:
            raise ValueError('publish_rate must be greater than zero')
        if self._start_delay_sec < 0.0:
            raise ValueError('start_delay_sec must be greater than or equal to zero')

        self._plan = default_square_plan()
        self._publisher = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self._timer = self.create_timer(1.0 / publish_rate, self._publish_current_command)
        self._start_time = time.monotonic()
        self._step_index = 0
        self._step_started_at = None
        self._finished = False
        self._shutdown_requested = False

        self.get_logger().info(
            'scripted_controller ready: steps=%d total_duration=%.1fs start_delay=%.1fs '
            'repeat=%s' % (
                len(self._plan),
                total_duration_sec(self._plan),
                self._start_delay_sec,
                'true' if self._repeat else 'false',
            )
        )

    def _publish_current_command(self) -> None:
        now = time.monotonic()
        if self._shutdown_requested:
            self._timer.cancel()
            self.stop()
            rclpy.shutdown()
            return

        if self._finished:
            self._publish_velocity(0.0, 0.0)
            return

        if now - self._start_time < self._start_delay_sec:
            self._publish_velocity(0.0, 0.0)
            return

        if self._step_started_at is None:
            self._step_started_at = now
            self.get_logger().info(
                'starting step: %s' % self._plan[self._step_index].label)

        current_step = self._plan[self._step_index]
        elapsed = now - self._step_started_at
        if elapsed >= current_step.duration_sec:
            self._step_index += 1
            self._step_started_at = now
            if self._step_index >= len(self._plan):
                if self._repeat:
                    self._step_index = 0
                    self.get_logger().info('motion plan completed, restarting')
                else:
                    self._finished = True
                    self._publish_velocity(0.0, 0.0)
                    self.get_logger().info('motion plan completed')
                    if self._shutdown_on_complete:
                        self.get_logger().info('shutting down scripted_controller')
                        self._shutdown_requested = True
                    return
            self.get_logger().info(
                'starting step: %s' % self._plan[self._step_index].label)
            current_step = self._plan[self._step_index]

        self._publish_velocity(current_step.linear_x, current_step.angular_z)

    def _publish_velocity(self, linear_x: float, angular_z: float) -> None:
        if not self._context_is_valid():
            return
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.linear.x = linear_x
        message.twist.angular.z = angular_z
        try:
            self._publisher.publish(message)
        except Exception:
            if self._context_is_valid():
                raise

    def stop(self) -> None:
        if not self._context_is_valid():
            return
        self._publish_velocity(0.0, 0.0)

    def _context_is_valid(self) -> bool:
        return self.context.ok()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScriptedController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
