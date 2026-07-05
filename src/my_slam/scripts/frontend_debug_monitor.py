#!/usr/bin/env python3

import csv
import math
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from my_slam.msg import FrontendDebug


class FrontendDebugMonitor(Node):
    def __init__(self) -> None:
        super().__init__('frontend_debug_monitor')
        self.declare_parameter('save_csv', False)
        self.declare_parameter('output_path', '')
        self._message_count = 0
        self._accepted_count = 0
        self._rejected_count = 0
        self._matcher_run_count = 0
        self._keyframe_created_count = 0
        self._latest_keyframe_count = 0
        self._latest_active_submap_id = 0
        self._latest_submap_count = 0
        self._latest_frozen_submap_count = 0
        self._latest_pose_graph_node_count = 0
        self._latest_pose_graph_edge_count = 0
        self._latest_loop_closure_candidate_count = 0
        self._latest_loop_closure_validation_count = 0
        self._latest_accepted_loop_closure_count = 0
        self._translation_correction_sum = 0.0
        self._angular_correction_sum = 0.0
        self._score_sum = 0.0
        self._csv_file = None
        self._csv_writer = None

        save_csv = bool(self.get_parameter('save_csv').value)
        output_path = str(self.get_parameter('output_path').value)
        if save_csv:
            if not output_path:
                raise ValueError('output_path must be set when save_csv is true')
            self._initialize_csv(Path(output_path))

        self.create_subscription(
            FrontendDebug,
            '/my_slam/frontend_debug',
            self._handle_debug,
            10,
        )
        self.create_timer(2.0, self._report)

    def _handle_debug(self, message: FrontendDebug) -> None:
        self._message_count += 1
        self._translation_correction_sum += message.correction_translation
        self._angular_correction_sum += message.correction_theta
        self._latest_keyframe_count = message.keyframe_count
        self._latest_active_submap_id = message.active_submap_id
        self._latest_submap_count = message.submap_count
        self._latest_frozen_submap_count = message.frozen_submap_count
        self._latest_pose_graph_node_count = message.pose_graph_node_count
        self._latest_pose_graph_edge_count = message.pose_graph_edge_count
        self._latest_loop_closure_candidate_count = message.loop_closure_candidate_count
        self._latest_loop_closure_validation_count = message.loop_closure_validation_count
        self._latest_accepted_loop_closure_count = message.accepted_loop_closures

        if message.keyframe_created:
            self._keyframe_created_count += 1

        if message.matcher_ran:
            self._matcher_run_count += 1
            self._score_sum += message.score
            if message.accepted:
                self._accepted_count += 1
            else:
                self._rejected_count += 1

        if self._csv_writer is not None:
            self._csv_writer.writerow({
                'stamp_sec': message.stamp.sec + message.stamp.nanosec * 1e-9,
                'beam_count': message.beam_count,
                'matcher_ran': int(message.matcher_ran),
                'accepted': int(message.accepted),
                'used_match': int(message.used_match),
                'score': message.score,
                'valid_points': message.valid_points,
                'predicted_x': message.predicted_x,
                'predicted_y': message.predicted_y,
                'predicted_theta': message.predicted_theta,
                'selected_x': message.selected_x,
                'selected_y': message.selected_y,
                'selected_theta': message.selected_theta,
                'matched_x': message.matched_x,
                'matched_y': message.matched_y,
                'matched_theta': message.matched_theta,
                'correction_translation': message.correction_translation,
                'correction_theta': message.correction_theta,
                'acceptance_rate': message.acceptance_rate,
                'average_translation_correction': message.average_translation_correction,
                'average_angular_correction': message.average_angular_correction,
                'keyframe_created': int(message.keyframe_created),
                'keyframe_count': message.keyframe_count,
                'active_submap_id': message.active_submap_id,
                'submap_count': message.submap_count,
                'frozen_submap_count': message.frozen_submap_count,
                'pose_graph_node_count': message.pose_graph_node_count,
                'pose_graph_edge_count': message.pose_graph_edge_count,
                'loop_closure_candidate_count': message.loop_closure_candidate_count,
                'loop_closure_validation_count': message.loop_closure_validation_count,
                'accepted_loop_closures': message.accepted_loop_closures,
                'rejected_matches': message.rejected_matches,
                'tf_skips': message.tf_skips,
                'invalid_skips': message.invalid_skips,
                'latest_tf_fallbacks': message.latest_tf_fallbacks,
            })
            self._csv_file.flush()

    def _report(self) -> None:
        if self._message_count == 0:
            self.get_logger().info('waiting for /my_slam/frontend_debug')
            return

        acceptance_rate = 0.0
        average_score = 0.0
        if self._matcher_run_count > 0:
            acceptance_rate = 100.0 * self._accepted_count / self._matcher_run_count
            average_score = self._score_sum / self._matcher_run_count

        average_translation = self._translation_correction_sum / self._message_count
        average_theta_deg = math.degrees(
            self._angular_correction_sum / self._message_count)

        self.get_logger().info(
            'messages=%d matcher_runs=%d accepted=%d rejected=%d '
            'acceptance_rate=%.1f%% avg_score=%.3f avg_translation=%.3fm '
            'avg_theta=%.2fdeg keyframes=%d latest_keyframe_count=%d '
            'submaps=%d frozen=%d active_submap=%d pose_graph=(%d,%d) '
            'loop=(%d,%d,%d)' % (
                self._message_count,
                self._matcher_run_count,
                self._accepted_count,
                self._rejected_count,
                acceptance_rate,
                average_score,
                average_translation,
                average_theta_deg,
                self._keyframe_created_count,
                self._latest_keyframe_count,
                self._latest_submap_count,
                self._latest_frozen_submap_count,
                self._latest_active_submap_id,
                self._latest_pose_graph_node_count,
                self._latest_pose_graph_edge_count,
                self._latest_loop_closure_candidate_count,
                self._latest_loop_closure_validation_count,
                self._latest_accepted_loop_closure_count,
            )
        )

    def _initialize_csv(self, output_path: Path) -> None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        self._csv_file = output_path.open('w', newline='', encoding='utf-8')
        self._csv_writer = csv.DictWriter(
            self._csv_file,
            fieldnames=[
                'stamp_sec',
                'beam_count',
                'matcher_ran',
                'accepted',
                'used_match',
                'score',
                'valid_points',
                'predicted_x',
                'predicted_y',
                'predicted_theta',
                'selected_x',
                'selected_y',
                'selected_theta',
                'matched_x',
                'matched_y',
                'matched_theta',
                'correction_translation',
                'correction_theta',
                'acceptance_rate',
                'average_translation_correction',
                'average_angular_correction',
                'keyframe_created',
                'keyframe_count',
                'active_submap_id',
                'submap_count',
                'frozen_submap_count',
                'pose_graph_node_count',
                'pose_graph_edge_count',
                'loop_closure_candidate_count',
                'loop_closure_validation_count',
                'accepted_loop_closures',
                'rejected_matches',
                'tf_skips',
                'invalid_skips',
                'latest_tf_fallbacks',
            ],
        )
        self._csv_writer.writeheader()
        self.get_logger().info('recording frontend debug CSV: %s' % output_path)

    def close(self) -> None:
        if self._csv_file is not None:
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None


def main() -> None:
    rclpy.init()
    node = FrontendDebugMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
