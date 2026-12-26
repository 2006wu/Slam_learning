#!/usr/bin/env python3

import csv
import math
import statistics
import sys
from pathlib import Path


def parse_bool(value: str) -> bool:
    return value.strip() not in ('0', 'false', 'False', '')


def parse_float(value: str) -> float:
    return float(value)


def percentile(values: list[float], fraction: float) -> float:
    if not values:
      return 0.0
    if len(values) == 1:
      return values[0]
    index = fraction * (len(values) - 1)
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
      return values[lower]
    blend = index - lower
    return values[lower] * (1.0 - blend) + values[upper] * blend


def summarize_csv(csv_path: Path) -> dict[str, float | int | str]:
    with csv_path.open(newline='', encoding='utf-8') as csv_file:
        rows = list(csv.DictReader(csv_file))

    if not rows:
        raise ValueError(f'CSV has no data rows: {csv_path}')

    message_count = len(rows)
    matcher_rows = [row for row in rows if parse_bool(row['matcher_ran'])]
    accepted_rows = [row for row in matcher_rows if parse_bool(row['accepted'])]
    keyframe_rows = [row for row in rows if parse_bool(row['keyframe_created'])]

    scores = sorted(parse_float(row['score']) for row in matcher_rows)
    translations = sorted(parse_float(row['correction_translation']) for row in rows)
    theta_degrees = sorted(
        math.degrees(parse_float(row['correction_theta'])) for row in rows)
    valid_points = sorted(parse_float(row['valid_points']) for row in matcher_rows)
    beam_counts = sorted(parse_float(row['beam_count']) for row in rows)
    stamps = [parse_float(row['stamp_sec']) for row in rows]

    matcher_run_count = len(matcher_rows)
    accepted_count = len(accepted_rows)
    acceptance_rate = (
        100.0 * accepted_count / matcher_run_count if matcher_run_count > 0 else 0.0)

    return {
        'name': csv_path.name,
        'path': str(csv_path),
        'messages': message_count,
        'duration_sec': max(stamps) - min(stamps),
        'matcher_runs': matcher_run_count,
        'accepted': accepted_count,
        'rejected': matcher_run_count - accepted_count,
        'acceptance_rate': acceptance_rate,
        'keyframes_created': len(keyframe_rows),
        'keyframe_count_final': int(parse_float(rows[-1]['keyframe_count'])),
        'active_submap_id_final': int(parse_float(rows[-1]['active_submap_id'])),
        'submap_count_final': int(parse_float(rows[-1]['submap_count'])),
        'frozen_submap_count_final': int(parse_float(rows[-1]['frozen_submap_count'])),
        'pose_graph_node_count_final': int(parse_float(rows[-1]['pose_graph_node_count'])),
        'pose_graph_edge_count_final': int(parse_float(rows[-1]['pose_graph_edge_count'])),
        'loop_closure_candidate_count_final': int(
            parse_float(rows[-1]['loop_closure_candidate_count'])),
        'loop_closure_validation_count_final': int(
            parse_float(rows[-1]['loop_closure_validation_count'])),
        'accepted_loop_closures_final': int(
            parse_float(rows[-1]['accepted_loop_closures'])),
        'score_mean': statistics.fmean(scores) if scores else 0.0,
        'score_p50': percentile(scores, 0.50),
        'score_p95': percentile(scores, 0.95),
        'translation_mean': statistics.fmean(translations),
        'translation_p95': percentile(translations, 0.95),
        'theta_deg_mean': statistics.fmean(theta_degrees),
        'theta_deg_p95': percentile(theta_degrees, 0.95),
        'valid_points_mean': statistics.fmean(valid_points) if valid_points else 0.0,
        'beam_count_mean': statistics.fmean(beam_counts),
        'tf_skips_final': int(parse_float(rows[-1]['tf_skips'])),
        'invalid_skips_final': int(parse_float(rows[-1]['invalid_skips'])),
        'latest_tf_fallbacks_final': int(parse_float(rows[-1]['latest_tf_fallbacks'])),
    }


def print_summary(summary: dict[str, float | int | str]) -> None:
    print(summary['name'])
    print(f"  path:               {summary['path']}")
    print(f"  messages:           {summary['messages']}")
    print(f"  duration_sec:       {summary['duration_sec']:.2f}")
    print(f"  matcher_runs:       {summary['matcher_runs']}")
    print(f"  accepted:           {summary['accepted']}")
    print(f"  rejected:           {summary['rejected']}")
    print(f"  acceptance_rate:    {summary['acceptance_rate']:.1f}%")
    print(f"  keyframes_created:  {summary['keyframes_created']}")
    print(f"  keyframe_count:     {summary['keyframe_count_final']}")
    print(f"  submap_count:       {summary['submap_count_final']}")
    print(f"  frozen_submaps:     {summary['frozen_submap_count_final']}")
    print(f"  active_submap_id:   {summary['active_submap_id_final']}")
    print(f"  pose_graph_nodes:   {summary['pose_graph_node_count_final']}")
    print(f"  pose_graph_edges:   {summary['pose_graph_edge_count_final']}")
    print(f"  loop_candidates:    {summary['loop_closure_candidate_count_final']}")
    print(f"  loop_validated:     {summary['loop_closure_validation_count_final']}")
    print(f"  loop_accepted:      {summary['accepted_loop_closures_final']}")
    print(f"  score_mean:         {summary['score_mean']:.3f}")
    print(f"  score_p50:          {summary['score_p50']:.3f}")
    print(f"  score_p95:          {summary['score_p95']:.3f}")
    print(f"  translation_mean:   {summary['translation_mean']:.4f} m")
    print(f"  translation_p95:    {summary['translation_p95']:.4f} m")
    print(f"  theta_deg_mean:     {summary['theta_deg_mean']:.3f} deg")
    print(f"  theta_deg_p95:      {summary['theta_deg_p95']:.3f} deg")
    print(f"  valid_points_mean:  {summary['valid_points_mean']:.1f}")
    print(f"  beam_count_mean:    {summary['beam_count_mean']:.1f}")
    print(f"  tf_skips_final:     {summary['tf_skips_final']}")
    print(f"  invalid_skips_final:{summary['invalid_skips_final']}")
    print(f"  latest_tf_fallbacks:{summary['latest_tf_fallbacks_final']}")


def print_comparison(summaries: list[dict[str, float | int | str]]) -> None:
    if len(summaries) < 2:
        return

    headers = [
        'name',
        'acceptance_rate',
        'keyframe_count_final',
        'submap_count_final',
        'pose_graph_edge_count_final',
        'loop_closure_candidate_count_final',
        'accepted_loop_closures_final',
        'score_mean',
        'translation_mean',
        'theta_deg_mean',
        'valid_points_mean',
    ]
    print('\ncomparison')
    print('  ' + ' | '.join(f'{header:>18}' for header in headers))
    for summary in summaries:
        print(
            '  ' + ' | '.join([
                f"{str(summary['name']):>18}",
                f"{summary['acceptance_rate']:>18.1f}",
                f"{summary['keyframe_count_final']:>18}",
                f"{summary['submap_count_final']:>18}",
                f"{summary['pose_graph_edge_count_final']:>18}",
                f"{summary['loop_closure_candidate_count_final']:>18}",
                f"{summary['accepted_loop_closures_final']:>18}",
                f"{summary['score_mean']:>18.3f}",
                f"{summary['translation_mean']:>18.4f}",
                f"{summary['theta_deg_mean']:>18.3f}",
                f"{summary['valid_points_mean']:>18.1f}",
            ])
        )


def main() -> int:
    if len(sys.argv) < 2:
        print('Usage: frontend_debug_report.py <csv_path> [<csv_path> ...]', file=sys.stderr)
        return 1

    summaries = []
    for raw_path in sys.argv[1:]:
        csv_path = Path(raw_path)
        if not csv_path.exists():
            print(f'CSV not found: {csv_path}', file=sys.stderr)
            return 1
        summaries.append(summarize_csv(csv_path))

    for index, summary in enumerate(summaries):
        if index > 0:
            print()
        print_summary(summary)

    print_comparison(summaries)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
