#!/usr/bin/env python3

import argparse
import os
import time
from pathlib import Path


RESET = '\033[0m'
BOLD = '\033[1m'
GREEN = '\033[38;5;82m'
YELLOW = '\033[38;5;214m'
RED = '\033[38;5;203m'
CYAN = '\033[38;5;51m'
WHITE = '\033[38;5;255m'
COLORS = (
    CYAN,
    '\033[38;5;177m',
    '\033[38;5;111m',
    '\033[38;5;203m',
    '\033[38;5;141m',
    '\033[38;5;220m',
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description='Tail multiple session log files with colored source labels.')
    parser.add_argument(
        '--source',
        action='append',
        default=[],
        metavar='LABEL=PATH',
        help='A log source to watch.')
    parser.add_argument(
        '--poll-interval',
        type=float,
        default=0.2,
        help='Polling interval in seconds.')
    return parser.parse_args()


def parse_sources(raw_sources: list[str]) -> list[tuple[str, Path]]:
    sources: list[tuple[str, Path]] = []
    for raw_source in raw_sources:
        if '=' not in raw_source:
            raise ValueError(f'invalid source specification: {raw_source}')
        label, path = raw_source.split('=', 1)
        sources.append((label.strip(), Path(path).expanduser()))
    if not sources:
        raise ValueError('at least one --source LABEL=PATH is required')
    return sources


def print_banner(sources: list[tuple[str, Path]]) -> None:
    print(f'{BOLD}{WHITE}Session Log Viewer{RESET}')
    for index, (label, path) in enumerate(sources):
        color = COLORS[index % len(COLORS)]
        print(f'{color}[{label:<8}]{RESET} {path}')
    print('')


def highlight_level(content: str) -> str:
    if '[ERROR]' in content or 'ERROR' in content:
        return f'{RED}{BOLD}{content}{RESET}'
    if '[WARN]' in content or 'WARN' in content:
        return f'{YELLOW}{content}{RESET}'
    if '[INFO]' in content or 'INFO' in content:
        return f'{GREEN}{content}{RESET}'
    return content


def highlight_node(content: str) -> str:
    if '[' not in content or ']' not in content:
        return content

    highlighted = content
    for token in ('[slam_node-1]', '[gazebo-1]', '[gazebo-2]', '[scripted_controller]', '[my_slam]'):
        if token in highlighted:
            highlighted = highlighted.replace(token, f'{CYAN}{token}{RESET}')
    return highlighted


def format_content(content: str) -> str:
    return highlight_node(highlight_level(content))


def main() -> None:
    args = parse_args()
    sources = parse_sources(args.source)
    print_banner(sources)

    offsets = {path: 0 for _, path in sources}
    while True:
        made_progress = False
        for index, (label, path) in enumerate(sources):
            if not path.exists():
                continue

            current_size = path.stat().st_size
            if current_size < offsets[path]:
                offsets[path] = 0

            with path.open('r', encoding='utf-8', errors='replace') as handle:
                handle.seek(offsets[path], os.SEEK_SET)
                chunk = handle.read()
                offsets[path] = handle.tell()

            if not chunk:
                continue

            color = COLORS[index % len(COLORS)]
            for line in chunk.splitlines():
                print(f'{color}[{label:<8}]{RESET} {format_content(line)}')
            made_progress = True

        if not made_progress:
            time.sleep(args.poll_interval)


if __name__ == '__main__':
    main()
