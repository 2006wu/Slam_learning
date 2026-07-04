#!/usr/bin/env bash

set -euo pipefail

exec "$(dirname "$0")/start_turtle_tmux" "$@"
