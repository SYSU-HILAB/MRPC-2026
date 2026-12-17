#!/usr/bin/env bash
set -euo pipefail
course_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
exec python3 "${course_root}/notebook_course/v8/launch.py" --root "${course_root}" "$@"
