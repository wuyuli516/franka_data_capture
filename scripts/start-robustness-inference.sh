#!/usr/bin/env bash
set -euo pipefail

repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$repo"
export PYTHONPATH="$repo/src"
python="${FRANKA_POLICY_PYTHON:-$repo/.venv/bin/python}"
module=franka_capture.robustness_inference
pid_file=.run/policy-ui/robustness-server.pid
mkdir -p "$(dirname -- "$pid_file")"
test -x "$python"

if [[ "$#" -gt 0 && ( "$#" -ne 1 || "$1" != --enable-motion ) ]]; then
    printf 'Usage: %s [--enable-motion]\n' "$0" >&2
    exit 2
fi
if [[ "${1:-}" == --enable-motion ]]; then
    if [[ ! -t 0 || ! -t 1 ]]; then
        printf '%s\n' 'Run motion mode in an interactive pnp terminal.' >&2
        exit 1
    fi
    sudo -v
    sudo -n -v
fi

if [[ -r "$pid_file" ]]; then
    read -r old_pid < "$pid_file"
    if [[ "$old_pid" =~ ^[0-9]+$ ]] && kill -0 "$old_pid" 2>/dev/null; then
        args="$(ps -p "$old_pid" -o args=)"
        if [[ "$args" != *"-m $module"* || "$(readlink /proc/"$old_pid"/cwd)" != "$repo" ]]; then
            printf '%s\n' 'The saved 8083 PID belongs to a different process.' >&2
            exit 1
        fi
        if [[ "${1:-}" != --enable-motion || "$args" == *"--enable-motion"* ]]; then
            printf '%s\n' 'The 8083 robustness console is already running.' >&2
            exit 1
        fi
        kill -TERM "$old_pid"
        for ((i=0; i<50; i++)); do
            state="$(ps -p "$old_pid" -o stat= 2>/dev/null || true)"
            if [[ -z "$state" || "$state" == Z* ]]; then
                break
            fi
            sleep 0.1
        done
        if [[ -n "$state" && "$state" != Z* ]]; then
            printf '%s\n' 'The 8083 preview did not exit.' >&2
            exit 1
        fi
    fi
fi

printf '%s\n' "$$" > "$pid_file"
exec "$python" -m "$module" "$@"
