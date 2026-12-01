# shellcheck shell=bash

# Copyright 2026 Husarion sp. z o.o.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Sourced right before `exec "$@"`: ros2 launch ignores SIGTERM, so without a terminal the command
# runs as a child that gets SIGTERM/SIGINT as SIGINT. With a terminal the plain exec stays, as an
# interactive command must keep the terminal's foreground process group; such runs rely on
# STOPSIGNAL SIGINT. Other signals (SIGHUP, SIGQUIT, SIGUSR1/2) do not reach the command.

if [ ! -t 0 ]; then
    # Sourced under set -a; our variables must not reach the command's env.
    set +a

    # Trap before the fork, so a signal that comes before $! is known is not lost.
    child=
    pending=
    trap 'if [ -n "${child}" ]; then kill -INT "${child}" 2>/dev/null || true; else pending=1; fi' INT TERM

    # Without job control bash starts the child with SIGINT ignored, and Python keeps that. Off
    # again right after, or bash prints a job status line when the child exits.
    set -m
    "$@" &
    child=$!
    set +m
    [ -z "${pending}" ] || kill -INT "${child}" 2>/dev/null || true

    # A trap makes wait return early, so wait until the child is gone.
    while :; do
        if wait "${child}"; then status=0; else status=$?; fi
        kill -0 "${child}" 2>/dev/null || break
    done
    # A wait cut short by a trap returns 128 + signal; bash keeps the reaped child's real status.
    # 127 (unknown pid) keeps the loop's status.
    if wait "${child}" 2>/dev/null; then
        status=0
    else
        rc=$?
        [ "${rc}" -eq 127 ] || status=${rc}
    fi

    exit "${status}"
fi
