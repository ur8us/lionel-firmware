#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$script_dir/lib/pluto-drm-replay.sh"
pluto_drm_replay "$script_dir/../artifacts/drm-bench/lionel-journaline-test.wav" B "$@"
