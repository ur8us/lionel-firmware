#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$script_dir/lib/pluto-drm-replay.sh"
pluto_drm_replay "${DRM_IQ_DIR:-/media/dn/HDD500/Music}/Magnifico-Pegica-ModeE-IQ.wav" E "$@"
