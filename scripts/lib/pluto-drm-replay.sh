# SPDX-License-Identifier: MIT
# Sourced by the DRM launchers in scripts/.

pluto_drm_replay() {
    recording=$1
    profile=$2
    shift 2

    if [ ! -r "$recording" ]; then
        printf 'DRM I/Q recording missing or unreadable: %s\n' "$recording" >&2
        exit 1
    fi

    rf_hz=${DRM_RF_HZ:-99100000}
    lo_hz=${DRM_LO_HZ:-99000000}
    printf 'Lionel: tune to %s Hz and choose DRM %s. Use the input connected to your antenna.\n' "$rf_hz" "$profile"
    exec python3 "$script_dir/pluto_drm.py" --uri "${PLUTO_URI:-ip:192.168.2.1}" \
        replay "$recording" "$rf_hz" --lo-hz "$lo_hz" --rate 3072000 --loop \
        --gain -60 "$@"
}
