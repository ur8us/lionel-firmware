# Embedded DecDRM core

Adapted from CasualArclamp's DecDRM revision
[7ab4895f4c757bb70038442fce96e737a7963111](https://github.com/CasualArclamp/DecDRM/tree/7ab4895f4c757bb70038442fce96e737a7963111).
This component retains the upstream GPL-2.0-or-later terms in COPYING.
The embedded port uses alloc without std, single-precision arithmetic,
a mixed-radix FFT, and removes the spectrum display path.

The drm_data subset adapts the upstream decdrm-data packet, data-group and Journaline NML modules from the same revision.

The [standalone Cargo manifest](../../../../third_party/decdrm-core/Cargo.toml)
points to these sources and keeps the embedded core outside the receiver workspace.
