# DMR voice decoder sources

- The AMBE+2 3600x2450 decoder, ECC and common synthesis are from [mbelib](https://github.com/szechyjs/mbelib/tree/9a04ed5c78176a9965f3d43f7aa1b1f5330e771f). The ISC license is in COPYRIGHT.
- The DMR voice bit interleave is from [DSD](https://github.com/szechyjs/dsd/blob/59423fa46be8b41ef0bd2f3d2b45590600be29f0/include/dmr_const.h), with its ISC notice in dsd_dmr_interleave.h.

Lionel's bridge supplies per-call state and resamples the 8 kHz decoded speech to 12 kHz. In mbelib.c, Lionel uses a bounded cosine interpolation for speech synthesis and omits console diagnostics from the embedded build.
