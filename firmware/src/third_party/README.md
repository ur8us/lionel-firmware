# Bundled non-MIT sources

The combined Lionel program is distributed under GPL-3.0-or-later. Each component retains its upstream license and notices. [GPLv3 text](COPYING) · [Project licenses](../../../README.md#license-and-source-references)

| Source | License | Origin and notices |
| --- | --- | --- |
| [DecDRM](decdrm-core/) | GPL-2.0-or-later | Embedded port of DecDRM `7ab4895`. See [provenance](decdrm-core/README.md) and [GPLv2 text](decdrm-core/COPYING). |
| [JS8 tables](js8call/tables.rs) | GPL-3.0-or-later | Rust representation of the JS8Call tables from [revision `a7ff1be`](https://github.com/js8call/js8call/tree/a7ff1be0b389d287fdc56e2ea0d06962aa68127d). The optional dictionary is generated from that revision's `jsc_map.cpp` when supplied at build time. |
| [FST4W parity checks](wsjtx/fst4w_checks.rs) | GPL-3.0-or-later | Rust representation of the WSJT-X [LDPC matrix at `967c85a`](https://github.com/WSJTX/wsjtx/blob/967c85a6119110788b0df3782cf796485b2cee14/lib/fst4/ldpc_240_74_parity.f90). |
| [KISS FFT](kissfft/) | BSD-3-Clause | Imported through ft8_lib. See the [copyright notice](kissfft/LICENSE-kissfft) and [license text](kissfft/LICENSE-BSD-3-Clause). |
| [mbelib and the DSD interleave table](mbelib/) | ISC | See the [mbelib notice](mbelib/COPYRIGHT), [DSD notice](mbelib/dsd_dmr_interleave.h) and [provenance](mbelib/README.md). |
