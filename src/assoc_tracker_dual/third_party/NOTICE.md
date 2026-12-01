# Third-party provenance

## FHOG

`fhog/gradient.cpp` comes from `feature/gradientMex.cpp` in the authors'
AutoTrack repository at commit `e9b34ae09702f152407a7bf7cce5e3ed75bf2797`.
Original copyright: Piotr Dollar and Ron Appel, 2014. Simplified BSD license,
reproduced in `fhog/BSD.txt`. The same underlying FHOG is used by AutoTrack.

Local changes: retain native gradient/FHOG functions, remove the MATLAB-only
entry points, replace one `mxFree` call with `wrFree`, include C++ allocation
headers. No MATLAB runtime dependency remains.

`wrappers.hpp` and `sse.hpp` are Piotr Dollar Toolbox headers:
https://github.com/pdollar/toolbox/tree/master/channels/private
The SSE include now selects sse2neon on ARM. The original copyright notices
and BSD license are retained. Only this feature extractor is vendored; the
tracking/optimization implementation is written in this package.

## ARM SIMD translation

`fhog/sse2neon.h`: DLTcollab/sse2neon commit
`2272251cc3ad9cba8b8c47c4065811cfb396b802`.
MIT license is included at the top of that header.
https://github.com/DLTcollab/sse2neon

## Color Names table

`../assets/CNnorm.bin` contains the official AutoTrack
`feature/lookup_tables/CNnorm.mat` array named `CNnorm`, converted without
quantization to row-major, little-endian float32 (32768 rows x 10 columns).
RGB lookup index: R/8 + 32*(G/8) + 1024*(B/8), integer divisions.
Source commit: `e9b34ae09702f152407a7bf7cce5e3ed75bf2797`.
https://github.com/vision4robotics/AutoTrack

The author repository attributes feature extraction modules to MCCT and
scale estimation to DSST. This table is research material from that repository;
no separate license for the table was found there. Preserve this attribution
when distributing it and review its upstream terms for redistribution.
