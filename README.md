# GTS with quad-edge, crust/skeleton and terrain refinement (qegts)

A fork of the GNU Triangulated Surface library (GTS 0.7.6, by Stéphane
Popinet, LGPL 2 or later).  Upstream's own README is in [`README`](README).

If you want upstream GTS, use upstream: this fork keeps `src/gts.h` and the
existing API byte-for-byte unchanged, so code written for GTS builds as before.
What the fork adds is separate and opt-in.

## What is added

| | |
|---|---|
| `src/qegts.h` | declarations of everything below; `#include <qegts.h>` (it includes `<gts.h>`) |
| `src/qedge.c` | quad-edge structure of Guibas & Stolfi, built over a `GtsSurface` |
| `src/crust.c` | one-step crust and skeleton extraction (Gold) |
| `src/terrain.c` | terrain refinement with the skeleton: flat faces at peaks, pits, ridges and valleys |
| `examples/contours.c` | contour lines of a terrain surface to a DXF file |
| `examples/terrainrefine.c` | stand-alone terrain refinement application |
| `test/qedge/` | `qetest`, `crusttest`, `terraintest` |

The new code is compiled into `libgts`; no extra library is needed.  Details
are in [`README.quadedge`](README.quadedge).

## Building

* autotools: `./configure && make`, then `make -C test/qedge check`
* CMake: see [`README.cmake`](README.cmake)
  (`cmake -B build -DGTS_BUILD_EXAMPLES=ON && cmake --build build && ctest --test-dir build`)
* Open Watcom (32-bit Windows): see [`README.watcom`](README.watcom)
* MSVC: see [`MSVC/readme-w32.txt`](MSVC/readme-w32.txt)

## Differences from upstream outside the new files

* build files list the new sources and install `qegts.h`
  (`src/Makefile.am`, `examples/Makefile.am`, their `.in`, `src/makefile.msc`);
* small portability changes for MSVC and Open Watcom (for example the
  `setlocale` call in the examples and tools, `src/rounding.h`);
* `ChangeLog`, and the HTML pages for the new modules in `doc/html`.

`git diff` against upstream's 0.7.6 tag shows all of it.

## Licence

LGPL 2 or later, as upstream; see `COPYING`.  The algorithms follow the
papers cited in `README.quadedge` and in the source files.
