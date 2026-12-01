# gtsedit — visual editor for GTS surfaces

A small Qt 6 program that loads a GTS surface straight into libgts and edits it in place, in a
top-down (x, y) view:

* **Vertices:** add (inside a face, on an edge, or outside next to the boundary), drag, edit
  x/y/z and extra data, delete (the hole is filled again).
* **Edges:** flip (swap the shared edge of two triangles for the other diagonal), turn an edge
  into a constraint.
* **Faces:** delete (makes a hole or notch).
* **Constraints (breaklines):** add, remove (the edge stays), reverse, edit the tag or end
  vertices.
* **Mesh menu:**
  * *Restore Delaunay* (whole surface)
  * *Rebuild constrained Delaunay* (libgts `gts_delaunay_*`, optional hull and hole removal)
  * *Coarsen* (to a vertical tolerance or a triangle count)
  * *Check surface*

Every edit can be undone.

## Delaunay is optional

The `GtsSurface` is the data: its faces are kept as loaded and every edit changes them directly.
**Edit → Keep Delaunay while editing** (also on the tool bar, on by default) decides what happens
around an edit:

* **On:** after a vertex is added, moved or deleted, the edges around it are flipped back to
  constrained Delaunay (Lawson flips; constraints are never flipped). If a move would fold
  triangles over, the vertex is taken out and inserted again at the new place, and its
  constraints follow it.
* **Off:** nothing is flipped. A move that would fold triangles is refused. Flips you make by
  hand stay.

**Mesh → Restore Delaunay** applies the flips to the whole surface later. It keeps deleted faces,
holes and constraints. A flip you want to survive it should be made a constraint (a breakline).
**Mesh → Rebuild constrained Delaunay** discards all faces and triangulates the vertices and
constraints from scratch.

**Flip edge (E):** the clicked edge must lie between two triangles that form a convex
quadrilateral, and must not be a constraint. To add a breakline along the other diagonal, use
*Add constraint* instead: GTS removes the crossed edge and re-triangulates, which gives the same
two triangles.

**Coarsen** removes interior vertices one at a time, cheapest first. A vertex is removed only if
every original vertex removed so far stays within the vertical tolerance of the new surface. The
result reports the largest error measured on the finished surface. Boundary vertices and vertices
on constraints are always kept. The hole left by a vertex is filled with its Delaunay
triangulation, so a Delaunay surface stays Delaunay. libgts's own `gts_surface_coarsen` isn't
used: it collapses edges to new midpoint vertices, moves vertices off breaklines, and doesn't
check constraints at all.

## How constraints are stored in the file

GTS itself has no per-edge constraint marker:

* The `delaunay` example treats every input edge as a constraint and writes plain edges back out.
* `gts_surface_read` passes extra tokens on an edge line to the edge class's `read` method.
  `GtsEdge` has none, so stock readers skip them.

gtsedit marks constraint edges with a trailing token:

```
12 40 C              constraint
12 40 C:wall-7       constraint with a tag (no spaces)
12 40 C:7 {...}      any other extra data is kept after the marker
```

The edge direction `v1 -> v2` is the constraint's orientation: the domain is on its **left**,
which matters for hole removal. Files written by gtsedit load in any GTS program; they only lose
the constraint marking there.

**Opening a file**

* **Faces** are kept, made counter-clockwise if needed, and the message after opening says how
  many were turned.
* **A file with no faces** (`nv ne 0`, the `delaunay` input form) is triangulated, with every
  edge as a constraint.
* **A file with faces but no `C` markers:** you choose which edges become constraints (none,
  boundary edges, or all).
* **Kept as they are:** vertex extra data, constraint tags and constraint extra data.

**Saving** writes vertices in order, constraint edges first in the order they were created, then
the other edges and the faces. Numbers are written in shortest round-trip form, so they reload
exactly. *File → Export for GTS delaunay* writes vertices plus constraint edges with no faces,
for the stock `delaunay` tool.

## libgts behaviour handled by the editor

Found by reading this GTS tree's `cdt.c`:

* `gts_delaunay_add_constraint` assumes general position: when the far end of a constraint is
  collinear with an edge it crosses (common in gridded or surveyed data), it aborts in
  `remove_intersected_edge` (`g_assert (o2 == 0.)`). It also aborts on a constraint through a
  vertex or one leaving the surface, and leaves a constraint on an existing edge unattached.
  gtsedit therefore inserts constraints itself:
  1. split them at vertices on the line;
  2. walk the triangles they cross with exact predicates;
  3. remove those triangles and fill both sides with Delaunay ears;
  4. flip back to Delaunay.

  A constraint that would leave the surface is refused with a message.
* `gts_delaunay_add_vertex_to_face` always splits a face into three, so a vertex exactly on a
  constraint edge would leave a zero-area triangle. The editor splits faces and edges itself.
* Every edit runs with `gts_allow_floating_vertices` and `gts_allow_floating_edges` set, so libgts
  never frees an object the editor still uses.

## Building

Needs a C++17 compiler and Qt 6.4 or later: **MSVC 2022 (x64)** on Windows, GCC or Clang on Linux.
Open Watcom can't build Qt 6 programs; keep using it for the library and tools. Qt 6 is 64-bit
only, so the editor links the **64-bit** MSVC GTS DLL (`src/makefile64.msc`, GLib 2.26.1 win64).

### Windows: Visual Studio 2022, x64

1. Build GTS 64-bit: in an *x64 Native Tools* prompt, `cd src`, then `nmake -f makefile64.msc`.
   That gives `gts-0.7.6.64.dll` and `gts-0.7.6.64.lib`.
2. Install Qt 6 for *MSVC 2022 64-bit* (Qt Online Installer).
3. Configure and build (adjust paths):

```bat
cmake -S gtsedit -B build -G "Visual Studio 17 2022" -A x64 ^
  -DCMAKE_PREFIX_PATH=C:/Qt/6.8.3/msvc2022_64 ^
  -DGTS_INCLUDE_DIR=C:/src/Quad-Edge-GTS/src ^
  -DGTS_LIBRARY=C:/src/Quad-Edge-GTS/src/gts-0.7.6.64.lib ^
  -DGTS_DLL=C:/bin64/gts-0.7.6.64.dll ^
  -DGLIB_PREFIX=C:/dev/glib-dev_2.26.1-1_win64 ^
  -DGLIB_BIN_DIR=C:/dev/glib_2.26.1-1_win64/bin
cmake --build build --config Release
build\Release\gtsedit.exe surface.gts
```

* `NATIVE_WIN32` is defined automatically (`GTS_IS_DLL=ON`), as in the tree's `MSVC/*.mvc`
  makefiles, so `gts.h` imports `gts_allow_floating_vertices` and the other globals from the DLL.
* For a static GTS (the tree's CMake build on Windows), add `-DGTS_IS_DLL=OFF`.
* The post-build step copies the GTS and GLib DLLs and runs `windeployqt`.

### Linux

```sh
cmake -S Quad-Edge-GTS -B gts-build -DCMAKE_INSTALL_PREFIX=$HOME/gts && cmake --build gts-build && cmake --install gts-build
sudo apt install qt6-base-dev          # or your distribution's Qt 6 package
PKG_CONFIG_PATH=$HOME/gts/lib/pkgconfig cmake -S gtsedit -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build && ./build/gtsedit surface.gts
```

The zipped GTS tree contains `src/config.h`, which the nmake build copies from `config.h.win32`.
On Linux it overrides the `config.h` that the GTS CMake build generates, and the build fails in
`rounding.h`. Delete `src/config.h` before a CMake build there.

## Using it

| Tool (key while the view has focus) | Click |
| --- | --- |
| Select / Move (S) | a vertex, constraint, edge or face; drag a vertex to move it |
| Add vertex (V) | inside, on an edge, or just outside the boundary; z is interpolated |
| Add constraint (C) | start vertex, then end vertex; empty space adds a vertex; clicks chain; Esc stops |
| Flip edge (E) | an edge between two triangles |
| Delete (D) | a vertex, a constraint (the edge stays), or inside a face |

* **Mouse:** the wheel zooms; middle or right drag (or Shift + left drag) pans; F fits the view.
* **Keys:** Del deletes the selection; Esc cancels.
* **Selection panel:** shows what is selected, with its edit buttons.
* **Constraints table:** edit From, To and Tag in place.
* **Status bar:** shows x, y and the interpolated z under the cursor.

## Layout

| Part | Files |
| --- | --- |
| GTS text reader/writer, constraint marker | `src/gtsio/` |
| Surface model on libgts | `src/model/` |
| Qt 6 GUI | `src/gui/` |

This package has the sources needed to build the editor; the unit and GUI tests are left out.
On `rolling_terrain_contours.gts` (5,459 vertices) with all 16,328 edges as constraints, an edit
takes about 0.02 s, an undo about 0.06 s, and a full rebuild 0.1 s.

License: LGPL-2.1-or-later, like GTS.
