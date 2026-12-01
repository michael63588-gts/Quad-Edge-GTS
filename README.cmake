Building qegts with CMake
=========================

This is an alternative to the autotools build (./configure && make). It builds
the same library, tools and examples, plus the test programs for the quad-edge
layer, the crust and skeleton extraction and the terrain refinement (see
README.quadedge). Both build systems are maintained by hand: if you add a
source file, add it to src/Makefile.am AND to GTS_LIBRARY_SOURCES in
CMakeLists.txt.

Requirements: CMake 3.12 or later, a C compiler, glib-2.0 and pkg-config.

Quick start
-----------

  cmake -S . -B build
  cmake --build build
  ctest --test-dir build --output-on-failure      # CMake >= 3.20; else: cd build && ctest
  cmake --install build --prefix /usr/local

Nothing is written to the source tree: config.h, gtsconfig.h, gts.pc, gts-config
and predicates_init.h are generated in build/generated.

What is built
-------------

  libgts                  the library (shared by default; static on Windows)
  gtscheck, gts2stl, ...  the eight tools of tools/, landxml2gts included
                                                            (GTS_BUILD_TOOLS=ON)
  transform, delaunay...  the programs of examples/       (GTS_BUILD_EXAMPLES=OFF)
  qetest                  quad-edge layer: primitives, conversion from a surface,
                          validation, edge swap                 (GTS_BUILD_TESTS=ON)
  crusttest               one-step crust and skeleton extraction
  terraintest             terrain refinement with the skeleton, against analytic
                          terrains with known elevations

The three test programs are registered with CTest, and, when the tools are
built, a landxml2gts test (test/landxml/run_test.cmake: test/landxml/sample.xml
must give the files of test/landxml/expected, which gtscheck must accept):

  ctest --test-dir build                  run all of them
  ctest --test-dir build -R terraintest -V   one of them, with its output

or run them directly (they need no arguments, except qetest, which reads the
sample surfaces of test/boolean):

  build/terraintest
  build/crusttest
  build/qetest test/boolean/surfaces

Options (-DNAME=value)
----------------------

  BUILD_SHARED_LIBS=ON          shared library (default ON; OFF on Windows)
  GTS_BUILD_TOOLS=ON            build the command line tools
  GTS_BUILD_EXAMPLES=OFF        build the example programs (happrox needs libnetpbm)
  GTS_BUILD_TESTS=ON            build and register the three test programs
                                (and the landxml2gts test, with the tools)
  GTS_INSTALL=ON                generate the install rules
  GTS_ENABLE_SANITIZERS=OFF     AddressSanitizer + UBSan (GCC or Clang)
  GTS_QUIET_WARNINGS=ON         silence glib's deprecation warnings (the old
                                G_INLINE_FUNC in gts.h, g_mem_chunk) while compiling
                                this project; the definition is private to the targets
  CMAKE_BUILD_TYPE              default RelWithDebInfo (GTS does not rely on assert())

Using the installed library
---------------------------

  pkg-config --cflags --libs gts        (or the legacy: gts-config --cflags --libs)

  # in a CMake project
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GTS REQUIRED IMPORTED_TARGET gts)
  target_link_libraries(myprogram PRIVATE PkgConfig::GTS)

Inside this project, or one that embeds it with add_subdirectory(), link against
the target gts::gts (alias of gts).

Differences from the autotools build
------------------------------------

  * Library file names: libgts.so.5.0.1 with the soname libgts.so.5, not
    libgts-0.7.so.5. The numbers are computed from configure.ac as libtool
    does (5:1:0), but the two builds are not interchangeable at run time.
  * gts.pc requires glib-2.0 only: libgts uses neither gthread nor gmodule.
    -lm is in Libs, as in the original gts.pc, so static installs link too.
  * No exported CMake package (no find_package(gts)); use pkg-config as above.
  * The CMake files are not listed in EXTRA_DIST, so `make dist` leaves them out.
  * tools/gtstemplate is installed only when the tools are built.

Known limitations
-----------------

  * Cross-compiling: predicates_init, which measures the floating-point
    environment, must run on the build machine (or through
    CMAKE_CROSSCOMPILING_EMULATOR).
  * Windows and Clang have not been tried. Windows needs more than this file
    provides (upstream uses config.h.win32); the DLL export is a guess.

How this was verified
---------------------

The author could not run CMake: it was not installed where this was written
and nothing could be downloaded. Instead:

  1. cmake_verify/lint_cmake.py checks syntax: balanced brackets and quotes,
     matching if/foreach/function blocks, only real commands, and that every
     ${VARIABLE} is defined. It was checked against deliberately broken copies.
  2. cmake_verify/emulate_cmake_build.py PARSES CMakeLists.txt and carries out the
     build it declares with gcc: it reads the source and program lists, flags,
     definitions, tests and install rules from the file; emulates every
     configure check with a real probe; renders the real templates; builds and
     links the library (shared and static), the tools, the examples and the tests;
     runs the tests as add_test() declares them; installs into a scratch prefix
     and builds a program with `pkg-config --cflags --libs gts`.
     All of this passed for: shared, static, examples on, warnings option off,
     tools off. The generated predicates_init.h was byte-identical to the one
     the autotools build made.

This checks what the build description CONTAINS (nothing missing, the flags
work, the link lines are complete, the generated header comes first). It does not
check how CMake itself reads the file: the first real run could still reveal a
syntax or semantic slip that the emulation cannot see. If it does, please say
what CMake reported.
