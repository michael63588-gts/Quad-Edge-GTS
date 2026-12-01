# CMakeLists.txt -- CMake build of qegts: the GNU Triangulated Surface library
# (GTS 0.7.6) with the quad-edge, crust/skeleton and terrain-refinement
# extensions, its command line tools, examples and tests.
#
# This is an alternative to the autotools build (./configure && make); both
# are kept in step by hand. See README.cmake for usage and options.
#
#   cmake -S . -B build
#   cmake --build build
#   ctest --test-dir build          (or: cd build && ctest)
#   cmake --install build --prefix /usr/local
#
# Requires: CMake 3.12 or later, a C compiler, glib-2.0 and pkg-config.

cmake_minimum_required(VERSION 3.12)

# ---------------------------------------------------------------------------
# Version. As for autotools, configure.ac is the single source of truth:
# GTS_MAJOR/MINOR/MICRO_VERSION, GTS_INTERFACE_AGE and GTS_BINARY_AGE.
# The values below are only used if configure.ac cannot be read.
# ---------------------------------------------------------------------------
set(GTS_MAJOR_VERSION 0)
set(GTS_MINOR_VERSION 7)
set(GTS_MICRO_VERSION 6)
set(GTS_INTERFACE_AGE 1)
set(GTS_BINARY_AGE 1)

file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/configure.ac" _gts_version_lines
     REGEX "^GTS_(MAJOR_VERSION|MINOR_VERSION|MICRO_VERSION|INTERFACE_AGE|BINARY_AGE)=[0-9]+")
foreach(_line IN LISTS _gts_version_lines)
  if(_line MATCHES "^(GTS_[A-Z_]+)=([0-9]+)")
    set(${CMAKE_MATCH_1} ${CMAKE_MATCH_2})
  endif()
endforeach()

set(GTS_VERSION "${GTS_MAJOR_VERSION}.${GTS_MINOR_VERSION}.${GTS_MICRO_VERSION}")

# libtool-style interface numbers, as in configure.ac:
#   current = micro - interface_age, revision = interface_age,
#   age = binary_age - interface_age
# which on Linux give the soname libgts.so.<current-age> and the file
# libgts.so.<current-age>.<age>.<revision>.
math(EXPR GTS_LT_CURRENT "${GTS_MICRO_VERSION} - ${GTS_INTERFACE_AGE}")
math(EXPR GTS_LT_REVISION "${GTS_INTERFACE_AGE}")
math(EXPR GTS_LT_AGE "${GTS_BINARY_AGE} - ${GTS_INTERFACE_AGE}")
math(EXPR GTS_SOVERSION "${GTS_LT_CURRENT} - ${GTS_LT_AGE}")
set(GTS_LIB_VERSION "${GTS_SOVERSION}.${GTS_LT_AGE}.${GTS_LT_REVISION}")

project(qegts VERSION ${GTS_VERSION} LANGUAGES C)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
if(WIN32)
  set(_gts_shared_default OFF)
else()
  set(_gts_shared_default ON)
endif()

option(BUILD_SHARED_LIBS "Build libgts as a shared library" ${_gts_shared_default})
option(GTS_BUILD_TOOLS "Build the command line tools (gtscheck, gts2stl, landxml2gts, ...)" ON)
option(GTS_BUILD_EXAMPLES "Build the example programs" OFF)
option(GTS_BUILD_TESTS "Build the quad-edge, crust and terrain test programs" ON)
option(GTS_INSTALL "Generate the install rules" ON)
option(GTS_ENABLE_SANITIZERS "Compile and link with AddressSanitizer and UBSan (GCC/Clang)" OFF)
option(GTS_QUIET_WARNINGS "Silence glib deprecation warnings (G_INLINE_FUNC in gts.h, g_mem_chunk, ...) when compiling this project" ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING
      "Build type (Debug, Release, RelWithDebInfo, MinSizeRel)" FORCE)
endif()

if(GTS_ENABLE_SANITIZERS)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fsanitize=address,undefined -fno-omit-frame-pointer")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=address,undefined")
  set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -fsanitize=address,undefined")
endif()

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLIB2 REQUIRED IMPORTED_TARGET glib-2.0)

# the math library is separate on most Unix systems, absent on others
find_library(GTS_MATH_LIBRARY m)

# optional, only used to generate the legacy gts-config script
pkg_check_modules(GTHREAD2 QUIET gthread-2.0)
pkg_check_modules(GMODULE2 QUIET gmodule-2.0)

# ---------------------------------------------------------------------------
# Configuration checks: what ./configure does for config.h
# ---------------------------------------------------------------------------
include(CheckIncludeFile)
include(CheckSymbolExists)
include(CheckCSourceCompiles)

check_include_file(fpu_control.h HAVE_FPU_CONTROL_H)
check_include_file(floatingpoint.h HAVE_FLOATINGPOINT_H)
check_include_file(unistd.h HAVE_UNISTD_H)
check_include_file(getopt.h HAVE_GETOPT_H)
if(HAVE_GETOPT_H)
  check_symbol_exists(getopt_long "getopt.h" HAVE_GETOPT_LONG)
endif()
check_c_source_compiles("
#warning \"probe\"
int main(void) { return 0; }
" CPP_HAS_WARNING)

# Generated files live in the build tree; the source tree is never modified.
set(GTS_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${GTS_GEN_DIR}")

configure_file("${CMAKE_CURRENT_SOURCE_DIR}/cmake/config.h.in"
               "${GTS_GEN_DIR}/config.h" @ONLY)
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/cmake/gtsconfig.h.in"
               "${GTS_GEN_DIR}/gtsconfig.h" @ONLY)

# ---------------------------------------------------------------------------
# predicates_init.h: written by a small program that measures the floating
# point environment (Shewchuk's exactinit), as in the autotools build.
# NOTE: when cross-compiling, the program must be runnable on the build host
# (or through CMAKE_CROSSCOMPILING_EMULATOR); otherwise supply the header.
# ---------------------------------------------------------------------------
add_executable(predicates_init "${CMAKE_CURRENT_SOURCE_DIR}/src/predicates_init.c")
target_include_directories(predicates_init PRIVATE
  "${GTS_GEN_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_definitions(predicates_init PRIVATE HAVE_CONFIG_H)

set(GTS_PREDICATES_HEADER "${GTS_GEN_DIR}/predicates_init.h")
add_custom_command(
  OUTPUT "${GTS_PREDICATES_HEADER}"
  COMMAND ${CMAKE_COMMAND}
          "-DPROGRAM=$<TARGET_FILE:predicates_init>"
          "-DOUTPUT=${GTS_PREDICATES_HEADER}"
          -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/run_to_file.cmake"
  DEPENDS predicates_init
  COMMENT "Generating predicates_init.h"
  VERBATIM)

# ---------------------------------------------------------------------------
# The library. This list mirrors libgts_la_SOURCES of src/Makefile.am; the
# last three files are the quad-edge, crust/skeleton and terrain modules.
# ---------------------------------------------------------------------------
set(GTS_LIBRARY_SOURCES
  object.c point.c vertex.c segment.c edge.c triangle.c face.c
  kdtree.c bbtree.c misc.c predicates.c heap.c eheap.c fifo.c matrix.c
  surface.c stripe.c vopt.c refine.c iso.c isotetra.c split.c psurface.c
  hsurface.c cdt.c boolean.c named.c oocs.c container.c graph.c pgraph.c
  partition.c curvature.c tribox3.c
  qedge.c crust.c terrain.c)

set(GTS_LIBRARY_PATHS "")
foreach(_source IN LISTS GTS_LIBRARY_SOURCES)
  list(APPEND GTS_LIBRARY_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src/${_source}")
endforeach()

add_library(gts ${GTS_LIBRARY_PATHS} "${GTS_PREDICATES_HEADER}")
add_library(gts::gts ALIAS gts)

target_include_directories(gts
  PUBLIC
    # the generated gtsconfig.h and config.h first, then gts.h
    "${GTS_GEN_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/src")

# the same definitions as the autotools build
target_compile_definitions(gts PRIVATE
  HAVE_CONFIG_H
  "G_LOG_DOMAIN=\"Gts\"")

target_link_libraries(gts PUBLIC PkgConfig::GLIB2)
if(GTS_MATH_LIBRARY)
  target_link_libraries(gts PUBLIC "${GTS_MATH_LIBRARY}")
endif()

set_target_properties(gts PROPERTIES
  OUTPUT_NAME gts
  VERSION ${GTS_LIB_VERSION}
  SOVERSION ${GTS_SOVERSION})

# gts.h exports no symbol-visibility macros: on Windows a DLL needs them
if(WIN32)
  set_target_properties(gts PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

# the warning options that configure.ac adds with GCC
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(gts PRIVATE
    -Wall
    -Werror-implicit-function-declaration
    -Wstrict-prototypes
    -Wmissing-prototypes
    -Wmissing-declarations)
endif()

# GLIB_DISABLE_DEPRECATION_WARNINGS is glib's own switch for the "Deprecated
# pre-processor symbol" messages that the old G_INLINE_FUNC of gts.h triggers
# in every file (compiler flags such as -Wno-cpp do not remove them). It is
# PRIVATE on purpose: it must not leak into projects that use libgts.
if(GTS_QUIET_WARNINGS)
  target_compile_definitions(gts PRIVATE GLIB_DISABLE_DEPRECATION_WARNINGS)
endif()

# ---------------------------------------------------------------------------
# Programs: one source file per program, linked with libgts
# ---------------------------------------------------------------------------
function(gts_add_program name directory domain install_it)
  add_executable(${name} "${CMAKE_CURRENT_SOURCE_DIR}/${directory}/${name}.c")
  target_link_libraries(${name} PRIVATE gts)
  target_compile_definitions(${name} PRIVATE
    HAVE_CONFIG_H
    "G_LOG_DOMAIN=\"${domain}\"")
  if(GTS_QUIET_WARNINGS)
    target_compile_definitions(${name} PRIVATE GLIB_DISABLE_DEPRECATION_WARNINGS)
  endif()
  if(install_it AND GTS_INSTALL)
    install(TARGETS ${name} RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
  endif()
endfunction()

include(GNUInstallDirs)

# tools/Makefile.am: bin_PROGRAMS
set(GTS_TOOLS gts2oogl gtscompare gtscheck stl2gts gts2dxf gts2stl gts2xyz
  landxml2gts)

# examples/Makefile.am: bin_PROGRAMS (installed) and noinst_PROGRAMS
set(GTS_EXAMPLES_INSTALLED transform delaunay)
set(GTS_EXAMPLES_NOINST
  set volume cleanup coarsen refine iso gtstoc oocs partition traverse
  cartesian split smooth sphere stripe optimize merge contours terrainrefine)

if(GTS_BUILD_TOOLS)
  foreach(_tool IN LISTS GTS_TOOLS)
    gts_add_program(${_tool} tools "Gts-tools" ON)
  endforeach()
endif()

if(GTS_BUILD_EXAMPLES)
  foreach(_example IN LISTS GTS_EXAMPLES_INSTALLED)
    gts_add_program(${_example} examples "Gts-examples" ON)
  endforeach()
  foreach(_example IN LISTS GTS_EXAMPLES_NOINST)
    gts_add_program(${_example} examples "Gts-examples" OFF)
  endforeach()

  # happrox needs libnetpbm (autotools: EXTRA_PROGRAMS, built if found)
  find_library(GTS_NETPBM_LIBRARY netpbm)
  find_path(GTS_NETPBM_INCLUDE_DIR pgm.h PATH_SUFFIXES netpbm)
  if(GTS_NETPBM_LIBRARY AND GTS_NETPBM_INCLUDE_DIR)
    gts_add_program(happrox examples "Gts-examples" OFF)
    target_include_directories(happrox PRIVATE "${GTS_NETPBM_INCLUDE_DIR}")
    target_link_libraries(happrox PRIVATE "${GTS_NETPBM_LIBRARY}")
  else()
    message(STATUS "libnetpbm not found: the happrox example is not built")
  endif()
endif()

# ---------------------------------------------------------------------------
# Tests: quad-edge layer, crust and skeleton, terrain refinement.
# qetest reads the sample surfaces of the boolean tests.
# ---------------------------------------------------------------------------
if(GTS_BUILD_TESTS)
  enable_testing()

  set(GTS_TEST_PROGRAMS qetest crusttest terraintest)
  foreach(_test IN LISTS GTS_TEST_PROGRAMS)
    add_executable(${_test} "${CMAKE_CURRENT_SOURCE_DIR}/test/qedge/${_test}.c")
    target_link_libraries(${_test} PRIVATE gts)
    if(GTS_QUIET_WARNINGS)
      target_compile_definitions(${_test} PRIVATE GLIB_DISABLE_DEPRECATION_WARNINGS)
    endif()
  endforeach()

  add_test(NAME qetest
           COMMAND qetest "${CMAKE_CURRENT_SOURCE_DIR}/test/boolean/surfaces"
           WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test/qedge")
  add_test(NAME crusttest
           COMMAND crusttest
           WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test/qedge")
  add_test(NAME terraintest
           COMMAND terraintest
           WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test/qedge")
  set_tests_properties(qetest crusttest terraintest PROPERTIES TIMEOUT 900)

  # landxml2gts: test/landxml/sample.xml against the files in expected/,
  # each also read back by gtscheck
  if(GTS_BUILD_TOOLS)
    add_test(NAME landxml2gts
             COMMAND ${CMAKE_COMMAND}
                     "-DPROGRAM=$<TARGET_FILE:landxml2gts>"
                     "-DGTSCHECK=$<TARGET_FILE:gtscheck>"
                     "-DINPUT=${CMAKE_CURRENT_SOURCE_DIR}/test/landxml/sample.xml"
                     "-DEXPECTED=${CMAKE_CURRENT_SOURCE_DIR}/test/landxml/expected"
                     "-DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/test/landxml"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/test/landxml/run_test.cmake")
    set_tests_properties(landxml2gts PROPERTIES TIMEOUT 60)
  endif()
endif()

# ---------------------------------------------------------------------------
# Installation: gts.h and gtsconfig.h, the library, pkg-config file, the
# gts-config script and gts.m4 (as the autotools build), and the tools.
# ---------------------------------------------------------------------------
if(GTS_INSTALL)
  # pkg-config file. As in the autotools gts.pc, -lm is in Libs (not
  # Libs.private) so that `pkg-config --libs gts` also links a static libgts.
  if(GTS_MATH_LIBRARY)
    set(GTS_PC_MATH "-lm")
  else()
    set(GTS_PC_MATH "")
  endif()
  configure_file("${CMAKE_CURRENT_SOURCE_DIR}/cmake/gts.pc.in"
                 "${GTS_GEN_DIR}/gts.pc" @ONLY)

  # legacy gts-config script, from the same template as autotools
  string(REPLACE ";" " " glib_libs "${GLIB2_LDFLAGS}")
  string(REPLACE ";" " " glib_cflags "${GLIB2_CFLAGS}")
  string(REPLACE ";" " " glib_thread_libs "${GTHREAD2_LDFLAGS}")
  string(REPLACE ";" " " glib_thread_cflags "${GTHREAD2_CFLAGS}")
  string(REPLACE ";" " " glib_module_libs "${GMODULE2_LDFLAGS}")
  string(REPLACE ";" " " glib_module_cflags "${GMODULE2_CFLAGS}")
  set(prefix "${CMAKE_INSTALL_PREFIX}")
  set(exec_prefix "${CMAKE_INSTALL_PREFIX}")
  configure_file("${CMAKE_CURRENT_SOURCE_DIR}/src/gts-config.in"
                 "${GTS_GEN_DIR}/gts-config" @ONLY)

  install(TARGETS gts
          RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
          LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
          ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}")
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/src/gts.h"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/qegts.h"
                "${GTS_GEN_DIR}/gtsconfig.h"
          DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
  install(FILES "${GTS_GEN_DIR}/gts.pc"
          DESTINATION "${CMAKE_INSTALL_LIBDIR}/pkgconfig")
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/src/gts.m4"
          DESTINATION "${CMAKE_INSTALL_DATADIR}/aclocal")
  install(PROGRAMS "${GTS_GEN_DIR}/gts-config"
          DESTINATION "${CMAKE_INSTALL_BINDIR}")
  if(GTS_BUILD_TOOLS)
    install(PROGRAMS "${CMAKE_CURRENT_SOURCE_DIR}/tools/gtstemplate"
            DESTINATION "${CMAKE_INSTALL_BINDIR}")
  endif()
endif()

message(STATUS "qegts ${GTS_VERSION}: library ${GTS_LIB_VERSION}, "
               "tools=${GTS_BUILD_TOOLS}, examples=${GTS_BUILD_EXAMPLES}, "
               "tests=${GTS_BUILD_TESTS}, shared=${BUILD_SHARED_LIBS}")
