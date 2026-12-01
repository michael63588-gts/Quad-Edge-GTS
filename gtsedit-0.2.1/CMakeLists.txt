# gtsedit - visual editor for GTS constrained Delaunay surfaces
#
# Windows (base case): Visual Studio 2022, x64, Qt 6 (msvc2022_64), and the
# MSVC-built 64-bit GTS DLL (GTS-0.7.6.64) with the GLib 2.26.1 win64 bundle.
# Linux: Qt 6 and libgts found with pkg-config (gts.pc from the GTS install).
# See README.md for the exact commands.

cmake_minimum_required(VERSION 3.16)
project(gtsedit VERSION 0.2.1 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(GTSEDIT_BUILD_GUI   "Build the Qt 6 editor" ON)

# ---------------------------------------------------------------------------
# libgts + GLib
#
# Either pkg-config finds 'gts' (Linux, or MSYS2), or set these by hand
# (Windows with the MSVC makefiles of the GTS tree):
#   GTS_INCLUDE_DIR   folder with gts.h        (e.g. C:/bin64 or <gts tree>/src)
#   GTS_LIBRARY       import library           (e.g. C:/bin64/GTS-0.7.6.64.lib)
#   GTS_DLL           the DLL, copied next to gtsedit.exe (optional)
#   GLIB_PREFIX       GLib bundle root         (e.g. C:/dev/glib-dev_2.26.1-1_win64)
#   GLIB_BIN_DIR      folder with libglib-2.0-0.dll etc., copied too (optional)
#   GTS_IS_DLL        ON when GTS_LIBRARY is a DLL import library: defines
#                     NATIVE_WIN32 so gts.h imports its global variables
set(GTS_INCLUDE_DIR "" CACHE PATH "Folder containing gts.h")
set(GTS_LIBRARY "" CACHE FILEPATH "libgts library (import .lib on Windows)")
set(GTS_DLL "" CACHE FILEPATH "libgts DLL to copy next to the executable (Windows)")
set(GLIB_PREFIX "" CACHE PATH "GLib bundle root (include/glib-2.0, lib/glib-2.0/include, lib/glib-2.0.lib)")
set(GLIB_BIN_DIR "" CACHE PATH "Folder with the GLib runtime DLLs to copy next to the executable")
option(GTS_IS_DLL "GTS_LIBRARY is a Windows DLL import library (defines NATIVE_WIN32)" ${WIN32})

add_library(gts_dep INTERFACE)
if(GTS_INCLUDE_DIR AND GTS_LIBRARY)
  if(NOT GLIB_PREFIX)
    message(FATAL_ERROR "Set GLIB_PREFIX to the GLib bundle root (it must contain include/glib-2.0)")
  endif()
  if(NOT EXISTS "${GTS_INCLUDE_DIR}/gts.h")
    message(FATAL_ERROR "gts.h not found in GTS_INCLUDE_DIR=${GTS_INCLUDE_DIR}")
  endif()
  target_include_directories(gts_dep INTERFACE
    "${GTS_INCLUDE_DIR}"
    "${GLIB_PREFIX}/include/glib-2.0"
    "${GLIB_PREFIX}/lib/glib-2.0/include")
  target_link_libraries(gts_dep INTERFACE "${GTS_LIBRARY}" "${GLIB_PREFIX}/lib/glib-2.0.lib")
  if(WIN32 AND GTS_IS_DLL)
    target_compile_definitions(gts_dep INTERFACE NATIVE_WIN32)
  endif()
  set(GTSEDIT_HAVE_GTS ON)
else()
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(GTS QUIET IMPORTED_TARGET gts)
  endif()
  if(GTS_FOUND)
    target_link_libraries(gts_dep INTERFACE PkgConfig::GTS)
    set(GTSEDIT_HAVE_GTS ON)
  else()
    set(GTSEDIT_HAVE_GTS OFF)
    message(FATAL_ERROR "libgts not found: "
                    "Set GTS_INCLUDE_DIR, GTS_LIBRARY and GLIB_PREFIX, or PKG_CONFIG_PATH.")
  endif()
endif()

if(MSVC)
  add_compile_options(/utf-8 /W3 /permissive- /Zc:__cplusplus)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX)
endif()

# ---------------------------------------------------------------------------
# Libraries

add_library(gtsio STATIC src/gtsio/gts_text.cpp src/gtsio/gts_text.h)
target_include_directories(gtsio PUBLIC src)

if(GTSEDIT_HAVE_GTS)
  add_library(surfacemodel STATIC src/model/surface_model.cpp src/model/surface_model.h)
  target_include_directories(surfacemodel PUBLIC src)
  target_link_libraries(surfacemodel PUBLIC gtsio gts_dep)
  if(NOT MSVC)
    # gts.h uses deprecated GLib macros
    target_compile_options(surfacemodel PRIVATE -Wno-deprecated-declarations)
  endif()
endif()

# ---------------------------------------------------------------------------
# GUI

if(GTSEDIT_BUILD_GUI AND GTSEDIT_HAVE_GTS)
  find_package(Qt6 6.4 REQUIRED COMPONENTS Widgets)
  qt_standard_project_setup()

  qt_add_library(gtsedit_gui STATIC
    src/gui/main_window.cpp src/gui/main_window.h
    src/gui/mesh_view.cpp src/gui/mesh_view.h)
  target_link_libraries(gtsedit_gui PUBLIC surfacemodel Qt6::Widgets)
  target_include_directories(gtsedit_gui PUBLIC src/gui)

  qt_add_executable(gtsedit WIN32 src/gui/main.cpp)
  target_link_libraries(gtsedit PRIVATE gtsedit_gui)

  if(WIN32)
    # Copy the GTS and GLib DLLs next to the executable.
    if(GTS_DLL)
      add_custom_command(TARGET gtsedit POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${GTS_DLL}" "$<TARGET_FILE_DIR:gtsedit>")
    endif()
    if(GLIB_BIN_DIR)
      file(GLOB _glib_dlls "${GLIB_BIN_DIR}/*.dll")
      foreach(_dll IN LISTS _glib_dlls)
        add_custom_command(TARGET gtsedit POST_BUILD
          COMMAND ${CMAKE_COMMAND} -E copy_if_different "${_dll}" "$<TARGET_FILE_DIR:gtsedit>")
      endforeach()
    endif()
    # Qt runtime: windeployqt, when it is next to qmake.
    set(_qtbin "")
    if(TARGET Qt6::qmake)
      get_target_property(_qmake Qt6::qmake IMPORTED_LOCATION)
      get_filename_component(_qtbin "${_qmake}" DIRECTORY)
    endif()
    find_program(WINDEPLOYQT windeployqt HINTS "${_qtbin}" "${Qt6_DIR}/../../../bin")
    if(WINDEPLOYQT)
      add_custom_command(TARGET gtsedit POST_BUILD
        COMMAND "${WINDEPLOYQT}" --no-translations --no-system-d3d-compiler --no-opengl-sw
                "$<TARGET_FILE:gtsedit>"
        COMMENT "windeployqt: copying the Qt runtime next to gtsedit.exe")
    endif()
  endif()

  install(TARGETS gtsedit RUNTIME DESTINATION bin)
elseif(GTSEDIT_BUILD_GUI)
  message(WARNING "The editor needs libgts; it is not built.")
endif()
