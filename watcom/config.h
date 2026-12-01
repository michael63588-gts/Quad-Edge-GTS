/* config.h for the qegts programs (examples, tests) built with Open Watcom.
 *
 * The programs do not have src\ on their include path (they get gts.h from
 * src\ow\include, see GTS_INC in watcom\watcom.mif), so this is the only
 * config.h they can find. It deliberately does not define NATIVE_WIN32: with
 * NATIVE_WIN32, gts.h declares the variables of the library
 * __declspec(dllimport), which is right for gts-0.7.6.dll of the MSVC build
 * but not for the static gts.lib of the Watcom build.
 */
#ifndef GTS_OW_CONFIG_H
#define GTS_OW_CONFIG_H

#define STDC_HEADERS 1

#define GTS_MAJOR_VERSION 0
#define GTS_MINOR_VERSION 7
#define GTS_MICRO_VERSION 7
#define GTS_INTERFACE_AGE 0
#define GTS_BINARY_AGE 0

/* GNU getopt of MSVC\GETOPT.C and MSVC\GETOPTL.C, as in the MSVC build */
#define HAVE_GETOPT_H 1
#define HAVE_GETOPT_LONG 1

#ifndef M_PI
# define M_PI 3.14159265358979323846
#endif

#endif /* GTS_OW_CONFIG_H */
