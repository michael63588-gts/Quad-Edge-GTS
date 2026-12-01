/* owcompat.h -- force-included (wcc386 -fi=) into every qegts source file
 * compiled with Open Watcom; see watcom\watcom.mif and README.watcom.
 *
 * The Watcom build uses __cdecl as the default calling convention (-ecc),
 * because GLib is a MinGW/MSVC DLL. Two things follow from that:
 *
 *  - The Open Watcom C run-time library is compiled with __watcall and calls
 *    the comparison function of qsort() and bsearch() that way, while our
 *    comparison functions are cdecl. qsort() is therefore routed through
 *    g_qsort_with_data() of GLib, and bsearch() through gts_ow_bsearch()
 *    (watcom\owcompat.c, compiled into gts.lib).
 *
 *  - main() must keep the __watcall convention the Watcom start-up code calls
 *    it with.
 */
#ifndef GTS_OWCOMPAT_H
#define GTS_OWCOMPAT_H

#ifndef __WATCOMC__
# error "owcompat.h is for the Open Watcom build only"
#endif

#include <stddef.h>
#include <stdlib.h>
#include <math.h>

/* the program entry point keeps the convention of the start-up code */
#pragma aux (__watcall) main;

/* GLib log domains, as in the autotools and CMake builds (set here so that no
 * string literal has to be quoted on the wcc386 command line) */
#ifndef G_LOG_DOMAIN
# if defined (GTS_OW_LIBRARY)
#  define G_LOG_DOMAIN "Gts"
# elif defined (GTS_OW_EXAMPLES)
#  define G_LOG_DOMAIN "Gts-examples"
# endif
#endif

/* the Open Watcom C library has no fabsf() (src\tribox3.c) and no fabsl()
 * (test\qedge\crusttest.c); long double is double with Open Watcom */
#undef fabsf
#define fabsf(x) ((float) fabs ((double) (x)))
#undef fabsl
#define fabsl(x) ((long double) fabs ((double) (x)))

/* C99 isfinite() (examples\contours.c, terrainrefine.c), if math.h lacks it */
#ifndef isfinite
# include <float.h>
# define isfinite(x) _finite ((double) (x))
#endif

#ifndef M_PI
# define M_PI 3.14159265358979323846
#endif
#ifndef M_SQRT2
# define M_SQRT2 1.41421356237309504880
#endif

/* cdecl-safe qsort(): GLib calls the comparison function as cdecl, and a
 * cdecl function of two arguments may be called with a third (user_data).
 * Every file that calls qsort() includes gts.h, hence glib.h. */
#define qsort(base, nmemb, size, compar)                                \
  g_qsort_with_data ((base), (gint) (nmemb), (gsize) (size),            \
                     (GCompareDataFunc) (compar), NULL)

/* cdecl-safe bsearch() */
void * gts_ow_bsearch (const void * key, const void * base,
                       size_t nmemb, size_t size,
                       int (* compar) (const void *, const void *));
#define bsearch gts_ow_bsearch

#endif /* GTS_OWCOMPAT_H */
