/* owcompat.c -- run-time helpers of the Open Watcom build of qegts.
 * Compiled into gts.lib; see owcompat.h.
 */
#include "owcompat.h"

/* bsearch() with a comparison function in the default (cdecl) convention */
void * gts_ow_bsearch (const void * key, const void * base,
                       size_t nmemb, size_t size,
                       int (* compar) (const void *, const void *))
{
  size_t lo = 0, hi = nmemb;

  while (lo < hi) {
    size_t mid = lo + (hi - lo)/2;
    const char * p = (const char *) base + mid*size;
    int c = (* compar) (key, p);

    if (c < 0)
      hi = mid;
    else if (c > 0)
      lo = mid + 1;
    else
      return (void *) p;
  }
  return NULL;
}
