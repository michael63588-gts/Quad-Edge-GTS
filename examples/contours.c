/* GTS - Library for the manipulation of triangulated surfaces
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public
 * License along with this library; if not, write to the
 * Free Software Foundation, Inc., 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

/* contours: extracts contour lines (isolines of the z coordinate) from a
 * triangulated terrain surface and writes them as polylines in a DXF
 * (release 12, AC1009) file.
 *
 * For each level z0 = base + k*interval:
 *   - a vertex with z >= z0 is "above", otherwise "below" (so a vertex lying
 *     exactly on a level is treated consistently and never creates a gap);
 *   - each triangle with one vertex on one side and two on the other is
 *     crossed by a segment joining the points where the level cuts the two
 *     mixed edges; the crossing point of an edge is computed once, from its
 *     below end to its above end, so both triangles sharing the edge get
 *     bit-identical coordinates;
 *   - segments are directed with the higher ground on their left, which
 *     makes chaining unambiguous and independent of the face orientation;
 *   - segments are chained through the shared edges into polylines: open
 *     ones start at the surface boundary, the others are closed.
 */

#include <stdlib.h>
#include <string.h>
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include "config.h"
#ifdef HAVE_GETOPT_H
#  include <getopt.h>
#endif /* HAVE_GETOPT_H */
#ifdef HAVE_UNISTD_H
#  include <unistd.h>
#endif /* HAVE_UNISTD_H */
#include "qegts.h"

typedef struct { gdouble x, y, z; } Pt;

typedef struct {
  GtsVertex * v[3];
  GtsEdge * e[3];     /* e[i] joins v[i] and v[(i+1)%3] */
} Tri;

typedef struct {
  gpointer from, to;      /* crossing keys (an edge, or the vertex when the
                           * level passes exactly through it); higher ground
                           * on the left */
  Pt * pfrom, * pto;
  gboolean used;
} Seg;

typedef struct {
  gdouble level;
  gboolean closed;
  GArray * pts;           /* Pt */
} Line;

/* options and statistics */
static gboolean flat = FALSE;
static gint index_every = 5;
static gint nlevels = 0, nclosed = 0, nopen = 0, ndegenerate = 0;
static gdouble total_length = 0.;

/* ---- geometry --------------------------------------------------------- */

static Pt * crossing (GHashTable * cache, GPtrArray * store,
                      GtsEdge * e, gdouble level, gpointer * key)
{
  GtsPoint * a = GTS_POINT (GTS_SEGMENT (e)->v1);
  GtsPoint * b = GTS_POINT (GTS_SEGMENT (e)->v2);
  GtsPoint * lo = a->z < level ? a : b;   /* the below end */
  GtsPoint * hi = lo == a ? b : a;        /* the at-or-above end */
  gdouble t = (level - lo->z)/(hi->z - lo->z);
  Pt * p;

  /* A crossing that lands on the at-or-above vertex is keyed by that vertex:
   * all the edges reaching it from below share one node, which is what
   * happens when the data lie exactly on contour levels. */
  *key = t >= 1. ? (gpointer) hi : (gpointer) e;
  p = g_hash_table_lookup (cache, *key);
  if (p == NULL) {
    p = g_malloc (sizeof (Pt));
    if (t >= 1.) {
      p->x = hi->x; p->y = hi->y;
    }
    else {
      p->x = lo->x + t*(hi->x - lo->x);
      p->y = lo->y + t*(hi->y - lo->y);
    }
    p->z = level;
    g_hash_table_insert (cache, *key, p);
    g_ptr_array_add (store, p);
  }
  return p;
}

/* ---- polyline assembly ------------------------------------------------ */

static gint collect_face (gpointer face, gpointer data)
{
  g_ptr_array_add (data, face);
  return 0;
}

static void add_point (GArray * pts, const Pt * p)
{
  if (pts->len > 0) {
    const Pt * q = &g_array_index (pts, Pt, pts->len - 1);
    if (q->x == p->x && q->y == p->y)
      return;                      /* drop repeated consecutive points */
  }
  g_array_append_val (pts, *p);
}

static void emit (GPtrArray * lines, gdouble level, gboolean closed,
                  GArray * pts)
{
  if (closed && pts->len > 1) {
    const Pt * a = &g_array_index (pts, Pt, 0);
    const Pt * b = &g_array_index (pts, Pt, pts->len - 1);
    if (a->x == b->x && a->y == b->y)
      g_array_set_size (pts, pts->len - 1);
  }
  if (pts->len < (closed ? 3u : 2u)) {   /* collapsed to a point or a spike */
    ndegenerate++;
    g_array_free (pts, TRUE);
    return;
  }
  {
    Line * l = g_malloc (sizeof (Line));
    l->level = level; l->closed = closed; l->pts = pts;
    g_ptr_array_add (lines, l);
  }
}

/* first unused segment leaving a node */
static Seg * next_from (GHashTable * starts, gpointer key)
{
  GSList * l;

  for (l = g_hash_table_lookup (starts, key); l; l = l->next)
    if (!((Seg *) l->data)->used)
      return l->data;
  return NULL;
}

static void multi_add (GHashTable * h, gpointer key, Seg * s)
{
  g_hash_table_insert (h, key, g_slist_prepend (g_hash_table_lookup (h, key), s));
}

static void free_list (gpointer list)
{
  g_slist_free (list);
}

static void walk (GPtrArray * lines, gdouble level, Seg * s0,
                  GHashTable * starts)
{
  GArray * pts = g_array_new (FALSE, FALSE, sizeof (Pt));
  Seg * s = s0;
  gboolean closed = FALSE;

  add_point (pts, s0->pfrom);
  while (s) {
    Seg * next;
    s->used = TRUE;
    add_point (pts, s->pto);
    if (s->to == s0->from) { closed = TRUE; break; }
    next = next_from (starts, s->to);
    s = next;
  }
  emit (lines, level, closed, pts);
}

static void contour_level (GtsSurface * unused, Tri * tris, guint ntris,
                           gdouble level, GPtrArray * lines)
{
  GHashTable * cache = g_hash_table_new (g_direct_hash, g_direct_equal);
  GHashTable * starts = g_hash_table_new_full (g_direct_hash, g_direct_equal,
                                               NULL, free_list);
  GHashTable * ends = g_hash_table_new_full (g_direct_hash, g_direct_equal,
                                             NULL, free_list);
  GPtrArray * store = g_ptr_array_new ();
  GArray * segs = g_array_new (FALSE, FALSE, sizeof (Seg));
  guint i;

  for (i = 0; i < ntris; i++) {
    Tri * t = &tris[i];
    gboolean up[3];
    GtsEdge * ce[2];
    gpointer ka, kb;
    gint nc = 0, lone = -1, j;
    Pt * pa, * pb;
    Seg seg;
    gdouble cr;

    for (j = 0; j < 3; j++)
      up[j] = GTS_POINT (t->v[j])->z >= level;
    if (up[0] == up[1] && up[1] == up[2])
      continue;
    /* the lone vertex is the one on its own side of the level */
    lone = (up[0] != up[1]) ? (up[0] == up[2] ? 1 : 0) : 2;
    /* the two crossed edges are those incident to the lone vertex */
    ce[nc++] = t->e[lone];
    ce[nc++] = t->e[(lone + 2) % 3];
    pa = crossing (cache, store, ce[0], level, &ka);
    pb = crossing (cache, store, ce[1], level, &kb);
    if (ka == kb)
      continue;                  /* both crossings on one vertex: no length */

    {
      GtsPoint * L = GTS_POINT (t->v[lone]);
      cr = (pb->x - pa->x)*(L->y - pa->y) - (pb->y - pa->y)*(L->x - pa->x);
      /* lone vertex above: it must be on the left of pa->pb */
      if (!up[lone]) cr = -cr;
    }
    if (cr == 0.)
      continue;                  /* triangle is flat in plan: no direction */
    seg.used = FALSE;
    if (cr > 0.) { seg.from = ka; seg.to = kb; seg.pfrom = pa; seg.pto = pb; }
    else         { seg.from = kb; seg.to = ka; seg.pfrom = pb; seg.pto = pa; }
    g_array_append_val (segs, seg);
  }

  /* index the segments by the node they leave and the node they enter */
  for (i = 0; i < segs->len; i++) {
    Seg * sg = &g_array_index (segs, Seg, i);
    multi_add (starts, sg->from, sg);
    multi_add (ends, sg->to, sg);
  }

  /* open polylines: start where no segment arrives */
  for (i = 0; i < segs->len; i++) {
    Seg * sg = &g_array_index (segs, Seg, i);
    if (!sg->used && g_hash_table_lookup (ends, sg->from) == NULL)
      walk (lines, level, sg, starts);
  }
  /* a node where several arcs meet (the level touching a vertex) can leave
   * segments unreached by the pass above: they hang off a loop or an open
   * line already emitted, so chain what is left, starting from nodes that
   * still have an unused leaving segment and no unused arriving one */
  for (i = 0; i < segs->len; i++) {
    Seg * sg = &g_array_index (segs, Seg, i);
    GSList * l;
    gboolean arriving = FALSE;
    if (sg->used) continue;
    for (l = g_hash_table_lookup (ends, sg->from); l; l = l->next)
      if (!((Seg *) l->data)->used) { arriving = TRUE; break; }
    if (!arriving)
      walk (lines, level, sg, starts);
  }
  /* whatever is left forms closed loops */
  for (i = 0; i < segs->len; i++) {
    Seg * sg = &g_array_index (segs, Seg, i);
    if (!sg->used)
      walk (lines, level, sg, starts);
  }

  g_array_free (segs, TRUE);
  for (i = 0; i < store->len; i++)
    g_free (store->pdata[i]);
  g_ptr_array_free (store, TRUE);
  g_hash_table_destroy (cache);
  g_hash_table_destroy (starts);
  g_hash_table_destroy (ends);
}

/* ---- DXF output ------------------------------------------------------- */

static void dxf_header (FILE * fp)
{
  fputs ("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC\n"
         "0\nSECTION\n2\nTABLES\n"
         "0\nTABLE\n2\nLTYPE\n70\n1\n"
         "0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n"
         "0\nENDTAB\n"
         "0\nTABLE\n2\nLAYER\n70\n2\n"
         "0\nLAYER\n2\nCONTOUR\n70\n0\n62\n8\n6\nCONTINUOUS\n"
         "0\nLAYER\n2\nCONTOUR_INDEX\n70\n0\n62\n1\n6\nCONTINUOUS\n"
         "0\nENDTAB\n0\nENDSEC\n"
         "0\nSECTION\n2\nENTITIES\n", fp);
}

static void dxf_line (FILE * fp, const Line * l, const char * layer)
{
  guint i;

  /* flag 8: 3D polyline, 1: closed; a flat polyline carries its elevation */
  fprintf (fp, "0\nPOLYLINE\n8\n%s\n66\n1\n10\n0.0\n20\n0.0\n30\n%.15g\n70\n%d\n",
           layer, flat ? l->level : 0., (flat ? 0 : 8) | (l->closed ? 1 : 0));
  for (i = 0; i < l->pts->len; i++) {
    const Pt * p = &g_array_index (l->pts, Pt, i);
    fprintf (fp, "0\nVERTEX\n8\n%s\n10\n%.15g\n20\n%.15g\n30\n%.15g\n70\n%d\n",
             layer, p->x, p->y, p->z, flat ? 0 : 32);
  }
  fprintf (fp, "0\nSEQEND\n8\n%s\n", layer);
}

static gdouble line_length (const Line * l)
{
  gdouble len = 0.;
  guint i, n = l->pts->len;

  for (i = 0; i + 1 < n + (l->closed ? 1 : 0); i++) {
    const Pt * a = &g_array_index (l->pts, Pt, i);
    const Pt * b = &g_array_index (l->pts, Pt, (i + 1) % n);
    len += sqrt ((b->x - a->x)*(b->x - a->x) + (b->y - a->y)*(b->y - a->y));
  }
  return len;
}

/* ---- main ------------------------------------------------------------- */

int main (int argc, char * argv[])
{
  GtsSurface * s;
  GtsFile * gf;
  FILE * in = stdin, * out = stdout;
  const char * outname = NULL;
  gboolean verbose = FALSE, have_min = FALSE, have_max = FALSE;
  gdouble interval = 0., base = 0., zlo = 0., zhi = 0.;
  gdouble zmin = G_MAXDOUBLE, zmax = -G_MAXDOUBLE;
  GPtrArray * tarr;
  Tri * tris;
  guint ntris, i;
  gint k, k0, k1;
  int c = 0;

#ifdef _MSC_VER
    // Map "POSIX" to "C" because MSVC's setlocale doesn't understand "POSIX"
    setlocale(LC_ALL, "C");
#else
    if (!setlocale (LC_ALL, "POSIX"))
       g_warning ("cannot set locale to POSIX");
#endif

  while (c != EOF) {
#ifdef HAVE_GETOPT_LONG
    static struct option long_options[] = {
      {"help", no_argument, NULL, 'h'},
      {"verbose", no_argument, NULL, 'v'},
      {"interval", required_argument, NULL, 'i'},
      {"base", required_argument, NULL, 'b'},
      {"min", required_argument, NULL, 'm'},
      {"max", required_argument, NULL, 'M'},
      {"index", required_argument, NULL, 'n'},
      {"flat", no_argument, NULL, '2'},
      {"output", required_argument, NULL, 'o'},
      {NULL, 0, NULL, 0}
    };
    int option_index = 0;
    switch ((c = getopt_long (argc, argv, "hvi:b:m:M:n:2o:",
                              long_options, &option_index))) {
#else /* not HAVE_GETOPT_LONG */
    switch ((c = getopt (argc, argv, "hvi:b:m:M:n:2o:"))) {
#endif /* not HAVE_GETOPT_LONG */
    case 'v': verbose = TRUE; break;
    case 'i': interval = atof (optarg); break;
    case 'b': base = atof (optarg); break;
    case 'm': zlo = atof (optarg); have_min = TRUE; break;
    case 'M': zhi = atof (optarg); have_max = TRUE; break;
    case 'n': index_every = atoi (optarg); break;
    case '2': flat = TRUE; break;
    case 'o': outname = optarg; break;
    case 'h': /* help */
      fprintf (stderr,
        "Usage: contours -i INTERVAL [OPTION] [file.gts]\n"
        "Extracts contour lines from a GTS terrain surface (z is elevation)\n"
        "and writes them as DXF (R12) polylines.  Reads standard input if no\n"
        "file is given and writes standard output unless -o is used.\n"
        "\n"
        "  -i N  --interval=N  contour interval (required, > 0)\n"
        "  -b N  --base=N      elevation of the reference contour (default 0)\n"
        "  -m N  --min=N       lowest elevation to contour\n"
        "  -M N  --max=N       highest elevation to contour\n"
        "  -n N  --index=N     every N-th contour goes on layer CONTOUR_INDEX\n"
        "                      (default 5, 0 puts everything on CONTOUR)\n"
        "  -2    --flat        2D polylines at the contour elevation instead\n"
        "                      of 3D polylines\n"
        "  -o F  --output=F    write DXF to file F\n"
        "  -v    --verbose     print statistics\n"
        "  -h    --help        display this help and exit\n"
        "\n"
        "Reports bugs to %s\n", GTS_MAINTAINER);
      return 0;
    case '?':
      fprintf (stderr, "Try `contours --help' for more information.\n");
      return 1;
    }
  }

  if (!(interval > 0.) || !isfinite (interval) || !isfinite (base)) {
    fprintf (stderr, "contours: a positive -i INTERVAL is required\n");
    return 1;
  }
  if (index_every < 0)
    index_every = 0;

  if (optind < argc) {
    in = fopen (argv[optind], "r");
    if (in == NULL) {
      fprintf (stderr, "contours: can not open file `%s'\n", argv[optind]);
      return 1;
    }
  }
  s = GTS_SURFACE (gts_object_new (GTS_OBJECT_CLASS (gts_surface_class ())));
  gf = gts_file_new (in);
  if (gts_surface_read (s, gf)) {
    fprintf (stderr, "contours: input is not a valid GTS surface file\n");
    fprintf (stderr, "%d:%d: %s\n", gf->line, gf->pos, gf->error);
    gts_file_destroy (gf);
    gts_object_destroy (GTS_OBJECT (s));
    return 1;
  }
  gts_file_destroy (gf);
  if (in != stdin)
    fclose (in);

  /* snapshot the triangles: vertices and edges in a fixed order */
  tarr = g_ptr_array_new ();
  gts_surface_foreach_face (s, collect_face, tarr);
  ntris = tarr->len;
  tris = g_malloc (sizeof (Tri)*(ntris > 0 ? ntris : 1));
  for (i = 0; i < ntris; i++) {
    GtsTriangle * t = tarr->pdata[i];
    GtsVertex * a, * b, * d;
    GtsEdge * e1, * e2, * e3;
    gint j;

    gts_triangle_vertices_edges (t, NULL, &a, &b, &d, &e1, &e2, &e3);
    tris[i].v[0] = a; tris[i].v[1] = b; tris[i].v[2] = d;
    tris[i].e[0] = e1; tris[i].e[1] = e2; tris[i].e[2] = e3;
    for (j = 0; j < 3; j++) {
      gdouble z = GTS_POINT (tris[i].v[j])->z;
      if (!isfinite (z)) {
        fprintf (stderr, "contours: non-finite elevation in input\n");
        return 1;
      }
      if (z < zmin) zmin = z;
      if (z > zmax) zmax = z;
    }
  }
  g_ptr_array_free (tarr, TRUE);

  if (ntris == 0) {
    fprintf (stderr, "contours: the surface has no faces\n");
    return 1;
  }
  if (!have_min || zlo < zmin) zlo = zmin;
  if (!have_max || zhi > zmax) zhi = zmax;
  k0 = (gint) ceil ((zlo - base)/interval);
  k1 = (gint) floor ((zhi - base)/interval);
  if (verbose)
    fprintf (stderr, "contours: %u triangles, z in [%g, %g], levels %d..%d\n",
             ntris, zmin, zmax, k0, k1);

  if (outname) {
    out = fopen (outname, "w");
    if (out == NULL) {
      fprintf (stderr, "contours: can not create file `%s'\n", outname);
      return 1;
    }
  }
  dxf_header (out);

  for (k = k0; k <= k1; k++) {
    gdouble level = base + k*interval;
    GPtrArray * lines = g_ptr_array_new ();
    const char * layer = (index_every > 0 &&
                          ((k % index_every) + index_every) % index_every == 0)
      ? "CONTOUR_INDEX" : "CONTOUR";

    contour_level (s, tris, ntris, level, lines);
    if (lines->len > 0)
      nlevels++;
    for (i = 0; i < lines->len; i++) {
      Line * l = lines->pdata[i];
      dxf_line (out, l, layer);
      if (l->closed) nclosed++; else nopen++;
      total_length += line_length (l);
      g_array_free (l->pts, TRUE);
      g_free (l);
    }
    g_ptr_array_free (lines, TRUE);
  }
  fputs ("0\nENDSEC\n0\nEOF\n", out);
  if (out != stdout && fclose (out) != 0) {
    fprintf (stderr, "contours: error writing `%s'\n", outname);
    return 1;
  }

  if (verbose) {
    fprintf (stderr, "contours: %d levels with contours, %d polylines "
             "(%d closed, %d open), plan length %g\n",
             nlevels, nclosed + nopen, nclosed, nopen, total_length);
    if (ndegenerate)
      fprintf (stderr, "contours: %d degenerate polylines dropped\n",
               ndegenerate);
  }

  g_free (tris);
  gts_object_destroy (GTS_OBJECT (s));
  return 0;
}
