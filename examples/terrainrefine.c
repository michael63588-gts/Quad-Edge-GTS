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

/* terrainrefine: refines a terrain model built from contour lines, using
 * the crust and skeleton of its Delaunay triangulation (Thibault & Gold,
 * Matuk, Gold & Li; see gts_terrain_enrich_surface()).
 *
 * Input is either
 *   - a GTS surface whose triangulation is Delaunay (the default), or
 *   - a list of points, one "x y z" per line (-x), which is triangulated
 *     here; z is the elevation. Blanks, tabs and commas separate the
 *     numbers; empty lines and lines starting with # are ignored.
 * With -t a GTS surface is re-triangulated from its vertices first, which
 * is needed if it was not produced by a Delaunay triangulation.
 *
 * The refined surface is written as a GTS file, with the coordinates in
 * full precision so that reading it back gives the same triangulation (the
 * result stays Delaunay).  Optionally the vertices alone can be written
 * as points (-p) and the skeleton points with their elevation estimates
 * (-k).
 */

#include <stdlib.h>
#include <string.h>
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include "config.h"
#ifdef HAVE_GETOPT_H
#  include <getopt.h>
#endif /* HAVE_GETOPT_H */
#ifdef HAVE_UNISTD_H
#  include <unistd.h>
#endif /* HAVE_UNISTD_H */
#include "qegts.h"

typedef struct { gdouble x, y, z; } P3;

static const char * progname = "terrainrefine";

static void fail (const char * fmt, ...) G_GNUC_PRINTF (1, 2);

static void fail (const char * fmt, ...)
{
  va_list ap;

  fprintf (stderr, "%s: ", progname);
  va_start (ap, fmt);
  vfprintf (stderr, fmt, ap);
  va_end (ap);
  fputc ('\n', stderr);
  exit (1);
}

/* ---- input ------------------------------------------------------------ */

static GArray * read_points (FILE * fp, const char * name)
{
  GArray * pts = g_array_new (FALSE, FALSE, sizeof (P3));
  char line[1024];
  int lineno = 0;

  while (fgets (line, sizeof (line), fp)) {
    char * c, * end;
    P3 p;
    double v[3];
    int n;

    lineno++;
    for (c = line; *c; c++)
      if (*c == ',' || *c == ';')
        *c = ' ';
    for (c = line; *c == ' ' || *c == '\t'; c++);
    if (*c == '#' || *c == '\n' || *c == '\r' || *c == '\0')
      continue;
    for (n = 0; n < 3; n++) {
      v[n] = strtod (c, &end);
      if (end == c)
        fail ("%s:%d: expecting three numbers x y z", name, lineno);
      c = end;
    }
    if (!isfinite (v[0]) || !isfinite (v[1]) || !isfinite (v[2]))
      fail ("%s:%d: non-finite coordinate", name, lineno);
    p.x = v[0]; p.y = v[1]; p.z = v[2];
    g_array_append_val (pts, p);
  }
  return pts;
}

static gint collect_vertex (gpointer v, gpointer data)
{
  GtsPoint * p = GTS_POINT (v);
  P3 q;

  q.x = p->x; q.y = p->y; q.z = p->z;
  g_array_append_val ((GArray *) data, q);
  return 0;
}

/* Delaunay triangulation of the points; points with the same x,y as an
 * earlier one are dropped (the first is kept). */
static GtsSurface * triangulate (const GArray * pts, guint * ndup)
{
  GtsSurface * s;
  GSList * list = NULL;
  GtsTriangle * enc;
  GtsVertex * c1, * c2, * c3;
  GPtrArray * verts = g_ptr_array_new ();
  guint i;

  *ndup = 0;
  for (i = 0; i < pts->len; i++) {
    const P3 * p = &g_array_index (pts, P3, i);
    GtsVertex * v = gts_vertex_new (gts_vertex_class (), p->x, p->y, p->z);
    g_ptr_array_add (verts, v);
    list = g_slist_prepend (list, v);
  }
  enc = gts_triangle_enclosing (gts_triangle_class (), list, 100.);
  g_slist_free (list);
  gts_triangle_vertices (enc, &c1, &c2, &c3);
  s = gts_surface_new (gts_surface_class (), gts_face_class (),
                       gts_edge_class (), gts_vertex_class ());
  gts_surface_add_face (s, gts_face_new (gts_face_class (),
                                         enc->e1, enc->e2, enc->e3));
  gts_object_destroy (GTS_OBJECT (enc));
  for (i = 0; i < verts->len; i++) {
    GtsVertex * v = verts->pdata[i];
    if (gts_delaunay_add_vertex (s, v, NULL) != NULL) {
      (*ndup)++;
      gts_object_destroy (GTS_OBJECT (v));
    }
  }
  /* the enclosing triangle goes away, leaving the convex hull */
  gts_allow_floating_vertices = TRUE;
  gts_object_destroy (GTS_OBJECT (c1));
  gts_object_destroy (GTS_OBJECT (c2));
  gts_object_destroy (GTS_OBJECT (c3));
  gts_allow_floating_vertices = FALSE;
  g_ptr_array_free (verts, TRUE);
  return s;
}

/* ---- output ----------------------------------------------------------- */

static gint cmp_p3 (gconstpointer a, gconstpointer b)
{
  const P3 * p = a, * q = b;

  if (p->x != q->x) return p->x < q->x ? -1 : 1;
  if (p->y != q->y) return p->y < q->y ? -1 : 1;
  if (p->z != q->z) return p->z < q->z ? -1 : 1;
  return 0;
}

/* Order of the output: vertices by x,y,z; edges by their vertex numbers;
 * faces by theirs, each starting at its lowest vertex and keeping its
 * orientation.  The file then depends only on the surface, not on the
 * order in which GTS happens to store its objects. */
typedef struct { guint a, b; } EdgeKey;
typedef struct { guint v[3]; } FaceKey;

static gint cmp_vptr (gconstpointer a, gconstpointer b)
{
  GtsPoint * p = GTS_POINT (*(gpointer *) a), * q = GTS_POINT (*(gpointer *) b);
  P3 u, w;

  u.x = p->x; u.y = p->y; u.z = p->z;
  w.x = q->x; w.y = q->y; w.z = q->z;
  return cmp_p3 (&u, &w);
}

static gint cmp_edge_key (gconstpointer x, gconstpointer y)
{
  const EdgeKey * p = x, * q = y;

  if (p->a != q->a) return p->a < q->a ? -1 : 1;
  return p->b < q->b ? -1 : (p->b > q->b);
}

static gint cmp_face_key (gconstpointer x, gconstpointer y)
{
  const FaceKey * p = x, * q = y;
  guint i;

  for (i = 0; i < 3; i++)
    if (p->v[i] != q->v[i])
      return p->v[i] < q->v[i] ? -1 : 1;
  return 0;
}

static gint collect_obj (gpointer o, gpointer data)
{
  g_ptr_array_add ((GPtrArray *) data, o);
  return 0;
}

/* GTS file with the coordinates in full precision (gts_surface_write uses
 * %.10g, which is enough to break the Delaunay property on reading). */
static void write_exact (GtsSurface * s, FILE * fp)
{
  GPtrArray * V = g_ptr_array_new (), * F = g_ptr_array_new ();
  GHashTable * vi = g_hash_table_new (NULL, NULL);
  GArray * E = g_array_new (FALSE, FALSE, sizeof (EdgeKey));
  GArray * FK = g_array_new (FALSE, FALSE, sizeof (FaceKey));
  guint i, j, nv, ne;

  gts_surface_foreach_vertex (s, collect_obj, V);
  gts_surface_foreach_face (s, collect_obj, F);
  g_ptr_array_sort (V, cmp_vptr);
  nv = V->len;
  for (i = 0; i < nv; i++)
    g_hash_table_insert (vi, V->pdata[i], GUINT_TO_POINTER (i + 1));

  for (i = 0; i < F->len; i++) {
    GtsVertex * w[3];
    FaceKey fk;
    guint r = 0;

    gts_triangle_vertices (GTS_TRIANGLE (F->pdata[i]), &w[0], &w[1], &w[2]);
    for (j = 0; j < 3; j++)
      fk.v[j] = GPOINTER_TO_UINT (g_hash_table_lookup (vi, w[j]));
    for (j = 1; j < 3; j++)
      if (fk.v[j] < fk.v[r]) r = j;
    {
      FaceKey rot;
      for (j = 0; j < 3; j++)
        rot.v[j] = fk.v[(r + j) % 3];
      g_array_append_val (FK, rot);
    }
  }
  g_array_sort (FK, cmp_face_key);

  for (i = 0; i < FK->len; i++) {
    const FaceKey * fk = &g_array_index (FK, FaceKey, i);
    for (j = 0; j < 3; j++) {
      EdgeKey e;
      guint x = fk->v[j], y = fk->v[(j + 1) % 3];
      e.a = MIN (x, y); e.b = MAX (x, y);
      g_array_append_val (E, e);
    }
  }
  g_array_sort (E, cmp_edge_key);
  {                                     /* unique */
    guint n = 0;
    for (i = 0; i < E->len; i++)
      if (n == 0 || cmp_edge_key (&g_array_index (E, EdgeKey, i),
                                  &g_array_index (E, EdgeKey, n - 1)) != 0)
        g_array_index (E, EdgeKey, n++) = g_array_index (E, EdgeKey, i);
    g_array_set_size (E, n);
  }
  ne = E->len;

  fprintf (fp, "%u %u %u\n", nv, ne, FK->len);
  for (i = 0; i < nv; i++) {
    GtsPoint * p = GTS_POINT (V->pdata[i]);
    fprintf (fp, "%.17g %.17g %.17g\n", p->x, p->y, p->z);
  }
  for (i = 0; i < ne; i++)
    fprintf (fp, "%u %u\n", g_array_index (E, EdgeKey, i).a,
             g_array_index (E, EdgeKey, i).b);
  for (i = 0; i < FK->len; i++) {
    const FaceKey * fk = &g_array_index (FK, FaceKey, i);
    guint idx[3];

    for (j = 0; j < 3; j++) {
      EdgeKey key, * f;
      guint x = fk->v[j], y = fk->v[(j + 1) % 3];

      key.a = MIN (x, y); key.b = MAX (x, y);
      f = bsearch (&key, E->data, ne, sizeof (EdgeKey), cmp_edge_key);
      g_assert (f != NULL);
      idx[j] = (guint) (f - (EdgeKey *) E->data) + 1;
    }
    fprintf (fp, "%u %u %u\n", idx[0], idx[1], idx[2]);
  }
  g_ptr_array_free (V, TRUE); g_ptr_array_free (F, TRUE);
  g_array_free (E, TRUE); g_array_free (FK, TRUE);
  g_hash_table_destroy (vi);
}

static void write_points (GtsSurface * s, FILE * fp)
{
  GArray * pts = g_array_new (FALSE, FALSE, sizeof (P3));
  guint i;

  gts_surface_foreach_vertex (s, collect_vertex, pts);
  g_array_sort (pts, cmp_p3);
  fprintf (fp, "# x y z\n");
  for (i = 0; i < pts->len; i++) {
    const P3 * p = &g_array_index (pts, P3, i);
    fprintf (fp, "%.17g %.17g %.17g\n", p->x, p->y, p->z);
  }
  g_array_free (pts, TRUE);
}

static gint cmp_tpoint (gconstpointer a, gconstpointer b)
{
  const GtsTerrainPoint * p = a, * q = b;

  if (p->x != q->x) return p->x < q->x ? -1 : 1;
  if (p->y != q->y) return p->y < q->y ? -1 : 1;
  if (p->z != q->z) return p->z < q->z ? -1 : 1;
  return 0;
}

static const char * kind_name (GtsTerrainZKind k)
{
  switch (k) {
  case GTS_TERRAIN_Z_MIDPOINT: return "midpoint";
  case GTS_TERRAIN_Z_BRANCH:   return "branch";
  case GTS_TERRAIN_Z_SUMMIT:   return "summit";
  default:                     return "unknown";
  }
}

static const char * feature_name (GtsTerrainFeature f)
{
  switch (f) {
  case GTS_TERRAIN_RIDGE:  return "ridge";
  case GTS_TERRAIN_VALLEY: return "valley";
  case GTS_TERRAIN_PEAK:   return "peak";
  case GTS_TERRAIN_PIT:    return "pit";
  default:                 return "-";
  }
}

/* The skeleton points (circumcentres with an elevation estimate) of the
 * surface as it is passed in, one per line with what they were taken for. */
static void write_skeleton (GtsSurface * s, const GtsTerrainParams * params,
                            FILE * fp)
{
  gchar * err = NULL;
  GtsQEMesh * m = gts_qemesh_new_from_surface (s, &err);
  GtsTerrainSkeleton * sk;
  GArray * rows;
  guint i;

  if (m == NULL)
    fail ("skeleton: %s", err ? err : "can not build the quad-edge mesh");
  sk = gts_terrain_skeleton_new (m, params, &err);
  if (sk == NULL)
    fail ("skeleton: %s", err ? err : "failed");
  /* sort by position so the file does not depend on the mesh order */
  rows = g_array_new (FALSE, FALSE, sizeof (GtsTerrainPoint));
  for (i = 0; i < sk->points->len; i++) {
    GtsTerrainPoint * p = sk->points->pdata[i];
    if (p && p->kind != GTS_TERRAIN_Z_UNKNOWN)
      g_array_append_val (rows, *p);
  }
  g_array_sort (rows, cmp_tpoint);
  fprintf (fp, "# x y z radius contour_z kind feature flat\n");
  for (i = 0; i < rows->len; i++) {
    const GtsTerrainPoint * p = &g_array_index (rows, GtsTerrainPoint, i);
    fprintf (fp, "%.17g %.17g %.17g %.17g %.17g %s %s %d\n", p->x, p->y, p->z,
             p->radius, p->contour_z, kind_name (p->kind),
             feature_name (p->feature), p->flat ? 1 : 0);
  }
  g_array_free (rows, TRUE);
  gts_terrain_skeleton_destroy (sk);
  gts_qemesh_destroy (m);
}

/* ---- main ------------------------------------------------------------- */

static void usage (FILE * out)
{
  fprintf (out,
    "Usage: terrainrefine [OPTION] [input]\n"
    "Refines a terrain model made from contour lines by inserting vertices\n"
    "estimated on the skeleton of its Delaunay triangulation, which breaks\n"
    "up the flat triangles at peaks, pits, ridges and valleys.  The input\n"
    "is a GTS surface (Delaunay) or, with -x, a list of \"x y z\" points; it\n"
    "is read from standard input if no file is given.\n"
    "\n"
    "  -x  --xyz               input is a list of x y z points\n"
    "  -t  --triangulate       re-triangulate (Delaunay) the input vertices\n"
    "  -o F  --output=F        write the refined GTS surface to F\n"
    "                          (default standard output)\n"
    "  -p F  --points=F        also write the refined vertices as x y z\n"
    "  -k F  --skeleton=F      also write the skeleton points of the input\n"
    "                          with elevation estimates and classification\n"
    "  -b R  --boundary=R      hull edges: test (default), crust or skeleton\n"
    "  -f E  --flat-tolerance=E  elevation difference below which a triangle\n"
    "                          is flat (default 1e-9)\n"
    "  -r E  --min-residual=E  ignore skeleton points whose boundary\n"
    "                          residual is at most E\n"
    "  -s D  --svo=D           smallest visible object of diameter D: sets\n"
    "                          the minimum residual to D*pi/2\n"
    "  -m E  --merge-tolerance=E  merge skeleton points closer than E times the\n"
    "                          extent of the data (default 1e-9, 0 = off)\n"
    "  -F  --flat-only         only insert points of flat triangles\n"
    "  -C  --no-clamp          do not limit branch estimates to the contour\n"
    "                          levels at the junction\n"
    "  -S  --no-clamp-summit   let peaks and pits exceed one contour interval\n"
    "                          (use when contour levels are missing)\n"
    "  -v  --verbose           print a report\n"
    "  -h  --help              display this help and exit\n"
    "\n"
    "Reports bugs to %s\n", GTS_MAINTAINER);
}

int main (int argc, char * argv[])
{
  GtsSurface * s;
  GtsTerrainParams params;
  GtsTerrainReport rep;
  FILE * in = stdin, * out = stdout;
  const char * outname = NULL, * ptsname = NULL, * skname = NULL;
  const char * inname = "standard input";
  gboolean verbose = FALSE, xyz = FALSE, retri = FALSE;
  gchar * err = NULL;
  guint nv0, nf0;
  int c = 0;

#ifdef _MSC_VER
    // Map "POSIX" to "C" because MSVC's setlocale doesn't understand "POSIX"
    setlocale(LC_ALL, "C");
#else
    if (!setlocale (LC_ALL, "POSIX"))
       g_warning ("cannot set locale to POSIX");
#endif
  gts_terrain_params_init (&params);

  while (c != EOF) {
#ifdef HAVE_GETOPT_LONG
    static struct option long_options[] = {
      {"help", no_argument, NULL, 'h'},
      {"verbose", no_argument, NULL, 'v'},
      {"xyz", no_argument, NULL, 'x'},
      {"triangulate", no_argument, NULL, 't'},
      {"output", required_argument, NULL, 'o'},
      {"points", required_argument, NULL, 'p'},
      {"skeleton", required_argument, NULL, 'k'},
      {"boundary", required_argument, NULL, 'b'},
      {"flat-tolerance", required_argument, NULL, 'f'},
      {"min-residual", required_argument, NULL, 'r'},
      {"svo", required_argument, NULL, 's'},
      {"merge-tolerance", required_argument, NULL, 'm'},
      {"flat-only", no_argument, NULL, 'F'},
      {"no-clamp", no_argument, NULL, 'C'},
      {"no-clamp-summit", no_argument, NULL, 'S'},
      {NULL, 0, NULL, 0}
    };
    int option_index = 0;
    switch ((c = getopt_long (argc, argv, "hvxto:p:k:b:f:r:s:m:FCS",
                              long_options, &option_index))) {
#else /* not HAVE_GETOPT_LONG */
    switch ((c = getopt (argc, argv, "hvxto:p:k:b:f:r:s:m:FCS"))) {
#endif /* not HAVE_GETOPT_LONG */
    case 'v': verbose = TRUE; break;
    case 'x': xyz = TRUE; break;
    case 't': retri = TRUE; break;
    case 'o': outname = optarg; break;
    case 'p': ptsname = optarg; break;
    case 'k': skname = optarg; break;
    case 'b':
      if (!strcmp (optarg, "test")) params.boundary = GTS_CRUST_BOUNDARY_TEST;
      else if (!strcmp (optarg, "crust")) params.boundary = GTS_CRUST_BOUNDARY_CRUST;
      else if (!strcmp (optarg, "skeleton")) params.boundary = GTS_CRUST_BOUNDARY_SKELETON;
      else fail ("unknown boundary rule `%s' (test, crust or skeleton)", optarg);
      break;
    case 'f': params.flat_tolerance = atof (optarg); break;
    case 'r': params.min_residual = atof (optarg); break;
    case 's':
      if (!(atof (optarg) > 0.))
        fail ("the smallest visible object diameter must be positive");
      params.min_residual = GTS_TERRAIN_SVO_RESIDUAL (atof (optarg));
      break;
    case 'm': params.merge_tolerance = atof (optarg); break;
    case 'F': params.flat_only = TRUE; break;
    case 'C': params.clamp = FALSE; break;
    case 'S': params.clamp_summit = FALSE; break;
    case 'h': usage (stderr); return 0;
    case '?':
      fprintf (stderr, "Try `terrainrefine --help' for more information.\n");
      return 1;
    }
  }
  if (!(params.flat_tolerance >= 0.) || !(params.merge_tolerance >= 0.) ||
      !(params.min_residual >= 0.))
    fail ("tolerances and residuals must not be negative");

  if (optind < argc) {
    inname = argv[optind];
    in = fopen (inname, "r");
    if (in == NULL)
      fail ("can not open file `%s'", inname);
  }

  /* read */
  if (xyz) {
    GArray * pts = read_points (in, inname);
    guint ndup;

    if (pts->len < 3)
      fail ("%s: at least three points are needed", inname);
    s = triangulate (pts, &ndup);
    if (verbose) {
      fprintf (stderr, "%s: %u points triangulated", progname, pts->len - ndup);
      if (ndup)
        fprintf (stderr, " (%u with a repeated x,y dropped)", ndup);
      fputc ('\n', stderr);
    }
    g_array_free (pts, TRUE);
  }
  else {
    GtsFile * gf;

    s = gts_surface_new (gts_surface_class (), gts_face_class (),
                         gts_edge_class (), gts_vertex_class ());
    gf = gts_file_new (in);
    if (gts_surface_read (s, gf)) {
      fprintf (stderr, "%s: `%s' is not a valid GTS surface file\n"
               "%d:%d: %s\n", progname, inname, gf->line, gf->pos, gf->error);
      gts_file_destroy (gf);
      gts_object_destroy (GTS_OBJECT (s));
      return 1;
    }
    gts_file_destroy (gf);
    if (retri) {
      GArray * pts = g_array_new (FALSE, FALSE, sizeof (P3));
      guint ndup;

      gts_surface_foreach_vertex (s, collect_vertex, pts);
      g_array_sort (pts, cmp_p3);       /* independent of the file order */
      gts_object_destroy (GTS_OBJECT (s));
      s = triangulate (pts, &ndup);
      if (verbose)
        fprintf (stderr, "%s: re-triangulated %u vertices\n", progname,
                 pts->len - ndup);
      g_array_free (pts, TRUE);
    }
  }
  if (in != stdin)
    fclose (in);
  if (gts_surface_face_number (s) == 0)
    fail ("%s: the surface has no faces", inname);

  nv0 = gts_surface_vertex_number (s);
  nf0 = gts_surface_face_number (s);

  if (skname) {
    FILE * kf = fopen (skname, "w");
    if (kf == NULL)
      fail ("can not create file `%s'", skname);
    write_skeleton (s, &params, kf);
    if (fclose (kf) != 0)
      fail ("error writing `%s'", skname);
  }

  /* refine */
  if (!gts_terrain_enrich_surface (s, &params, &rep, &err)) {
    fprintf (stderr, "%s: %s\n", progname, err ? err : "refinement failed");
    if (err && strstr (err, "Delaunay") && !retri && !xyz)
      fprintf (stderr, "%s: the input is not a Delaunay triangulation; "
               "try -t to re-triangulate its vertices\n", progname);
    return 1;
  }

  if (verbose) {
    fprintf (stderr, "%s: %u vertices, %u triangles in; %u vertices, %u "
             "triangles out\n", progname, nv0, nf0,
             gts_surface_vertex_number (s), gts_surface_face_number (s));
    fprintf (stderr, "  skeleton estimates: %u midpoint, %u branch, %u summit, "
             "%u unknown\n", rep.nmidpoint, rep.nbranch, rep.nsummit,
             rep.nunknown);
    fprintf (stderr, "  features: %u ridge, %u valley, %u peak, %u pit\n",
             rep.nridge, rep.nvalley, rep.npeak, rep.npit);
    fprintf (stderr, "  inserted %u (pruned %u, merged %u, outside %u, "
             "duplicate %u)\n", rep.ninserted, rep.npruned, rep.nmerged,
             rep.noutside, rep.nduplicate);
    fprintf (stderr, "  flat triangles %u -> %u (%u of them between original "
             "vertices only)\n", rep.nflat_before, rep.nflat_after,
             rep.nflat_data_after);
    fprintf (stderr, "  result is %sDelaunay\n",
             gts_delaunay_check (s) == NULL ? "" : "NOT ");
  }

  /* write */
  if (outname) {
    out = fopen (outname, "w");
    if (out == NULL)
      fail ("can not create file `%s'", outname);
  }
  write_exact (s, out);
  if (out != stdout && fclose (out) != 0)
    fail ("error writing `%s'", outname);
  if (ptsname) {
    FILE * pf = fopen (ptsname, "w");
    if (pf == NULL)
      fail ("can not create file `%s'", ptsname);
    write_points (s, pf);
    if (fclose (pf) != 0)
      fail ("error writing `%s'", ptsname);
  }

  gts_object_destroy (GTS_OBJECT (s));
  return 0;
}
