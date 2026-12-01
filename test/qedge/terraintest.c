/* Tests for the terrain refinement with the skeleton (src/terrain.c).
 *
 * The references are analytic terrains whose true elevation is known
 * everywhere: contour points are sampled from them (marching squares),
 * triangulated, refined, and the interpolated height of the triangulation
 * is compared with the true height at random points, before and after.
 * Cones have an exactly known summit, and a circle's boundary residual is
 * known in closed form.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "qegts.h"


#ifndef M_PI
# define M_PI 3.14159265359
#endif /* not M_PI */

static int nchecks = 0, nfail = 0;
static guint summit_clamp_moves = 0;
static guint clamp_overshoots_seen = 0;   /* overshoots that the clamp prevented, over all terrains */

#define CHECK(cond, ...) do { \
  nchecks++; \
  if (!(cond)) { nfail++; printf ("  FAIL (%s:%d) %s: ", __FILE__, __LINE__, #cond); \
    printf (__VA_ARGS__); printf ("\n"); } \
} while (0)

typedef struct { gdouble x, y, z; } P3;
typedef gdouble (*Terrain) (gdouble x, gdouble y);

/* ---------------------------------------------------------------- */
/* helpers                                                           */
/* ---------------------------------------------------------------- */

typedef struct { GtsSurface * s; GtsVertex ** v; guint n; } Tri;

static void destroy_object (gpointer o, gpointer unused)
{
  gts_object_destroy (GTS_OBJECT (o));
}

/* Delaunay triangulation of the points (z is the elevation) */
static Tri delaunay3 (guint n, const P3 * p)
{
  Tri t;
  GSList * list = NULL;
  GtsTriangle * enc;
  GtsVertex * c1, * c2, * c3;
  guint i;

  t.n = n;
  t.v = g_malloc (n * sizeof (GtsVertex *));
  for (i = 0; i < n; i++) {
    t.v[i] = gts_vertex_new (gts_vertex_class (), p[i].x, p[i].y, p[i].z);
    list = g_slist_prepend (list, t.v[i]);
  }
  enc = gts_triangle_enclosing (gts_triangle_class (), list, 100.);
  g_slist_free (list);
  gts_triangle_vertices (enc, &c1, &c2, &c3);
  t.s = gts_surface_new (gts_surface_class (), gts_face_class (),
                         gts_edge_class (), gts_vertex_class ());
  gts_surface_add_face (t.s, gts_face_new (gts_face_class (), enc->e1, enc->e2, enc->e3));
  gts_object_destroy (GTS_OBJECT (enc));
  for (i = 0; i < n; i++)
    g_assert (gts_delaunay_add_vertex (t.s, t.v[i], NULL) == NULL);
  gts_allow_floating_vertices = TRUE;
  gts_object_destroy (GTS_OBJECT (c1));
  gts_object_destroy (GTS_OBJECT (c2));
  gts_object_destroy (GTS_OBJECT (c3));
  gts_allow_floating_vertices = FALSE;
  return t;
}

static void tri_free (Tri * t)
{
  gts_object_destroy (GTS_OBJECT (t->s));
  g_free (t->v);
}

/* Points of the contours of f at the given levels, by marching squares on
 * a grid of the given step: the crossing of each grid edge. */
static GArray * contour_samples (Terrain f, gdouble lo, gdouble hi, gdouble step,
                                 const gdouble * levels, guint nlev)
{
  GArray * out = g_array_new (FALSE, FALSE, sizeof (P3));
  GHashTable * seen = g_hash_table_new_full (g_str_hash, g_str_equal, g_free, NULL);
  gint n = (gint) ceil ((hi - lo)/step), i, j;
  guint k;

  for (k = 0; k < nlev; k++)
    for (j = 0; j <= n; j++)
      for (i = 0; i <= n; i++) {
        gdouble x = lo + i*step, y = lo + j*step, fv = f (x, y) - levels[k];
        gint dir;

        for (dir = 0; dir < 2; dir++) {
          gdouble fw, t;
          P3 p;
          gchar * key;

          if ((dir == 0 && i == n) || (dir == 1 && j == n))
            continue;
          fw = (dir == 0 ? f (x + step, y) : f (x, y + step)) - levels[k];
          if ((fv < 0.) == (fw < 0.))
            continue;
          t = fv/(fv - fw);
          p.x = dir == 0 ? x + t*step : x;
          p.y = dir == 0 ? y : y + t*step;
          p.z = levels[k];
          key = g_strdup_printf ("%.8f,%.8f", p.x, p.y);
          if (g_hash_table_lookup (seen, key))
            g_free (key);
          else {
            g_hash_table_insert (seen, key, GINT_TO_POINTER (1));
            g_array_append_val (out, p);
          }
        }
      }
  g_hash_table_destroy (seen);
  return out;
}

/* ---------------------------------------------------------------- */
/* analytic terrains                                                   */
/* ---------------------------------------------------------------- */

static gdouble hill (gdouble x, gdouble y)
{
  return 8. + 80.*exp (-((x + 10)*(x + 10) + (y - 5)*(y - 5))/(2*18.*18.))
            + 45.*exp (-((x - 25)*(x - 25) + (y + 15)*(y + 15))/(2*14.*14.));
}

static gdouble rolling (gdouble x, gdouble y)
{
  return 50. + 22.*sin (x/17.)*cos (y/21.) + 14.*cos ((x + 0.6*y)/13.)
             + 6.*sin (y/7.);
}

#define CONE_K 1.2

/* concentric circles, one per level, sampled every h along the circle */
static GArray * cone_samples (gboolean peak, gdouble apex, gdouble h)
{
  GArray * out = g_array_new (FALSE, FALSE, sizeof (P3));
  gdouble level;

  for (level = 10.; level < 95.; level += 10.) {
    gdouble r = peak ? (apex - level)/CONE_K : (level - apex)/CONE_K;
    guint n = (guint) ceil (2.*M_PI*r/h), i;

    for (i = 0; i < n; i++) {
      P3 p;
      p.x = r*cos (2.*M_PI*i/n);
      p.y = r*sin (2.*M_PI*i/n);
      p.z = level;
      g_array_append_val (out, p);
    }
  }
  return out;
}

/* ---------------------------------------------------------------- */
/* evaluation against the true terrain                                 */
/* ---------------------------------------------------------------- */

typedef struct {
  guint n, nflat;
  gdouble rmse_plain, rmse_rich, max_plain, max_rich;
  gdouble rmse_flat_plain, rmse_flat_rich;
} Compare;

/* heights of two triangulations of the same contours (plain and enriched)
 * against f, at random points of the square [-w, w]^2; "flat" samples
 * fall in a flat triangle of the plain triangulation */
static Compare compare_tins (GtsSurface * plain, GtsSurface * rich, Terrain f,
                             gdouble w, guint nsamples, guint seed)
{
  GRand * rng = g_rand_new_with_seed (seed);
  Compare c;
  guint i;
  gdouble s_plain = 0, s_rich = 0, sf_plain = 0, sf_rich = 0;

  memset (&c, 0, sizeof c);
  for (i = 0; i < nsamples; i++) {
    gdouble x = g_rand_double_range (rng, -w, w), y = g_rand_double_range (rng, -w, w);
    GtsPoint * a = gts_point_new (gts_point_class (), x, y, 0.);
    GtsPoint * b = gts_point_new (gts_point_class (), x, y, 0.);
    GtsFace * fa = gts_point_locate (a, plain, NULL), * fb = gts_point_locate (b, rich, NULL);

    if (fa && fb) {
      gdouble truth = f (x, y), ea, eb;

      gts_triangle_interpolate_height (GTS_TRIANGLE (fa), a);
      gts_triangle_interpolate_height (GTS_TRIANGLE (fb), b);
      ea = a->z - truth;
      eb = b->z - truth;
      c.n++;
      s_plain += ea*ea; s_rich += eb*eb;
      c.max_plain = MAX (c.max_plain, fabs (ea));
      c.max_rich = MAX (c.max_rich, fabs (eb));
      if (gts_terrain_face_is_flat (fa, 1e-9)) {
        c.nflat++;
        sf_plain += ea*ea; sf_rich += eb*eb;
      }
    }
    gts_object_destroy (GTS_OBJECT (a));
    gts_object_destroy (GTS_OBJECT (b));
  }
  c.rmse_plain = c.n ? sqrt (s_plain/c.n) : 0;
  c.rmse_rich = c.n ? sqrt (s_rich/c.n) : 0;
  c.rmse_flat_plain = c.nflat ? sqrt (sf_plain/c.nflat) : 0;
  c.rmse_flat_rich = c.nflat ? sqrt (sf_rich/c.nflat) : 0;
  g_rand_free (rng);
  return c;
}

/* crust edges of a surface, as pairs of vertices */
typedef struct { GtsVertex * a, * b; } VPair;

static GArray * crust_pairs (GtsSurface * s)
{
  GArray * out = g_array_new (FALSE, FALSE, sizeof (VPair));
  GSList * crust = NULL, * skel = NULL, * l;
  gchar * err = NULL;

  if (!gts_surface_crust_skeleton (s, GTS_CRUST_BOUNDARY_TEST, &crust, &skel, &err)) {
    printf ("  crust failed: %s\n", err ? err : "?");
    g_free (err);
    return out;
  }
  for (l = crust; l; l = l->next) {
    VPair p;
    p.a = GTS_SEGMENT (l->data)->v1;
    p.b = GTS_SEGMENT (l->data)->v2;
    g_array_append_val (out, p);
  }
  g_slist_foreach (skel, destroy_object, NULL);
  g_slist_free (skel);
  g_slist_free (crust);
  return out;
}

/* ---------------------------------------------------------------- */
/* 1. flat faces                                                       */
/* ---------------------------------------------------------------- */

static void test_flat_helpers (void)
{
  const P3 p[] = { {0,0,5}, {4,0,5}, {2,3,5}, {6,3,9}, {2,-3,5} };
  Tri t = delaunay3 (5, p);
  GSList * flat = gts_terrain_flat_faces (t.s, 1e-9), * l;
  guint nflat = 0;
  GtsTerrainParams params;

  printf ("flat triangles\n");
  for (l = flat; l; l = l->next) {
    CHECK (gts_terrain_face_is_flat (l->data, 0.), "listed face is not flat");
    nflat++;
  }
  /* the vertices at z = 5 form flat triangles (0,0)-(4,0)-(2,3) and
   * (0,0)-(4,0)-(2,-3); the others involve (6,3,9) */
  CHECK (nflat == 2, "expected 2 flat faces, got %u", nflat);
  g_slist_free (flat);
  flat = gts_terrain_flat_faces (t.s, 5.);
  CHECK (g_slist_length (flat) > 2, "a tolerance of 5 must accept more triangles");
  g_slist_free (flat);

  gts_terrain_params_init (&params);
  CHECK (params.boundary == GTS_CRUST_BOUNDARY_TEST && params.clamp && params.clamp_summit &&
         !params.flat_only && params.min_residual == 0. && params.flat_tolerance > 0.,
         "defaults");
  tri_free (&t);
}

/* ---------------------------------------------------------------- */
/* 2. midpoint elevations between two straight contours                */
/* ---------------------------------------------------------------- */

static void test_midpoint (void)
{
  P3 p[42];
  guint i, n = 0, nmid = 0, bad = 0;
  Tri t;
  GtsQEMesh * m;
  GtsTerrainSkeleton * sk;
  gchar * err = NULL;

  printf ("midpoint: skeleton between two straight contours\n");
  for (i = 0; i < 21; i++) { p[n].x = i; p[n].y = 0.;  p[n].z = 0.;  n++; }
  for (i = 0; i < 21; i++) { p[n].x = i + 0.5; p[n].y = 10.; p[n].z = 10.; n++; }
  t = delaunay3 (n, p);
  m = gts_qemesh_new_from_surface (t.s, &err);
  CHECK (m != NULL, "%s", err ? err : "?");
  if (m) {
    sk = gts_terrain_skeleton_new (m, NULL, &err);
    CHECK (sk != NULL, "%s", err ? err : "?");
    if (sk) {
      for (i = 0; i < sk->points->len; i++) {
        GtsTerrainPoint * q = sk->points->pdata[i];
        if (q && q->kind == GTS_TERRAIN_Z_MIDPOINT) {
          nmid++;
          if (fabs (q->z - 5.) > 1e-12) bad++;
        }
      }
      CHECK (nmid > 0 && bad == 0, "%u midpoint points, %u not at 5", nmid, bad);
      CHECK (sk->nflat == 0 && sk->nunknown == 0 && sk->nmidpoint > 0,
             "no flat triangle expected between the two lines");
      gts_terrain_skeleton_destroy (sk);
    }
    gts_qemesh_destroy (m);
  }
  g_free (err);
  tri_free (&t);
}

/* ---------------------------------------------------------------- */
/* 3. cones: exact summit, slope, features                             */
/* ---------------------------------------------------------------- */

/* A cone with its apex @apex: levels every 10 from 10 to 90. A real
 * contour map has its apex strictly within one interval of the top contour;
 * @exact tells whether the estimate must be exact, or only inside the bound
 * (apex exactly one interval away, the limit). */
static void test_cone (gboolean peak, gdouble apex, gboolean exact)
{
  GArray * pts = cone_samples (peak, apex, 0.7);
  Tri t = delaunay3 (pts->len, (P3 *) pts->data);
  GtsQEMesh * m;
  GtsTerrainSkeleton * sk;
  gchar * err = NULL;
  gdouble zsum = 0., zmax_dev = 0.;
  guint nsummit = 0, i;

  printf ("cone %s, apex %.0f%s: %u contour points\n", peak ? "(peak)" : "(pit)", apex,
          exact ? "" : " (one interval above the top contour: the limit)", pts->len);
  m = gts_qemesh_new_from_surface (t.s, &err);
  CHECK (m != NULL, "%s", err ? err : "?");
  if (m) {
    sk = gts_terrain_skeleton_new (m, NULL, &err);
    CHECK (sk != NULL, "%s", err ? err : "?");
    if (sk) {
      GSList * slopes, * l;
      gdouble sum = 0., worst = 0.;
      guint ns = 0, radial_ok = 0;

      for (i = 0; i < sk->points->len; i++) {
        GtsTerrainPoint * q = sk->points->pdata[i];
        if (q && q->kind == GTS_TERRAIN_Z_SUMMIT && hypot (q->x, q->y) < 2.) {
          nsummit++;
          zsum += q->z;
          zmax_dev = MAX (zmax_dev, fabs (q->z - apex));
          CHECK (q->feature == (peak ? GTS_TERRAIN_PEAK : GTS_TERRAIN_PIT), "feature");
        }
      }
      printf ("  %u summit points: mean z %.4f (apex %.0f), largest deviation %.4f; "
              "flat %u: peaks %u pits %u branches %u\n", nsummit,
              nsummit ? zsum/nsummit : 0., apex, zmax_dev, sk->nflat,
              sk->npeak, sk->npit, sk->nbranch);
      CHECK (nsummit > 0, "no summit point found");
      if (exact)
        CHECK (nsummit && fabs (zsum/nsummit - apex) < 0.15,
               "summit estimate %.4f, apex %.1f", nsummit ? zsum/nsummit : 0., apex);
      else {
        /* beyond half an interval the estimate saturates: it must stay on the
         * contour side of the true apex but not collapse towards the contour */
        gdouble top = peak ? 90. : 10., d = fabs (zsum/nsummit - top);
        CHECK (nsummit && d < 10. && d > 7.5, "limit case: offset %.3f from the contour, expected in (7.5, 10)", d);
      }

      /* slope at the contour segments: the cone has constant slope K,
       * steepest descent along the radius */
      slopes = gts_terrain_skeleton_slopes (sk);
      for (l = slopes; l; l = l->next) {
        GtsTerrainSlope * s = l->data;
        GtsPoint * a = GTS_POINT (gts_qedge_org (s->edge));
        gdouble r = hypot (a->x, a->y);

        if (r < 20. && r > 3.) {          /* away from the hull */
          gdouble down = peak ? 1. : -1.;     /* downhill is outward for a peak */
          gdouble dot = down*(s->dx*a->x + s->dy*a->y)/r;

          sum += s->slope; ns++;
          worst = MAX (worst, fabs (s->slope - CONE_K));
          if (dot > 0.95) radial_ok++;
        }
        g_free (s);
      }
      g_slist_free (slopes);
      printf ("  slope at %u contour segments: mean %.4f (true %.1f), worst deviation %.4f; "
              "%u point downhill\n", ns, ns ? sum/ns : 0., CONE_K, worst, radial_ok);
      CHECK (ns > 0 && fabs (sum/ns - CONE_K) < 0.05*CONE_K,
             "mean slope %.4f vs %.1f", ns ? sum/ns : 0., CONE_K);
      CHECK (radial_ok >= ns*95/100, "only %u of %u slopes point downhill", radial_ok, ns);
      gts_terrain_skeleton_destroy (sk);
    }
    gts_qemesh_destroy (m);
  }

  /* enrichment of the surface itself */
  {
    GtsTerrainReport rep;
    GArray * before = crust_pairs (t.s);
    guint lost = 0, nv0 = gts_surface_vertex_number (t.s);
    GSList * l;

    CHECK (gts_terrain_enrich_surface (t.s, NULL, &rep, &err), "%s", err ? err : "?");
    printf ("  enrichment: %u inserted (%u merged, %u outside, %u duplicates, %u pruned); "
            "flat triangles %u -> %u\n", rep.ninserted, rep.nmerged, rep.noutside,
            rep.nduplicate, rep.npruned, rep.nflat_before, rep.nflat_after);
    CHECK (rep.nflat_before > 0 && rep.nflat_after < rep.nflat_before,
           "flat triangles %u -> %u", rep.nflat_before, rep.nflat_after);
    CHECK (gts_delaunay_check (t.s) == NULL, "result is not Delaunay");
    CHECK (gts_surface_vertex_number (t.s) == nv0 + rep.ninserted, "vertex count");
    for (i = 0; i < before->len; i++) {
      VPair * p = &g_array_index (before, VPair, i);
      if (!gts_vertices_are_connected (p->a, p->b)) lost++;
    }
    CHECK (lost == 0, "%u of %u contour segments no longer edges", lost, before->len);
    g_array_free (before, TRUE);

    /* no flat triangle may remain inside the summit contour */
    {
      GSList * flat = gts_terrain_flat_faces (t.s, 1e-9);
      guint inner = 0;
      for (l = flat; l; l = l->next) {
        GtsVertex * a, * b, * c;
        gts_triangle_vertices (GTS_TRIANGLE (l->data), &a, &b, &c);
        if (hypot (GTS_POINT (a)->x, GTS_POINT (a)->y) < 4.4) inner++;
      }
      CHECK (inner == 0, "%u flat triangles remain inside the summit contour", inner);
      g_slist_free (flat);
    }
  }
  g_free (err);
  tri_free (&t);
  g_array_free (pts, TRUE);
}

/* ---------------------------------------------------------------- */
/* 4. synthetic terrains: effect on the interpolated heights            */
/* ---------------------------------------------------------------- */

static void terrain_case (const char * name, Terrain f, gdouble half, gdouble step,
                          gdouble interval, gdouble lo_level, gdouble hi_level,
                          gdouble eval_w)
{
  gdouble levels[32];
  guint nlev = 0;
  GArray * pts;
  Tri plain, rich;
  GtsTerrainReport rep;
  gchar * err = NULL;
  Compare c;
  GArray * before;
  guint i, lost = 0;
  gdouble l;

  for (l = lo_level; l <= hi_level + 1e-9 && nlev < 32; l += interval)
    levels[nlev++] = l;
  pts = contour_samples (f, -half, half, step, levels, nlev);
  printf ("%s: %u contour points on %u levels\n", name, pts->len, nlev);
  plain = delaunay3 (pts->len, (P3 *) pts->data);
  rich = delaunay3 (pts->len, (P3 *) pts->data);

  before = crust_pairs (rich.s);
  CHECK (gts_terrain_enrich_surface (rich.s, NULL, &rep, &err), "%s", err ? err : "?");
  printf ("  %u triangles, %u flat (%u peak, %u pit, %u ridge, %u valley, %u unresolved)\n"
          "  inserted %u skeleton points (%u midpoint, %u branch, %u summit; %u outside, %u duplicate)\n"
          "  flat triangles %u -> %u (of which %u made only of original contour points)\n", rep.nfaces, rep.nflat_before, rep.npeak, rep.npit,
          rep.nridge, rep.nvalley, rep.nunknown,
          rep.ninserted, rep.nmidpoint, rep.nbranch, rep.nsummit, rep.noutside, rep.nduplicate,
          rep.nflat_before, rep.nflat_after, rep.nflat_data_after);
  CHECK (rep.nflat_before > 0, "terrain without flat triangles is not a test");
  CHECK (rep.nflat_data_after < rep.nflat_before, "flat triangles of the contour data not reduced");
  CHECK (gts_delaunay_check (rich.s) == NULL, "enriched triangulation is not Delaunay");
  for (i = 0; i < before->len; i++) {
    VPair * p = &g_array_index (before, VPair, i);
    if (!gts_vertices_are_connected (p->a, p->b)) lost++;
  }
  /* the flat triangles of the data that remain should be those whose circumcentre
   * is outside the triangulation, where there is nothing to insert into */
  {
    GHashTable * orig = g_hash_table_new (NULL, NULL);
    GSList * flat = gts_terrain_flat_faces (rich.s, 1e-9), * fl;
    guint ndata = 0, nout = 0;

    for (i = 0; i < rich.n; i++) g_hash_table_insert (orig, rich.v[i], rich.v[i]);
    for (fl = flat; fl; fl = fl->next) {
      GtsVertex * a, * b, * c;
      gts_triangle_vertices (GTS_TRIANGLE (fl->data), &a, &b, &c);
      if (g_hash_table_lookup (orig, a) && g_hash_table_lookup (orig, b) && g_hash_table_lookup (orig, c)) {
        GtsPoint * cc = gts_triangle_circumcircle_center (GTS_TRIANGLE (fl->data), gts_point_class ());
        ndata++;
        if (cc == NULL || gts_point_locate (cc, rich.s, NULL) == NULL) nout++;
        if (cc) gts_object_destroy (GTS_OBJECT (cc));
      }
    }
    printf ("  %u flat triangles of the data remain, %u of them with the circumcentre outside the triangulation\n",
            ndata, nout);
    CHECK (ndata == rep.nflat_data_after, "report says %u, recount gives %u", rep.nflat_data_after, ndata);
    CHECK (nout*100 >= ndata*95, "%u of %u remaining flat triangles have an interior circumcentre", ndata - nout, ndata);
    g_slist_free (flat);
    g_hash_table_destroy (orig);
  }
  printf ("  contour segments preserved: %u of %u\n", before->len - lost, before->len);
  CHECK (lost*100 <= before->len, "%u of %u contour segments lost", lost, before->len);
  g_array_free (before, TRUE);

  c = compare_tins (plain.s, rich.s, f, eval_w, 20000, 7);
  printf ("  height error against the true terrain, %u random points:\n"
          "    whole area          RMSE %.3f -> %.3f   max %.3f -> %.3f\n"
          "    in flat triangles   RMSE %.3f -> %.3f   (%u points)\n",
          c.n, c.rmse_plain, c.rmse_rich, c.max_plain, c.max_rich,
          c.rmse_flat_plain, c.rmse_flat_rich, c.nflat);
  CHECK (c.n > 10000, "too few evaluation points");
  CHECK (c.rmse_rich < c.rmse_plain, "enrichment did not reduce the RMSE");
  CHECK (c.nflat > 0 && c.rmse_flat_rich < c.rmse_flat_plain,
         "enrichment did not reduce the error in flat triangles");

  /* accuracy of the estimates themselves, by kind */
  {
    GtsQEMesh * m = gts_qemesh_new_from_surface (plain.s, &err);
    GtsTerrainSkeleton * sk = m ? gts_terrain_skeleton_new (m, NULL, &err) : NULL;
    gdouble sum[4] = {0, 0, 0, 0}, base[4] = {0, 0, 0, 0}, bias[4] = {0, 0, 0, 0};
    guint cnt[4] = {0, 0, 0, 0};

    CHECK (sk != NULL, "%s", err ? err : "?");
    for (i = 0; sk && i < sk->points->len; i++) {
      GtsTerrainPoint * q = sk->points->pdata[i];

      if (q && fabs (q->x) < eval_w && fabs (q->y) < eval_w && q->kind != GTS_TERRAIN_Z_UNKNOWN) {
        gdouble truth = f (q->x, q->y);
        cnt[q->kind]++;
        sum[q->kind] += fabs (q->z - truth);
        bias[q->kind] += q->z - truth;
        base[q->kind] += fabs (q->contour_z - truth);
      }
    }
    if (sk) {
      printf ("  mean |estimated z - true z| at skeleton points (flat TIN would give the contour level):\n");
      printf ("    midpoint %6u points  %.3f\n", cnt[1], cnt[1] ? sum[1]/cnt[1] : 0.);
      printf ("    branch   %6u points  %.3f   (contour level: %.3f; mean signed error %+.3f)\n", cnt[2],
              cnt[2] ? sum[2]/cnt[2] : 0., cnt[2] ? base[2]/cnt[2] : 0., cnt[2] ? bias[2]/cnt[2] : 0.);
      printf ("    summit   %6u points  %.3f   (contour level: %.3f; mean signed error %+.3f)\n", cnt[3],
              cnt[3] ? sum[3]/cnt[3] : 0., cnt[3] ? base[3]/cnt[3] : 0., cnt[3] ? bias[3]/cnt[3] : 0.);
      /* the labels against the true terrain: a ridge or peak rises above its
       * contour, a valley or pit falls below it */
      {
        guint agree[5] = {0, 0, 0, 0, 0}, total[5] = {0, 0, 0, 0, 0};
        const char * names[5] = { "", "ridge", "valley", "peak", "pit" };
        guint nbranch_checked = 0, nbranch_bad = 0, clamp_violations = 0, clamp_violations_on = 0, f2;

        for (i = 0; i < sk->points->len; i++) {
          GtsTerrainPoint * q = sk->points->pdata[i];
          gdouble dz;

          if (!q) continue;
          /* the formula of the paper, recomputed, and the clamp bounds, everywhere */
          if (q->kind == GTS_TERRAIN_Z_BRANCH) {
            GtsTerrainPoint * r = q->reference;
            gdouble z = q->contour_z + (r->z - q->contour_z)*q->radius/r->radius;
            gdouble other = 2*r->z - q->contour_z;
            gdouble lo = MIN (q->contour_z, other), hi = MAX (q->contour_z, other);

            z = CLAMP (z, lo, hi);
            nbranch_checked++;
            if (r->kind != GTS_TERRAIN_Z_MIDPOINT || fabs (z - q->z) > 1e-9) nbranch_bad++;
            if (q->z < lo - 1e-9 || q->z > hi + 1e-9) clamp_violations_on++;
          }
          if (fabs (q->x) >= eval_w || fabs (q->y) >= eval_w) continue;
          if (q->feature != GTS_TERRAIN_FEATURE_NONE) {
            dz = f (q->x, q->y) - q->contour_z;
            total[q->feature]++;
            if ((q->feature == GTS_TERRAIN_RIDGE || q->feature == GTS_TERRAIN_PEAK) ? dz > 0 : dz < 0)
              agree[q->feature]++;
          }
        }
        printf ("    labels agreeing with the true terrain:");
        for (f2 = 1; f2 < 5; f2++)
          printf (" %s %u/%u", names[f2], agree[f2], total[f2]);
        printf ("\n");
        for (f2 = 1; f2 < 5; f2++)
          CHECK (total[f2] == 0 || agree[f2]*100 >= total[f2]*75,
                 "%s: only %u of %u labels agree with the terrain", names[f2], agree[f2], total[f2]);
        CHECK (nbranch_checked == 0 || nbranch_bad == 0,
               "%u of %u branch elevations differ from the formula of the paper", nbranch_bad, nbranch_checked);
        CHECK (clamp_violations_on == 0, "%u branch estimates overshoot the next contour despite the clamp",
               clamp_violations_on);

        /* without the clamp some estimates overshoot the neighbouring contour */
        {
          GtsTerrainParams free_params;
          GtsTerrainSkeleton * sk2;

          gts_terrain_params_init (&free_params);
          free_params.clamp = FALSE;
          sk2 = gts_terrain_skeleton_new (m, &free_params, &err);
          for (i = 0; sk2 && i < sk2->points->len; i++) {
            GtsTerrainPoint * q = sk2->points->pdata[i];
            if (q && q->kind == GTS_TERRAIN_Z_BRANCH) {
              gdouble other = 2*q->reference->z - q->contour_z;
              if (q->z < MIN (q->contour_z, other) - 1e-9 || q->z > MAX (q->contour_z, other) + 1e-9)
                clamp_violations++;
            }
          }
          printf ("    branch estimates beyond the next contour: %u of %u without the clamp, %u with it\n",
                  clamp_violations, sk2 ? sk2->nbranch : 0, clamp_violations_on);
          clamp_overshoots_seen += clamp_violations;
          gts_terrain_skeleton_destroy (sk2);
        }

        /* the summit clamp: a summit estimate may only move towards its contour */
        {
          GtsTerrainParams p_on, p_off;
          GtsTerrainSkeleton * son, * soff;
          guint nmoved = 0, nwrong = 0, nsum = 0;

          gts_terrain_params_init (&p_on);
          p_on.clamp_summit = TRUE;
          p_off = p_on;
          p_off.clamp_summit = FALSE;
          son = gts_terrain_skeleton_new (m, &p_on, &err);
          soff = gts_terrain_skeleton_new (m, &p_off, &err);
          for (i = 0; son && soff && i < son->points->len; i++) {
            GtsTerrainPoint * a = son->points->pdata[i], * b = soff->points->pdata[i];

            if (!a || a->kind != GTS_TERRAIN_Z_SUMMIT) continue;
            nsum++;
            if (fabs (a->z - a->contour_z) > fabs (b->z - b->contour_z) + 1e-9) nwrong++;
            if (fabs (a->z - b->z) > 1e-9) nmoved++;
          }
          printf ("    summit clamp changes %u of %u summit estimates\n", nmoved, nsum);
          CHECK (nwrong == 0, "%u clamped summit estimates are farther from their contour than unclamped", nwrong);
          summit_clamp_moves += nmoved;
          gts_terrain_skeleton_destroy (son);
          gts_terrain_skeleton_destroy (soff);
        }
      }
      CHECK (cnt[2] == 0 || sum[2]/cnt[2] < base[2]/cnt[2],
             "branch estimates are no better than the contour level");
      CHECK (cnt[3] == 0 || sum[3]/cnt[3] < base[3]/cnt[3],
             "summit estimates are no better than the contour level");
      gts_terrain_skeleton_destroy (sk);
    }
    gts_qemesh_destroy (m);
  }
  g_free (err);
  tri_free (&plain);
  tri_free (&rich);
  g_array_free (pts, TRUE);
}

/* ---------------------------------------------------------------- */
/* 5. boundary residuals                                                */
/* ---------------------------------------------------------------- */

static void test_residuals (void)
{
  const guint n1 = 40, n2 = 70;
  const gdouble r1 = 5., r2 = 9.;
  P3 p[110];
  Tri t;
  GtsQEMesh * m;
  GtsTerrainSkeleton * sk;
  gchar * err = NULL;
  GHashTable * idx = g_hash_table_new (NULL, NULL);
  guint i, k, bad = 0, checked = 0, infinite = 0;
  gdouble chord1 = 2*r1*sin (M_PI/n1), chord2 = 2*r2*sin (M_PI/n2);
  for (i = 0; i < n1; i++) { p[i].x = r1*cos (2*M_PI*i/n1); p[i].y = r1*sin (2*M_PI*i/n1); p[i].z = 10.; }
  for (i = 0; i < n2; i++) { p[n1+i].x = r2*cos (2*M_PI*i/n2); p[n1+i].y = r2*sin (2*M_PI*i/n2); p[n1+i].z = 20.; }
  t = delaunay3 (n1 + n2, p);
  for (i = 0; i < n1 + n2; i++) g_hash_table_insert (idx, t.v[i], GUINT_TO_POINTER (i + 1));

  printf ("boundary residuals: two circles (%u and %u samples)\n", n1, n2);
  m = gts_qemesh_new_from_surface (t.s, &err);
  CHECK (m != NULL, "%s", err ? err : "?");
  if (!m) { g_free (err); g_hash_table_destroy (idx); tri_free (&t); return; }
  {
    GtsTerrainParams nomerge;
    gts_terrain_params_init (&nomerge);
    nomerge.merge_tolerance = 0.;
    sk = gts_terrain_skeleton_new (m, &nomerge, &err);
  }
  CHECK (sk != NULL, "%s", err ? err : "?");
  if (sk) {
    gdouble * want = g_new0 (gdouble, m->faces->len);

    /* oracle: arc length along the shorter way round, from the sample indices */
    for (k = 0; k < m->quads->len; k++) {
      GtsQuadEdge * q = m->quads->pdata[k];
      GtsQFace * l = gts_qedge_left (&q->e[0]), * r = gts_qedge_right (&q->e[0]);
      guint a, b;
      gdouble res;

      if (!(q->flags & GTS_QUADEDGE_SKELETON)) continue;
      a = GPOINTER_TO_UINT (g_hash_table_lookup (idx, gts_qedge_org (&q->e[0]))) - 1;
      b = GPOINTER_TO_UINT (g_hash_table_lookup (idx, gts_qedge_dest (&q->e[0]))) - 1;
      if ((a < n1) != (b < n1)) res = G_MAXDOUBLE;
      else {
        guint nn = a < n1 ? n1 : n2, d = a > b ? a - b : b - a;
        res = MIN (d, nn - d) * (a < n1 ? chord1 : chord2);
      }
      if (!(l->flags & GTS_QFACE_HOLE)) want[l->index] = MAX (want[l->index], res);
      if (!(r->flags & GTS_QFACE_HOLE)) want[r->index] = MAX (want[r->index], res);
    }
    for (i = 0; i < m->faces->len; i++) {
      GtsTerrainPoint * q = sk->points->pdata[i];
      if (!q) continue;
      checked++;
      if (want[i] == G_MAXDOUBLE) infinite++;
      if (q->residual != want[i] && fabs (q->residual - want[i]) > 1e-9*MAX (1., want[i])) bad++;
    }
    printf ("  %u triangles checked, %u with an edge between the two circles (infinite residual)\n",
            checked, infinite);
    CHECK (bad == 0, "%u residuals differ from the closed-form arc length", bad);
    CHECK (infinite > 0, "no edge between the circles");

    /* the residual threshold removes exactly the points at or below it */
    {
      GtsTerrainParams params;
      GtsTerrainSkeleton * s2;
      GSList * all = gts_terrain_skeleton_vertices (sk, gts_vertex_class ()), * some;
      guint expect = 0;
      gdouble thr = 4.5*chord1;

      for (i = 0; i < m->faces->len; i++) {
        GtsTerrainPoint * q = sk->points->pdata[i];
        if (q && q->kind != GTS_TERRAIN_Z_UNKNOWN && q->residual > thr) expect++;
      }
      gts_terrain_params_init (&params);
      params.min_residual = thr;
      params.merge_tolerance = 0.;
      s2 = gts_terrain_skeleton_new (m, &params, &err);
      some = gts_terrain_skeleton_vertices (s2, gts_vertex_class ());
      printf ("  residual threshold %.3f keeps %u of %u skeleton points\n", thr,
              g_slist_length (some), g_slist_length (all));
      CHECK (g_slist_length (some) == expect && expect > 0 && expect < g_slist_length (all),
             "threshold keeps %u points, expected %u of %u", g_slist_length (some),
             expect, g_slist_length (all));
      g_slist_foreach (all, destroy_object, NULL); g_slist_free (all);
      g_slist_foreach (some, destroy_object, NULL); g_slist_free (some);
      gts_terrain_skeleton_destroy (s2);
    }
    g_free (want);
    gts_terrain_skeleton_destroy (sk);
  }
  gts_qemesh_destroy (m);
  g_hash_table_destroy (idx);
  g_free (err);
  tri_free (&t);
}

/* ---------------------------------------------------------------- */
/* 6. options and invalid input                                         */
/* ---------------------------------------------------------------- */

typedef struct { GtsSurface * s; GSList * list; } InteriorData;

/* edges with a triangle on both sides */
static gint collect_interior (gpointer item, gpointer data)
{
  InteriorData * d = data;

  if (gts_edge_face_number (item, d->s) == 2)
    d->list = g_slist_prepend (d->list, item);
  return 0;
}

/* The summit clamp rests on the contour set being complete: it must help
 * on a complete set and be the wrong choice (hence switchable) on one with
 * levels missing. */
static void test_summit_clamp (void)
{
  struct { const char * name; gdouble lo, hi; gboolean clamp_wins; } c[] = {
    { "complete contour set (10..90)", 10., 90., TRUE },
    { "incomplete contour set (28..76: summits and pits deeper than an interval)", 28., 76., FALSE },
  };
  guint k;

  printf ("summit clamp against the completeness of the contour set\n");
  for (k = 0; k < 2; k++) {
    gdouble levels[32], l;
    guint nlev = 0;
    GArray * pts;
    Tri plain, on, off;
    GtsTerrainParams p;
    gchar * err = NULL;
    Compare con, coff;

    for (l = c[k].lo; l <= c[k].hi + 1e-9; l += 8.) levels[nlev++] = l;
    pts = contour_samples (rolling, -60., 60., 0.5, levels, nlev);
    plain = delaunay3 (pts->len, (P3 *) pts->data);
    on = delaunay3 (pts->len, (P3 *) pts->data);
    off = delaunay3 (pts->len, (P3 *) pts->data);
    gts_terrain_params_init (&p);
    CHECK (gts_terrain_enrich_surface (on.s, &p, NULL, &err), "%s", err ? err : "?");
    p.clamp_summit = FALSE;
    CHECK (gts_terrain_enrich_surface (off.s, &p, NULL, &err), "%s", err ? err : "?");
    con = compare_tins (plain.s, on.s, rolling, 45., 20000, 7);
    coff = compare_tins (plain.s, off.s, rolling, 45., 20000, 7);
    printf ("  %s\n    plain RMSE %.3f max %.2f | clamp on: %.3f max %.2f | clamp off: %.3f max %.2f\n",
            c[k].name, con.rmse_plain, con.max_plain, con.rmse_rich, con.max_rich,
            coff.rmse_rich, coff.max_rich);
    if (c[k].clamp_wins) {
      CHECK (con.rmse_rich < coff.rmse_rich, "the clamp should win on a complete contour set");
      CHECK (con.max_rich < con.max_plain, "the clamped result must not have a larger worst error than the plain TIN");
    }
    else
      CHECK (coff.rmse_rich < con.rmse_rich, "switching the clamp off should win when contours are missing");
    g_free (err);
    tri_free (&plain); tri_free (&on); tri_free (&off);
    g_array_free (pts, TRUE);
  }
}

static void test_options_and_errors (void)
{
  gdouble levels[] = { 20, 30, 40, 50, 60, 70, 80 };
  GArray * pts = contour_samples (hill, -60, 60, 0.6, levels, 7);
  Tri a = delaunay3 (pts->len, (P3 *) pts->data), b = delaunay3 (pts->len, (P3 *) pts->data);
  GtsTerrainReport ra, rb;
  GtsTerrainParams params;
  gchar * err = NULL;

  printf ("options and invalid input\n");
  CHECK (gts_terrain_enrich_surface (a.s, NULL, &ra, &err), "%s", err ? err : "?");
  gts_terrain_params_init (&params);
  params.flat_only = TRUE;
  CHECK (gts_terrain_enrich_surface (b.s, &params, &rb, &err), "%s", err ? err : "?");
  printf ("  all points: %u inserted, data flats %u -> %u;  flat only: %u inserted, data flats %u -> %u (%u pruned)\n",
          ra.ninserted, ra.nflat_before, ra.nflat_data_after, rb.ninserted, rb.nflat_before,
          rb.nflat_data_after, rb.npruned);
  CHECK (rb.ninserted < ra.ninserted && rb.npruned > 0, "flat_only should insert fewer points");
  CHECK (rb.nflat_data_after < rb.nflat_before, "flat_only does not reduce the flat triangles of the data");
  tri_free (&a); tri_free (&b); g_array_free (pts, TRUE);

  /* clockwise triangles cannot be refined by incremental insertion */
  {
    GtsSurface * s = gts_surface_new (gts_surface_class (), gts_face_class (),
                                      gts_edge_class (), gts_vertex_class ());
    GtsVertex * v1 = gts_vertex_new (gts_vertex_class (), 0, 0, 1);
    GtsVertex * v2 = gts_vertex_new (gts_vertex_class (), 0, 1, 1);
    GtsVertex * v3 = gts_vertex_new (gts_vertex_class (), 1, 0, 1);   /* clockwise */
    GtsEdge * e1 = gts_edge_new (gts_edge_class (), v1, v2);
    GtsEdge * e2 = gts_edge_new (gts_edge_class (), v2, v3);
    GtsEdge * e3 = gts_edge_new (gts_edge_class (), v3, v1);

    gts_surface_add_face (s, gts_face_new (gts_face_class (), e1, e2, e3));
    CHECK (!gts_terrain_enrich_surface (s, NULL, NULL, &err) && err && strstr (err, "counter-clockwise"),
           "clockwise surface must be refused");
    printf ("  clockwise surface refused: %s\n", err ? err : "(accepted!)");
    CHECK (gts_surface_face_number (s) == 1, "refused surface was modified");
    g_free (err); err = NULL;
    gts_object_destroy (GTS_OBJECT (s));
  }

  /* a triangulation that is not Delaunay is refused, and left alone: flip
   * the diagonal of a convex quadrilateral that is not cyclic */
  {
    P3 p[] = { {0,0,0}, {10,0,0}, {9,4,1}, {1,7,1} };
    Tri t = delaunay3 (4, p);
    InteriorData id;
    GSList * interior;
    guint faces_before;

    id.s = t.s;
    id.list = NULL;
    gts_surface_foreach_edge (t.s, collect_interior, &id);
    interior = id.list;
    CHECK (g_slist_length (interior) == 1, "a quadrilateral has one interior edge");
    if (g_slist_length (interior) == 1) {
      CHECK (gts_delaunay_check (t.s) == NULL, "starting triangulation must be Delaunay");
      gts_edge_swap (interior->data, t.s);
      CHECK (gts_delaunay_check (t.s) != NULL, "the flipped diagonal must violate Delaunay");
      faces_before = gts_surface_face_number (t.s);
      CHECK (!gts_terrain_enrich_surface (t.s, NULL, NULL, &err) && err && strstr (err, "Delaunay"),
             "non-Delaunay surface must be refused");
      printf ("  non-Delaunay surface refused: %s\n", err ? err : "(accepted!)");
      CHECK (gts_surface_face_number (t.s) == faces_before, "refused surface was modified");
    }
    g_slist_free (interior);
    g_free (err);
    tri_free (&t);
  }
}

/* ---------------------------------------------------------------- */
/* reproducibility                                                   */
/* ---------------------------------------------------------------- */

static gint collect_obj_ptr (gpointer o, gpointer data)
{
  g_ptr_array_add ((GPtrArray *) data, o);
  return 0;
}

static gint cmp_str (gconstpointer a, gconstpointer b)
{
  return strcmp (*(char * const *) a, *(char * const *) b);
}

/* MD5 of the surface as a set of triangles given by coordinates, with
 * nothing that depends on how the objects are stored or numbered. */
static gchar * surface_digest (GtsSurface * s)
{
  GPtrArray * faces = g_ptr_array_new (), * lines = g_ptr_array_new ();
  GChecksum * sum = g_checksum_new (G_CHECKSUM_MD5);
  gchar * out;
  guint i, j;

  gts_surface_foreach_face (s, collect_obj_ptr, faces);
  for (i = 0; i < faces->len; i++) {
    GtsVertex * v[3];
    gchar * a[3];
    guint r = 0;

    gts_triangle_vertices (GTS_TRIANGLE (faces->pdata[i]), &v[0], &v[1], &v[2]);
    for (j = 0; j < 3; j++)
      a[j] = g_strdup_printf ("%.17g %.17g %.17g", GTS_POINT (v[j])->x,
                              GTS_POINT (v[j])->y, GTS_POINT (v[j])->z);
    for (j = 1; j < 3; j++)
      if (strcmp (a[j], a[r]) < 0) r = j;
    g_ptr_array_add (lines, g_strdup_printf ("%s|%s|%s", a[r], a[(r + 1) % 3],
                                             a[(r + 2) % 3]));
    for (j = 0; j < 3; j++) g_free (a[j]);
  }
  g_ptr_array_sort (lines, cmp_str);
  for (i = 0; i < lines->len; i++) {
    g_checksum_update (sum, lines->pdata[i], -1);
    g_checksum_update (sum, (const guchar *) "\n", 1);
    g_free (lines->pdata[i]);
  }
  out = g_strdup (g_checksum_get_string (sum));
  g_checksum_free (sum);
  g_ptr_array_free (lines, TRUE);
  g_ptr_array_free (faces, TRUE);
  return out;
}

/* The refinement must give exactly the same triangulation however the
 * objects of the surface happen to be laid out in memory (face numbering,
 * adjacency lists and hash tables follow the addresses otherwise). The same
 * input is built and refined several times with the heap disturbed in
 * between, on a terrain with ridges, valleys, peaks, pits and cocircular
 * samples. */
static void test_reproducible (void)
{
  const gdouble levels[] = { 20., 28., 36., 44., 52., 60., 68., 76. };
  GArray * pts = contour_samples (rolling, -40., 40., 0.8, levels, 8);
  GPtrArray * junk = g_ptr_array_new ();
  gchar * first = NULL;
  guint run, ndiff = 0;

  printf ("reproducibility: %u contour points\n", pts->len);
  for (run = 0; run < 6; run++) {
    Tri t;
    GtsTerrainReport rep;
    gchar * err = NULL, * d;
    guint k;

    for (k = 0; k < 40*(run + 1); k++)       /* move the heap around */
      g_ptr_array_add (junk, g_malloc (16 + 8*((k*7 + run*13) % 37)));
    t = delaunay3 (pts->len, (P3 *) pts->data);
    for (k = 0; k < 25*run; k++)
      g_free (g_ptr_array_index (junk, k*3 % junk->len));
    CHECK (gts_terrain_enrich_surface (t.s, NULL, &rep, &err), "%s", err ? err : "?");
    d = surface_digest (t.s);
    if (first == NULL)
      first = d;
    else {
      if (strcmp (first, d) != 0)
        ndiff++;
      g_free (d);
    }
    tri_free (&t);
    /* the freed blocks above were released once: do not free them again */
    for (k = 0; k < 25*run; k++)
      g_ptr_array_index (junk, k*3 % junk->len) = NULL;
    (void) rep;
  }
  CHECK (ndiff == 0, "%u of 5 repeated refinements differ from the first", ndiff);
  g_free (first);
  g_ptr_array_free (junk, TRUE);
  g_array_free (pts, TRUE);
}

int main (void)
{
  test_flat_helpers ();
  test_midpoint ();
  test_cone (TRUE, 95., TRUE);
  test_cone (FALSE, 5., TRUE);
  test_cone (TRUE, 100., FALSE);
  test_residuals ();
  printf ("synthetic terrains (analytic ground truth)\n");
  terrain_case ("hill (two peaks and a saddle)", hill, 60., 0.5, 10., 10., 80., 45.);
  terrain_case ("rolling terrain (peaks, pits, ridges, valleys)", rolling, 60., 0.5, 8., 10., 90., 45.);
  test_reproducible ();
  test_summit_clamp ();
  CHECK (summit_clamp_moves > 0, "the summit clamp changed nothing: its test would be vacuous");
  CHECK (clamp_overshoots_seen > 0, "no terrain exercised the clamp: the clamp test would be vacuous");
  test_options_and_errors ();
  printf ("\n%d checks, %d failed\n", nchecks, nfail);
  return nfail != 0;
}
