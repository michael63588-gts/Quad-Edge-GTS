/* GTS - Library for the manipulation of triangulated surfaces
 * One-step crust and skeleton extraction.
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

/*
 * Crust and skeleton of a planar Delaunay triangulation, after
 *
 *   C. Gold and J. Snoeyink, "A One-Step Crust and Skeleton Extraction
 *   Algorithm", Algorithmica 30:144-163, 2001.
 *
 * The crust of Amenta, Bern and Eppstein joins neighbouring samples of
 * a sampled curve. Their algorithm triangulates the samples together
 * with the Voronoi vertices a second time. Gold and Snoeyink observed
 * that one local test on the first triangulation is enough: a Delaunay
 * edge (q,r) whose adjacent triangles have circumcentres a and b (the
 * endpoints of its dual Voronoi edge) is a crust edge iff some circle
 * through q and r contains neither a nor b. Every other Delaunay edge
 * is assigned to the skeleton ("anti-crust") through its dual Voronoi
 * edge, so that all quad-edges end up either crust or skeleton.
 *
 * The test
 * --------
 * With (p,q,r) and (r,q,s) the two triangles on (q,r), v the vector
 * (r-q) rotated by 90 degrees clockwise, and "." the dot product, the
 * paper shows that (q,r) is a crust edge iff
 *
 *    (s-q).(s-r) * (p-q).(p-r)  >=  -((s-r).v) * ((p-q).v)
 *
 * a polynomial of degree 4 in the coordinates of the samples, so it can
 * be evaluated exactly. gts_crust_test() returns the difference of the
 * two sides, with an exact sign. Geometrically, if t_p and t_s are the
 * signed distances of the two circumcentres from the midpoint of (q,r)
 * along its bisector and h = |qr|/2, the inequality reads t_p t_s <= -h^2.
 *
 * Edges with one triangle only (the hull, or the border of a hole)
 * are outside the scope of the paper; see GtsCrustBoundaryRule.
 */

#include <math.h>
#include <string.h>
#include "qegts.h"
#include "rounding.h"

/* ------------------------------------------------------------------ */
/* Exact arithmetic on floating-point expansions (Shewchuk, "Adaptive   */
/* precision floating-point arithmetic and fast robust geometric        */
/* predicates", 1997). Only used when the floating-point filter cannot  */
/* certify the sign, i.e. for (nearly) degenerate configurations such   */
/* as cocircular samples. Assumes IEEE double arithmetic without        */
/* extended precision (guaranteed by FPU_ROUND_DOUBLE on x87) and no    */
/* overflow or underflow, like the predicates of GTS itself: the        */
/* evaluation multiplies four coordinate differences, so non-zero       */
/* differences should lie between about 1e-60 and 1e60.                 */
/* ------------------------------------------------------------------ */

#define SPLITTER 134217729.0   /* 2^27 + 1 */

static void two_sum (gdouble a, gdouble b, gdouble * x, gdouble * y)
{
  gdouble s = a + b;
  gdouble bv = s - a;
  gdouble av = s - bv;

  *y = (a - av) + (b - bv);
  *x = s;
}

static void two_product (gdouble a, gdouble b, gdouble * x, gdouble * y)
{
  gdouble p = a * b;
#ifdef FP_FAST_FMA
  *y = fma (a, b, -p);
#else
  gdouble c, abig, ahi, alo, bhi, blo, err1, err2, err3;

  c = SPLITTER * a; abig = c - a; ahi = c - abig; alo = a - ahi;
  c = SPLITTER * b; abig = c - b; bhi = c - abig; blo = b - bhi;
  err1 = p - ahi * bhi;
  err2 = err1 - alo * bhi;
  err3 = err2 - ahi * blo;
  *y = alo * blo - err3;
#endif
  *x = p;
}

/* An expansion is a sum of n non-overlapping, zero-free doubles in
 * increasing order of magnitude; n = 0 stands for zero. Their storage
 * belongs to an Arena that is released as a whole. */
typedef struct { gdouble * c; guint n; } Expansion;
typedef struct { GPtrArray * blocks; } Arena;

static gdouble * arena_alloc (Arena * a, guint n)
{
  gdouble * c = g_new (gdouble, n + 1);
  g_ptr_array_add (a->blocks, c);
  return c;
}

/* h = e + b; returns the length of h (at most n + 1) */
static guint grow (guint n, const gdouble * e, gdouble b, gdouble * h)
{
  gdouble q = b, qn, hh;
  guint i, k = 0;

  for (i = 0; i < n; i++) {
    two_sum (q, e[i], &qn, &hh);
    q = qn;
    if (hh != 0.)
      h[k++] = hh;
  }
  if (q != 0.)
    h[k++] = q;
  return k;
}

static Expansion exp_diff (Arena * a, gdouble x, gdouble y)
{
  Expansion r;
  gdouble s = x - y, bv = s - x, av = s - bv;
  gdouble err = (x - av) + (-y - bv);

  r.c = arena_alloc (a, 2);
  r.n = 0;
  if (err != 0.) r.c[r.n++] = err;
  if (s != 0.) r.c[r.n++] = s;
  return r;
}

static Expansion exp_neg (Arena * a, Expansion e)
{
  Expansion r;
  guint i;

  r.c = arena_alloc (a, e.n);
  r.n = e.n;
  for (i = 0; i < e.n; i++)
    r.c[i] = -e.c[i];
  return r;
}

static Expansion exp_add (Arena * a, Expansion x, Expansion y)
{
  Expansion r;
  guint cap = x.n + y.n + 1, n = x.n, i, k;
  gdouble * cur = g_new (gdouble, cap);
  gdouble * nxt = g_new (gdouble, cap), * tmp;

  memcpy (cur, x.c, x.n * sizeof (gdouble));
  for (i = 0; i < y.n; i++) {
    k = grow (n, cur, y.c[i], nxt);
    tmp = cur; cur = nxt; nxt = tmp;
    n = k;
  }
  r.c = arena_alloc (a, n);
  memcpy (r.c, cur, n * sizeof (gdouble));
  r.n = n;
  g_free (cur);
  g_free (nxt);
  return r;
}

static Expansion exp_scale (Arena * a, Expansion e, gdouble b)
{
  Expansion r;
  gdouble * acc = g_new (gdouble, 2 * e.n + 2);
  gdouble * t = g_new (gdouble, 2 * e.n + 2), * u;
  guint n = 0, i, k;

  for (i = 0; i < e.n; i++) {
    gdouble x, y;

    two_product (e.c[i], b, &x, &y);
    k = grow (n, acc, y, t); u = acc; acc = t; t = u; n = k;
    k = grow (n, acc, x, t); u = acc; acc = t; t = u; n = k;
  }
  r.c = arena_alloc (a, n);
  memcpy (r.c, acc, n * sizeof (gdouble));
  r.n = n;
  g_free (acc);
  g_free (t);
  return r;
}

static Expansion exp_mul (Arena * a, Expansion x, Expansion y)
{
  Expansion r;
  guint j;

  r.c = arena_alloc (a, 0);
  r.n = 0;
  for (j = 0; j < y.n; j++)
    r = exp_add (a, r, exp_scale (a, x, y.c[j]));
  return r;
}

/* sign-exact estimate: the component of largest magnitude */
static gdouble exp_estimate (Expansion e)
{
  return e.n ? e.c[e.n - 1] : 0.;
}

/* ------------------------------------------------------------------ */
/* The two tests                                                       */
/* ------------------------------------------------------------------ */

/* error bound: 10 u (permanent) with u = 2^-53 for the double
 * evaluation below; 1e-14 leaves a factor of 9 of slack */
#define CRUST_ERRBOUND 1.0e-14

static gdouble crust_test_exact (GtsPoint * q, GtsPoint * r,
				 GtsPoint * p, GtsPoint * s)
{
  Arena a;
  Expansion sqx, sqy, srx, sry, pqx, pqy, prx, pry, rqx, rqy, vx, vy;
  Expansion ks, kp, ea, eb, val;
  gdouble result;
  guint i;

  a.blocks = g_ptr_array_new ();
  sqx = exp_diff (&a, s->x, q->x); sqy = exp_diff (&a, s->y, q->y);
  srx = exp_diff (&a, s->x, r->x); sry = exp_diff (&a, s->y, r->y);
  pqx = exp_diff (&a, p->x, q->x); pqy = exp_diff (&a, p->y, q->y);
  prx = exp_diff (&a, p->x, r->x); pry = exp_diff (&a, p->y, r->y);
  rqx = exp_diff (&a, r->x, q->x); rqy = exp_diff (&a, r->y, q->y);
  vx = rqy;                       /* v = (r-q) rotated 90 degrees clockwise */
  vy = exp_neg (&a, rqx);

  ks = exp_add (&a, exp_mul (&a, sqx, srx), exp_mul (&a, sqy, sry));
  kp = exp_add (&a, exp_mul (&a, pqx, prx), exp_mul (&a, pqy, pry));
  ea = exp_add (&a, exp_mul (&a, srx, vx), exp_mul (&a, sry, vy));
  eb = exp_add (&a, exp_mul (&a, pqx, vx), exp_mul (&a, pqy, vy));
  val = exp_add (&a, exp_mul (&a, ks, kp), exp_mul (&a, ea, eb));
  result = exp_estimate (val);

  for (i = 0; i < a.blocks->len; i++)
    g_free (a.blocks->pdata[i]);
  g_ptr_array_free (a.blocks, TRUE);
  return result;
}

/**
 * gts_crust_test:
 * @q: a #GtsPoint.
 * @r: a #GtsPoint.
 * @p: a #GtsPoint, apex of a triangle (p,q,r) of a Delaunay triangulation.
 * @s: a #GtsPoint, apex of the triangle on the other side of (q,r).
 *
 * The local crust test of Gold and Snoeyink for the Delaunay edge (@q,@r)
 * whose adjacent triangles have apexes @p and @s (on opposite sides of the
 * edge, in either order). Only the x and y coordinates are used.
 *
 * Returns: a value whose sign is exact: positive or zero if (@q,@r) belongs
 * to the crust, that is if some circle through @q and @r contains neither
 * of the circumcentres of the two triangles; negative if it belongs to the
 * skeleton. The magnitude has no meaning, and the result is only
 * meaningful if the two triangles satisfy the Delaunay condition.
 */
gdouble gts_crust_test (GtsPoint * q, GtsPoint * r, GtsPoint * p, GtsPoint * s)
{
  gdouble sqx, sqy, srx, sry, pqx, pqy, prx, pry, vx, vy;
  gdouble ks, kp, ea, eb, val, perm, result;

  g_return_val_if_fail (q != NULL && r != NULL && p != NULL && s != NULL, 0.);

  FPU_ROUND_DOUBLE;
  sqx = s->x - q->x; sqy = s->y - q->y;
  srx = s->x - r->x; sry = s->y - r->y;
  pqx = p->x - q->x; pqy = p->y - q->y;
  prx = p->x - r->x; pry = p->y - r->y;
  vx = r->y - q->y;  vy = -(r->x - q->x);

  ks = sqx*srx + sqy*sry;
  kp = pqx*prx + pqy*pry;
  ea = srx*vx + sry*vy;
  eb = pqx*vx + pqy*vy;
  val = ks*kp + ea*eb;
  perm = (fabs (sqx*srx) + fabs (sqy*sry)) * (fabs (pqx*prx) + fabs (pqy*pry))
       + (fabs (srx*vx) + fabs (sry*vy)) * (fabs (pqx*vx) + fabs (pqy*vy));

  if (fabs (val) > CRUST_ERRBOUND * perm)
    result = val;
  else
    result = crust_test_exact (q, r, p, s);
  FPU_RESTORE;
  return result;
}

/**
 * gts_crust_test_boundary:
 * @q: a #GtsPoint.
 * @r: a #GtsPoint.
 * @p: a #GtsPoint, apex of the only triangle (p,q,r) adjacent to (q,r).
 *
 * Test for an edge with a single adjacent triangle, the limit of
 * gts_crust_test() when the circumcentre of the missing triangle goes to
 * infinity away from the triangle. Equivalent to asking whether the
 * angle at @p is acute. Only x and y are used.
 *
 * Returns: a value of exact sign: positive if (@q,@r) is a crust edge,
 * zero or negative otherwise (a right or obtuse angle at @p).
 */
gdouble gts_crust_test_boundary (GtsPoint * q, GtsPoint * r, GtsPoint * p)
{
  gdouble pqx, pqy, prx, pry, val, perm, result;

  g_return_val_if_fail (q != NULL && r != NULL && p != NULL, 0.);

  FPU_ROUND_DOUBLE;
  pqx = p->x - q->x; pqy = p->y - q->y;
  prx = p->x - r->x; pry = p->y - r->y;
  val = pqx*prx + pqy*pry;
  perm = fabs (pqx*prx) + fabs (pqy*pry);
  if (fabs (val) > CRUST_ERRBOUND * perm)
    result = val;
  else {
    Arena a;
    Expansion x1, y1, x2, y2, e;
    guint i;

    a.blocks = g_ptr_array_new ();
    x1 = exp_diff (&a, p->x, q->x); y1 = exp_diff (&a, p->y, q->y);
    x2 = exp_diff (&a, p->x, r->x); y2 = exp_diff (&a, p->y, r->y);
    e = exp_add (&a, exp_mul (&a, x1, x2), exp_mul (&a, y1, y2));
    result = exp_estimate (e);
    for (i = 0; i < a.blocks->len; i++)
      g_free (a.blocks->pdata[i]);
    g_ptr_array_free (a.blocks, TRUE);
  }
  FPU_RESTORE;
  return result;
}

/* ------------------------------------------------------------------ */
/* Classification of a quad-edge mesh                                  */
/* ------------------------------------------------------------------ */

#define IS_HOLE(f) ((f)->flags & GTS_QFACE_HOLE)

static gboolean is_triangle (GtsQEdge * e)
{
  GtsQEdge * l1 = gts_qedge_lnext (e), * l2 = gts_qedge_lnext (l1);

  return l1 != e && l2 != e && gts_qedge_lnext (l2) == e;
}

/* apex of the triangle on the left of e */
static GtsPoint * apex (GtsQEdge * e)
{
  return GTS_POINT (gts_qedge_dest (gts_qedge_lnext (e)));
}

/**
 * gts_qemesh_delaunay_violation:
 * @m: a #GtsQEMesh whose faces are triangles.
 *
 * Checks the planar projection of @m against the Delaunay condition,
 * with exact predicates: the apex of each triangle must not lie strictly
 * inside the circumcircle of the triangle on the other side of an edge.
 * Cocircular points are allowed. Faces that are not triangles and edges
 * on the boundary are ignored.
 *
 * Returns: %NULL if @m is a Delaunay triangulation, otherwise an edge
 * that violates the condition (or whose triangle is flat).
 */
GtsQEdge * gts_qemesh_delaunay_violation (GtsQEMesh * m)
{
  guint n;

  g_return_val_if_fail (m != NULL, NULL);

  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * qe = m->quads->pdata[n];
    GtsQEdge * e = &qe->e[0];
    GtsQFace * l = gts_qedge_left (e), * r = gts_qedge_right (e);
    GtsPoint * a, * b, * p, * s;
    gdouble o, ic;

    if (l == NULL || r == NULL || IS_HOLE (l) || IS_HOLE (r) ||
	!is_triangle (e) || !is_triangle (gts_qedge_sym (e)))
      continue;
    a = GTS_POINT (gts_qedge_org (e));
    b = GTS_POINT (gts_qedge_dest (e));
    p = apex (e);
    s = apex (gts_qedge_sym (e));
    o = gts_point_orientation (a, b, p);
    ic = gts_point_in_circle (s, a, b, p);
    if (o == 0. || (o > 0. && ic > 0.) || (o < 0. && ic < 0.))
      return e;
  }
  return NULL;
}

/**
 * gts_qemesh_crust_skeleton:
 * @m: a #GtsQEMesh whose real faces are the triangles of a planar
 * Delaunay triangulation (see gts_qemesh_new_from_surface()).
 * @boundary: how to classify edges that have a triangle on one side only.
 * @ncrust: location for the number of crust edges, or %NULL.
 * @nskeleton: location for the number of skeleton edges, or %NULL.
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * The one-step algorithm of Gold and Snoeyink: assigns every quad-edge of
 * @m either to the crust, or to the skeleton (anti-crust), by setting
 * %GTS_QUADEDGE_CRUST or %GTS_QUADEDGE_SKELETON in
 * #GtsQuadEdge->flags. A crust edge is a Delaunay edge; a skeleton
 * edge stands for its dual Voronoi edge, between the circumcentres of the
 * two triangles adjacent to it. @nskeleton also counts the boundary edges
 * whose dual Voronoi edge is an unbounded ray, which
 * gts_qemesh_skeleton_segments() cannot represent.
 *
 * The test is exact (gts_crust_test()), so cocircular samples are
 * classified consistently. The input is rejected, and the flags are left
 * untouched, if a face is not a triangle, if the triangulation is not
 * Delaunay (see gts_qemesh_delaunay_violation()), or if an edge has no
 * triangle on either side.
 *
 * Returns: %TRUE on success.
 */
gboolean gts_qemesh_crust_skeleton (GtsQEMesh * m,
				    GtsCrustBoundaryRule boundary,
				    guint * ncrust, guint * nskeleton,
				    gchar ** error)
{
  guint n, nc = 0, ns = 0;
  GtsQEdge * bad;

  g_return_val_if_fail (m != NULL, FALSE);

  if (error)
    *error = NULL;

  /* validate everything before touching any flag */
  for (n = 0; n < m->faces->len; n++) {
    GtsQFace * f = m->faces->pdata[n];

    if (!IS_HOLE (f) && !is_triangle (f->edge)) {
      if (error)
	*error = g_strdup_printf ("face %u has %u edges: the crust test "
				  "needs a triangulation", n,
				  gts_qedge_face_size (f->edge));
      return FALSE;
    }
  }
  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * qe = m->quads->pdata[n];
    GtsQFace * l = gts_qedge_left (&qe->e[0]), * r = gts_qedge_right (&qe->e[0]);

    if (l == NULL || r == NULL || (IS_HOLE (l) && IS_HOLE (r))) {
      if (error)
	*error = g_strdup_printf ("edge %u has no triangle on either side", n);
      return FALSE;
    }
  }
  bad = gts_qemesh_delaunay_violation (m);
  if (bad) {
    if (error)
      *error = g_strdup_printf ("not a Delaunay triangulation: edge "
				"(%g,%g)-(%g,%g) violates the empty-circle "
				"condition",
				GTS_POINT (gts_qedge_org (bad))->x,
				GTS_POINT (gts_qedge_org (bad))->y,
				GTS_POINT (gts_qedge_dest (bad))->x,
				GTS_POINT (gts_qedge_dest (bad))->y);
    return FALSE;
  }

  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * qe = m->quads->pdata[n];
    GtsQEdge * e = &qe->e[0], * s = gts_qedge_sym (e);
    GtsQFace * l = gts_qedge_left (e), * r = gts_qedge_right (e);
    gboolean crust;

    if (!IS_HOLE (l) && !IS_HOLE (r))
      crust = gts_crust_test (GTS_POINT (gts_qedge_org (e)),
			      GTS_POINT (gts_qedge_dest (e)),
			      apex (e), apex (s)) >= 0.;
    else if (boundary == GTS_CRUST_BOUNDARY_CRUST)
      crust = TRUE;
    else if (boundary == GTS_CRUST_BOUNDARY_SKELETON)
      crust = FALSE;
    else {
      GtsQEdge * t = IS_HOLE (l) ? s : e;   /* the side that has a triangle */

      crust = gts_crust_test_boundary (GTS_POINT (gts_qedge_org (t)),
				       GTS_POINT (gts_qedge_dest (t)),
				       apex (t)) > 0.;
    }
    qe->flags &= ~(GTS_QUADEDGE_CRUST | GTS_QUADEDGE_SKELETON);
    if (crust) { qe->flags |= GTS_QUADEDGE_CRUST; nc++; }
    else       { qe->flags |= GTS_QUADEDGE_SKELETON; ns++; }
  }
  if (ncrust) *ncrust = nc;
  if (nskeleton) *nskeleton = ns;
  return TRUE;
}

/**
 * gts_qemesh_crust_edges:
 * @m: a #GtsQEMesh classified with gts_qemesh_crust_skeleton().
 *
 * Returns: a new list of the #GtsQEdge of @m flagged as crust, one primal
 * record per quad-edge (the other direction is gts_qedge_sym()). Free it
 * with g_slist_free().
 */
GSList * gts_qemesh_crust_edges (GtsQEMesh * m)
{
  GSList * list = NULL;
  guint n;

  g_return_val_if_fail (m != NULL, NULL);

  for (n = m->quads->len; n > 0; n--) {
    GtsQuadEdge * qe = m->quads->pdata[n - 1];
    if (qe->flags & GTS_QUADEDGE_CRUST)
      list = g_slist_prepend (list, &qe->e[0]);
  }
  return list;
}

static GtsVertex * face_center (GtsQEMesh * m, GHashTable * centers,
				GtsQFace * f, GtsVertexClass * klass)
{
  GtsVertex * c = g_hash_table_lookup (centers, f), * v[3];
  gdouble bx, by, cx, cy, d, b2, c2;

  if (c)
    return c;
  gts_qface_vertices (f, v, 3);
  bx = GTS_POINT (v[1])->x - GTS_POINT (v[0])->x;
  by = GTS_POINT (v[1])->y - GTS_POINT (v[0])->y;
  cx = GTS_POINT (v[2])->x - GTS_POINT (v[0])->x;
  cy = GTS_POINT (v[2])->y - GTS_POINT (v[0])->y;
  d = 2.*(bx*cy - by*cx);
  b2 = bx*bx + by*by;
  c2 = cx*cx + cy*cy;
  c = gts_vertex_new (klass,
		      GTS_POINT (v[0])->x + (cy*b2 - by*c2)/d,
		      GTS_POINT (v[0])->y + (bx*c2 - cx*b2)/d, 0.);
  g_hash_table_insert (centers, f, c);
  return c;
}

/**
 * gts_qemesh_skeleton_segments:
 * @m: a #GtsQEMesh classified with gts_qemesh_crust_skeleton().
 * @vertex_class: class of the new vertices.
 * @segment_class: class of the new segments.
 *
 * Builds the skeleton: for every skeleton edge with a triangle on both
 * sides, a new #GtsSegment joining the circumcentres of the two
 * triangles, i.e. the dual Voronoi edge. Each triangle has a single new
 * #GtsVertex (z = 0) shared by all the segments that meet there, so the
 * result is a connected graph. Skeleton edges on the boundary have an
 * unbounded dual and are skipped.
 *
 * The segments are not part of any surface. Destroy them with
 * gts_object_destroy(): their vertices go with the last segment that
 * uses them.
 *
 * Returns: a new list of #GtsSegment, to be freed with g_slist_free().
 */
GSList * gts_qemesh_skeleton_segments (GtsQEMesh * m,
				       GtsVertexClass * vertex_class,
				       GtsSegmentClass * segment_class)
{
  GSList * list = NULL;
  GHashTable * centers;
  guint n;

  g_return_val_if_fail (m != NULL, NULL);
  g_return_val_if_fail (vertex_class != NULL, NULL);
  g_return_val_if_fail (segment_class != NULL, NULL);

  centers = g_hash_table_new (NULL, NULL);
  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * qe = m->quads->pdata[n];
    GtsQFace * l = gts_qedge_left (&qe->e[0]), * r = gts_qedge_right (&qe->e[0]);

    if ((qe->flags & GTS_QUADEDGE_SKELETON) && l && r &&
	!IS_HOLE (l) && !IS_HOLE (r))
      list = g_slist_prepend (list, 
	       gts_segment_new (segment_class,
				face_center (m, centers, l, vertex_class),
				face_center (m, centers, r, vertex_class)));
  }
  g_hash_table_destroy (centers);
  return g_slist_reverse (list);
}

/**
 * gts_surface_crust_skeleton:
 * @s: a #GtsSurface whose planar projection is a Delaunay triangulation
 * of the samples, such as those built with gts_delaunay_add_vertex().
 * @boundary: how to classify the boundary edges of @s.
 * @crust: location for the crust, a new list of the #GtsEdge of @s that
 * belong to the crust, or %NULL. Free it with g_slist_free().
 * @skeleton: location for the skeleton, a new list of #GtsSegment
 * (see gts_qemesh_skeleton_segments()), or %NULL. Destroy the segments
 * with gts_object_destroy() and free the list with g_slist_free().
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * Computes the one-step crust and skeleton of @s: converts it to a
 * #GtsQEMesh, classifies its edges and extracts the results. The surface
 * is not modified. Applications that need the quad-edge structure itself,
 * for instance to traverse the arcs of the skeleton, can call the
 * functions used here directly.
 *
 * Returns: %TRUE on success, %FALSE (with @error set) if @s cannot be
 * converted to a quad-edge mesh or is not a Delaunay triangulation.
 */
gboolean gts_surface_crust_skeleton (GtsSurface * s,
				     GtsCrustBoundaryRule boundary,
				     GSList ** crust, GSList ** skeleton,
				     gchar ** error)
{
  GtsQEMesh * m;
  guint n;

  g_return_val_if_fail (s != NULL, FALSE);

  if (crust)
    *crust = NULL;
  if (skeleton)
    *skeleton = NULL;
  m = gts_qemesh_new_from_surface (s, error);
  if (m == NULL)
    return FALSE;
  if (!gts_qemesh_crust_skeleton (m, boundary, NULL, NULL, error)) {
    gts_qemesh_destroy (m);
    return FALSE;
  }
  if (crust)
    for (n = m->quads->len; n > 0; n--) {
      GtsQuadEdge * qe = m->quads->pdata[n - 1];
      if ((qe->flags & GTS_QUADEDGE_CRUST) && qe->edge)
	*crust = g_slist_prepend (*crust, qe->edge);
    }
  if (skeleton)
    *skeleton = gts_qemesh_skeleton_segments (m, s->vertex_class,
					      gts_segment_class ());
  gts_qemesh_destroy (m);
  return TRUE;
}
