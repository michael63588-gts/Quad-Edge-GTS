/* GTS - Library for the manipulation of triangulated surfaces
 * Terrain refinement with the skeleton.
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
 * Terrain refinement from the skeleton of the contour lines.
 *
 * A terrain model made by triangulating the points of contour lines has
 * "flat" triangles: three vertices on the same contour. They carry no
 * slope information and occur at peaks, pits, ridges and valleys. The
 * remedy of Thibault and Gold (GeoInformatica 4(4), 2000) is to insert
 * the vertices of the skeleton -- the Voronoi vertices, i.e. circumcentres
 * of the triangles -- into the triangulation, with elevations estimated
 * as follows (all circles are circumcircles of Delaunay triangles):
 *
 *  - Three vertices at different elevations: the circle touches two
 *    contours, its centre is on the skeleton between them and the
 *    elevation is halfway between them. (MIDPOINT)
 *
 *  - Three vertices at the same elevation z_c (a flat triangle) on a
 *    branch of the skeleton that joins the main skeleton: with a circle
 *    of radius R_r at the junction, where the elevation is z_r, a circle
 *    of radius R_i on the branch has the elevation
 *
 *        z_i = z_c + (R_i / R_r) (z_r - z_c).
 *
 *    The paper prints this as "Z_i = Z_c - R_i/R_r (Z_c - Z_b)/2" (the
 *    brackets are lost in the text we have): with z_r = (z_c + z_b)/2
 *    both are the same, z_i = z_c at the head of the branch (R_i = 0) and
 *    halfway between the two contours at the junction. (BRANCH)
 *
 *  - Flat triangles with no path to the main skeleton lie inside a closed
 *    contour (a peak or a pit). Across each crust edge of that contour is
 *    a Voronoi vertex with a known elevation z_g and radius R_g; assuming
 *    a constant slope, the elevation inside is z_c - (z_g - z_c) R_i/R_g.
 *    Having several such references, the paper uses one and notes that the
 *    result is insensitive to the choice; this implementation averages
 *    the slopes of all of them. (SUMMIT)
 *    The linear model is exact for a cone but overshoots rounded summits
 *    (a Gaussian hill is flat on top). By the definition of a contour map
 *    a summit is less than one contour interval above its highest contour,
 *    which clamp_summit uses as a bound. A hard limit would give many
 *    estimates exactly the same elevation, a plateau of flat triangles;
 *    an offset d from the contour is therefore kept up to I/2 and then
 *    saturates smoothly towards I, the interval (not in the paper). On
 *    synthetic terrains with all their contour levels, against refining
 *    without the bound (RMSE 1.36, worst error 8.6), it gave 0.53 and 3.9,
 *    and cut the area of flat triangles among the inserted points by more
 *    than half. It is the wrong choice only if contour levels are missing
 *    (1.47 against 1.14), so it can be switched off.
 *
 * Boundary residuals (Matuk, Gold and Li): the residual of a Delaunay
 * edge is the length of boundary between its two endpoints, assigned to
 * its dual Voronoi edge. Skeleton branches with a small residual are
 * insignificant at the scale of interest (equation (2) of that paper
 * gives the threshold from the smallest visible object).
 */

#include <math.h>
#include <string.h>
#include "qegts.h"

#define IS_HOLE(f) ((f)->flags & GTS_QFACE_HOLE)

/* ------------------------------------------------------------------ */
/* Parameters and flat triangles                                       */
/* ------------------------------------------------------------------ */

/**
 * gts_terrain_params_init:
 * @params: a #GtsTerrainParams.
 *
 * Fills @params with the defaults: boundary edges classified by
 * %GTS_CRUST_BOUNDARY_TEST, flat tolerance 1e-9, no residual threshold,
 * clamping of branches and summits on, all skeleton points returned, merge
 * tolerance 1e-9.
 */
void gts_terrain_params_init (GtsTerrainParams * params)
{
  g_return_if_fail (params != NULL);

  params->boundary = GTS_CRUST_BOUNDARY_TEST;
  params->flat_tolerance = 1e-9;
  params->min_residual = 0.;
  params->clamp = TRUE;
  params->clamp_summit = TRUE;
  params->flat_only = FALSE;
  params->merge_tolerance = 1e-9;
}

/**
 * gts_terrain_face_is_flat:
 * @f: a #GtsFace.
 * @tolerance: largest elevation difference accepted.
 *
 * Returns: %TRUE if the three vertices of @f have the same elevation
 * (z coordinate), up to @tolerance.
 */
gboolean gts_terrain_face_is_flat (GtsFace * f, gdouble tolerance)
{
  GtsVertex * v1, * v2, * v3;
  gdouble lo, hi;

  g_return_val_if_fail (f != NULL, FALSE);

  gts_triangle_vertices (GTS_TRIANGLE (f), &v1, &v2, &v3);
  lo = MIN (GTS_POINT (v1)->z, MIN (GTS_POINT (v2)->z, GTS_POINT (v3)->z));
  hi = MAX (GTS_POINT (v1)->z, MAX (GTS_POINT (v2)->z, GTS_POINT (v3)->z));
  return hi - lo <= tolerance;
}

typedef struct { gdouble tolerance; GSList * list; } FlatData;

static gint collect_flat (gpointer item, gpointer data)
{
  FlatData * d = data;

  if (gts_terrain_face_is_flat (item, d->tolerance))
    d->list = g_slist_prepend (d->list, item);
  return 0;
}

/**
 * gts_terrain_flat_faces:
 * @s: a #GtsSurface.
 * @tolerance: see gts_terrain_face_is_flat().
 *
 * Returns: a new list of the flat faces of @s, to be freed with
 * g_slist_free().
 */
GSList * gts_terrain_flat_faces (GtsSurface * s, gdouble tolerance)
{
  FlatData d;

  g_return_val_if_fail (s != NULL, NULL);

  d.tolerance = tolerance;
  d.list = NULL;
  gts_surface_foreach_face (s, collect_flat, &d);
  return d.list;
}

/* ------------------------------------------------------------------ */
/* Circumcircle                                                        */
/* ------------------------------------------------------------------ */

/* centre and radius of the circle through a, b, c in the xy plane */
static gboolean circumcircle (GtsPoint * a, GtsPoint * b, GtsPoint * c,
			      gdouble * x, gdouble * y, gdouble * r)
{
  gdouble bx = b->x - a->x, by = b->y - a->y;
  gdouble cx = c->x - a->x, cy = c->y - a->y;
  gdouble d = 2.*(bx*cy - by*cx), b2 = bx*bx + by*by, c2 = cx*cx + cy*cy;
  gdouble ux, uy;

  if (d == 0.)
    return FALSE;
  ux = (cy*b2 - by*c2)/d;
  uy = (bx*c2 - cx*b2)/d;
  *x = a->x + ux;
  *y = a->y + uy;
  *r = sqrt (ux*ux + uy*uy);
  return TRUE;
}

/* ------------------------------------------------------------------ */
/* Boundary chains and residuals                                       */
/* ------------------------------------------------------------------ */

/* The crust edges are chained into curves; each sample on a curve has an
 * arc-length position, so that the boundary distance of two samples is
 * known. Samples where three or more crust edges meet are not part of
 * any chain (their residual is taken as infinite). */

typedef struct { gint chain; gdouble s; } ChainPos;
typedef struct { gdouble length; gboolean closed; } Chain;
typedef struct { GtsVertex * v; gdouble s; } Step;

typedef struct {
  GHashTable * pos;      /* GtsVertex * -> ChainPos *   */
  GArray * chains;       /* Chain                       */
} Chains;

static GtsVertex * other_end (GtsQEdge * e, GtsVertex * v)
{
  return gts_qedge_org (e) == v ? gts_qedge_dest (e) : gts_qedge_org (e);
}

static gdouble xy_distance (GtsVertex * a, GtsVertex * b)
{
  return hypot (GTS_POINT (a)->x - GTS_POINT (b)->x,
		GTS_POINT (a)->y - GTS_POINT (b)->y);
}

/* Follows the crust from @start along @first until the curve ends, meets
 * a junction, or returns to @start (then *closed is set). */
static GArray * trace (GHashTable * adj, GtsVertex * start, GtsQEdge * first,
		       guint limit, gboolean * closed, gdouble * total)
{
  GArray * a = g_array_new (FALSE, FALSE, sizeof (Step));
  GtsVertex * cur = start;
  GtsQEdge * e = first;
  gdouble s = 0.;
  Step st;
  guint steps = 0;

  *closed = FALSE;
  st.v = start;
  st.s = 0.;
  g_array_append_val (a, st);
  for (;;) {
    GtsVertex * nx = other_end (e, cur);
    GSList * l;
    guint deg;

    s += xy_distance (cur, nx);
    if (nx == start) {
      *closed = TRUE;
      break;
    }
    l = g_hash_table_lookup (adj, nx);
    deg = g_slist_length (l);
    if (deg > 2 || ++steps > limit)
      break;                                  /* junction: stop before it */
    st.v = nx;
    st.s = s;
    g_array_append_val (a, st);
    if (deg != 2)
      break;                                  /* end of an open curve */
    e = (l->data == e) ? ((GSList *) l->next)->data : l->data;
    cur = nx;
  }
  *total = s;
  return a;
}

static void record_chain (Chains * c, GArray * steps, gboolean closed,
			  gdouble total)
{
  Chain ch;
  guint i;
  gint id = c->chains->len;

  ch.length = total;
  ch.closed = closed;
  g_array_append_val (c->chains, ch);
  for (i = 0; i < steps->len; i++) {
    Step * st = &g_array_index (steps, Step, i);
    ChainPos * p = g_malloc (sizeof (ChainPos));

    p->chain = id;
    p->s = st->s;
    g_hash_table_insert (c->pos, st->v, p);
  }
}

static void free_adj_list (gpointer key, gpointer value, gpointer data)
{
  g_slist_free (value);
}

static void free_pos (gpointer key, gpointer value, gpointer data)
{
  g_free (value);
}

static Chains * chains_new (GtsQEMesh * m)
{
  Chains * c = g_malloc (sizeof (Chains));
  GHashTable * adj = g_hash_table_new (NULL, NULL);
  GHashTable * seen = g_hash_table_new (NULL, NULL);
  GPtrArray * keys = g_ptr_array_new ();
  guint n, i, limit = m->quads->len + 2;

  c->pos = g_hash_table_new (NULL, NULL);
  c->chains = g_array_new (FALSE, FALSE, sizeof (Chain));

  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];
    GtsQEdge * e = &q->e[0];
    GtsVertex * a, * b;

    if (!(q->flags & GTS_QUADEDGE_CRUST))
      continue;
    a = gts_qedge_org (e);
    b = gts_qedge_dest (e);
    if (!g_hash_table_lookup (adj, a)) g_ptr_array_add (keys, a);
    if (!g_hash_table_lookup (adj, b)) g_ptr_array_add (keys, b);
    g_hash_table_insert (adj, a, g_slist_prepend (g_hash_table_lookup (adj, a), e));
    g_hash_table_insert (adj, b, g_slist_prepend (g_hash_table_lookup (adj, b), e));
  }

  /* open curves, from their ends */
  for (i = 0; i < keys->len; i++) {
    GtsVertex * v = keys->pdata[i];
    GSList * l = g_hash_table_lookup (adj, v);

    if (g_slist_length (l) == 1 && !g_hash_table_lookup (c->pos, v)) {
      gboolean closed;
      gdouble total;
      GArray * st = trace (adj, v, l->data, limit, &closed, &total);

      record_chain (c, st, FALSE, total);
      g_array_free (st, TRUE);
    }
  }
  /* closed curves: every vertex has two crust edges */
  for (i = 0; i < keys->len; i++) {
    GtsVertex * v = keys->pdata[i];
    GSList * l = g_hash_table_lookup (adj, v);

    if (g_slist_length (l) == 2 && !g_hash_table_lookup (c->pos, v) &&
	!g_hash_table_lookup (seen, v)) {
      gboolean closed;
      gdouble total;
      GArray * st = trace (adj, v, l->data, limit, &closed, &total);
      guint k;

      for (k = 0; k < st->len; k++)
	g_hash_table_insert (seen, g_array_index (st, Step, k).v, v);
      if (closed)
	record_chain (c, st, TRUE, total);
      /* otherwise the curve is bounded by junctions: not chained */
      g_array_free (st, TRUE);
    }
  }
  g_hash_table_foreach (adj, free_adj_list, NULL);
  g_hash_table_destroy (adj);
  g_hash_table_destroy (seen);
  g_ptr_array_free (keys, TRUE);
  return c;
}

static void chains_destroy (Chains * c)
{
  g_hash_table_foreach (c->pos, free_pos, NULL);
  g_hash_table_destroy (c->pos);
  g_array_free (c->chains, TRUE);
  g_free (c);
}

/* length of boundary between two samples: along the shorter way round for
 * a closed curve; G_MAXDOUBLE if they are on different curves */
static gdouble chains_residual (Chains * c, GtsVertex * p, GtsVertex * q)
{
  ChainPos * a = g_hash_table_lookup (c->pos, p);
  ChainPos * b = g_hash_table_lookup (c->pos, q);
  gdouble d;
  Chain * ch;

  if (a == NULL || b == NULL || a->chain != b->chain)
    return G_MAXDOUBLE;
  d = fabs (a->s - b->s);
  ch = &g_array_index (c->chains, Chain, a->chain);
  if (ch->closed && ch->length - d < d)
    d = ch->length - d;
  return d;
}

/* ------------------------------------------------------------------ */
/* Elevations of the skeleton                                          */
/* ------------------------------------------------------------------ */

static void estimate_branch (GtsTerrainSkeleton * sk, GtsTerrainPoint * w,
			     GtsTerrainPoint * ref)
{
  gdouble zc = w->contour_z, z;

  w->kind = GTS_TERRAIN_Z_BRANCH;
  w->reference = ref;
  if (ref->radius > 0.)
    z = zc + (ref->z - zc) * w->radius / ref->radius;
  else
    z = ref->z;
  if (sk->params.clamp) {
    /* the contour on the other side of the junction is at 2 z_r - z_c */
    gdouble other = 2.*ref->z - zc;
    z = CLAMP (z, MIN (zc, other), MAX (zc, other));
  }
  w->z = z;
}

static gboolean is_flat_unknown (GtsTerrainPoint * p)
{
  return p != NULL && p->flat && p->kind == GTS_TERRAIN_Z_UNKNOWN;
}

/**
 * gts_terrain_skeleton_new:
 * @m: a #GtsQEMesh built from a planar Delaunay triangulation of contour
 * points, whose #GtsVertex have the elevation as z coordinate.
 * @params: parameters, or %NULL for the defaults.
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * Classifies the edges of @m as crust or skeleton (see
 * gts_qemesh_crust_skeleton(), which sets the flags of @m and whose
 * conditions on the input apply), then computes for every triangle the
 * circumcentre and an estimate of its elevation, as described at the top
 * of terrain.c, and the boundary residual of the skeleton edges around it.
 *
 * The result refers to @m, which must not change while it is used.
 *
 * Returns: a new #GtsTerrainSkeleton, or %NULL with @error set.
 */
GtsTerrainSkeleton * gts_terrain_skeleton_new (GtsQEMesh * m,
					       const GtsTerrainParams * params,
					       gchar ** error)
{
  GtsTerrainSkeleton * sk;
  GtsTerrainParams defaults;
  GtsTerrainPoint ** pt;
  GSList ** skel_adj, ** crust_adj, * l;
  GQueue * queue;
  Chains * chains;
  guint nf, i, n;
  gboolean progress;

  g_return_val_if_fail (m != NULL, NULL);

  if (error)
    *error = NULL;
  if (params == NULL) {
    gts_terrain_params_init (&defaults);
    params = &defaults;
  }
  if (!gts_qemesh_crust_skeleton (m, params->boundary, NULL, NULL, error))
    return NULL;

  nf = m->faces->len;
  sk = g_malloc0 (sizeof (GtsTerrainSkeleton));
  sk->mesh = m;
  sk->params = *params;
  sk->points = g_ptr_array_new ();
  for (i = 0; i < nf; i++)
    g_ptr_array_add (sk->points, NULL);
  pt = (GtsTerrainPoint **) sk->points->pdata;

  /* 1. circumcentre, radius and, where possible, the midpoint elevation */
  for (i = 0; i < nf; i++) {
    GtsQFace * f = m->faces->pdata[i];
    GtsVertex * v[3];
    gdouble z0, z1, z2, lo, hi;
    GtsTerrainPoint * p;

    if (IS_HOLE (f))
      continue;
    gts_qface_vertices (f, v, 3);
    z0 = GTS_POINT (v[0])->z; z1 = GTS_POINT (v[1])->z; z2 = GTS_POINT (v[2])->z;
    lo = MIN (z0, MIN (z1, z2));
    hi = MAX (z0, MAX (z1, z2));
    p = g_malloc0 (sizeof (GtsTerrainPoint));
    p->face = f;
    p->contour_z = (z0 + z1 + z2)/3.;
    p->flat = hi - lo <= params->flat_tolerance;
    p->kind = GTS_TERRAIN_Z_UNKNOWN;
    p->feature = GTS_TERRAIN_FEATURE_NONE;
    if (!circumcircle (GTS_POINT (v[0]), GTS_POINT (v[1]), GTS_POINT (v[2]),
		       &p->x, &p->y, &p->radius)) {
      p->x = (GTS_POINT (v[0])->x + GTS_POINT (v[1])->x + GTS_POINT (v[2])->x)/3.;
      p->y = (GTS_POINT (v[0])->y + GTS_POINT (v[1])->y + GTS_POINT (v[2])->y)/3.;
      p->radius = 0.;
    }
    else if (!p->flat) {
      p->z = (lo + hi)/2.;
      p->kind = GTS_TERRAIN_Z_MIDPOINT;
    }
    pt[i] = p;
  }

  /* extent of the data, for the tolerance used to merge points */
  {
    gdouble x0 = G_MAXDOUBLE, y0 = G_MAXDOUBLE, x1 = -G_MAXDOUBLE, y1 = -G_MAXDOUBLE;

    for (n = 0; n < m->quads->len; n++) {
      GtsQuadEdge * q = m->quads->pdata[n];
      guint k;

      for (k = 0; k < 2; k++) {
	GtsPoint * v = GTS_POINT (q->e[2*k].data);
	x0 = MIN (x0, v->x); x1 = MAX (x1, v->x);
	y0 = MIN (y0, v->y); y1 = MAX (y1, v->y);
      }
    }
    sk->extent = m->quads->len ? hypot (x1 - x0, y1 - y0) : 0.;
  }

  /* 2. graphs: skeleton edges (Voronoi edges) and crust edges, between
   *    triangles */
  skel_adj = g_new0 (GSList *, nf + 1);
  crust_adj = g_new0 (GSList *, nf + 1);
  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];
    GtsQFace * lf = gts_qedge_left (&q->e[0]), * rf = gts_qedge_right (&q->e[0]);

    if (IS_HOLE (lf) || IS_HOLE (rf))
      continue;
    if (q->flags & GTS_QUADEDGE_SKELETON) {
      skel_adj[lf->index] = g_slist_prepend (skel_adj[lf->index], GUINT_TO_POINTER (rf->index));
      skel_adj[rf->index] = g_slist_prepend (skel_adj[rf->index], GUINT_TO_POINTER (lf->index));
    }
    else if (q->flags & GTS_QUADEDGE_CRUST) {
      crust_adj[lf->index] = g_slist_prepend (crust_adj[lf->index], GUINT_TO_POINTER (rf->index));
      crust_adj[rf->index] = g_slist_prepend (crust_adj[rf->index], GUINT_TO_POINTER (lf->index));
    }
  }

  /* 3. flat triangles reached from the main skeleton along the skeleton:
   *    branches of ridges and valleys, estimated from the junction */
  queue = g_queue_new ();
  for (i = 0; i < nf; i++)
    if (pt[i] && pt[i]->kind == GTS_TERRAIN_Z_MIDPOINT)
      g_queue_push_tail (queue, GUINT_TO_POINTER (i));
  while (!g_queue_is_empty (queue)) {
    guint u = GPOINTER_TO_UINT (g_queue_pop_head (queue));
    GtsTerrainPoint * pu = pt[u];

    for (l = skel_adj[u]; l; l = l->next) {
      guint w = GPOINTER_TO_UINT (l->data);

      if (is_flat_unknown (pt[w])) {
	estimate_branch (sk, pt[w],
			 pu->kind == GTS_TERRAIN_Z_MIDPOINT ? pu : pu->reference);
	g_queue_push_tail (queue, GUINT_TO_POINTER (w));
      }
    }
  }
  g_queue_free (queue);

  /* 4. what remains lies inside closed contours (peaks and pits): the
   *    slope comes from the Voronoi vertices across the contour edges.
   *    Components are resolved one after the other; one that was
   *    resolved can serve as a reference for the next. */
  do {
    gboolean * seen = g_new0 (gboolean, nf + 1);

    progress = FALSE;
    for (i = 0; i < nf; i++) {
      GSList * comp = NULL, * stack, * c;
      gdouble sum = 0., interval = 0., zc;
      guint nref = 0;

      if (!is_flat_unknown (pt[i]) || seen[i])
	continue;
      /* the connected component of unknown flat triangles around i */
      stack = g_slist_prepend (NULL, GUINT_TO_POINTER (i));
      seen[i] = TRUE;
      while (stack) {
	guint u = GPOINTER_TO_UINT (stack->data);

	stack = g_slist_delete_link (stack, stack);
	comp = g_slist_prepend (comp, GUINT_TO_POINTER (u));
	for (l = skel_adj[u]; l; l = l->next) {
	  guint w = GPOINTER_TO_UINT (l->data);

	  if (is_flat_unknown (pt[w]) && !seen[w]) {
	    seen[w] = TRUE;
	    stack = g_slist_prepend (stack, GUINT_TO_POINTER (w));
	  }
	}
      }
      zc = pt[i]->contour_z;
      for (c = comp; c; c = c->next)
	for (l = crust_adj[GPOINTER_TO_UINT (c->data)]; l; l = l->next) {
	  GtsTerrainPoint * g = pt[GPOINTER_TO_UINT (l->data)];

	  if (g && g->kind != GTS_TERRAIN_Z_UNKNOWN && g->radius > 0. &&
	      fabs (g->z - zc) > params->flat_tolerance) {
	    sum += (g->z - zc)/g->radius;
	    interval = MAX (interval, 2.*fabs (g->z - zc));
	    nref++;
	  }
	}
      if (nref > 0) {
	gdouble slope = sum/nref;

	for (c = comp; c; c = c->next) {
	  GtsTerrainPoint * p = pt[GPOINTER_TO_UINT (c->data)];
	  gdouble z = zc - slope*p->radius;

	  if (params->clamp_summit && interval > 0.) {
	    /* the offset is left alone up to half an interval, then saturates
	     * smoothly at one interval: no estimate reaches the bound, so
	     * there is no plateau of equal elevations */
	    gdouble d = fabs (z - zc), lim = 0.5*interval;

	    if (d > lim)
	      d = lim + (interval - lim) * tanh ((d - lim)/(interval - lim));
	    z = zc + (z >= zc ? d : -d);
	  }
	  p->z = z;
	  p->kind = GTS_TERRAIN_Z_SUMMIT;
	}
	progress = TRUE;
      }
      g_slist_free (comp);
    }
    g_free (seen);
  } while (progress);

  for (i = 0; i < nf; i++) {
    g_slist_free (skel_adj[i]);
    g_slist_free (crust_adj[i]);
  }
  g_free (skel_adj);
  g_free (crust_adj);

  /* 5. boundary residual of the skeleton edges around each triangle */
  chains = chains_new (m);
  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];
    GtsQFace * lf = gts_qedge_left (&q->e[0]), * rf = gts_qedge_right (&q->e[0]);
    gdouble res;

    if (!(q->flags & GTS_QUADEDGE_SKELETON))
      continue;
    res = chains_residual (chains, gts_qedge_org (&q->e[0]),
			   gts_qedge_dest (&q->e[0]));
    if (!IS_HOLE (lf)) pt[lf->index]->residual = MAX (pt[lf->index]->residual, res);
    if (!IS_HOLE (rf)) pt[rf->index]->residual = MAX (pt[rf->index]->residual, res);
  }
  chains_destroy (chains);

  /* 6. features and statistics */
  for (i = 0; i < nf; i++) {
    GtsTerrainPoint * p = pt[i];

    if (p == NULL)
      continue;
    if (p->flat)
      sk->nflat++;
    switch (p->kind) {
    case GTS_TERRAIN_Z_MIDPOINT: sk->nmidpoint++; break;
    case GTS_TERRAIN_Z_BRANCH:   sk->nbranch++;   break;
    case GTS_TERRAIN_Z_SUMMIT:   sk->nsummit++;   break;
    default:                     sk->nunknown++;  break;
    }
    if (p->flat && p->kind != GTS_TERRAIN_Z_UNKNOWN) {
      gdouble dz = p->z - p->contour_z;

      if (p->radius > 0.)
	p->slope = dz/p->radius;
      if (dz > 0.)
	p->feature = p->kind == GTS_TERRAIN_Z_BRANCH ? GTS_TERRAIN_RIDGE
	                                             : GTS_TERRAIN_PEAK;
      else if (dz < 0.)
	p->feature = p->kind == GTS_TERRAIN_Z_BRANCH ? GTS_TERRAIN_VALLEY
	                                             : GTS_TERRAIN_PIT;
      switch (p->feature) {
      case GTS_TERRAIN_RIDGE:  sk->nridge++;  break;
      case GTS_TERRAIN_VALLEY: sk->nvalley++; break;
      case GTS_TERRAIN_PEAK:   sk->npeak++;   break;
      case GTS_TERRAIN_PIT:    sk->npit++;    break;
      default: break;
      }
    }
  }
  return sk;
}

/**
 * gts_terrain_skeleton_destroy:
 * @sk: a #GtsTerrainSkeleton or %NULL.
 *
 * Frees @sk. The mesh it was built from is not touched.
 */
void gts_terrain_skeleton_destroy (GtsTerrainSkeleton * sk)
{
  guint i;

  if (sk == NULL)
    return;
  for (i = 0; i < sk->points->len; i++)
    g_free (sk->points->pdata[i]);
  g_ptr_array_free (sk->points, TRUE);
  g_free (sk);
}

/**
 * gts_terrain_skeleton_point:
 * @sk: a #GtsTerrainSkeleton.
 * @f: a #GtsQFace of the mesh of @sk.
 *
 * Returns: the circumcentre of @f with its elevation estimate, or %NULL
 * if @f is a hole.
 */
GtsTerrainPoint * gts_terrain_skeleton_point (GtsTerrainSkeleton * sk,
					      GtsQFace * f)
{
  g_return_val_if_fail (sk != NULL, NULL);
  g_return_val_if_fail (f != NULL, NULL);

  return g_ptr_array_index (sk->points, f->index);
}

typedef struct {
  GtsTerrainPoint * rep;     /* first point of the cluster */
  gdouble zsum;
  guint n;
} Cluster;

static gint cmp_point_x (gconstpointer a, gconstpointer b)
{
  const GtsTerrainPoint * p = *(GtsTerrainPoint * const *) a;
  const GtsTerrainPoint * q = *(GtsTerrainPoint * const *) b;

  /* x, then y and z, so that ties do not depend on the input order */
  if (p->x != q->x) return p->x < q->x ? -1 : 1;
  if (p->y != q->y) return p->y < q->y ? -1 : 1;
  return p->z < q->z ? -1 : (p->z > q->z);
}

/* The skeleton points that qualify, merged; *neligible is the number
 * before merging. */
static GSList * select_vertices (GtsTerrainSkeleton * sk,
				 GtsVertexClass * vertex_class,
				 guint * neligible)
{
  GPtrArray * cand = g_ptr_array_new ();
  GArray * clusters = g_array_new (FALSE, FALSE, sizeof (Cluster));
  gdouble tol = sk->params.merge_tolerance * sk->extent;
  GSList * list = NULL;
  guint i, k;

  for (i = 0; i < sk->points->len; i++) {
    GtsTerrainPoint * p = sk->points->pdata[i];

    if (p == NULL || p->kind == GTS_TERRAIN_Z_UNKNOWN)
      continue;
    if (sk->params.flat_only && !p->flat)
      continue;
    if (sk->params.min_residual > 0. && p->residual <= sk->params.min_residual)
      continue;
    g_ptr_array_add (cand, p);
  }
  *neligible = cand->len;
  g_ptr_array_sort (cand, cmp_point_x);
  for (i = 0; i < cand->len; i++) {
    GtsTerrainPoint * p = cand->pdata[i];
    gboolean merged = FALSE;

    /* clusters are created in order of increasing x of their first point */
    for (k = clusters->len; k > 0 && tol > 0.; k--) {
      Cluster * c = &g_array_index (clusters, Cluster, k - 1);

      if (c->rep->x < p->x - tol)
	break;
      if (fabs (c->rep->y - p->y) <= tol) {
	c->zsum += p->z;
	c->n++;
	merged = TRUE;
	break;
      }
    }
    if (!merged) {
      Cluster c;

      c.rep = p;
      c.zsum = p->z;
      c.n = 1;
      g_array_append_val (clusters, c);
    }
  }
  for (k = 0; k < clusters->len; k++) {
    Cluster * c = &g_array_index (clusters, Cluster, k);

    list = g_slist_prepend (list, gts_vertex_new (vertex_class, c->rep->x,
						  c->rep->y, c->zsum/c->n));
  }
  g_ptr_array_free (cand, TRUE);
  g_array_free (clusters, TRUE);
  return g_slist_reverse (list);
}

/**
 * gts_terrain_skeleton_vertices:
 * @sk: a #GtsTerrainSkeleton.
 * @vertex_class: class of the new vertices.
 *
 * Creates a #GtsVertex, at the circumcentre with the estimated elevation
 * as z, for each skeleton point that has an estimate and is not excluded
 * by the parameters of @sk (min_residual, flat_only). Points that coincide
 * within the merge tolerance become one vertex with the mean elevation: the
 * circumcentres of triangles that share a circumcircle (cocircular samples,
 * which a summit contour or a lattice produces) differ only by rounding,
 * and inserting each of them would create slivers. The vertices are not part
 * of any surface; insert them with gts_delaunay_add_vertex(), which also
 * discards those outside the triangulation, or use
 * gts_terrain_enrich_surface().
 *
 * Returns: a new list of #GtsVertex, to be freed with g_slist_free().
 */
GSList * gts_terrain_skeleton_vertices (GtsTerrainSkeleton * sk,
					GtsVertexClass * vertex_class)
{
  guint neligible;

  g_return_val_if_fail (sk != NULL, NULL);
  g_return_val_if_fail (vertex_class != NULL, NULL);

  return select_vertices (sk, vertex_class, &neligible);
}

/**
 * gts_terrain_skeleton_slopes:
 * @sk: a #GtsTerrainSkeleton.
 *
 * Estimates the slope of the terrain at each contour segment (crust
 * edge). The line of steepest descent is perpendicular to the segment;
 * along it the elevation changes by |z - z_c| over the distance R to
 * the circumcentre of an adjacent triangle (R is its circumradius, z its
 * estimated elevation and z_c that of the contour). With estimates on
 * both sides the two slopes are averaged. Edges with no estimate on
 * either side are skipped.
 *
 * Returns: a new list of #GtsTerrainSlope; free the elements with
 * g_free() and the list with g_slist_free().
 */
GSList * gts_terrain_skeleton_slopes (GtsTerrainSkeleton * sk)
{
  GSList * list = NULL;
  GtsQEMesh * m;
  guint n;

  g_return_val_if_fail (sk != NULL, NULL);

  m = sk->mesh;
  for (n = m->quads->len; n > 0; n--) {
    GtsQuadEdge * q = m->quads->pdata[n - 1];
    GtsQEdge * e = &q->e[0];
    GtsQFace * side[2];
    GtsTerrainPoint * p[2], * low = NULL;
    GtsPoint * a = GTS_POINT (gts_qedge_org (e)), * b = GTS_POINT (gts_qedge_dest (e));
    gdouble zc = (a->z + b->z)/2., sum = 0., ex, ey, len, nx, ny, mx, my, side_sign;
    guint k, used = 0;
    GtsTerrainSlope * s;

    if (!(q->flags & GTS_QUADEDGE_CRUST))
      continue;
    side[0] = gts_qedge_left (e);
    side[1] = gts_qedge_right (e);
    for (k = 0; k < 2; k++) {
      p[k] = IS_HOLE (side[k]) ? NULL : g_ptr_array_index (sk->points, side[k]->index);
      if (p[k] && p[k]->kind != GTS_TERRAIN_Z_UNKNOWN && p[k]->radius > 0.) {
	sum += fabs (p[k]->z - zc)/p[k]->radius;
	used++;
	if (low == NULL || p[k]->z < low->z)
	  low = p[k];
      }
    }
    if (used == 0)
      continue;
    ex = b->x - a->x;
    ey = b->y - a->y;
    len = hypot (ex, ey);
    if (len == 0.)
      continue;
    nx = -ey/len;
    ny = ex/len;
    mx = (a->x + b->x)/2.;
    my = (a->y + b->y)/2.;
    /* towards the lower circumcentre if it is below the contour, else away */
    side_sign = (low->x - mx)*nx + (low->y - my)*ny >= 0. ? 1. : -1.;
    if (low->z >= zc)
      side_sign = -side_sign;
    s = g_malloc (sizeof (GtsTerrainSlope));
    s->edge = e;
    s->slope = sum/used;
    s->dx = side_sign*nx;
    s->dy = side_sign*ny;
    list = g_slist_prepend (list, s);
  }
  return list;
}

/* ------------------------------------------------------------------ */
/* Enrichment of a surface                                             */
/* ------------------------------------------------------------------ */

static gint collect_original (gpointer item, gpointer data)
{
  g_hash_table_insert (data, item, item);
  return 0;
}

static gint check_positive (gpointer item, gpointer data)
{
  if (gts_triangle_orientation (GTS_TRIANGLE (item)) <= 0.)
    *(guint *) data += 1;
  return 0;
}

/**
 * gts_terrain_enrich_surface:
 * @s: a #GtsSurface: a planar Delaunay triangulation of contour points
 * whose z coordinate is the elevation, with positive (counter-clockwise)
 * orientation, such as one built with gts_delaunay_add_vertex().
 * @params: parameters, or %NULL for the defaults.
 * @report: location for statistics, or %NULL.
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * Refines the terrain model @s in place: builds its crust and skeleton,
 * estimates an elevation at every skeleton point (see the top of
 * terrain.c) and inserts the points into the Delaunay triangulation. The
 * crust edges, the contour segments, remain edges of the triangulation
 * when the contours are sampled densely enough for the crust to be
 * extracted. Flat triangles, which cannot represent a slope, are broken
 * up wherever their circumcentre could be given an elevation.
 *
 * Skeleton points outside the triangulation are not inserted, as with
 * gts_delaunay_add_vertex(); the same goes for points with the same x and
 * y as an existing vertex. @report counts both.
 *
 * The faces of @s are replaced by the insertion: #GtsFace pointers
 * obtained before the call must not be used afterwards, and @s must not
 * be shared with a #GtsQEMesh built earlier.
 *
 * Returns: %TRUE on success; %FALSE, with @s unchanged and @error set,
 * if @s cannot be converted to a quad-edge mesh, is not a Delaunay
 * triangulation, or does not have the orientation required by
 * gts_delaunay_add_vertex().
 */
gboolean gts_terrain_enrich_surface (GtsSurface * s,
				     const GtsTerrainParams * params,
				     GtsTerrainReport * report,
				     gchar ** error)
{
  GtsTerrainReport local;
  GtsTerrainParams defaults;
  GtsQEMesh * m;
  GtsTerrainSkeleton * sk;
  GSList * verts, * l, * flat;
  GHashTable * original;
  guint bad = 0, nknown, neligible;

  g_return_val_if_fail (s != NULL, FALSE);

  if (error)
    *error = NULL;
  if (params == NULL) {
    gts_terrain_params_init (&defaults);
    params = &defaults;
  }
  if (report == NULL)
    report = &local;
  memset (report, 0, sizeof (GtsTerrainReport));

  gts_surface_foreach_face (s, check_positive, &bad);
  if (bad > 0) {
    if (error)
      *error = g_strdup_printf ("%u faces are not counter-clockwise in the "
				"xy plane: gts_delaunay_add_vertex() needs a "
				"positively oriented triangulation", bad);
    return FALSE;
  }

  m = gts_qemesh_new_from_surface (s, error);
  if (m == NULL)
    return FALSE;
  sk = gts_terrain_skeleton_new (m, params, error);
  if (sk == NULL) {
    gts_qemesh_destroy (m);
    return FALSE;
  }
  report->nfaces = gts_surface_face_number (s);
  report->nflat_before = sk->nflat;
  report->nmidpoint = sk->nmidpoint;
  report->nbranch = sk->nbranch;
  report->nsummit = sk->nsummit;
  report->nunknown = sk->nunknown;
  report->nridge = sk->nridge;
  report->nvalley = sk->nvalley;
  report->npeak = sk->npeak;
  report->npit = sk->npit;
  nknown = sk->nmidpoint + sk->nbranch + sk->nsummit;

  original = g_hash_table_new (NULL, NULL);
  gts_surface_foreach_vertex (s, collect_original, original);
  verts = select_vertices (sk, s->vertex_class, &neligible);
  report->npruned = nknown - neligible;
  report->nmerged = neligible - g_slist_length (verts);
  gts_terrain_skeleton_destroy (sk);
  gts_qemesh_destroy (m);

  for (l = verts; l; l = l->next) {
    GtsVertex * v = l->data;
    GtsVertex * dup = gts_delaunay_add_vertex (s, v, NULL);

    if (dup == NULL)
      report->ninserted++;
    else {
      if (dup == v)
	report->noutside++;
      else
	report->nduplicate++;
      gts_object_destroy (GTS_OBJECT (v));
    }
  }
  g_slist_free (verts);

  flat = gts_terrain_flat_faces (s, params->flat_tolerance);
  report->nflat_after = g_slist_length (flat);
  for (l = flat; l; l = l->next) {
    GtsVertex * v1, * v2, * v3;

    gts_triangle_vertices (GTS_TRIANGLE (l->data), &v1, &v2, &v3);
    if (g_hash_table_lookup (original, v1) && g_hash_table_lookup (original, v2) &&
	g_hash_table_lookup (original, v3))
      report->nflat_data_after++;
  }
  g_slist_free (flat);
  g_hash_table_destroy (original);
  return TRUE;
}
