/* GTS - Library for the manipulation of triangulated surfaces
 * Quad-edge extension.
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
 * Quad-edge data structure of Guibas & Stolfi, layered on GtsSurface.
 * See the block comment in gts.h for the conventions.
 *
 * How a GtsSurface is converted
 * -----------------------------
 * GTS stores, for every triangle, three unordered-looking GtsEdge
 * pointers; the orientation is implicit and recovered by
 * gts_triangle_vertices_edges(). Taking those oriented loops as faces on
 * the LEFT of their edges, consecutive half-edges a, b of one face
 * (Lnext(a) = b) satisfy
 *
 *      Onext(b) = Sym(a)                       (primal ring at a vertex)
 *      Onext(InvRot(a)) = InvRot(b)            (dual ring around a face)
 *
 * and these two rules wire every Onext pointer. Boundary half-edges have
 * no face on their other side; they are chained into loops with the same
 * rules and those loops become "hole" faces, so the structure is a closed
 * surface in which every orbit is defined.
 */

#include <stdarg.h>
#include "qegts.h"

#define POINT_ARGS(v) GTS_POINT (v)->x, GTS_POINT (v)->y, GTS_POINT (v)->z

static void set_error (gchar ** error, const gchar * format, ...)
{
  va_list ap;

  if (error == NULL)
    return;
  va_start (ap, format);
  *error = g_strdup_vprintf (format, ap);
  va_end (ap);
}

/* ------------------------------------------------------------------ */
/* Primitives                                                          */
/* ------------------------------------------------------------------ */

/**
 * gts_qedge_valence:
 * @e: a #GtsQEdge.
 *
 * Returns: the number of edges in the Onext ring of @e, i.e. the number
 * of edges leaving the origin of @e.
 */
guint gts_qedge_valence (GtsQEdge * e)
{
  GtsQEdge * i = e;
  guint n = 0;

  g_return_val_if_fail (e != NULL, 0);

  do {
    n++;
    i = gts_qedge_onext (i);
  } while (i != e);
  return n;
}

/**
 * gts_qedge_face_size:
 * @e: a #GtsQEdge.
 *
 * Returns: the number of edges in the Lnext loop of @e, i.e. the number
 * of edges bounding the face on the left of @e.
 */
guint gts_qedge_face_size (GtsQEdge * e)
{
  GtsQEdge * i = e;
  guint n = 0;

  g_return_val_if_fail (e != NULL, 0);

  do {
    n++;
    i = gts_qedge_lnext (i);
  } while (i != e);
  return n;
}

/* An isolated edge: trivial primal rings, and the dual rings swapped so
 * that the dual of the edge is a single loop (one face on both sides). */
static GtsQuadEdge * quad_new (GtsQEMesh * m)
{
  GtsQuadEdge * q = g_malloc0 (sizeof (GtsQuadEdge));
  guint i;

  for (i = 0; i < 4; i++)
    q->e[i].idx = i;
  q->e[0].next = &q->e[0];
  q->e[1].next = &q->e[3];
  q->e[2].next = &q->e[2];
  q->e[3].next = &q->e[1];
  if (m) {
    q->index = m->quads->len;
    g_ptr_array_add (m->quads, q);
  }
  return q;
}

/**
 * gts_qedge_splice:
 * @a: a #GtsQEdge.
 * @b: a #GtsQEdge.
 *
 * The splice operator of Guibas & Stolfi. If @a and @b are on different
 * Onext rings the rings are merged; if they are on the same ring it is
 * split in two. The dual rings are updated accordingly. Vertex and face
 * payloads are not touched.
 */
void gts_qedge_splice (GtsQEdge * a, GtsQEdge * b)
{
  GtsQEdge * alpha, * beta, * t1, * t2, * t3, * t4;

  g_return_if_fail (a != NULL);
  g_return_if_fail (b != NULL);

  alpha = gts_qedge_rot (gts_qedge_onext (a));
  beta  = gts_qedge_rot (gts_qedge_onext (b));

  t1 = gts_qedge_onext (b);
  t2 = gts_qedge_onext (a);
  t3 = gts_qedge_onext (beta);
  t4 = gts_qedge_onext (alpha);

  a->next     = t1;
  b->next     = t2;
  alpha->next = t3;
  beta->next  = t4;
}

/* ------------------------------------------------------------------ */
/* Mesh life cycle and low-level construction                          */
/* ------------------------------------------------------------------ */

/**
 * gts_qemesh_new:
 *
 * Returns: a new, empty #GtsQEMesh.
 */
GtsQEMesh * gts_qemesh_new (void)
{
  GtsQEMesh * m = g_malloc0 (sizeof (GtsQEMesh));

  m->quads = g_ptr_array_new ();
  m->faces = g_ptr_array_new ();
  m->vertex_edge = g_hash_table_new (NULL, NULL);
  return m;
}

/**
 * gts_qemesh_destroy:
 * @m: a #GtsQEMesh or %NULL.
 *
 * Frees @m. The #GtsVertex, #GtsFace and #GtsEdge objects it refers to
 * belong to the #GtsSurface and are not touched.
 */
void gts_qemesh_destroy (GtsQEMesh * m)
{
  guint i;

  if (m == NULL)
    return;
  for (i = 0; i < m->quads->len; i++)
    g_free (m->quads->pdata[i]);
  g_ptr_array_free (m->quads, TRUE);
  for (i = 0; i < m->faces->len; i++)
    g_free (m->faces->pdata[i]);
  g_ptr_array_free (m->faces, TRUE);
  g_hash_table_destroy (m->vertex_edge);
  g_free (m);
}

/**
 * gts_qemesh_make_edge:
 * @m: a #GtsQEMesh.
 * @org: origin vertex, or %NULL.
 * @dest: destination vertex, or %NULL.
 *
 * The MakeEdge operator: adds an isolated edge to @m. Its left and right
 * faces are unset (%NULL). If @org or @dest has no outgoing edge yet the
 * new edge becomes its representative.
 *
 * Returns: the new primal edge, directed from @org to @dest.
 */
GtsQEdge * gts_qemesh_make_edge (GtsQEMesh * m,
				 GtsVertex * org, GtsVertex * dest)
{
  GtsQuadEdge * q;

  g_return_val_if_fail (m != NULL, NULL);

  q = quad_new (m);
  q->e[0].data = org;
  q->e[2].data = dest;
  if (org && !g_hash_table_lookup (m->vertex_edge, org))
    g_hash_table_insert (m->vertex_edge, org, &q->e[0]);
  if (dest && !g_hash_table_lookup (m->vertex_edge, dest))
    g_hash_table_insert (m->vertex_edge, dest, &q->e[2]);
  return &q->e[0];
}

/**
 * gts_qemesh_delete_edge:
 * @m: a #GtsQEMesh.
 * @e: a #GtsQEdge of @m.
 *
 * The DeleteEdge operator: detaches @e from its rings and frees it.
 * Deleting an edge merges the faces on its two sides; the caller is
 * responsible for updating face payloads, #GtsQFace->edge pointers and
 * the entries of the vertex-edge table that referred to @e.
 */
void gts_qemesh_delete_edge (GtsQEMesh * m, GtsQEdge * e)
{
  GtsQuadEdge * q, * last;

  g_return_if_fail (m != NULL);
  g_return_if_fail (e != NULL);

  q = GTS_QUADEDGE (e);
  gts_qedge_splice (e, gts_qedge_oprev (e));
  gts_qedge_splice (gts_qedge_sym (e), gts_qedge_oprev (gts_qedge_sym (e)));

  last = g_ptr_array_index (m->quads, m->quads->len - 1);
  g_ptr_array_remove_index_fast (m->quads, q->index);
  if (last != q) {
    last->index = q->index;
  }
  g_free (q);
}

/**
 * gts_qemesh_add_face:
 * @m: a #GtsQEMesh.
 * @face: the #GtsFace mirrored by the new record, or %NULL.
 * @hole: whether the new face stands for a boundary loop.
 *
 * Adds a face record to @m. Use gts_qface_set_loop() afterwards to
 * attach it to a loop of edges.
 *
 * Returns: the new #GtsQFace.
 */
GtsQFace * gts_qemesh_add_face (GtsQEMesh * m, GtsFace * face, gboolean hole)
{
  GtsQFace * f;

  g_return_val_if_fail (m != NULL, NULL);

  f = g_malloc0 (sizeof (GtsQFace));
  f->face = face;
  f->flags = hole ? GTS_QFACE_HOLE : 0;
  f->index = m->faces->len;
  g_ptr_array_add (m->faces, f);
  return f;
}

/**
 * gts_qemesh_remove_face:
 * @m: a #GtsQEMesh.
 * @f: a #GtsQFace of @m.
 *
 * Removes and frees the face record @f. Edges whose left face is @f are
 * left dangling: re-label them with gts_qface_set_loop() first.
 */
void gts_qemesh_remove_face (GtsQEMesh * m, GtsQFace * f)
{
  GtsQFace * last;

  g_return_if_fail (m != NULL);
  g_return_if_fail (f != NULL);

  last = g_ptr_array_index (m->faces, m->faces->len - 1);
  g_ptr_array_remove_index_fast (m->faces, f->index);
  if (last != f)
    last->index = f->index;
  g_free (f);
}

/**
 * gts_qface_set_loop:
 * @f: a #GtsQFace.
 * @e: a #GtsQEdge.
 *
 * Makes @f the left face of every edge in the Lnext loop of @e, and
 * @e its representative edge.
 */
void gts_qface_set_loop (GtsQFace * f, GtsQEdge * e)
{
  GtsQEdge * i;

  g_return_if_fail (f != NULL);
  g_return_if_fail (e != NULL);

  f->edge = e;
  i = e;
  do {
    gts_qedge_inv_rot (i)->data = f;
    i = gts_qedge_lnext (i);
  } while (i != e);
}

/* ------------------------------------------------------------------ */
/* Queries                                                             */
/* ------------------------------------------------------------------ */

/**
 * gts_qemesh_vertex_edge:
 * @m: a #GtsQEMesh.
 * @v: a #GtsVertex.
 *
 * Returns: an edge of @m leaving @v, or %NULL if @v is not in @m.
 */
GtsQEdge * gts_qemesh_vertex_edge (GtsQEMesh * m, GtsVertex * v)
{
  g_return_val_if_fail (m != NULL, NULL);
  g_return_val_if_fail (v != NULL, NULL);

  return g_hash_table_lookup (m->vertex_edge, v);
}

/**
 * gts_qface_vertices:
 * @f: a #GtsQFace.
 * @v: an array of at least @max #GtsVertex pointers.
 * @max: size of @v.
 *
 * Fills @v with the vertices of @f in order (face on the left).
 *
 * Returns: the number of vertices of @f, which may exceed @max, in which
 * case only the first @max were stored.
 */
guint gts_qface_vertices (GtsQFace * f, GtsVertex ** v, guint max)
{
  GtsQEdge * i;
  guint n = 0;

  g_return_val_if_fail (f != NULL, 0);
  g_return_val_if_fail (f->edge != NULL, 0);

  i = f->edge;
  do {
    if (n < max)
      v[n] = gts_qedge_org (i);
    n++;
    i = gts_qedge_lnext (i);
  } while (i != f->edge);
  return n;
}

/**
 * gts_qemesh_euler_characteristic:
 * @m: a #GtsQEMesh.
 *
 * Returns: V - E + F, counting hole faces as faces (so a sphere gives
 * 2 whether or not it has been cut open).
 */
gint gts_qemesh_euler_characteristic (GtsQEMesh * m)
{
  g_return_val_if_fail (m != NULL, 0);

  return (gint) g_hash_table_size (m->vertex_edge)
       - (gint) m->quads->len
       + (gint) m->faces->len;
}

/* ------------------------------------------------------------------ */
/* Validation                                                          */
/* ------------------------------------------------------------------ */

typedef struct {
  GtsQEMesh * m;
  gchar ** error;
  gboolean ok;
} CheckData;

static void check_fail (CheckData * d, const gchar * format, ...)
{
  va_list ap;

  if (d->ok && d->error != NULL) {
    va_start (ap, format);
    *d->error = g_strdup_vprintf (format, ap);
    va_end (ap);
  }
  d->ok = FALSE;
}

static void check_vertex_ring (gpointer key, gpointer value, gpointer data)
{
  CheckData * d = data;
  GtsVertex * v = key;
  GtsQEdge * start = value, * e;
  guint steps = 0, limit = 2 * d->m->quads->len + 1;

  if (!d->ok)
    return;
  e = start;
  do {
    if (gts_qedge_org (e) != v) {
      check_fail (d, "Onext ring of vertex (%g,%g,%g) contains an edge "
		  "with a different origin", POINT_ARGS (v));
      return;
    }
    if (e->flags & GTS_QEDGE_MARK) {
      check_fail (d, "Onext ring of vertex (%g,%g,%g) shares an edge with "
		  "another ring: the vertex is non-manifold",
		  POINT_ARGS (v));
      return;
    }
    e->flags |= GTS_QEDGE_MARK;
    e = gts_qedge_onext (e);
    if (++steps > limit) {
      check_fail (d, "runaway Onext ring at vertex (%g,%g,%g)",
		  POINT_ARGS (v));
      return;
    }
  } while (e != start);
}

static void clear_marks (GtsQEMesh * m)
{
  guint n, i;

  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];
    for (i = 0; i < 4; i++)
      q->e[i].flags &= ~GTS_QEDGE_MARK;
  }
}

static gboolean all_primal_marked (GtsQEMesh * m, guint * n_unmarked)
{
  guint n;

  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];
    if (!(q->e[0].flags & GTS_QEDGE_MARK) ||
	!(q->e[2].flags & GTS_QEDGE_MARK)) {
      *n_unmarked = n;
      return FALSE;
    }
  }
  return TRUE;
}

/**
 * gts_qemesh_is_ok:
 * @m: a #GtsQEMesh.
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * Checks the quad-edge axioms on every record, that each vertex owns
 * exactly one Onext ring and each face exactly one Lnext loop, that those
 * rings and loops together cover every edge once, and that every
 * mirrored #GtsEdge really joins the endpoints of its quad-edge.
 *
 * Returns: %TRUE if @m is a valid quad-edge mesh.
 */
gboolean gts_qemesh_is_ok (GtsQEMesh * m, gchar ** error)
{
  CheckData d;
  guint n, i, bad = 0;

  g_return_val_if_fail (m != NULL, FALSE);

  d.m = m;
  d.error = error;
  d.ok = TRUE;

  clear_marks (m);

  /* local axioms and payload sanity */
  for (n = 0; n < m->quads->len && d.ok; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];

    if (q->index != n)
      check_fail (&d, "quad-edge %u has a stale index", n);
    for (i = 0; i < 4 && d.ok; i++) {
      GtsQEdge * e = &q->e[i];

      if (e->idx != i || e->next == NULL)
	check_fail (&d, "quad-edge %u record %u is uninitialised", n, i);
      else if (gts_qedge_sym (gts_qedge_sym (e)) != e ||
	       gts_qedge_rot (gts_qedge_rot (gts_qedge_rot 
					     (gts_qedge_rot (e)))) != e)
	check_fail (&d, "Rot/Sym algebra broken at quad-edge %u", n);
      else if (gts_qedge_onext (gts_qedge_rot (gts_qedge_onext 
					       (gts_qedge_rot (e)))) != e)
	check_fail (&d, "axiom e.Rot.Onext.Rot.Onext = e fails at "
		    "quad-edge %u record %u", n, i);
    }
    if (d.ok && (q->e[0].data == NULL || q->e[2].data == NULL))
      check_fail (&d, "quad-edge %u has no origin/destination vertex", n);
    if (d.ok && q->edge != NULL) {
      GtsVertex * a = q->e[0].data, * b = q->e[2].data;
      GtsSegment * s = GTS_SEGMENT (q->edge);

      if (!((s->v1 == a && s->v2 == b) || (s->v1 == b && s->v2 == a)))
	check_fail (&d, "quad-edge %u does not match the endpoints of "
		    "its GtsEdge", n);
    }
  }

  /* vertex orbits */
  if (d.ok) {
    g_hash_table_foreach (m->vertex_edge, check_vertex_ring, &d);
    if (d.ok && !all_primal_marked (m, &bad))
      check_fail (&d, "quad-edge %u is on an Onext ring that no vertex "
		  "owns (non-manifold vertex?)", bad);
  }

  /* face orbits */
  clear_marks (m);
  for (n = 0; n < m->faces->len && d.ok; n++) {
    GtsQFace * f = m->faces->pdata[n];
    GtsQEdge * start = f->edge, * e;
    guint steps = 0, limit = 2 * m->quads->len + 1;

    if (f->index != n) {
      check_fail (&d, "face %u has a stale index", n);
      break;
    }
    if (start == NULL) {
      check_fail (&d, "face %u has no edge", n);
      break;
    }
    e = start;
    do {
      if (gts_qedge_left (e) != f) {
	check_fail (&d, "face %u: loop edge has a different left face", n);
	break;
      }
      if (e->flags & GTS_QEDGE_MARK) {
	check_fail (&d, "face %u: Lnext loop shares an edge with "
		    "another loop", n);
	break;
      }
      e->flags |= GTS_QEDGE_MARK;
      e = gts_qedge_lnext (e);
      if (++steps > limit) {
	check_fail (&d, "face %u: runaway Lnext loop", n);
	break;
      }
    } while (e != start);
  }
  if (d.ok && !all_primal_marked (m, &bad))
    check_fail (&d, "quad-edge %u belongs to no face loop", bad);

  clear_marks (m);
  return d.ok;
}

/* ------------------------------------------------------------------ */
/* GtsSurface -> GtsQEMesh                                             */
/* ------------------------------------------------------------------ */

static gint collect_face (gpointer f, gpointer list)
{
  *(GSList **) list = g_slist_prepend (*(GSList **) list, f);
  return 0;
}

/* Faces are numbered in an order that depends only on their geometry (and
 * each is started at its lowest vertex), not on the order in which the
 * surface happens to store them, which varies from run to run with the
 * addresses of the objects. Everything computed on the mesh by index
 * (crust and skeleton, terrain refinement) is then reproducible. */
typedef struct {
  GtsFace * f;
  gdouble k[9];            /* the vertices, starting at the lowest one */
} FaceRec;

static gint cmp_vertex_xyz (GtsPoint * a, GtsPoint * b)
{
  if (a->x != b->x) return a->x < b->x ? -1 : 1;
  if (a->y != b->y) return a->y < b->y ? -1 : 1;
  if (a->z != b->z) return a->z < b->z ? -1 : 1;
  return 0;
}

static gint cmp_face_rec (gconstpointer a, gconstpointer b)
{
  const FaceRec * p = *(FaceRec * const *) a, * q = *(FaceRec * const *) b;
  guint i;

  for (i = 0; i < 9; i++)
    if (p->k[i] != q->k[i])
      return p->k[i] < q->k[i] ? -1 : 1;
  return 0;
}

/* rotation putting the lowest vertex first */
static guint lowest_vertex (GtsVertex ** v)
{
  guint r = 0, k;

  for (k = 1; k < 3; k++)
    if (cmp_vertex_xyz (GTS_POINT (v[k]), GTS_POINT (v[r])) < 0)
      r = k;
  return r;
}

/**
 * gts_qemesh_new_from_surface:
 * @s: a #GtsSurface.
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * Builds the quad-edge mesh of @s. The result refers to the vertices,
 * edges and faces of @s without owning them, so it must not outlive them.
 *
 * Each #GtsEdge becomes one quad-edge, so the construction is linear in
 * the size of @s. Face orientation is taken from
 * gts_triangle_vertices_edges(). The surface must be a consistently
 * oriented 2-manifold, possibly with boundary: an edge shared by more
 * than two faces, two faces that traverse a shared edge in the same
 * direction, or a vertex whose faces do not form a single fan make the
 * conversion fail.
 *
 * Returns: a new #GtsQEMesh, or %NULL (with @error set) on failure.
 */
GtsQEMesh * gts_qemesh_new_from_surface (GtsSurface * s, gchar ** error)
{
  GtsQEMesh * m;
  GSList * faces = NULL, * i;
  GHashTable * quad_of, * bnd_out, * bnd_in;
  GPtrArray * bnd;
  GtsQEdge ** he;
  guint nf, fi, k, n;
  gboolean ok = FALSE;

  g_return_val_if_fail (s != NULL, NULL);

  if (error)
    *error = NULL;
  m = gts_qemesh_new ();
  m->surface = s;
  quad_of = g_hash_table_new (NULL, NULL);
  bnd_out = g_hash_table_new (NULL, NULL);
  bnd_in = g_hash_table_new (NULL, NULL);
  bnd = g_ptr_array_new ();

  gts_surface_foreach_face (s, collect_face, &faces);
  nf = g_slist_length (faces);
  {
    GPtrArray * recs = g_ptr_array_new ();
    GSList * l;
    guint j;

    for (l = faces; l; l = l->next) {
      FaceRec * fr = g_malloc (sizeof (FaceRec));
      GtsVertex * w[3];
      guint r;

      gts_triangle_vertices (GTS_TRIANGLE (l->data), &w[0], &w[1], &w[2]);
      r = lowest_vertex (w);
      for (j = 0; j < 3; j++) {
	GtsPoint * pt = GTS_POINT (w[(r + j) % 3]);
	fr->k[3*j] = pt->x; fr->k[3*j + 1] = pt->y; fr->k[3*j + 2] = pt->z;
      }
      fr->f = l->data;
      g_ptr_array_add (recs, fr);
    }
    g_ptr_array_sort (recs, cmp_face_rec);
    g_slist_free (faces);
    faces = NULL;
    for (j = recs->len; j > 0; j--) {
      faces = g_slist_prepend (faces, ((FaceRec *) recs->pdata[j - 1])->f);
      g_free (recs->pdata[j - 1]);
    }
    g_ptr_array_free (recs, TRUE);
  }
  he = g_malloc (3 * (nf + 1) * sizeof (GtsQEdge *));

  /* 1. one quad-edge per GtsEdge; attach vertex and face payloads */
  fi = 0;
  for (i = faces; i; i = i->next, fi++) {
    GtsFace * gf = i->data;
    GtsVertex * v[3];
    GtsEdge * ed[3];
    GtsQFace * qf;

    gts_triangle_vertices_edges (GTS_TRIANGLE (gf), NULL,
				 &v[0], &v[1], &v[2], &ed[0], &ed[1], &ed[2]);
    {
      guint r = lowest_vertex (v);

      if (r != 0) {                   /* start at the lowest vertex */
	GtsVertex * vv[3];
	GtsEdge * ee[3];

	for (k = 0; k < 3; k++) {     /* C89: no non-constant initializers */
	  vv[k] = v[k];
	  ee[k] = ed[k];
	}

	for (k = 0; k < 3; k++) {
	  v[k] = vv[(k + r) % 3];
	  ed[k] = ee[(k + r) % 3];
	}
      }
    }
    if (v[0] == v[1] || v[1] == v[2] || v[2] == v[0]) {
      set_error (error, "degenerate face with a repeated vertex at "
		 "(%g,%g,%g)", POINT_ARGS (v[0]));
      goto done;
    }
    qf = gts_qemesh_add_face (m, gf, FALSE);
    for (k = 0; k < 3; k++) {
      GtsVertex * from = v[k], * to = v[(k + 1) % 3];
      GtsQuadEdge * q = g_hash_table_lookup (quad_of, ed[k]);

      if (q == NULL) {
	q = quad_new (m);
	q->edge = ed[k];
	q->e[0].data = from;
	q->e[2].data = to;
	q->e[3].data = qf;            /* Left of e[0] */
	g_hash_table_insert (quad_of, ed[k], q);
	if (!g_hash_table_lookup (m->vertex_edge, from))
	  g_hash_table_insert (m->vertex_edge, from, &q->e[0]);
	if (!g_hash_table_lookup (m->vertex_edge, to))
	  g_hash_table_insert (m->vertex_edge, to, &q->e[2]);
	he[3*fi + k] = &q->e[0];
      }
      else {
	if (q->e[1].data != NULL) {
	  set_error (error, "non-manifold edge between (%g,%g,%g) and "
		     "(%g,%g,%g): more than two faces share it",
		     POINT_ARGS (from), POINT_ARGS (to));
	  goto done;
	}
	if (q->e[0].data == (gpointer) from) {
	  set_error (error, "inconsistent orientation: two faces traverse "
		     "the edge (%g,%g,%g)->(%g,%g,%g) in the same direction",
		     POINT_ARGS (from), POINT_ARGS (to));
	  goto done;
	}
	q->e[1].data = qf;            /* Left of e[2] */
	he[3*fi + k] = &q->e[2];
      }
    }
  }

  /* 2. wire Onext for the faces: Onext(b) = Sym(a) where b = Lnext(a) */
  for (fi = 0; fi < nf; fi++) {
    for (k = 0; k < 3; k++) {
      GtsQEdge * a = he[3*fi + k];
      GtsQEdge * b = he[3*fi + (k + 1) % 3];

      b->next = gts_qedge_sym (a);
      gts_qedge_inv_rot (a)->next = gts_qedge_inv_rot (b);
    }
    ((GtsQFace *) m->faces->pdata[fi])->edge = he[3*fi];
  }

  /* 3. boundary half-edges: those with no face on their left */
  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];

    if (q->e[1].data == NULL) {
      GtsQEdge * b = &q->e[2];
      GtsVertex * org = b->data, * dest = q->e[0].data;

      if (g_hash_table_lookup (bnd_out, org) ||
	  g_hash_table_lookup (bnd_in, dest)) {
	GtsVertex * bad = g_hash_table_lookup (bnd_out, org) ? org : dest;
	set_error (error, "non-manifold vertex at (%g,%g,%g): the "
		   "boundary pinches here", POINT_ARGS (bad));
	goto done;
      }
      g_hash_table_insert (bnd_out, org, b);
      g_hash_table_insert (bnd_in, dest, dest);
      g_ptr_array_add (bnd, b);
    }
  }
  for (n = 0; n < bnd->len; n++) {
    GtsQEdge * a = bnd->pdata[n];
    GtsQEdge * b = g_hash_table_lookup (bnd_out, gts_qedge_dest (a));

    if (b == NULL) {
      set_error (error, "open boundary at (%g,%g,%g) cannot be closed",
		 POINT_ARGS (gts_qedge_dest (a)));
      goto done;
    }
    b->next = gts_qedge_sym (a);
    gts_qedge_inv_rot (a)->next = gts_qedge_inv_rot (b);
  }
  for (n = 0; n < bnd->len; n++) {
    GtsQEdge * a = bnd->pdata[n];

    if (gts_qedge_inv_rot (a)->data == NULL)
      gts_qface_set_loop (gts_qemesh_add_face (m, NULL, TRUE), a);
  }

  /* 4. reject whatever the local rules cannot see (e.g. two closed
   *    surfaces touching at one vertex) */
  ok = gts_qemesh_is_ok (m, error);

 done:
  g_hash_table_destroy (quad_of);
  g_hash_table_destroy (bnd_out);
  g_hash_table_destroy (bnd_in);
  g_ptr_array_free (bnd, TRUE);
  g_slist_free (faces);
  g_free (he);
  if (!ok) {
    gts_qemesh_destroy (m);
    return NULL;
  }
  return m;
}

/* ------------------------------------------------------------------ */
/* Edge swap                                                           */
/* ------------------------------------------------------------------ */

/**
 * gts_qemesh_edge_swap:
 * @m: a #GtsQEMesh.
 * @e: a #GtsQEdge of @m.
 *
 * Flips the diagonal @e of the quadrilateral formed by the two triangles
 * on either side of it (the Swap operator of Guibas & Stolfi, with
 * payload maintenance). @e keeps its identity but is re-directed from
 * the apex of its right triangle to the apex of its left triangle; each
 * of the two #GtsQFace records keeps its identity and takes over the
 * new triangle on its side. The #GtsEdge mirrored by @e, if any, is
 * dropped (set to %NULL) since it no longer matches.
 *
 * The flip is refused, leaving @m unchanged, if @e is a boundary edge,
 * if either neighbouring face is not a triangle, or if the two apexes
 * coincide or are already joined by an edge (the flip would create a
 * double edge). Geometry is not examined: a flip across a non-convex
 * quadrilateral produces a topologically valid but folded mesh.
 *
 * The change is only visible to the #GtsSurface after
 * gts_qemesh_update_surface().
 *
 * Returns: %TRUE if the edge was flipped.
 */
gboolean gts_qemesh_edge_swap (GtsQEMesh * m, GtsQEdge * e)
{
  GtsQEdge * s, * l1, * l2, * r1, * r2, * a, * b, * i;
  GtsQFace * f1, * f2;
  GtsVertex * va, * vb, * vc, * vd;

  g_return_val_if_fail (m != NULL, FALSE);
  g_return_val_if_fail (e != NULL, FALSE);

  if (e->idx & 1)               /* a dual record: use the primal it leads to */
    e = gts_qedge_rot (e);
  s = gts_qedge_sym (e);
  f1 = gts_qedge_left (e);
  f2 = gts_qedge_left (s);
  if (f1 == NULL || f2 == NULL || f1 == f2 ||
      (f1->flags & GTS_QFACE_HOLE) || (f2->flags & GTS_QFACE_HOLE))
    return FALSE;

  /* both neighbouring faces must be triangles */
  l1 = gts_qedge_lnext (e);
  l2 = gts_qedge_lnext (l1);
  r1 = gts_qedge_lnext (s);
  r2 = gts_qedge_lnext (r1);
  if (l1 == e || l2 == e || gts_qedge_lnext (l2) != e ||
      r1 == s || r2 == s || gts_qedge_lnext (r2) != s)
    return FALSE;

  va = gts_qedge_org (e);
  vb = gts_qedge_org (s);
  vd = gts_qedge_dest (l1);     /* apex of the left triangle  (a,b,d) */
  vc = gts_qedge_dest (r1);     /* apex of the right triangle (b,a,c) */
  if (vc == vd)
    return FALSE;

  /* c and d must not be adjacent already */
  i = gts_qedge_sym (r1);       /* c -> a, leaves c */
  do {
    if (gts_qedge_dest (i) == vd)
      return FALSE;
    i = gts_qedge_onext (i);
  } while (i != gts_qedge_sym (r1));

  /* Guibas & Stolfi, Swap() */
  a = gts_qedge_oprev (e);
  b = gts_qedge_oprev (s);
  gts_qedge_splice (e, a);
  gts_qedge_splice (s, b);
  gts_qedge_splice (e, gts_qedge_lnext (a));
  gts_qedge_splice (s, gts_qedge_lnext (b));
  e->data = gts_qedge_dest (a);
  s->data = gts_qedge_dest (b);

  /* payload: the left loop of e is now (c,d,a), the right one (d,c,b) */
  gts_qface_set_loop (f1, e);
  gts_qface_set_loop (f2, s);
  g_hash_table_insert (m->vertex_edge, va, a);
  g_hash_table_insert (m->vertex_edge, vb, b);
  g_hash_table_insert (m->vertex_edge, vc, e);
  g_hash_table_insert (m->vertex_edge, vd, s);
  GTS_QUADEDGE (e)->edge = NULL;
  return TRUE;
}

/* ------------------------------------------------------------------ */
/* GtsQEMesh -> GtsSurface                                             */
/* ------------------------------------------------------------------ */

static gboolean qface_triangle (GtsQFace * f, GtsVertex ** v)
{
  GtsQEdge * e = f->edge, * l1, * l2;

  l1 = gts_qedge_lnext (e);
  l2 = gts_qedge_lnext (l1);
  if (l1 == e || l2 == e || gts_qedge_lnext (l2) != e)
    return FALSE;
  v[0] = gts_qedge_org (e);
  v[1] = gts_qedge_org (l1);
  v[2] = gts_qedge_org (l2);
  return TRUE;
}

/* Does face @gf have vertices @v as a cyclic permutation, same sense? */
static gboolean same_loop (GtsFace * gf, GtsVertex ** v)
{
  GtsVertex * u1, * u2, * u3;

  gts_triangle_vertices (GTS_TRIANGLE (gf), &u1, &u2, &u3);
  return (u1 == v[0] && u2 == v[1] && u3 == v[2]) ||
         (u1 == v[1] && u2 == v[2] && u3 == v[0]) ||
         (u1 == v[2] && u2 == v[0] && u3 == v[1]);
}

static GtsEdge * edge_between (GtsSurface * s, GtsVertex * a, GtsVertex * b)
{
  GtsSegment * seg = gts_vertices_are_connected (a, b);

  if (seg && GTS_IS_EDGE (seg))
    return GTS_EDGE (seg);
  return gts_edge_new (s->edge_class, a, b);
}

static gint collect_unkept (gpointer f, gpointer data)
{
  gpointer * info = data;

  if (!g_hash_table_lookup (info[0], f))
    *(GSList **) info[1] = g_slist_prepend (*(GSList **) info[1], f);
  return 0;
}

/**
 * gts_qemesh_update_surface:
 * @m: a #GtsQEMesh.
 * @s: a #GtsSurface, usually the one @m was built from.
 * @error: location for an error message (to be freed with g_free()),
 * or %NULL. *@error must be %NULL on entry.
 *
 * Makes @s contain exactly the faces of @m. A face of @m whose
 * #GtsQFace->face is already in @s with the same oriented vertices is
 * left untouched (so attributes attached to it survive); every other
 * face of @m gets a new #GtsFace, reusing existing #GtsEdge objects
 * between its vertices where possible; faces of @s that @m no longer
 * has are removed. Afterwards the #GtsQFace->face and #GtsQuadEdge->edge
 * pointers of @m are refreshed.
 *
 * All faces of @m (hole faces excepted) must be triangles; this is
 * checked before @s is modified. The vertices of @m must be alive and
 * still used by at least one face that remains in @s, otherwise GTS
 * destroys them as floating vertices. Apart from the above, @m should
 * pass gts_qemesh_is_ok(), and must not contain two faces with the same
 * vertices.
 *
 * Returns: %TRUE on success.
 */
gboolean gts_qemesh_update_surface (GtsQEMesh * m, GtsSurface * s,
				    gchar ** error)
{
  GSList * todo = NULL, * stale = NULL, * i;
  GHashTable * kept;
  gpointer info[2];
  guint n;

  g_return_val_if_fail (m != NULL, FALSE);
  g_return_val_if_fail (s != NULL, FALSE);

  if (error)
    *error = NULL;
  kept = g_hash_table_new (NULL, NULL);

  /* 1. classify faces; nothing is modified until every face is known
   *    to be a triangle */
  for (n = 0; n < m->faces->len; n++) {
    GtsQFace * f = m->faces->pdata[n];
    GtsVertex * v[3];

    if (f->flags & GTS_QFACE_HOLE)
      continue;
    if (!qface_triangle (f, v)) {
      set_error (error, "face %u has %u vertices; only triangles can be "
		 "written to a GtsSurface", n, gts_qedge_face_size (f->edge));
      g_slist_free (todo);
      g_hash_table_destroy (kept);
      return FALSE;
    }
    if (f->face != NULL && gts_face_has_parent_surface (f->face, s) &&
	same_loop (f->face, v))
      g_hash_table_insert (kept, f->face, f->face);
    else
      todo = g_slist_prepend (todo, f);
  }

  /* 2. add the new faces before removing anything, so that shared edges
   *    and vertices are never left floating (and thus destroyed) */
  for (i = todo; i; i = i->next) {
    GtsQFace * f = i->data;
    GtsVertex * v[3];
    GtsEdge * e1, * e2, * e3;
    GtsFace * gf;

    qface_triangle (f, v);
    e1 = edge_between (s, v[0], v[1]);
    e2 = edge_between (s, v[1], v[2]);
    e3 = edge_between (s, v[2], v[0]);
    gf = gts_face_new (s->face_class, e1, e2, e3);
    gts_surface_add_face (s, gf);
    f->face = gf;
    g_hash_table_insert (kept, gf, gf);
  }

  /* 3. drop the faces of s that m no longer has */
  info[0] = kept;
  info[1] = &stale;
  gts_surface_foreach_face (s, collect_unkept, info);
  for (i = stale; i; i = i->next)
    gts_surface_remove_face (s, i->data);

  /* 4. refresh the mirrored GtsEdge pointers */
  for (n = 0; n < m->quads->len; n++) {
    GtsQuadEdge * q = m->quads->pdata[n];
    GtsSegment * seg = gts_vertices_are_connected (q->e[0].data, 
						   q->e[2].data);

    q->edge = (seg && GTS_IS_EDGE (seg)) ? GTS_EDGE (seg) : NULL;
  }
  m->surface = s;

  g_slist_free (todo);
  g_slist_free (stale);
  g_hash_table_destroy (kept);
  return TRUE;
}
