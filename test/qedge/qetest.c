/* Tests for the quad-edge extension of GTS (src/qedge.c).
 *
 * usage: qetest [directory containing the .gts sample surfaces]
 *
 * Three kinds of checks:
 *  - hand-built surfaces whose topology is known in advance;
 *  - invalid surfaces, which must be rejected with a message;
 *  - real surfaces, where the quad-edge mesh is compared with GTS's own
 *    face-based structures and gts_qemesh_edge_swap() is compared with
 *    GTS's gts_edge_swap() applied to an identical copy.
 */
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "qegts.h"

static int nchecks = 0, nfail = 0;

#define CHECK(cond, ...) do { \
  nchecks++; \
  if (!(cond)) { nfail++; printf ("  FAIL (%s:%d) %s: ", __FILE__, __LINE__, #cond); \
    printf (__VA_ARGS__); printf ("\n"); } \
} while (0)

/* ---------------------------------------------------------------- */
/* surface construction helpers                                      */
/* ---------------------------------------------------------------- */

static GtsSurface * new_surface (void)
{
  return gts_surface_new (gts_surface_class (), gts_face_class (),
			  gts_edge_class (), gts_vertex_class ());
}

static GtsEdge * get_edge (GtsSurface * s, GtsVertex * a, GtsVertex * b)
{
  GtsSegment * seg = gts_vertices_are_connected (a, b);
  return (seg && GTS_IS_EDGE (seg)) ? GTS_EDGE (seg)
                                    : gts_edge_new (s->edge_class, a, b);
}

/* triangles are loops (a,b,c): edges are given in that order so that
 * gts_triangle_vertices() returns the same cyclic order */
static GtsSurface * build (guint nv, const gdouble * xyz, 
			   guint nt, const guint * tri)
{
  GtsSurface * s = new_surface ();
  GtsVertex ** v = g_malloc (nv * sizeof (GtsVertex *));
  guint i;

  for (i = 0; i < nv; i++)
    v[i] = gts_vertex_new (s->vertex_class, 
			   xyz[3*i], xyz[3*i + 1], xyz[3*i + 2]);
  for (i = 0; i < nt; i++) {
    GtsVertex * a = v[tri[3*i]], * b = v[tri[3*i + 1]], * c = v[tri[3*i + 2]];
    gts_surface_add_face (s, gts_face_new (s->face_class,
					   get_edge (s, a, b),
					   get_edge (s, b, c),
					   get_edge (s, c, a)));
  }
  /* GTS only frees vertices through their edges: drop unused ones */
  for (i = 0; i < nv; i++)
    if (v[i]->segments == NULL)
      gts_object_destroy (GTS_OBJECT (v[i]));
  g_free (v);
  return s;
}

static GtsSurface * build_grid (guint n)
{
  guint nv = (n + 1) * (n + 1), nt = 2 * n * n, i, j, k = 0;
  gdouble * xyz = g_malloc (3 * nv * sizeof (gdouble));
  guint * tri = g_malloc (3 * nt * sizeof (guint));
  GtsSurface * s;

  for (j = 0; j <= n; j++)
    for (i = 0; i <= n; i++) {
      xyz[3*(j*(n + 1) + i) + 0] = i;
      xyz[3*(j*(n + 1) + i) + 1] = j;
      xyz[3*(j*(n + 1) + i) + 2] = 0.1*((i*7 + j*3) % 5);  /* distinct */
    }
  for (j = 0; j < n; j++)
    for (i = 0; i < n; i++) {
      guint a = j*(n + 1) + i, b = a + 1, c = b + n + 1, d = a + n + 1;
      tri[k++] = a; tri[k++] = b; tri[k++] = c;
      tri[k++] = a; tri[k++] = c; tri[k++] = d;
    }
  s = build (nv, xyz, nt, tri);
  g_free (xyz); g_free (tri);
  return s;
}

static GtsSurface * read_surface (const char * path)
{
  FILE * fp = fopen (path, "r");
  GtsSurface * s;
  GtsFile * gf;

  if (fp == NULL)
    return NULL;
  s = new_surface ();
  gf = gts_file_new (fp);
  if (gts_surface_read (s, gf)) {
    gts_file_destroy (gf);
    fclose (fp);
    gts_object_destroy (GTS_OBJECT (s));
    return NULL;
  }
  gts_file_destroy (gf);
  fclose (fp);
  return s;
}

/* ---------------------------------------------------------------- */
/* generic consistency checks between the two representations         */
/* ---------------------------------------------------------------- */

static gboolean cyclic_equal (GtsVertex ** a, GtsVertex ** b)
{
  guint r;
  for (r = 0; r < 3; r++)
    if (a[0] == b[r] && a[1] == b[(r + 1) % 3] && a[2] == b[(r + 2) % 3])
      return TRUE;
  return FALSE;
}

/* every real face of the mesh mirrors its GtsFace exactly */
static void check_faces_match (GtsQEMesh * m, const char * name)
{
  guint n, real = 0, holes = 0, bad = 0;

  for (n = 0; n < m->faces->len; n++) {
    GtsQFace * f = m->faces->pdata[n];
    if (f->flags & GTS_QFACE_HOLE) {
      holes++;
      if (f->face != NULL) bad++;
    }
    else {
      GtsVertex * q[3], * g[3];
      real++;
      if (gts_qface_vertices (f, q, 3) != 3) { bad++; continue; }
      gts_triangle_vertices (GTS_TRIANGLE (f->face), &g[0], &g[1], &g[2]);
      if (!cyclic_equal (q, g)) bad++;
    }
  }
  CHECK (bad == 0, "%s: %u faces disagree with GTS", name, bad);
  CHECK (real == gts_surface_face_number (m->surface),
	 "%s: %u real faces vs %u in surface", name, real,
	 gts_surface_face_number (m->surface));
}

static guint count_boundary_loops (GtsQEMesh * m)
{
  guint n, h = 0;
  for (n = 0; n < m->faces->len; n++)
    if (((GtsQFace *) m->faces->pdata[n])->flags & GTS_QFACE_HOLE)
      h++;
  return h;
}

/* ---------------------------------------------------------------- */
/* tests                                                              */
/* ---------------------------------------------------------------- */

static void test_primitives (void)
{
  GtsQEMesh * m = gts_qemesh_new ();
  GtsVertex * a = gts_vertex_new (gts_vertex_class (), 0, 0, 0);
  GtsVertex * b = gts_vertex_new (gts_vertex_class (), 1, 0, 0);
  GtsVertex * c = gts_vertex_new (gts_vertex_class (), 0, 1, 0);
  GtsQEdge * e1, * e2;

  printf ("primitives (MakeEdge / Splice / DeleteEdge)\n");
  e1 = gts_qemesh_make_edge (m, a, b);
  e2 = gts_qemesh_make_edge (m, a, c);
  CHECK (gts_qedge_onext (e1) == e1 && gts_qedge_oprev (e1) == e1,
	 "isolated edge must be alone on its ring");
  CHECK (gts_qedge_dest (e1) == b && gts_qedge_org (e1) == a, "payload");
  CHECK (gts_qedge_sym (gts_qedge_sym (e1)) == e1, "Sym is an involution");
  CHECK (gts_qedge_rot (gts_qedge_rot (e1)) == gts_qedge_sym (e1),
	 "Rot^2 = Sym");

  gts_qedge_splice (e1, e2);                 /* join the two origins */
  CHECK (gts_qedge_onext (e1) == e2 && gts_qedge_onext (e2) == e1,
	 "splice must merge the two rings");
  CHECK (gts_qedge_valence (e1) == 2, "valence 2 after splice");
  /* two isolated vertex rings of one edge each have no face loops yet,
   * so is_ok must complain about the missing faces */
  CHECK (gts_qemesh_is_ok (m, NULL) == FALSE, "mesh without faces is invalid");

  gts_qemesh_delete_edge (m, e2);
  CHECK (gts_qedge_onext (e1) == e1, "delete must restore the ring");
  CHECK (m->quads->len == 1, "one quad-edge left");
  gts_qemesh_destroy (m);
  gts_object_destroy (GTS_OBJECT (a));
  gts_object_destroy (GTS_OBJECT (b));
  gts_object_destroy (GTS_OBJECT (c));
}

static void test_tetrahedron (void)
{
  static const gdouble xyz[] = {0,0,0, 1,0,0, 0,1,0, 0,0,1};
  static const guint tri[] = {0,2,1,  0,1,3,  1,2,3,  0,3,2};
  GtsSurface * s = build (4, xyz, 4, tri);
  gchar * err = NULL;
  GtsQEMesh * m = gts_qemesh_new_from_surface (s, &err);
  guint n;

  printf ("tetrahedron\n");
  CHECK (m != NULL, "build failed: %s", err ? err : "?");
  if (m) {
    CHECK (gts_qemesh_is_ok (m, &err), "is_ok: %s", err ? err : "?");
    CHECK (m->quads->len == 6, "6 edges, got %u", m->quads->len);
    CHECK (count_boundary_loops (m) == 0, "closed surface has no holes");
    CHECK (gts_qemesh_euler_characteristic (m) == 2, "Euler = 2");
    for (n = 0; n < m->quads->len; n++) {
      GtsQEdge * e = &((GtsQuadEdge *) m->quads->pdata[n])->e[0];
      CHECK (gts_qedge_valence (e) == 3, "valence 3");
      CHECK (gts_qedge_face_size (e) == 3, "triangles");
      CHECK (gts_qedge_left (e) != gts_qedge_right (e), "two distinct faces");
    }
    check_faces_match (m, "tetrahedron");
    gts_qemesh_destroy (m);
  }
  gts_object_destroy (GTS_OBJECT (s));
}

static void test_grid (void)
{
  GtsSurface * s = build_grid (4);
  gchar * err = NULL;
  GtsQEMesh * m = gts_qemesh_new_from_surface (s, &err);
  guint n, hole_size = 0;

  printf ("open 4x4 grid (boundary)\n");
  CHECK (m != NULL, "build failed: %s", err ? err : "?");
  if (m) {
    CHECK (gts_qemesh_is_ok (m, &err), "is_ok: %s", err ? err : "?");
    CHECK (m->quads->len == 3*16 + 2*4, "edge count %u", m->quads->len);
    CHECK (count_boundary_loops (m) == 1, "one boundary loop");
    CHECK (gts_qemesh_euler_characteristic (m) == 2, "Euler = 2 with cap");
    for (n = 0; n < m->faces->len; n++) {
      GtsQFace * f = m->faces->pdata[n];
      if (f->flags & GTS_QFACE_HOLE)
	hole_size = gts_qedge_face_size (f->edge);
    }
    CHECK (hole_size == 16, "boundary loop of 16 edges, got %u", hole_size);
    check_faces_match (m, "grid");
    gts_qemesh_destroy (m);
  }
  gts_object_destroy (GTS_OBJECT (s));
}

static void test_rejects (void)
{
  static const gdouble xyz[] = {0,0,0, 1,0,0, 0,1,0, 0,0,1, 1,1,1, 2,2,2, 3,3,3};
  static const guint nonmanifold[] = {0,1,2,  1,0,3,  0,1,4};
  static const guint flipped[]     = {0,1,2,  0,1,3};
  static const guint pinch[]       = {0,1,2,  0,3,4};
  /* two closed tetrahedra sharing vertex 0 */
  static const guint twotetra[]    = {0,2,1, 0,1,3, 1,2,3, 0,3,2,
				      0,5,4, 0,4,6, 4,5,6, 0,6,5};
  const struct { const char * name; guint nt; const guint * t; } c[] = {
    {"edge shared by 3 faces",      3, nonmanifold},
    {"inconsistent orientation",    2, flipped},
    {"boundary pinch at a vertex",  2, pinch},
    {"closed surfaces touching at a vertex", 8, twotetra},
  };
  guint i;

  printf ("invalid surfaces must be rejected\n");
  for (i = 0; i < sizeof (c) / sizeof (c[0]); i++) {
    GtsSurface * s = build (7, xyz, c[i].nt, c[i].t);
    gchar * err = NULL;
    GtsQEMesh * m = gts_qemesh_new_from_surface (s, &err);

    CHECK (m == NULL && err != NULL, "'%s' was accepted", c[i].name);
    printf ("  %-40s -> %s\n", c[i].name, err ? err : "(accepted!)");
    if (m) gts_qemesh_destroy (m);
    g_free (err);
    gts_object_destroy (GTS_OBJECT (s));
  }
}

/* oriented triangle -> string key, rotated to start at the smallest vertex */
static gchar * tri_key (GtsFace * f)
{
  GtsVertex * v[3];
  gchar * k[3], * best = NULL, * out;
  guint r, i;

  gts_triangle_vertices (GTS_TRIANGLE (f), &v[0], &v[1], &v[2]);
  for (i = 0; i < 3; i++)
    k[i] = g_strdup_printf ("%.9g,%.9g,%.9g", GTS_POINT (v[i])->x,
			    GTS_POINT (v[i])->y, GTS_POINT (v[i])->z);
  for (r = 0; r < 3; r++) {
    gchar * c = g_strdup_printf ("%s|%s|%s", k[r], k[(r + 1) % 3],
				 k[(r + 2) % 3]);
    if (best == NULL || strcmp (c, best) < 0) { g_free (best); best = c; }
    else g_free (c);
  }
  out = best;
  for (i = 0; i < 3; i++) g_free (k[i]);
  return out;
}

static gint collect_key (gpointer f, gpointer data)
{
  g_ptr_array_add (data, tri_key (f));
  return 0;
}

static gint cmp_str (gconstpointer a, gconstpointer b)
{
  return strcmp (*(gchar * const *) a, *(gchar * const *) b);
}

static GPtrArray * triangle_set (GtsSurface * s)
{
  GPtrArray * a = g_ptr_array_new ();
  gts_surface_foreach_face (s, collect_key, a);
  g_ptr_array_sort (a, cmp_str);
  return a;
}

static gboolean same_sets (GPtrArray * a, GPtrArray * b)
{
  guint i;
  if (a->len != b->len) return FALSE;
  for (i = 0; i < a->len; i++)
    if (strcmp (a->pdata[i], b->pdata[i])) return FALSE;
  return TRUE;
}

static void free_set (GPtrArray * a)
{
  guint i;
  for (i = 0; i < a->len; i++) g_free (a->pdata[i]);
  g_ptr_array_free (a, TRUE);
}

static gchar * vkey (GtsVertex * v)
{
  return g_strdup_printf ("%.9g,%.9g,%.9g", GTS_POINT (v)->x,
			  GTS_POINT (v)->y, GTS_POINT (v)->z);
}

static gint collect_vertex (gpointer v, gpointer data)
{
  g_ptr_array_add (data, v);
  return 0;
}

/* find the edge a -> b leaving a in the mesh, or NULL */
static GtsQEdge * find_edge (GtsQEMesh * m, GtsVertex * a, GtsVertex * b)
{
  GtsQEdge * s = gts_qemesh_vertex_edge (m, a), * i = s;

  if (s == NULL) return NULL;
  do {
    if (gts_qedge_dest (i) == b) return i;
    i = gts_qedge_onext (i);
  } while (i != s);
  return NULL;
}

/* Applies the same sequence of edge swaps to (a) a quad-edge mesh of
 * surface s1 and (b) GTS's face-based gts_edge_swap() on surface s2, an
 * identical copy, then requires the same triangles. */
static void swap_comparison (const char * name, GtsSurface * s1, 
			     GtsSurface * s2, guint stride)
{
  GtsQEMesh * m;
  GPtrArray * v1 = g_ptr_array_new (), * v2 = g_ptr_array_new ();
  GHashTable * by_key = g_hash_table_new (g_str_hash, g_str_equal);
  GPtrArray * sets1, * sets2;
  gchar * err = NULL;
  guint n, i, tried = 0, swapped = 0, dup = 0;
  gint chi0 = 0;
  clock_t t0;

  gts_surface_foreach_vertex (s1, collect_vertex, v1);
  gts_surface_foreach_vertex (s2, collect_vertex, v2);
  for (i = 0; i < v2->len; i++) {
    gchar * k = vkey (v2->pdata[i]);
    if (g_hash_table_lookup (by_key, k)) dup++;
    g_hash_table_insert (by_key, k, v2->pdata[i]);
  }
  CHECK (dup == 0, "%s: %u duplicate vertex coordinates", name, dup);
  CHECK (v1->len == v2->len, "%s: copies differ", name);

  m = gts_qemesh_new_from_surface (s1, &err);
  CHECK (m != NULL, "%s: build failed: %s", name, err ? err : "?");
  if (m == NULL) goto out;
  chi0 = gts_qemesh_euler_characteristic (m);

  /* candidate edges: every stride-th quad-edge, identified by endpoints */
  {
    guint ncand = m->quads->len / stride;
    GtsVertex ** ca = g_malloc (ncand * sizeof (GtsVertex *));
    GtsVertex ** cb = g_malloc (ncand * sizeof (GtsVertex *));

    for (n = 0; n < ncand; n++) {
      GtsQuadEdge * q = m->quads->pdata[n * stride];
      ca[n] = gts_qedge_org (&q->e[0]);
      cb[n] = gts_qedge_org (&q->e[2]);
    }
    t0 = clock ();
    for (n = 0; n < ncand; n++) {
      GtsQEdge * e = find_edge (m, ca[n], cb[n]);
      gchar * ka, * kb;
      GtsVertex * a2, * b2;
      GtsSegment * seg;

      tried++;
      if (e == NULL || !gts_qemesh_edge_swap (m, e))
	continue;                       /* refused: skip in both */
      ka = vkey (ca[n]); kb = vkey (cb[n]);
      a2 = g_hash_table_lookup (by_key, ka);
      b2 = g_hash_table_lookup (by_key, kb);
      g_free (ka); g_free (kb);
      seg = gts_vertices_are_connected (a2, b2);
      CHECK (seg != NULL && GTS_IS_EDGE (seg), "%s: edge missing in copy",
	     name);
      if (seg && GTS_IS_EDGE (seg)) {
	gts_edge_swap (GTS_EDGE (seg), s2);
	swapped++;
      }
    }
    g_free (ca); g_free (cb);
  }
  printf ("  %-22s %u candidate edges, %u swapped (%.1f ms for the "
	  "quad-edge side incl. lookups)\n", name, tried, swapped,
	  1000.0 * (clock () - t0) / CLOCKS_PER_SEC);
  CHECK (swapped > 0, "%s: no swap happened, test is vacuous", name);

  /* the mesh itself must still be a valid quad-edge mesh */
  CHECK (gts_qemesh_is_ok (m, &err), "%s: is_ok after swaps: %s", name,
	 err ? err : "?");
  CHECK (gts_qemesh_euler_characteristic (m) == chi0,
	 "%s: a swap must preserve the Euler characteristic", name);

  /* write back and compare with GTS's own result */
  CHECK (gts_qemesh_update_surface (m, s1, &err), "%s: update failed: %s",
	 name, err ? err : "?");
  sets1 = triangle_set (s1);
  sets2 = triangle_set (s2);
  CHECK (same_sets (sets1, sets2),
	 "%s: quad-edge swaps and gts_edge_swap() give different surfaces "
	 "(%u vs %u triangles)", name, sets1->len, sets2->len);
  free_set (sets1);
  free_set (sets2);

  /* the surface must be sound, and a fresh conversion must agree with m */
  CHECK (gts_surface_is_orientable (s1), "%s: result not orientable", name);
  CHECK (gts_surface_face_number (s1) == gts_surface_face_number (s2),
	 "%s: face count", name);
  CHECK (gts_surface_edge_number (s1) == gts_surface_edge_number (s2),
	 "%s: edge count", name);
  check_faces_match (m, name);
  {
    gint chi = gts_qemesh_euler_characteristic (m);
    GtsQEMesh * m2 = gts_qemesh_new_from_surface (s1, &err);
    CHECK (m2 != NULL, "%s: rebuild failed: %s", name, err ? err : "?");
    if (m2) {
      CHECK (gts_qemesh_is_ok (m2, &err), "%s: rebuilt mesh: %s", name,
	     err ? err : "?");
      CHECK (m2->quads->len == m->quads->len, "%s: edge count", name);
      CHECK (gts_qemesh_euler_characteristic (m2) == chi, "%s: Euler", name);
      gts_qemesh_destroy (m2);
    }
  }
  gts_qemesh_destroy (m);

 out:
  g_hash_table_foreach (by_key, (GHFunc) g_free, NULL);
  g_hash_table_destroy (by_key);
  g_ptr_array_free (v1, TRUE);
  g_ptr_array_free (v2, TRUE);
}

static void test_swap_grid (void)
{
  printf ("edge swap vs gts_edge_swap(): 8x8 grid\n");
  {
    GtsSurface * a = build_grid (8), * b = build_grid (8);
    swap_comparison ("grid 8x8", a, b, 3);
    gts_object_destroy (GTS_OBJECT (a));
    gts_object_destroy (GTS_OBJECT (b));
  }
}

/* Real surfaces: the mesh must agree with GTS's own counters. */
static void test_file (const char * dir, const char * file, gboolean swaps)
{
  gchar * path = g_strconcat (dir, "/", file, NULL);
  GtsSurface * s = read_surface (path);
  gchar * err = NULL;
  GtsQEMesh * m;
  clock_t t0;
  gboolean gts_ok;

  if (s == NULL) {
    printf ("%s: cannot read, skipped\n", file);
    g_free (path);
    return;
  }
  gts_ok = gts_surface_is_manifold (s) && gts_surface_is_orientable (s);
  t0 = clock ();
  m = gts_qemesh_new_from_surface (s, &err);
  printf ("%s: V=%u E=%u F=%u  GTS manifold+orientable=%s  ", file,
	  gts_surface_vertex_number (s), gts_surface_edge_number (s),
	  gts_surface_face_number (s), gts_ok ? "yes" : "no");
  if (m == NULL) {
    printf ("quad-edge: rejected (%s)\n", err ? err : "?");
    CHECK (!gts_ok, "%s: GTS says manifold+orientable but conversion "
	   "failed: %s", file, err ? err : "?");
  }
  else {
    printf ("quad-edge: ok, %.1f ms, holes=%u, Euler=%d\n",
	    1000.0 * (clock () - t0) / CLOCKS_PER_SEC,
	    count_boundary_loops (m), gts_qemesh_euler_characteristic (m));
    CHECK (gts_ok, "%s: conversion succeeded but GTS says otherwise", file);
    CHECK (gts_qemesh_is_ok (m, &err), "%s: is_ok: %s", file,
	   err ? err : "?");
    CHECK (m->quads->len == gts_surface_edge_number (s),
	   "%s: %u quad-edges vs %u GtsEdges", file, m->quads->len,
	   gts_surface_edge_number (s));
    CHECK (g_hash_table_size (m->vertex_edge) == gts_surface_vertex_number (s),
	   "%s: vertex count", file);
    check_faces_match (m, file);

    /* a no-op write-back must keep every GtsFace object */
    {
      GPtrArray * before = triangle_set (s);
      guint nf = gts_surface_face_number (s), n, same = 0;
      GtsFace ** old = g_malloc (nf * sizeof (GtsFace *)), * f;

      for (n = 0; n < m->faces->len; n++) {
	GtsQFace * q = m->faces->pdata[n];
	if (!(q->flags & GTS_QFACE_HOLE)) old[same++] = q->face;
      }
      CHECK (gts_qemesh_update_surface (m, s, &err), "update: %s",
	     err ? err : "?");
      for (n = 0, nf = 0; n < m->faces->len; n++) {
	GtsQFace * q = m->faces->pdata[n];
	if (!(q->flags & GTS_QFACE_HOLE)) {
	  f = old[nf++];
	  CHECK (q->face == f, "%s: no-op update replaced a GtsFace", file);
	  if (q->face != f) break;
	}
      }
      {
	GPtrArray * after = triangle_set (s);
	CHECK (same_sets (before, after), "%s: no-op update changed surface",
	       file);
	free_set (after);
      }
      free_set (before);
      g_free (old);
    }
    gts_qemesh_destroy (m);

    if (swaps) {
      GtsSurface * s2 = read_surface (path);
      swap_comparison (file, s, s2, 4);
      gts_object_destroy (GTS_OBJECT (s2));
    }
  }
  g_free (err);
  gts_object_destroy (GTS_OBJECT (s));
  g_free (path);
}

int main (int argc, char ** argv)
{
  const char * dir = argc > 1 ? argv[1] : "../boolean/surfaces";
  const char * files[] = { "cube1", "cube10", "cutter", "sponge", "sphere.gts",
			   "horse4.gts", "1.gts", NULL };
  const char * swapfiles[] = { "sphere.gts", "horse4.gts", NULL };
  guint i, j;

  test_primitives ();
  test_tetrahedron ();
  test_grid ();
  test_rejects ();
  test_swap_grid ();
  printf ("sample surfaces from %s\n", dir);
  for (i = 0; files[i]; i++) {
    gboolean sw = FALSE;
    for (j = 0; swapfiles[j]; j++)
      if (!strcmp (files[i], swapfiles[j])) sw = TRUE;
    test_file (dir, files[i], sw);
  }
  printf ("\n%d checks, %d failed\n", nchecks, nfail);
  return nfail != 0;
}
