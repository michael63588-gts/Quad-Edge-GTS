/* qegts - quad-edge, crust/skeleton and terrain-refinement extensions
 * for GTS (Library for the manipulation of triangulated surfaces)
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

/* Everything declared here is implemented in qedge.c, crust.c and
 * terrain.c, which are part of libgts in this fork; gts.h itself is the
 * unmodified upstream header.  Include this file, which includes gts.h,
 * to use the quad-edge API:
 *
 *     #include <qegts.h>
 */

#ifndef __QEGTS_H__
#define __QEGTS_H__

#include "gts.h"

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Quad-edge data structure: qedge.c
 *
 * An implementation of the quad-edge data structure of L. Guibas and
 * J. Stolfi ("Primitives for the manipulation of general subdivisions
 * and the computation of Voronoi diagrams", ACM Trans. Graphics 4(2),
 * 1985), layered on top of the existing GtsSurface representation.
 *
 * A #GtsQEMesh mirrors a #GtsSurface: its primal vertices are the real
 * #GtsVertex objects, its faces are #GtsQFace records pointing at the
 * real #GtsFace objects, and each #GtsQuadEdge points at the #GtsEdge
 * it mirrors. Algorithms that need constant-time ring traversal
 * (Onext, Oprev, Lnext, ...) work on the #GtsQEMesh and write their
 * result back with gts_qemesh_update_surface().
 *
 * Conventions: faces lie on the LEFT of their boundary edges, in the
 * order returned by gts_triangle_vertices(). Boundary loops of an open
 * surface are represented by "hole" faces (GTS_QFACE_HOLE) so that every
 * Lnext orbit is defined.
 */

typedef struct _GtsQEdge     GtsQEdge;
typedef struct _GtsQuadEdge  GtsQuadEdge;
typedef struct _GtsQFace     GtsQFace;
typedef struct _GtsQEMesh    GtsQEMesh;

/* flags of a GtsQFace */
#define GTS_QFACE_HOLE   (1 << 0)  /* boundary loop, not a real face */
/* flags of a GtsQEdge: bit 0 is scratch space for traversals; it is
 * always clear between calls to the library. */
#define GTS_QEDGE_MARK   (1 << 0)

/**
 * GtsQEdge:
 *
 * One of the four directed records of a quad-edge. Records 0 and 2 are
 * the two orientations of the primal edge, records 1 and 3 their duals.
 * For a primal record, @data is the origin #GtsVertex; for a dual
 * record, @data is the #GtsQFace on whose boundary the record starts.
 */
struct _GtsQEdge {
  GtsQEdge * next;   /* Onext: next edge counter-clockwise about origin */
  gpointer data;
  guint idx;         /* 0..3, position inside the #GtsQuadEdge */
  guint flags;
};

struct _GtsQuadEdge {
  GtsQEdge e[4];
  GtsEdge * edge;    /* mirrored GtsEdge, or NULL if none (yet) */
  guint index;       /* position in GtsQEMesh->quads */
  guint flags;       /* GTS_QUADEDGE_CRUST / _SKELETON, see crust.c */
  gpointer user;     /* free for applications */
};

struct _GtsQFace {
  GtsFace * face;    /* mirrored GtsFace; NULL for holes / new faces */
  GtsQEdge * edge;   /* some edge with this face on its left */
  guint flags;
  guint index;       /* position in GtsQEMesh->faces */
  gpointer user;     /* free for applications */
};

struct _GtsQEMesh {
  GPtrArray * quads;        /* GtsQuadEdge * */
  GPtrArray * faces;        /* GtsQFace *, real faces and holes */
  GHashTable * vertex_edge; /* GtsVertex * -> GtsQEdge * leaving it */
  GtsSurface * surface;     /* surface last read from / written to */
};

#ifdef _MSC_VER
# define GTS_QEDGE_INLINE static __inline
#else
# define GTS_QEDGE_INLINE static inline
#endif

/* The quad-edge owning a record. */
#define GTS_QUADEDGE(e)  ((GtsQuadEdge *) ((e) - (e)->idx))

/* Edge algebra (Guibas & Stolfi, section 2 and 3). */
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_rot (GtsQEdge * e)
{ return e->idx < 3 ? e + 1 : e - 3; }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_inv_rot (GtsQEdge * e)
{ return e->idx > 0 ? e - 1 : e + 3; }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_sym (GtsQEdge * e)
{ return e->idx < 2 ? e + 2 : e - 2; }

GTS_QEDGE_INLINE GtsQEdge * gts_qedge_onext (GtsQEdge * e)
{ return e->next; }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_oprev (GtsQEdge * e)
{ return gts_qedge_rot (gts_qedge_onext (gts_qedge_rot (e))); }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_dnext (GtsQEdge * e)
{ return gts_qedge_sym (gts_qedge_onext (gts_qedge_sym (e))); }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_dprev (GtsQEdge * e)
{ return gts_qedge_inv_rot (gts_qedge_onext (gts_qedge_inv_rot (e))); }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_lnext (GtsQEdge * e)
{ return gts_qedge_rot (gts_qedge_onext (gts_qedge_inv_rot (e))); }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_lprev (GtsQEdge * e)
{ return gts_qedge_sym (gts_qedge_onext (e)); }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_rnext (GtsQEdge * e)
{ return gts_qedge_inv_rot (gts_qedge_onext (gts_qedge_rot (e))); }
GTS_QEDGE_INLINE GtsQEdge * gts_qedge_rprev (GtsQEdge * e)
{ return gts_qedge_onext (gts_qedge_sym (e)); }

/* Payload access. Org/Dest are only meaningful on primal records. */
GTS_QEDGE_INLINE GtsVertex * gts_qedge_org (GtsQEdge * e)
{ return (GtsVertex *) e->data; }
GTS_QEDGE_INLINE GtsVertex * gts_qedge_dest (GtsQEdge * e)
{ return (GtsVertex *) gts_qedge_sym (e)->data; }
GTS_QEDGE_INLINE GtsQFace * gts_qedge_left (GtsQEdge * e)
{ return (GtsQFace *) gts_qedge_inv_rot (e)->data; }
GTS_QEDGE_INLINE GtsQFace * gts_qedge_right (GtsQEdge * e)
{ return (GtsQFace *) gts_qedge_rot (e)->data; }

/* Orbit sizes: number of edges leaving the origin of @e, and number of
 * edges around the left face of @e. */
guint         gts_qedge_valence            (GtsQEdge * e);
guint         gts_qedge_face_size          (GtsQEdge * e);

/* The two topological operators of the paper. They only rewire the
 * Onext rings; they do not maintain vertex/face payloads. */
void          gts_qedge_splice             (GtsQEdge * a,
                                            GtsQEdge * b);

/* Mesh life cycle */
GtsQEMesh *   gts_qemesh_new               (void);
GtsQEMesh *   gts_qemesh_new_from_surface  (GtsSurface * s,
                                            gchar ** error);
void          gts_qemesh_destroy           (GtsQEMesh * m);

/* Low-level construction (G&S MakeEdge / DeleteEdge, plus face records) */
GtsQEdge *    gts_qemesh_make_edge         (GtsQEMesh * m,
                                            GtsVertex * org,
                                            GtsVertex * dest);
void          gts_qemesh_delete_edge       (GtsQEMesh * m,
                                            GtsQEdge * e);
GtsQFace *    gts_qemesh_add_face          (GtsQEMesh * m,
                                            GtsFace * face,
                                            gboolean hole);
void          gts_qemesh_remove_face       (GtsQEMesh * m,
                                            GtsQFace * f);
void          gts_qface_set_loop           (GtsQFace * f,
                                            GtsQEdge * e);

/* Queries */
GtsQEdge *    gts_qemesh_vertex_edge       (GtsQEMesh * m,
                                            GtsVertex * v);
guint         gts_qface_vertices           (GtsQFace * f,
                                            GtsVertex ** v,
                                            guint max);
gint          gts_qemesh_euler_characteristic (GtsQEMesh * m);
gboolean      gts_qemesh_is_ok             (GtsQEMesh * m,
                                            gchar ** error);

/* Operations */
gboolean      gts_qemesh_edge_swap         (GtsQEMesh * m,
                                            GtsQEdge * e);

/* Write back */
gboolean      gts_qemesh_update_surface    (GtsQEMesh * m,
                                            GtsSurface * s,
                                            gchar ** error);

/* Crust and skeleton extraction: crust.c
 *
 * One-step crust and skeleton of a planar Delaunay triangulation, after
 * C. Gold and J. Snoeyink, "A One-Step Crust and Skeleton Extraction
 * Algorithm", Algorithmica 30:144-163, 2001. Every Delaunay edge is
 * assigned either to the crust (it joins neighbouring samples of a
 * boundary curve) or to the skeleton (its dual Voronoi edge belongs to
 * the approximate medial axis). The z coordinate of the points is ignored.
 */

/* GtsQuadEdge->flags set by gts_qemesh_crust_skeleton(). Both are clear
 * until the mesh has been classified, and are NOT maintained by topology
 * changes: classify again after modifying the mesh. */
#define GTS_QUADEDGE_CRUST     (1 << 0)
#define GTS_QUADEDGE_SKELETON  (1 << 1)

/* What to do with an edge that has a triangle on one side only (the
 * convex hull of the samples, or the border of a hole). The paper's test
 * needs two adjacent triangles, so this case is an extension:
 *
 *  GTS_CRUST_BOUNDARY_TEST     apply the limit of the paper's test as the
 *                              missing second Voronoi vertex goes to
 *                              infinity: the edge is crust iff the angle
 *                              opposite to it is acute. This assumes that
 *                              the outside of the edge is empty of
 *                              samples (true for the convex hull).
 *  GTS_CRUST_BOUNDARY_CRUST    all such edges are crust.
 *  GTS_CRUST_BOUNDARY_SKELETON all such edges are skeleton; their dual
 *                              Voronoi edges are unbounded rays, which
 *                              are counted but not represented. */
typedef enum {
  GTS_CRUST_BOUNDARY_TEST = 0,
  GTS_CRUST_BOUNDARY_CRUST,
  GTS_CRUST_BOUNDARY_SKELETON
} GtsCrustBoundaryRule;

gdouble       gts_crust_test               (GtsPoint * q,
                                            GtsPoint * r,
                                            GtsPoint * p,
                                            GtsPoint * s);
gdouble       gts_crust_test_boundary      (GtsPoint * q,
                                            GtsPoint * r,
                                            GtsPoint * p);
GtsQEdge *    gts_qemesh_delaunay_violation (GtsQEMesh * m);
gboolean      gts_qemesh_crust_skeleton    (GtsQEMesh * m,
                                            GtsCrustBoundaryRule boundary,
                                            guint * ncrust,
                                            guint * nskeleton,
                                            gchar ** error);
GSList *      gts_qemesh_crust_edges       (GtsQEMesh * m);
GSList *      gts_qemesh_skeleton_segments (GtsQEMesh * m,
                                            GtsVertexClass * vertex_class,
                                            GtsSegmentClass * segment_class);
gboolean      gts_surface_crust_skeleton   (GtsSurface * s,
                                            GtsCrustBoundaryRule boundary,
                                            GSList ** crust,
                                            GSList ** skeleton,
                                            gchar ** error);

/* Terrain refinement with the skeleton: terrain.c
 *
 * Refines a triangulated terrain model built from contour lines, using
 * the crust and skeleton of its Delaunay triangulation, after
 *
 *  D. Thibault and C. Gold, "Terrain Reconstruction from Contours by
 *  Skeleton Construction", GeoInformatica 4(4):349-373, 2000
 *  (estimation of elevations on the skeleton, enrichment of the
 *  triangulation, slope at contour segments), and
 *
 *  K. Matuk, C. Gold and Z. Li, "Skeleton Based Contour Line
 *  Generalization", 2006 (boundary potential residual and smallest
 *  visible object, here used to ignore insignificant skeleton branches).
 *
 * A triangle whose three vertices lie at the same elevation is "flat":
 * it cannot represent a slope, and typically occurs at peaks, pits,
 * ridges and valleys. The circumcentre of every triangle is a vertex of
 * the skeleton; an elevation is estimated for it and the vertex can be
 * inserted in the triangulation, which breaks the flat triangles up.
 */

/* How the elevation of a skeleton point was obtained. */
typedef enum {
  GTS_TERRAIN_Z_UNKNOWN = 0,  /* no estimate possible                      */
  GTS_TERRAIN_Z_MIDPOINT,     /* vertices at different elevations: the point
                               * is on an intermediate contour, halfway
                               * between the lowest and highest vertex      */
  GTS_TERRAIN_Z_BRANCH,       /* flat triangle on a branch of the skeleton
                               * that joins the main skeleton: elevation
                               * proportional to the radius of the circle,
                               * from the circle at the junction           */
  GTS_TERRAIN_Z_SUMMIT        /* flat triangle inside a closed contour (peak
                               * or pit): elevation proportional to the
                               * radius, with the slope taken from the
                               * Voronoi vertices across the contour        */
} GtsTerrainZKind;

/* What a flat triangle stands for, from the sign of the estimated
 * elevation relative to its contour. */
typedef enum {
  GTS_TERRAIN_FEATURE_NONE = 0,
  GTS_TERRAIN_RIDGE,          /* branch above its contour                  */
  GTS_TERRAIN_VALLEY,         /* branch below its contour                  */
  GTS_TERRAIN_PEAK,           /* closed contour, summit above it           */
  GTS_TERRAIN_PIT             /* closed contour, bottom below it           */
} GtsTerrainFeature;

typedef struct _GtsTerrainParams    GtsTerrainParams;
typedef struct _GtsTerrainPoint     GtsTerrainPoint;
typedef struct _GtsTerrainSkeleton  GtsTerrainSkeleton;
typedef struct _GtsTerrainReport    GtsTerrainReport;
typedef struct _GtsTerrainSlope     GtsTerrainSlope;

struct _GtsTerrainParams {
  GtsCrustBoundaryRule boundary; /* see gts_qemesh_crust_skeleton()          */
  gdouble flat_tolerance;        /* a triangle is flat if its vertex elevations
                                  * differ by at most this (default 1e-9)    */
  gdouble min_residual;          /* ignore skeleton points whose boundary
                                  * residual is at most this (default 0: keep
                                  * all). With a smallest visible object of
                                  * diameter d, GTS_TERRAIN_SVO_RESIDUAL (d)  */
  gboolean clamp;                /* keep estimates on branches between their
                                  * contour and the contour on the other side
                                  * of the junction, which the data give
                                  * (default TRUE)                           */
  gboolean clamp_summit;         /* keep estimates at peaks and pits within
                                  * one contour interval of their contour:
                                  * offsets are kept up to half an interval,
                                  * then saturate smoothly (default TRUE). Not
                                  * in the paper, but a consequence of what a
                                  * contour map is: a summit more than one
                                  * interval above the highest contour would
                                  * have a contour of its own. Turn it off if
                                  * contour levels are missing, so that a
                                  * summit or pit may be deeper than an
                                  * interval.                                  */
  gboolean flat_only;            /* only return points of flat triangles
                                  * (default FALSE: every skeleton point)    */
  gdouble merge_tolerance;       /* skeleton points closer than this times the
                                  * extent of the data are one point (the
                                  * circumcentres of triangles sharing a
                                  * circumcircle differ only by rounding), and
                                  * get the mean of their elevations
                                  * (default 1e-9; 0 disables merging)       */
};

/* Matuk, Gold and Li, equation (2): features with a boundary length below
 * half the circumference of the circle of diameter d are insignificant. */
#define GTS_TERRAIN_SVO_RESIDUAL(d)  ((d) * G_PI / 2.)

/* The circumcentre of one triangle, with its estimated elevation. */
struct _GtsTerrainPoint {
  GtsQFace * face;          /* the triangle                                */
  gdouble x, y, z;          /* circumcentre; z is the estimate             */
  gdouble radius;           /* circumradius: distance to the contours      */
  gdouble contour_z;        /* mean elevation of the three vertices (the
                             * elevation of the contour if the face is flat) */
  gboolean flat;
  GtsTerrainZKind kind;
  GtsTerrainFeature feature;
  gdouble slope;            /* (z - contour_z)/radius for BRANCH and SUMMIT */
  GtsTerrainPoint * reference; /* BRANCH: the junction point used          */
  gdouble residual;         /* largest boundary residual of the skeleton
                             * edges at this point; G_MAXDOUBLE if one joins
                             * two different curves                       */
};

struct _GtsTerrainSkeleton {
  GtsQEMesh * mesh;         /* classified with gts_qemesh_crust_skeleton() */
  GtsTerrainParams params;
  GPtrArray * points;       /* GtsTerrainPoint * indexed by the index of
                             * the GtsQFace; NULL for hole faces           */
  guint nflat, nmidpoint, nbranch, nsummit, nunknown;
  guint nridge, nvalley, npeak, npit;
  gdouble extent;           /* diagonal of the bounding box of the vertices */
};

struct _GtsTerrainReport {
  guint nfaces;             /* triangles before enrichment                 */
  guint nflat_before;       /* flat triangles before                       */
  guint nflat_after;        /* flat triangles after                        */
  guint nflat_data_after;   /* ... of which have only original vertices:
                             * the flat triangles of the contour data that
                             * enrichment could not break up (the others
                             * lie along an intermediate elevation)       */
  guint nmidpoint, nbranch, nsummit, nunknown;
  guint nridge, nvalley, npeak, npit;
  guint npruned;            /* points dropped by min_residual / flat_only   */
  guint nmerged;            /* points merged into another one               */
  guint ninserted;          /* vertices added to the triangulation          */
  guint noutside;           /* not inserted: outside the triangulation      */
  guint nduplicate;         /* not inserted: same x,y as an existing vertex */
};

/* Slope of the terrain at a contour segment: the line of steepest descent
 * is perpendicular to it. */
struct _GtsTerrainSlope {
  GtsQEdge * edge;          /* the crust edge                              */
  gdouble slope;            /* elevation change per unit horizontal distance */
  gdouble dx, dy;           /* unit vector, perpendicular to the segment,
                             * pointing downhill                          */
};

void          gts_terrain_params_init      (GtsTerrainParams * params);
gboolean      gts_terrain_face_is_flat     (GtsFace * f,
                                            gdouble tolerance);
GSList *      gts_terrain_flat_faces       (GtsSurface * s,
                                            gdouble tolerance);

GtsTerrainSkeleton * gts_terrain_skeleton_new (GtsQEMesh * m,
                                            const GtsTerrainParams * params,
                                            gchar ** error);
void          gts_terrain_skeleton_destroy (GtsTerrainSkeleton * sk);
GtsTerrainPoint * gts_terrain_skeleton_point (GtsTerrainSkeleton * sk,
                                            GtsQFace * f);
GSList *      gts_terrain_skeleton_vertices (GtsTerrainSkeleton * sk,
                                            GtsVertexClass * vertex_class);
GSList *      gts_terrain_skeleton_slopes  (GtsTerrainSkeleton * sk);
gboolean      gts_terrain_enrich_surface   (GtsSurface * s,
                                            const GtsTerrainParams * params,
                                            GtsTerrainReport * report,
                                            gchar ** error);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* __QEGTS_H__ */
