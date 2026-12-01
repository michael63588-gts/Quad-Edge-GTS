// surface_model.h - a GTS surface edited in place.
//
// The libgts GtsSurface is the data: its faces are kept as loaded and every
// edit changes them directly (split, flip, remove, re-fill). Constraints are
// GtsConstraint edges inside the surface. Delaunay is optional:
//   * settings().keepDelaunay: after inserting, moving or deleting a vertex,
//     edges around it are flipped back to (constrained) Delaunay;
//   * restoreDelaunay(): Lawson flips over the whole surface;
//   * rebuildCdt(): a new constrained Delaunay triangulation of all vertices
//     and constraints (libgts gts_delaunay_*), like the GTS 'delaunay' tool.
// All faces are kept counter-clockwise in (x, y) (normalised when loading).
#pragma once

#include <gts.h>

#include <array>
#include <algorithm>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "gtsio/gts_text.h"

namespace gtsedit {

struct VertexInfo {
    double x = 0, y = 0, z = 0;
    std::string extra;      // per-vertex extra data from the file, kept verbatim
    int  faces = 0;         // number of faces using it (0: isolated)
    bool boundary = false;  // on an edge with a single face
    int  constraints = 0;   // constraint edges using it
};

struct TriInfo { int a, b, c; };                  // vertex indices, counter-clockwise

struct EdgeInfo {
    int a, b;               // vertex indices (direction a -> b for constraints)
    int faces;              // 1: boundary, 2: interior
    int constraint;         // index into constraints(), or -1
};

struct ConstraintInfo {
    int a, b;               // direction a -> b: the domain is on the left
    std::string tag;        // written as C:<tag>
    std::string extra;      // other edge extra data, kept verbatim
    bool floating = false;  // not part of any face (e.g. dropped by a crossing)
};

struct EditSettings {
    bool keepDelaunay = true;   // flip to Delaunay around edited vertices
};

struct CdtOptions {
    bool removeHull  = false;   // like 'delaunay -b'
    bool removeHoles = false;   // drop faces on the right of constraints
};

struct CoarsenOptions {
    double maxError = 0.1;       // largest vertical (z) distance allowed between any removed vertex
                                 // and the coarsened surface
    int    targetTriangles = 0;  // stop at this many triangles (0: no target)
    // Boundary vertices and vertices on constraints are never removed.
};

struct CoarsenResult {
    int removed = 0;
    double largestError = 0;       // largest |z| difference of any removed vertex, measured on the result
    int trianglesBefore = 0, trianglesAfter = 0;
};

struct CheckReport {
    int faces = 0, edges = 0, vertices = 0;
    int clockwiseFaces = 0, degenerateFaces = 0, nonManifoldEdges = 0;
    int delaunayViolations = 0, floatingConstraints = 0, isolatedVertices = 0, duplicateXY = 0;
    std::string text() const;
};

// How to choose constraints when a file has no edges marked C.
enum class ImportConstraints {
    Auto,          // marked edges; else every edge when the file has no faces; else none
    AllEdges,
    BoundaryEdges, // edges used by one face, oriented with the face on the left
    None
};

class SurfaceModel {
public:
    SurfaceModel();
    ~SurfaceModel();
    SurfaceModel(const SurfaceModel&) = delete;
    SurfaceModel& operator=(const SurfaceModel&) = delete;

    // ---- read access (rebuilt after every change) ---------------------------
    const std::vector<VertexInfo>&     vertices() const { return vinfo_; }
    const std::vector<TriInfo>&        triangles() const { return tris_; }
    const std::vector<EdgeInfo>&       edges() const { return edges_; }
    const std::vector<ConstraintInfo>& constraints() const { return cons_; }
    EditSettings& settings() { return settings_; }
    GtsSurface* surface() const { return s_; }

    int    findEdge(int a, int b) const;            // index into edges(), or -1
    int    triangleAt(double x, double y) const;    // index into triangles(), or -1
    double interpolateZ(double x, double y, bool* inside = nullptr) const;

    // ---- files --------------------------------------------------------------
    // Builds the surface from a document. Faces are kept (orientation made
    // counter-clockwise). A document without faces is triangulated (CDT).
    // allowRebuild = false loads exactly what is there (used by undo).
    bool load(const gtsio::Document& doc, ImportConstraints mode, bool allowRebuild,
              std::string* info, std::string* error);
    gtsio::Document toDocument() const;       // full surface, constraints marked C / C:<tag>
    gtsio::Document toDelaunayInput() const;  // vertices + constraint edges, no faces
    static int countMarkedEdges(const gtsio::Document& doc);
    void clear();

    // ---- edits (false / -1 with *error set when refused; nothing changes then)
    int  addVertex(double x, double y, double z, std::string* error);
    bool moveVertex(int i, double x, double y, double z, std::string* error);
    bool setVertexExtra(int i, const std::string& extra);
    bool deleteVertex(int i, std::string* error, std::string* note = nullptr);
    bool flipEdge(int a, int b, std::string* error);
    bool deleteFace(int t, std::string* error);
    int  addConstraint(int a, int b, const std::string& tag, std::string* error);
    bool unconstrain(int ci, std::string* error);      // keeps the edge, drops the constraint
    bool reverseConstraint(int ci, std::string* error);
    bool setConstraintTag(int ci, const std::string& tag);
    bool setConstraintEnds(int ci, int a, int b, std::string* error);

    // ---- whole-surface operations -----------------------------------------
    int  restoreDelaunay();                                   // returns number of flips
    bool rebuildCdt(const CdtOptions& opt, std::string* info);
    CoarsenResult coarsen(const CoarsenOptions& opt);
    CheckReport check() const;

private:
    using VPair = std::pair<GtsVertex*, GtsVertex*>;      // ordered: smaller pointer first
    struct VPairHash {
        size_t operator()(const VPair& p) const
        { return std::hash<void*>()(p.first) * 1000003u ^ std::hash<void*>()(p.second); }
    };
    struct CInfo { std::string tag, extra; long long seq = 0; };

    static VPair key(GtsVertex* a, GtsVertex* b) { return a < b ? VPair(a, b) : VPair(b, a); }

    // helpers on the GTS surface
    GtsEdge* edgeBetween(GtsVertex* a, GtsVertex* b, bool withFaces) const;
    int      faceCount(GtsEdge* e) const;
    std::vector<GtsFace*> facesOf(GtsVertex* v) const;
    void     faceVertices(GtsFace* f, GtsVertex** a, GtsVertex** b, GtsVertex** c) const;
    GtsFace* makeFace(GtsVertex* a, GtsVertex* b, GtsVertex* c);
    GtsEdge* getEdge(GtsVertex* a, GtsVertex* b);
    void     cleanup();                 // destroys plain edges that lost all their faces
    void     refresh();                 // rebuilds the read caches
    void     destroyAll();

    GtsFace* locate(GtsVertex* probe, int* onEdge, GtsEdge** edge) const;
    bool     insertVertex(GtsVertex* v, std::string* error);   // into the surface
    bool     attachOutside(GtsVertex* v, std::string* error);
    bool     detachVertex(GtsVertex* v, std::vector<std::pair<GtsVertex*, GtsVertex*>>* chainEdges,
                          std::string* error);                 // removes v's faces, re-fills
    void     splitEdge(GtsEdge* e, GtsVertex* v);
    int      lawson(std::vector<VPair> queue);
    bool     earClip(std::vector<GtsVertex*> ring, bool closed,
                     std::vector<std::array<GtsVertex*, 3>>* out) const;
    void     linkOf(GtsVertex* v, std::vector<GtsVertex*>* ring, bool* closed, bool* ok) const;

    struct Incident { GtsVertex* other; bool outgoing; CInfo info; };
    std::vector<Incident> incidentConstraints(GtsVertex* v) const;

    // constraints
    bool   constraintCrosses(GtsVertex* a, GtsVertex* b, std::string* error) const;
    std::vector<GtsVertex*> verticesOnSegment(GtsVertex* a, GtsVertex* b);
    bool   insertPiece(GtsVertex* p, GtsVertex* q, const CInfo& info, bool checkSafety,
                       std::string* error);
    int    addConstraintV(GtsVertex* a, GtsVertex* b, const CInfo& info, bool checkSafety,
                          std::string* error);
    void   applyRemovals(const CdtOptions& opt);
    void   buildGrid();

    // transactions: snapshot + rollback for multi-step edits
    gtsio::Document snapshot() const { return toDocument(); }
    void rollback(const gtsio::Document& d);

    GtsSurface* s_ = nullptr;
    std::vector<GtsVertex*> verts_;            // all vertices, in file / creation order
    std::vector<std::string> vextra_;          // parallel to verts_
    std::unordered_map<GtsVertex*, int> vindex_;
    std::unordered_map<VPair, CInfo, VPairHash> cinfo_;   // constraint attributes by vertex pair
    long long seq_ = 0;
    std::vector<std::string> fileComments_;
    EditSettings settings_;

    struct Grid {
        double x0 = 0, y0 = 0, cell = 1;
        int nx = 0, ny = 0;
        std::vector<std::vector<GtsVertex*>> cells;
        bool valid = false;
    } grid_;

    // caches
    std::vector<VertexInfo> vinfo_;
    std::vector<TriInfo> tris_;
    std::vector<EdgeInfo> edges_;
    std::vector<ConstraintInfo> cons_;
    std::vector<GtsFace*> faceOf_;             // parallel to tris_
    std::unordered_map<long long, int> edgeIndex_;   // (min << 32 | max) -> edges_ index
    static long long ekey(int a, int b)
    { return (static_cast<long long>(std::min(a, b)) << 32) | static_cast<unsigned>(std::max(a, b)); }
};

} // namespace gtsedit
