// surface_model.cpp - see surface_model.h
//
// Object lifetime rules (libgts):
//  * Every edit runs with gts_allow_floating_vertices and _edges = TRUE, so
//    libgts never frees a vertex or an edge behind our back. Afterwards
//    cleanup() destroys plain edges left without faces; constraint edges
//    without faces stay ("floating" constraints) so no constraint is lost.
//  * Vertices are owned by verts_ and destroyed explicitly.
//  * Constraint attributes are keyed by vertex pair, never by edge pointer,
//    because libgts replaces edge objects during its operations.
#include "surface_model.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_set>

namespace gtsedit {

namespace {

const char* kBanner = " gtsedit: constraint edges are marked 'C' or 'C:<tag>' after the vertex indices";

gint collectFace(gpointer item, gpointer data)
{
    static_cast<std::vector<GtsFace*>*>(data)->push_back(GTS_FACE(item));
    return 0;
}

gint collectEdge(gpointer item, gpointer data)
{
    static_cast<std::vector<GtsEdge*>*>(data)->push_back(GTS_EDGE(item));
    return 0;
}

struct FloatingGuard {
    gboolean v, e;
    FloatingGuard(bool vertices = true, bool edges = true)
        : v(gts_allow_floating_vertices), e(gts_allow_floating_edges)
    {
        if (vertices) gts_allow_floating_vertices = TRUE;
        if (edges)    gts_allow_floating_edges = TRUE;
    }
    ~FloatingGuard() { gts_allow_floating_vertices = v; gts_allow_floating_edges = e; }
};

inline double orient(GtsVertex* a, GtsVertex* b, GtsVertex* c)
{
    return gts_point_orientation(GTS_POINT(a), GTS_POINT(b), GTS_POINT(c));
}

inline bool opposite(double p, double q) { return (p > 0 && q < 0) || (p < 0 && q > 0); }

// Segments a-b and c-d cross at a point interior to both.
bool properCross(GtsVertex* a, GtsVertex* b, GtsVertex* c, GtsVertex* d)
{
    return opposite(orient(a, b, c), orient(a, b, d)) && opposite(orient(c, d, a), orient(c, d, b));
}

bool inClosedTriangle(GtsVertex* p, GtsVertex* a, GtsVertex* b, GtsVertex* c)   // a b c CCW
{
    return orient(a, b, p) >= 0 && orient(b, c, p) >= 0 && orient(c, a, p) >= 0;
}

double minAngleCos(GtsVertex* a, GtsVertex* b, GtsVertex* c)   // larger = worse
{
    auto cosAt = [](GtsVertex* p, GtsVertex* q, GtsVertex* r) {
        const double ux = GTS_POINT(q)->x - GTS_POINT(p)->x, uy = GTS_POINT(q)->y - GTS_POINT(p)->y;
        const double vx = GTS_POINT(r)->x - GTS_POINT(p)->x, vy = GTS_POINT(r)->y - GTS_POINT(p)->y;
        const double n = std::sqrt((ux * ux + uy * uy) * (vx * vx + vy * vy));
        return n > 0 ? (ux * vx + uy * vy) / n : 1.0;
    };
    return std::max({ cosAt(a, b, c), cosAt(b, c, a), cosAt(c, a, b) });
}

} // namespace

std::string CheckReport::text() const
{
    std::string s;
    auto line = [&](const char* what, int n) { s += std::string(what) + ": " + std::to_string(n) + "\n"; };
    line("Vertices", vertices);
    line("Edges", edges);
    line("Faces", faces);
    line("Clockwise faces", clockwiseFaces);
    line("Degenerate (zero-area) faces", degenerateFaces);
    line("Edges in more than two faces", nonManifoldEdges);
    line("Edges that are not Delaunay (excluding constraints)", delaunayViolations);
    line("Constraints not part of any face", floatingConstraints);
    line("Isolated vertices", isolatedVertices);
    line("Vertices with the same x, y as another", duplicateXY);
    return s;
}

// ---------------------------------------------------------------------------

SurfaceModel::SurfaceModel()
{
    s_ = gts_surface_new(gts_surface_class(), gts_face_class(), gts_edge_class(), gts_vertex_class());
    refresh();
}

SurfaceModel::~SurfaceModel()
{
    FloatingGuard g(true, false);
    if (s_) gts_object_destroy(GTS_OBJECT(s_));
    for (GtsVertex* v : verts_) gts_object_destroy(GTS_OBJECT(v));
}

void SurfaceModel::destroyAll()
{
    {
        FloatingGuard g(true, false);
        if (s_) gts_object_destroy(GTS_OBJECT(s_));
        for (GtsVertex* v : verts_) gts_object_destroy(GTS_OBJECT(v));
    }
    verts_.clear();
    vextra_.clear();
    vindex_.clear();
    cinfo_.clear();
    grid_ = Grid();
    s_ = gts_surface_new(gts_surface_class(), gts_face_class(), gts_edge_class(), gts_vertex_class());
}

void SurfaceModel::clear()
{
    destroyAll();
    fileComments_.clear();
    refresh();
}

// ---------------------------------------------------------------------------
// Small helpers on the surface

int SurfaceModel::faceCount(GtsEdge* e) const
{
    int n = 0;
    for (GSList* i = e->triangles; i; i = i->next)
        if (GTS_IS_FACE(i->data) && gts_face_has_parent_surface(GTS_FACE(i->data), s_)) ++n;
    return n;
}

GtsEdge* SurfaceModel::edgeBetween(GtsVertex* a, GtsVertex* b, bool withFaces) const
{
    GtsEdge* any = nullptr;
    for (GSList* i = a->segments; i; i = i->next) {
        GtsSegment* s = GTS_SEGMENT(i->data);
        if (!GTS_IS_EDGE(s)) continue;
        if (!((s->v1 == a && s->v2 == b) || (s->v1 == b && s->v2 == a))) continue;
        if (faceCount(GTS_EDGE(s)) > 0) return GTS_EDGE(s);
        if (!any) any = GTS_EDGE(s);
    }
    return withFaces ? nullptr : any;
}

std::vector<GtsFace*> SurfaceModel::facesOf(GtsVertex* v) const
{
    std::vector<GtsFace*> out;
    for (GSList* i = v->segments; i; i = i->next) {
        if (!GTS_IS_EDGE(i->data)) continue;
        for (GSList* j = GTS_EDGE(i->data)->triangles; j; j = j->next)
            if (GTS_IS_FACE(j->data) && gts_face_has_parent_surface(GTS_FACE(j->data), s_))
                out.push_back(GTS_FACE(j->data));
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

void SurfaceModel::faceVertices(GtsFace* f, GtsVertex** a, GtsVertex** b, GtsVertex** c) const
{
    gts_triangle_vertices(GTS_TRIANGLE(f), a, b, c);
    if (orient(*a, *b, *c) < 0) std::swap(*b, *c);
}

GtsEdge* SurfaceModel::getEdge(GtsVertex* a, GtsVertex* b)
{
    if (GtsEdge* e = edgeBetween(a, b, false)) return e;
    return gts_edge_new(s_->edge_class, a, b);
}

GtsFace* SurfaceModel::makeFace(GtsVertex* a, GtsVertex* b, GtsVertex* c)
{
    const double o = orient(a, b, c);
    if (o == 0) return nullptr;
    if (o < 0) std::swap(b, c);
    // edges ab, bc, ca => gts_triangle_vertices gives a, b, c (counter-clockwise)
    GtsFace* f = gts_face_new(s_->face_class, getEdge(a, b), getEdge(b, c), getEdge(c, a));
    gts_surface_add_face(s_, f);
    return f;
}

void SurfaceModel::cleanup()
{
    FloatingGuard g(true, false);
    std::unordered_set<GtsEdge*> dead;
    for (GtsVertex* v : verts_)
        for (GSList* i = v->segments; i; i = i->next)
            if (GTS_IS_EDGE(i->data) && !GTS_IS_CONSTRAINT(i->data) && GTS_EDGE(i->data)->triangles == nullptr)
                dead.insert(GTS_EDGE(i->data));
    for (GtsEdge* e : dead) gts_object_destroy(GTS_OBJECT(e));
}

void SurfaceModel::rollback(const gtsio::Document& d)
{
    std::vector<std::string> comments = fileComments_;
    load(d, ImportConstraints::Auto, false, nullptr, nullptr);
    fileComments_ = comments;
}

// ---------------------------------------------------------------------------
// Caches

void SurfaceModel::refresh()
{
    vindex_.clear();
    for (size_t i = 0; i < verts_.size(); ++i) vindex_[verts_[i]] = static_cast<int>(i);

    vinfo_.assign(verts_.size(), VertexInfo());
    for (size_t i = 0; i < verts_.size(); ++i) {
        const GtsPoint* p = GTS_POINT(verts_[i]);
        vinfo_[i].x = p->x;
        vinfo_[i].y = p->y;
        vinfo_[i].z = p->z;
        vinfo_[i].extra = vextra_[i];
    }

    // faces
    std::vector<GtsFace*> faces;
    gts_surface_foreach_face(s_, collectFace, &faces);
    struct FT { std::array<int, 3> sorted; TriInfo t; GtsFace* f; };
    std::vector<FT> fts;
    fts.reserve(faces.size());
    for (GtsFace* f : faces) {
        GtsVertex *a, *b, *c;
        faceVertices(f, &a, &b, &c);
        auto ia = vindex_.find(a), ib = vindex_.find(b), ic = vindex_.find(c);
        if (ia == vindex_.end() || ib == vindex_.end() || ic == vindex_.end()) continue;
        FT x { { ia->second, ib->second, ic->second }, { ia->second, ib->second, ic->second }, f };
        std::sort(x.sorted.begin(), x.sorted.end());
        fts.push_back(x);
    }
    std::sort(fts.begin(), fts.end(), [](const FT& l, const FT& r) { return l.sorted < r.sorted; });
    tris_.clear();
    faceOf_.clear();
    for (const FT& x : fts) {
        tris_.push_back(x.t);
        faceOf_.push_back(x.f);
        ++vinfo_[x.t.a].faces; ++vinfo_[x.t.b].faces; ++vinfo_[x.t.c].faces;
    }

    // constraints (in the surface or floating), ordered by creation
    std::vector<std::pair<long long, GtsEdge*>> conEdges;
    std::unordered_set<VPair, VPairHash> seen;
    for (GtsVertex* v : verts_)
        for (GSList* i = v->segments; i; i = i->next)
            if (GTS_IS_CONSTRAINT(i->data) && GTS_SEGMENT(i->data)->v1 == v) {
                GtsEdge* e = GTS_EDGE(i->data);
                const VPair k = key(GTS_SEGMENT(e)->v1, GTS_SEGMENT(e)->v2);
                auto it = cinfo_.find(k);
                if (it == cinfo_.end()) { CInfo c; c.seq = ++seq_; it = cinfo_.emplace(k, c).first; }
                seen.insert(k);
                conEdges.push_back({ it->second.seq, e });
            }
    for (auto it = cinfo_.begin(); it != cinfo_.end();)
        it = seen.count(it->first) ? std::next(it) : cinfo_.erase(it);
    std::sort(conEdges.begin(), conEdges.end(),
              [](const auto& l, const auto& r) { return l.first < r.first; });
    cons_.clear();
    std::unordered_map<long long, int> conIndex;
    for (const auto& ce : conEdges) {
        GtsEdge* e = ce.second;
        const int a = vindex_.at(GTS_SEGMENT(e)->v1), b = vindex_.at(GTS_SEGMENT(e)->v2);
        const CInfo& ci = cinfo_.at(key(GTS_SEGMENT(e)->v1, GTS_SEGMENT(e)->v2));
        ConstraintInfo c;
        c.a = a; c.b = b; c.tag = ci.tag; c.extra = ci.extra;
        c.floating = e->triangles == nullptr || faceCount(e) == 0;
        conIndex[ekey(a, b)] = static_cast<int>(cons_.size());
        cons_.push_back(std::move(c));
        ++vinfo_[a].constraints;
        ++vinfo_[b].constraints;
    }

    // edges of the surface
    std::vector<GtsEdge*> es;
    gts_surface_foreach_edge(s_, collectEdge, &es);
    edges_.clear();
    edgeIndex_.clear();
    edges_.reserve(es.size());
    for (GtsEdge* e : es) {
        auto ia = vindex_.find(GTS_SEGMENT(e)->v1), ib = vindex_.find(GTS_SEGMENT(e)->v2);
        if (ia == vindex_.end() || ib == vindex_.end()) continue;
        int a = ia->second, b = ib->second;
        EdgeInfo x { a, b, faceCount(e), -1 };
        if (GTS_IS_CONSTRAINT(e)) {
            auto c = conIndex.find(ekey(a, b));
            if (c != conIndex.end()) x.constraint = c->second;
        } else if (a > b) {
            std::swap(x.a, x.b);
        }
        if (x.faces == 1) vinfo_[a].boundary = vinfo_[b].boundary = true;
        edges_.push_back(x);
    }
    std::sort(edges_.begin(), edges_.end(), [](const EdgeInfo& l, const EdgeInfo& r) {
        return ekey(l.a, l.b) < ekey(r.a, r.b);
    });
    edgeIndex_.reserve(edges_.size());
    for (size_t i = 0; i < edges_.size(); ++i) edgeIndex_[ekey(edges_[i].a, edges_[i].b)] = static_cast<int>(i);
}

int SurfaceModel::findEdge(int a, int b) const
{
    auto it = edgeIndex_.find(ekey(a, b));
    return it == edgeIndex_.end() ? -1 : it->second;
}

int SurfaceModel::triangleAt(double x, double y) const
{
    for (size_t t = 0; t < tris_.size(); ++t) {
        const VertexInfo& a = vinfo_[tris_[t].a];
        const VertexInfo& b = vinfo_[tris_[t].b];
        const VertexInfo& c = vinfo_[tris_[t].c];
        const double o1 = (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x);
        const double o2 = (c.x - b.x) * (y - b.y) - (c.y - b.y) * (x - b.x);
        const double o3 = (a.x - c.x) * (y - c.y) - (a.y - c.y) * (x - c.x);
        if (o1 >= 0 && o2 >= 0 && o3 >= 0) return static_cast<int>(t);
    }
    return -1;
}

double SurfaceModel::interpolateZ(double x, double y, bool* inside) const
{
    const int t = triangleAt(x, y);
    if (inside) *inside = t >= 0;
    if (t < 0) return 0;
    const VertexInfo& a = vinfo_[tris_[t].a];
    const VertexInfo& b = vinfo_[tris_[t].b];
    const VertexInfo& c = vinfo_[tris_[t].c];
    const double det = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    if (det == 0) return a.z;
    const double l1 = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / det;
    const double l2 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / det;
    return l1 * a.z + l2 * b.z + (1 - l1 - l2) * c.z;
}

// ---------------------------------------------------------------------------
// Files

int SurfaceModel::countMarkedEdges(const gtsio::Document& doc)
{
    int n = 0;
    for (const auto& e : doc.edges)
        if (gtsio::parseConstraintMark(e.extra).isConstraint) ++n;
    return n;
}

bool SurfaceModel::load(const gtsio::Document& doc, ImportConstraints mode, bool allowRebuild,
                        std::string* info, std::string* error)
{
    destroyAll();
    fileComments_.clear();
    for (const auto& c : doc.leadingComments)
        if (c != kBanner) fileComments_.push_back(c);

    FloatingGuard g;
    for (const auto& v : doc.vertices) {
        verts_.push_back(gts_vertex_new(s_->vertex_class, v.x, v.y, v.z));
        vextra_.push_back(v.extra);
    }

    // which edges are constraints
    const int marked = countMarkedEdges(doc);
    std::string source;
    if (mode == ImportConstraints::Auto) {
        if (marked > 0)             { source = "edges marked C"; }
        else if (doc.faces.empty()) { mode = ImportConstraints::AllEdges; source = "all edges (no faces: GTS 'delaunay' input)"; }
        else                        { mode = ImportConstraints::None; source = "none marked"; }
    } else if (mode == ImportConstraints::AllEdges)    source = "all edges";
    else if (mode == ImportConstraints::BoundaryEdges) source = "boundary edges";
    else                                               source = "none";

    const size_t ne = doc.edges.size();
    std::vector<char> isCon(ne, 0);
    std::vector<int> flipDir(ne, 0);
    if (mode == ImportConstraints::Auto) {
        for (size_t i = 0; i < ne; ++i) isCon[i] = gtsio::parseConstraintMark(doc.edges[i].extra).isConstraint;
    } else if (mode == ImportConstraints::AllEdges) {
        std::fill(isCon.begin(), isCon.end(), 1);
    } else if (mode == ImportConstraints::BoundaryEdges) {
        std::vector<int> uses(ne, 0), face(ne, -1);
        for (size_t f = 0; f < doc.faces.size(); ++f)
            for (int e : { doc.faces[f].e1, doc.faces[f].e2, doc.faces[f].e3 }) { ++uses[e]; face[e] = static_cast<int>(f); }
        for (size_t i = 0; i < ne; ++i) {
            if (uses[i] != 1) continue;
            isCon[i] = 1;
            const auto& e = doc.edges[i];
            const auto& f = doc.faces[face[i]];
            int third = -1;
            for (int fe : { f.e1, f.e2, f.e3 })
                for (int v : { doc.edges[fe].v1, doc.edges[fe].v2 })
                    if (v != e.v1 && v != e.v2) third = v;
            if (third >= 0 && orient(verts_[e.v1], verts_[e.v2], verts_[third]) < 0) flipDir[i] = 1;
        }
    }

    // edges (one object per vertex pair)
    std::map<VPair, GtsEdge*> pairEdge;
    std::vector<VPair> edgeKey(ne);
    int badEdges = 0;
    for (size_t i = 0; i < ne; ++i) {
        GtsVertex* a = verts_[doc.edges[i].v1];
        GtsVertex* b = verts_[doc.edges[i].v2];
        if (flipDir[i]) std::swap(a, b);
        edgeKey[i] = key(a, b);
        if (a == b) { ++badEdges; continue; }
        auto it = pairEdge.find(edgeKey[i]);
        if (it != pairEdge.end()) {
            if (isCon[i] && !GTS_IS_CONSTRAINT(it->second)) {
                GtsEdge* c = gts_edge_new(GTS_EDGE_CLASS(gts_constraint_class()), a, b);
                gts_object_destroy(GTS_OBJECT(it->second));
                it->second = c;
            } else {
                continue;
            }
        } else {
            pairEdge[edgeKey[i]] = gts_edge_new(isCon[i] ? GTS_EDGE_CLASS(gts_constraint_class()) : s_->edge_class, a, b);
        }
        if (isCon[i]) {
            gtsio::ConstraintMark m = gtsio::parseConstraintMark(doc.edges[i].extra);
            CInfo c;
            c.tag = m.tag;
            c.extra = m.rest;
            c.seq = ++seq_;
            cinfo_[edgeKey[i]] = c;
        }
    }

    // faces, made counter-clockwise
    int turned = 0, badFaces = 0, degenerate = 0;
    for (const auto& f : doc.faces) {
        GtsEdge* e[3];
        bool ok = true;
        const int ids[3] = { f.e1, f.e2, f.e3 };
        for (int k = 0; k < 3; ++k) {
            auto it = pairEdge.find(edgeKey[ids[k]]);
            if (it == pairEdge.end()) { ok = false; break; }
            e[k] = it->second;
        }
        if (!ok || e[0] == e[1] || e[1] == e[2] || e[0] == e[2]) { ++badFaces; continue; }
        // the three edges must form a triangle
        std::vector<GtsVertex*> vs;
        for (GtsEdge* x : e) { vs.push_back(GTS_SEGMENT(x)->v1); vs.push_back(GTS_SEGMENT(x)->v2); }
        bool tri = true;
        for (GtsVertex* v : vs) if (std::count(vs.begin(), vs.end(), v) != 2) tri = false;
        if (!tri) { ++badFaces; continue; }
        // order the edges so consecutive ones share a vertex (always true for 3 edges)
        GtsFace* face = gts_face_new(s_->face_class, e[0], e[1], e[2]);
        GtsVertex *a, *b, *c;
        gts_triangle_vertices(GTS_TRIANGLE(face), &a, &b, &c);
        const double o = orient(a, b, c);
        if (o < 0) {
            gts_object_destroy(GTS_OBJECT(face));
            face = gts_face_new(s_->face_class, e[0], e[2], e[1]);
            ++turned;
        } else if (o == 0) {
            ++degenerate;
        }
        gts_surface_add_face(s_, face);
    }
    const int nonFaceEdgesBefore = [&] {
        int n = 0;
        for (auto& pe : pairEdge) if (!pe.second->triangles && !GTS_IS_CONSTRAINT(pe.second)) ++n;
        return n;
    }();
    cleanup();

    std::string rebuilt;
    const bool noFaces = gts_surface_face_number(s_) == 0;
    if (noFaces && allowRebuild && verts_.size() >= 3) {
        std::string ri;
        rebuildCdt(CdtOptions(), &ri);
        rebuilt = " The file has no faces, so its vertices and constraints were triangulated (constrained Delaunay): " + ri;
    }
    refresh();

    if (info) {
        *info = "Read " + std::to_string(verts_.size()) + " vertices and " + std::to_string(tris_.size()) +
                " faces; " + std::to_string(cons_.size()) + " constraints (" + source + ").";
        if (turned) *info += " " + std::to_string(turned) + " clockwise faces were turned counter-clockwise.";
        if (degenerate) *info += " " + std::to_string(degenerate) + " faces have zero area.";
        if (badFaces) *info += " " + std::to_string(badFaces) + " invalid faces were skipped.";
        if (badEdges) *info += " " + std::to_string(badEdges) + " zero-length edges were skipped.";
        if (nonFaceEdgesBefore && !noFaces)
            *info += " " + std::to_string(nonFaceEdgesBefore) + " edges not used by any face were dropped.";
        *info += rebuilt;
    }
    if (error) error->clear();
    return true;
}

gtsio::Document SurfaceModel::toDocument() const
{
    gtsio::Document d;
    d.leadingComments = fileComments_;
    d.leadingComments.push_back(kBanner);
    d.headerClasses = { "GtsSurface", "GtsFace", "GtsEdge", "GtsVertex" };

    std::unordered_map<GtsVertex*, int> vi;
    for (size_t i = 0; i < verts_.size(); ++i) {
        vi[verts_[i]] = static_cast<int>(i);
        const GtsPoint* p = GTS_POINT(verts_[i]);
        d.vertices.push_back({ p->x, p->y, p->z, vextra_[i] });
    }

    std::unordered_map<GtsEdge*, int> ei;
    // constraint edges first, in creation order
    std::vector<GtsEdge*> cons;
    for (GtsVertex* v : verts_)
        for (GSList* i = v->segments; i; i = i->next)
            if (GTS_IS_CONSTRAINT(i->data) && GTS_SEGMENT(i->data)->v1 == v) cons.push_back(GTS_EDGE(i->data));
    {
        std::vector<std::pair<long long, GtsEdge*>> sk;
        for (GtsEdge* e : cons) {
            auto it = cinfo_.find(key(GTS_SEGMENT(e)->v1, GTS_SEGMENT(e)->v2));
            sk.push_back({ it == cinfo_.end() ? std::numeric_limits<long long>::max() : it->second.seq, e });
        }
        std::stable_sort(sk.begin(), sk.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
        for (size_t i = 0; i < sk.size(); ++i) cons[i] = sk[i].second;
    }
    for (GtsEdge* e : cons) {
        gtsio::ConstraintMark m;
        m.isConstraint = true;
        auto it = cinfo_.find(key(GTS_SEGMENT(e)->v1, GTS_SEGMENT(e)->v2));
        if (it != cinfo_.end()) { m.tag = it->second.tag; m.rest = it->second.extra; }
        ei[e] = static_cast<int>(d.edges.size());
        d.edges.push_back({ vi.at(GTS_SEGMENT(e)->v1), vi.at(GTS_SEGMENT(e)->v2), gtsio::formatConstraintMark(m) });
    }
    // other edges of the surface
    std::vector<GtsEdge*> es;
    gts_surface_foreach_edge(s_, collectEdge, &es);
    std::vector<std::pair<std::pair<int, int>, GtsEdge*>> plain;
    for (GtsEdge* e : es) {
        if (GTS_IS_CONSTRAINT(e)) continue;
        int a = vi.at(GTS_SEGMENT(e)->v1), b = vi.at(GTS_SEGMENT(e)->v2);
        if (a > b) std::swap(a, b);
        plain.push_back({ { a, b }, e });
    }
    std::sort(plain.begin(), plain.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
    for (const auto& p : plain) {
        ei[p.second] = static_cast<int>(d.edges.size());
        d.edges.push_back({ p.first.first, p.first.second, {} });
    }
    // faces (edge order kept: it defines the orientation)
    std::vector<GtsFace*> fs;
    gts_surface_foreach_face(s_, collectFace, &fs);
    struct F { std::array<int, 3> e, sorted; };
    std::vector<F> out;
    for (GtsFace* f : fs) {
        GtsTriangle* t = GTS_TRIANGLE(f);
        F x { { ei.at(t->e1), ei.at(t->e2), ei.at(t->e3) }, {} };
        x.sorted = x.e;
        std::sort(x.sorted.begin(), x.sorted.end());
        out.push_back(x);
    }
    std::sort(out.begin(), out.end(), [](const F& l, const F& r) { return l.sorted < r.sorted; });
    for (const F& f : out) d.faces.push_back({ f.e[0], f.e[1], f.e[2], {} });
    return d;
}

gtsio::Document SurfaceModel::toDelaunayInput() const
{
    gtsio::Document full = toDocument();
    gtsio::Document d;
    for (auto v : full.vertices) { v.extra.clear(); d.vertices.push_back(v); }
    for (const auto& e : full.edges)
        if (gtsio::parseConstraintMark(e.extra).isConstraint) d.edges.push_back({ e.v1, e.v2, {} });
    return d;
}

// ---------------------------------------------------------------------------
// Topology tools

void SurfaceModel::linkOf(GtsVertex* v, std::vector<GtsVertex*>* ring, bool* closed, bool* ok) const
{
    ring->clear();
    *ok = true;
    *closed = false;
    std::vector<GtsFace*> fs = facesOf(v);
    if (fs.empty()) return;
    std::unordered_map<GtsVertex*, GtsVertex*> next;
    std::unordered_set<GtsVertex*> targets;
    for (GtsFace* f : fs) {
        GtsVertex *a, *b, *c;
        faceVertices(f, &a, &b, &c);
        GtsVertex *p, *q;                       // face is (v, p, q) counter-clockwise
        if (a == v)      { p = b; q = c; }
        else if (b == v) { p = c; q = a; }
        else             { p = a; q = b; }
        if (next.count(p)) { *ok = false; return; }   // not a single fan
        next[p] = q;
        targets.insert(q);
    }
    GtsVertex* start = nullptr;
    int starts = 0;
    for (auto& kv : next) if (!targets.count(kv.first)) { start = kv.first; ++starts; }
    if (starts > 1) { *ok = false; return; }
    *closed = starts == 0;
    if (*closed) start = next.begin()->first;
    GtsVertex* cur = start;
    ring->push_back(cur);
    for (size_t guard = 0; guard <= fs.size() + 1; ++guard) {
        auto it = next.find(cur);
        if (it == next.end()) break;
        cur = it->second;
        if (cur == start) break;
        ring->push_back(cur);
    }
    const size_t expected = *closed ? fs.size() : fs.size() + 1;
    if (ring->size() != expected) *ok = false;
}

bool SurfaceModel::earClip(std::vector<GtsVertex*> ring, bool closed,
                           std::vector<std::array<GtsVertex*, 3>>* out) const
{
    out->clear();
    while (true) {
        const size_t n = ring.size();
        if (closed && n == 3) {
            if (orient(ring[0], ring[1], ring[2]) <= 0) return false;
            out->push_back({ ring[0], ring[1], ring[2] });
            return true;
        }
        if (!closed && n < 3) return true;
        // Prefer "Delaunay ears" (no other ring vertex inside the circumcircle):
        // filling the hole of a removed vertex that way gives the Delaunay
        // triangulation of the hole, so no flips are needed afterwards.
        int best = -1, bestD = -1;
        double bestCos = 2;
        const size_t first = closed ? 0 : 1, last = closed ? n : n - 1;
        for (size_t i = first; i < last; ++i) {
            GtsVertex* a = ring[(i + n - 1) % n];
            GtsVertex* b = ring[i];
            GtsVertex* c = ring[(i + 1) % n];
            if (orient(a, b, c) <= 0) continue;
            bool empty = true, del = true;
            for (GtsVertex* p : ring) {
                if (p == a || p == b || p == c) continue;
                if (inClosedTriangle(p, a, b, c)) { empty = false; break; }
                if (del && gts_point_in_circle(GTS_POINT(p), GTS_POINT(a), GTS_POINT(b), GTS_POINT(c)) > 0) del = false;
            }
            if (!empty) continue;
            const double q = minAngleCos(a, b, c);
            const int d = del ? 1 : 0;
            if (d > bestD || (d == bestD && q < bestCos)) { bestD = d; bestCos = q; best = static_cast<int>(i); }
        }
        if (best < 0) return !closed;          // open chain: fill as far as possible
        const size_t i = static_cast<size_t>(best);
        out->push_back({ ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n] });
        ring.erase(ring.begin() + static_cast<long>(i));
    }
}

int SurfaceModel::lawson(std::vector<VPair> queue)
{
    int flips = 0;
    const size_t limit = 50 * (queue.size() + 100) + 10 * static_cast<size_t>(gts_surface_face_number(s_));
    size_t steps = 0;
    while (!queue.empty() && steps++ < limit) {
        const VPair pr = queue.back();
        queue.pop_back();
        GtsVertex* a = pr.first;
        GtsVertex* b = pr.second;
        GtsEdge* e = edgeBetween(a, b, true);
        if (!e || GTS_IS_CONSTRAINT(e)) continue;
        GtsFace* f[2];
        int nf = 0;
        for (GSList* i = e->triangles; i; i = i->next)
            if (GTS_IS_FACE(i->data) && gts_face_has_parent_surface(GTS_FACE(i->data), s_)) {
                if (nf < 2) f[nf] = GTS_FACE(i->data);
                ++nf;
            }
        if (nf != 2) continue;
        GtsVertex *x, *y, *z, *c = nullptr, *d = nullptr;
        faceVertices(f[0], &x, &y, &z);
        for (GtsVertex* v : { x, y, z }) if (v != a && v != b) c = v;
        GtsVertex *x2, *y2, *z2;
        faceVertices(f[1], &x2, &y2, &z2);
        for (GtsVertex* v : { x2, y2, z2 }) if (v != a && v != b) d = v;
        if (!c || !d) continue;
        if (gts_point_in_circle(GTS_POINT(d), GTS_POINT(x), GTS_POINT(y), GTS_POINT(z)) <= 0) continue;
        if (!properCross(a, b, c, d) || edgeBetween(c, d, true)) continue;
        gts_surface_remove_face(s_, f[0]);
        gts_surface_remove_face(s_, f[1]);
        makeFace(c, d, a);
        makeFace(d, c, b);
        ++flips;
        queue.push_back(key(a, c));
        queue.push_back(key(c, b));
        queue.push_back(key(b, d));
        queue.push_back(key(d, a));
    }
    return flips;
}

GtsFace* SurfaceModel::locate(GtsVertex* p, int* onEdge, GtsEdge** edge) const
{
    std::vector<GtsFace*> faces;
    gts_surface_foreach_face(s_, collectFace, &faces);
    *onEdge = 0;
    *edge = nullptr;
    for (GtsFace* f : faces) {
        GtsVertex *a, *b, *c;
        faceVertices(f, &a, &b, &c);
        const double o1 = orient(a, b, p), o2 = orient(b, c, p), o3 = orient(c, a, p);
        if (o1 < 0 || o2 < 0 || o3 < 0) continue;
        const int zeros = (o1 == 0) + (o2 == 0) + (o3 == 0);
        if (zeros >= 2) { *onEdge = -2; return f; }       // on a vertex
        if (zeros == 1) {
            *onEdge = 1;
            *edge = o1 == 0 ? edgeBetween(a, b, true) : o2 == 0 ? edgeBetween(b, c, true) : edgeBetween(c, a, true);
        }
        return f;
    }
    return nullptr;
}

void SurfaceModel::splitEdge(GtsEdge* e, GtsVertex* v)
{
    GtsVertex* p = GTS_SEGMENT(e)->v1;
    GtsVertex* q = GTS_SEGMENT(e)->v2;
    const bool con = GTS_IS_CONSTRAINT(e);
    std::vector<GtsFace*> fs;
    for (GSList* i = e->triangles; i; i = i->next)
        if (GTS_IS_FACE(i->data) && gts_face_has_parent_surface(GTS_FACE(i->data), s_)) fs.push_back(GTS_FACE(i->data));
    std::vector<GtsVertex*> thirds;
    for (GtsFace* f : fs) {
        GtsVertex *a, *b, *c;
        faceVertices(f, &a, &b, &c);
        for (GtsVertex* t : { a, b, c }) if (t != p && t != q) thirds.push_back(t);
    }
    if (con) {
        CInfo info = cinfo_[key(p, q)];
        gts_edge_new(GTS_EDGE_CLASS(gts_constraint_class()), p, v);
        gts_edge_new(GTS_EDGE_CLASS(gts_constraint_class()), v, q);
        cinfo_[key(p, v)] = info;
        info.seq = ++seq_;
        cinfo_[key(v, q)] = info;
        cinfo_.erase(key(p, q));
    }
    for (GtsFace* f : fs) gts_surface_remove_face(s_, f);
    for (GtsVertex* t : thirds) {
        makeFace(p, v, t);
        makeFace(v, q, t);
    }
    if (con) gts_object_destroy(GTS_OBJECT(e));
}

bool SurfaceModel::attachOutside(GtsVertex* v, std::string* error)
{
    std::vector<GtsEdge*> es;
    gts_surface_foreach_edge(s_, collectEdge, &es);
    std::vector<std::pair<GtsVertex*, GtsVertex*>> boundary;    // u -> w with the face on the left
    for (GtsEdge* e : es) {
        GtsFace* f = nullptr;
        int n = 0;
        for (GSList* i = e->triangles; i; i = i->next)
            if (GTS_IS_FACE(i->data) && gts_face_has_parent_surface(GTS_FACE(i->data), s_)) { f = GTS_FACE(i->data); ++n; }
        if (n != 1) continue;
        GtsVertex *a, *b, *c;
        faceVertices(f, &a, &b, &c);
        GtsVertex* u = GTS_SEGMENT(e)->v1;
        GtsVertex* w = GTS_SEGMENT(e)->v2;
        // orient u -> w as in the counter-clockwise face
        if (!((a == u && b == w) || (b == u && c == w) || (c == u && a == w))) std::swap(u, w);
        boundary.push_back({ u, w });
    }
    std::vector<std::pair<GtsVertex*, GtsVertex*>> visible;
    for (const auto& bw : boundary) {
        GtsVertex* u = bw.first;
        GtsVertex* w = bw.second;
        if (orient(u, w, v) >= 0) continue;                 // v must be on the outer side
        bool ok = true;
        for (const auto& other : boundary) {                // new edges must not cross the boundary
            if (properCross(v, u, other.first, other.second) || properCross(v, w, other.first, other.second)) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        for (GtsVertex* x : verts_) {                       // no vertex inside the new triangle
            if (x == u || x == w || !x->segments) continue;
            if (inClosedTriangle(x, w, u, v)) { ok = false; break; }
        }
        if (ok) visible.push_back(bw);
    }
    if (visible.empty()) {
        if (error) *error = "the point is outside the surface and no boundary edge can be joined to it";
        return false;
    }
    std::vector<VPair> q;
    for (const auto& bw : visible) {
        makeFace(bw.second, bw.first, v);
        q.push_back(key(bw.first, bw.second));
    }
    if (settings_.keepDelaunay) lawson(q);
    return true;
}

bool SurfaceModel::insertVertex(GtsVertex* v, std::string* error)
{
    if (gts_surface_face_number(s_) == 0) return true;      // stays isolated
    int onEdge = 0;
    GtsEdge* e = nullptr;
    GtsFace* f = locate(v, &onEdge, &e);
    if (f && onEdge == -2) {
        if (error) *error = "a vertex already has these x, y coordinates";
        return false;
    }
    if (!f) return attachOutside(v, error);
    if (onEdge == 1 && e) {
        splitEdge(e, v);
    } else {
        GtsVertex *a, *b, *c;
        faceVertices(f, &a, &b, &c);
        gts_surface_remove_face(s_, f);
        makeFace(a, b, v);
        makeFace(b, c, v);
        makeFace(c, a, v);
    }
    if (settings_.keepDelaunay) {
        std::vector<GtsVertex*> ring;
        bool closed, ok;
        linkOf(v, &ring, &closed, &ok);
        std::vector<VPair> q;
        for (size_t i = 0; i + 1 < ring.size(); ++i) q.push_back(key(ring[i], ring[i + 1]));
        if (closed && ring.size() > 2) q.push_back(key(ring.back(), ring.front()));
        lawson(q);
    }
    return true;
}

bool SurfaceModel::detachVertex(GtsVertex* v, std::vector<std::pair<GtsVertex*, GtsVertex*>>* chainEdges,
                                std::string* error)
{
    std::vector<GtsVertex*> ring;
    bool closed = false, ok = true;
    linkOf(v, &ring, &closed, &ok);
    if (!ok) {
        if (error) *error = "its triangles do not form a single fan (non-manifold vertex)";
        return false;
    }
    if (ring.empty()) return true;
    std::vector<std::array<GtsVertex*, 3>> tris;
    if (!earClip(ring, closed, &tris)) {
        if (error) *error = "the hole left by the vertex could not be re-triangulated";
        return false;
    }
    for (GtsFace* f : facesOf(v)) gts_surface_remove_face(s_, f);
    for (const auto& t : tris) makeFace(t[0], t[1], t[2]);
    if (chainEdges) {
        chainEdges->clear();
        for (size_t i = 0; i + 1 < ring.size(); ++i) chainEdges->push_back(key(ring[i], ring[i + 1]));
        if (closed) chainEdges->push_back(key(ring.back(), ring.front()));
        for (const auto& t : tris) {
            chainEdges->push_back(key(t[0], t[1]));
            chainEdges->push_back(key(t[1], t[2]));
            chainEdges->push_back(key(t[2], t[0]));
        }
    }
    return true;
}

std::vector<SurfaceModel::Incident> SurfaceModel::incidentConstraints(GtsVertex* v) const
{
    std::vector<Incident> out;
    for (GSList* i = v->segments; i; i = i->next) {
        if (!GTS_IS_CONSTRAINT(i->data)) continue;
        GtsSegment* s = GTS_SEGMENT(i->data);
        Incident x;
        x.outgoing = s->v1 == v;
        x.other = x.outgoing ? s->v2 : s->v1;
        auto it = cinfo_.find(key(s->v1, s->v2));
        if (it != cinfo_.end()) x.info = it->second;
        out.push_back(x);
    }
    return out;
}

// ---------------------------------------------------------------------------
// Constraints

void SurfaceModel::buildGrid()
{
    grid_ = Grid();
    std::vector<GtsVertex*> vs;
    for (GtsVertex* v : verts_) {
        bool inSurface = false;
        for (GSList* i = v->segments; i && !inSurface; i = i->next)
            if (GTS_IS_EDGE(i->data) && GTS_EDGE(i->data)->triangles) inSurface = true;
        if (inSurface) vs.push_back(v);
    }
    if (vs.empty()) { grid_.valid = true; grid_.nx = grid_.ny = 1; grid_.cells.assign(1, {}); return; }
    double x1 = GTS_POINT(vs[0])->x, y1 = GTS_POINT(vs[0])->y;
    grid_.x0 = x1; grid_.y0 = y1;
    for (GtsVertex* v : vs) {
        grid_.x0 = std::min(grid_.x0, GTS_POINT(v)->x); x1 = std::max(x1, GTS_POINT(v)->x);
        grid_.y0 = std::min(grid_.y0, GTS_POINT(v)->y); y1 = std::max(y1, GTS_POINT(v)->y);
    }
    const double w = std::max(x1 - grid_.x0, 1e-300), h = std::max(y1 - grid_.y0, 1e-300);
    grid_.cell = std::max(std::sqrt(w * h / static_cast<double>(vs.size())) * 1.5, std::max(w, h) / 2048.);
    if (!(grid_.cell > 0) || !std::isfinite(grid_.cell)) grid_.cell = 1;
    grid_.nx = std::max(1, static_cast<int>(w / grid_.cell) + 1);
    grid_.ny = std::max(1, static_cast<int>(h / grid_.cell) + 1);
    grid_.cells.assign(static_cast<size_t>(grid_.nx) * grid_.ny, {});
    for (GtsVertex* v : vs) {
        const int i = std::clamp(static_cast<int>((GTS_POINT(v)->x - grid_.x0) / grid_.cell), 0, grid_.nx - 1);
        const int j = std::clamp(static_cast<int>((GTS_POINT(v)->y - grid_.y0) / grid_.cell), 0, grid_.ny - 1);
        grid_.cells[static_cast<size_t>(j) * grid_.nx + i].push_back(v);
    }
    grid_.valid = true;
}

std::vector<GtsVertex*> SurfaceModel::verticesOnSegment(GtsVertex* a, GtsVertex* b)
{
    if (!grid_.valid) buildGrid();
    const GtsPoint* pa = GTS_POINT(a);
    const GtsPoint* pb = GTS_POINT(b);
    const double minx = std::min(pa->x, pb->x), maxx = std::max(pa->x, pb->x);
    const double miny = std::min(pa->y, pb->y), maxy = std::max(pa->y, pb->y);
    const double dx = pb->x - pa->x, dy = pb->y - pa->y, len2 = dx * dx + dy * dy;
    const double len = std::sqrt(len2), reach = grid_.cell * 0.7072;
    std::vector<std::pair<double, GtsVertex*>> on;
    const int i0 = std::clamp(static_cast<int>((minx - grid_.x0) / grid_.cell), 0, grid_.nx - 1);
    const int i1 = std::clamp(static_cast<int>((maxx - grid_.x0) / grid_.cell), 0, grid_.nx - 1);
    const int j0 = std::clamp(static_cast<int>((miny - grid_.y0) / grid_.cell), 0, grid_.ny - 1);
    const int j1 = std::clamp(static_cast<int>((maxy - grid_.y0) / grid_.cell), 0, grid_.ny - 1);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const double cx = grid_.x0 + (i + 0.5) * grid_.cell, cy = grid_.y0 + (j + 0.5) * grid_.cell;
            if (std::fabs((cx - pa->x) * dy - (cy - pa->y) * dx) > reach * len * 1.0001 + 1e-300) continue;
            for (GtsVertex* v : grid_.cells[static_cast<size_t>(j) * grid_.nx + i]) {
                if (v == a || v == b) continue;
                const GtsPoint* p = GTS_POINT(v);
                if (p->x < minx || p->x > maxx || p->y < miny || p->y > maxy) continue;
                if (orient(a, b, v) != 0.) continue;
                const double t = ((p->x - pa->x) * dx + (p->y - pa->y) * dy) / len2;
                if (t > 0. && t < 1.) on.emplace_back(t, v);
            }
        }
    std::sort(on.begin(), on.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
    std::vector<GtsVertex*> out;
    for (auto& o : on) out.push_back(o.second);
    return out;
}

bool SurfaceModel::constraintCrosses(GtsVertex* a, GtsVertex* b, std::string* error) const
{
    for (GtsVertex* v : verts_)
        for (GSList* i = v->segments; i; i = i->next) {
            if (!GTS_IS_CONSTRAINT(i->data) || GTS_SEGMENT(i->data)->v1 != v) continue;
            GtsVertex* r = GTS_SEGMENT(i->data)->v1;
            GtsVertex* s = GTS_SEGMENT(i->data)->v2;
            if (r == a || r == b || s == a || s == b) {
                GtsVertex* shared = (r == a || r == b) ? r : s;
                GtsVertex* other = shared == r ? s : r;
                GtsVertex* mine = shared == a ? b : a;
                const GtsPoint* ps = GTS_POINT(shared);
                const GtsPoint* po = GTS_POINT(other);
                const GtsPoint* pm = GTS_POINT(mine);
                if (orient(shared, other, mine) == 0 &&
                    (po->x - ps->x) * (pm->x - ps->x) + (po->y - ps->y) * (pm->y - ps->y) > 0) {
                    if (error) *error = "it overlaps an existing constraint";
                    return true;
                }
                continue;
            }
            if (!properCross(a, b, r, s)) continue;
            // crossing exactly at a vertex is fine: both are split there
            bool atVertex = false;
            for (GtsVertex* w : verts_) {
                if (w == a || w == b || w == r || w == s) continue;
                if (orient(a, b, w) != 0 || orient(r, s, w) != 0) continue;
                const GtsPoint* p = GTS_POINT(w);
                auto within = [&](GtsVertex* u, GtsVertex* t) {
                    return p->x >= std::min(GTS_POINT(u)->x, GTS_POINT(t)->x) && p->x <= std::max(GTS_POINT(u)->x, GTS_POINT(t)->x) &&
                           p->y >= std::min(GTS_POINT(u)->y, GTS_POINT(t)->y) && p->y <= std::max(GTS_POINT(u)->y, GTS_POINT(t)->y);
                };
                if (within(a, b) && within(r, s)) { atVertex = true; break; }
            }
            if (!atVertex) {
                if (error) *error = "it crosses constraint " + std::to_string(vindex_.count(r) ? vindex_.at(r) + 1 : 0) +
                                    "-" + std::to_string(vindex_.count(s) ? vindex_.at(s) + 1 : 0);
                return true;
            }
        }
    return false;
}

bool SurfaceModel::insertPiece(GtsVertex* p, GtsVertex* q, const CInfo& info, bool checkSafety, std::string* error)
{
    // checkSafety: an interactive edit (Delaunay flips only with Keep
    // Delaunay); otherwise a rebuild, which always restores Delaunay.
    const bool delaunay = !checkSafety || settings_.keepDelaunay;
    const VPair k = key(p, q);
    if (GtsEdge* ex = edgeBetween(p, q, true)) {
        if (GTS_IS_CONSTRAINT(ex)) {
            if (!cinfo_.count(k)) cinfo_[k] = info;
            return true;
        }
        GtsEdge* c = gts_edge_new(GTS_EDGE_CLASS(gts_constraint_class()), p, q);
        gts_edge_replace(ex, c);
        gts_object_destroy(GTS_OBJECT(ex));
        cinfo_[k] = info;
        return true;
    }

    // The constraint is inserted here rather than with
    // gts_delaunay_add_constraint(): that function assumes general position
    // and aborts (cdt.c remove_intersected_edge, g_assert (o2 == 0.)) when
    // q is collinear with an edge it crosses - common in gridded or
    // surveyed data. Walk the faces crossed by p-q, remove them and fill
    // both sides again. No vertex lies inside p-q (pieces are split there).
    GtsVertex *left = nullptr, *right = nullptr;     // ends of the crossed edge
    GtsFace* cur = nullptr;
    for (GtsFace* g : facesOf(p)) {
        GtsVertex *x, *y, *z, *u, *w;
        faceVertices(g, &x, &y, &z);
        if (x == p)      { u = y; w = z; }
        else if (y == p) { u = z; w = x; }
        else             { u = x; w = y; }
        if (orient(p, q, u) < 0 && orient(p, q, w) > 0) { cur = g; right = u; left = w; break; }
    }
    if (!cur) {
        if (error) *error = "it would run outside the surface";
        return false;
    }
    std::vector<GtsFace*> crossed { cur };
    std::vector<GtsVertex*> L { left }, R { right };
    for (size_t steps = 0;; ++steps) {
        GtsEdge* e = edgeBetween(left, right, true);
        GtsFace* g = nullptr;
        if (e)
            for (GSList* i = e->triangles; i; i = i->next)
                if (GTS_IS_FACE(i->data) && GTS_FACE(i->data) != cur &&
                    gts_face_has_parent_surface(GTS_FACE(i->data), s_)) g = GTS_FACE(i->data);
        if (!g) {
            if (error) *error = "it would cross the boundary of the surface";
            return false;
        }
        crossed.push_back(g);
        GtsVertex *x, *y, *z, *t = nullptr;
        faceVertices(g, &x, &y, &z);
        for (GtsVertex* v : { x, y, z }) if (v != left && v != right) t = v;
        if (t == q) break;
        const double o = orient(p, q, t);
        if (o > 0)      { L.push_back(t); left = t; }
        else if (o < 0) { R.push_back(t); right = t; }
        else {
            if (error) *error = "it passes through a vertex";
            return false;
        }
        cur = g;
        if (steps > static_cast<size_t>(gts_surface_face_number(s_))) {
            if (error) *error = "the faces along it could not be followed";
            return false;
        }
    }
    // the two polygons on either side, counter-clockwise
    auto ccw = [](std::vector<GtsVertex*> ring) {
        double a = 0;
        for (size_t i = 0; i < ring.size(); ++i) {
            const GtsPoint* u = GTS_POINT(ring[i]);
            const GtsPoint* w = GTS_POINT(ring[(i + 1) % ring.size()]);
            a += u->x * w->y - w->x * u->y;
        }
        if (a < 0) std::reverse(ring.begin(), ring.end());
        return ring;
    };
    std::vector<GtsVertex*> lp { p }, rp { p };
    lp.insert(lp.end(), L.begin(), L.end());
    rp.insert(rp.end(), R.begin(), R.end());
    lp.push_back(q);
    rp.push_back(q);
    std::vector<std::array<GtsVertex*, 3>> lt, rt;
    if (!earClip(ccw(lp), true, &lt) || !earClip(ccw(rp), true, &rt)) {
        if (error) *error = "the faces along it could not be re-triangulated";
        return false;
    }
    if (GtsEdge* fl = edgeBetween(p, q, false)) gts_object_destroy(GTS_OBJECT(fl));   // faceless leftover
    for (GtsFace* f : crossed) gts_surface_remove_face(s_, f);   // crossed constraints stay, floating
    gts_edge_new(GTS_EDGE_CLASS(gts_constraint_class()), p, q);
    std::vector<VPair> flips;
    for (const auto* tris : { &lt, &rt })
        for (const auto& t : *tris) {
            makeFace(t[0], t[1], t[2]);
            flips.push_back(key(t[0], t[1]));
            flips.push_back(key(t[1], t[2]));
            flips.push_back(key(t[2], t[0]));
        }
    cinfo_[k] = info;
    if (delaunay) lawson(flips);
    return true;
}

int SurfaceModel::addConstraintV(GtsVertex* a, GtsVertex* b, const CInfo& info, bool checkSafety, std::string* error)
{
    if (a == b) { if (error) *error = "a constraint needs two different vertices"; return -1; }
    if (GTS_POINT(a)->x == GTS_POINT(b)->x && GTS_POINT(a)->y == GTS_POINT(b)->y) {
        if (error) *error = "the two vertices have the same x, y";
        return -1;
    }
    if (GtsEdge* ex = edgeBetween(a, b, false))
        if (GTS_IS_CONSTRAINT(ex)) { if (error) *error = "these vertices are already joined by a constraint"; return -1; }
    gtsio::Document before;
    if (checkSafety) {
        if (constraintCrosses(a, b, error)) {
            if (error) *error = "refused: " + *error + " (add a vertex at the crossing first)";
            return -1;
        }
        bool aIn = false, bIn = false;
        for (GSList* i = a->segments; i && !aIn; i = i->next) aIn = GTS_IS_EDGE(i->data) && GTS_EDGE(i->data)->triangles;
        for (GSList* i = b->segments; i && !bIn; i = i->next) bIn = GTS_IS_EDGE(i->data) && GTS_EDGE(i->data)->triangles;
        if (!aIn || !bIn) { if (error) *error = "both vertices must be part of the surface"; return -1; }
        before = snapshot();
    }
    std::vector<GtsVertex*> chain;
    chain.push_back(a);
    for (GtsVertex* v : verticesOnSegment(a, b)) chain.push_back(v);
    chain.push_back(b);
    for (size_t k = 0; k + 1 < chain.size(); ++k) {
        CInfo ci = info;
        if (k > 0) ci.seq = ++seq_;
        if (!insertPiece(chain[k], chain[k + 1], ci, checkSafety, error)) {
            if (checkSafety) rollback(before);
            return -1;
        }
    }
    return 0;
}

int SurfaceModel::addConstraint(int a, int b, const std::string& tag, std::string* error)
{
    const int n = static_cast<int>(verts_.size());
    if (a < 0 || b < 0 || a >= n || b >= n) { if (error) *error = "invalid vertex"; return -1; }
    long long seq;
    {
        FloatingGuard g;
        CInfo info;
        info.tag = tag;
        info.seq = seq = ++seq_;
        if (addConstraintV(verts_[a], verts_[b], info, true, error) < 0) { refresh(); return -1; }
    }
    cleanup();
    refresh();
    for (size_t i = 0; i < cons_.size(); ++i)
        if (cinfo_.count(key(verts_[cons_[i].a], verts_[cons_[i].b])) &&
            cinfo_.at(key(verts_[cons_[i].a], verts_[cons_[i].b])).seq == seq)
            return static_cast<int>(i);
    return static_cast<int>(cons_.size()) - 1;
}

static GtsEdge* constraintEdge(GtsVertex* a, GtsVertex* b)
{
    for (GSList* i = a->segments; i; i = i->next) {
        GtsSegment* s = GTS_SEGMENT(i->data);
        if (GTS_IS_CONSTRAINT(s) && ((s->v1 == a && s->v2 == b) || (s->v1 == b && s->v2 == a))) return GTS_EDGE(s);
    }
    return nullptr;
}

bool SurfaceModel::unconstrain(int ci, std::string* error)
{
    if (ci < 0 || ci >= static_cast<int>(cons_.size())) return false;
    GtsVertex* a = verts_[cons_[ci].a];
    GtsVertex* b = verts_[cons_[ci].b];
    GtsEdge* c = constraintEdge(a, b);
    if (!c) { if (error) *error = "constraint not found"; return false; }
    {
        FloatingGuard g;
        if (c->triangles) {
            GtsEdge* plain = gts_edge_new(s_->edge_class, GTS_SEGMENT(c)->v1, GTS_SEGMENT(c)->v2);
            gts_edge_replace(c, plain);
        }
        gts_object_destroy(GTS_OBJECT(c));
        cinfo_.erase(key(a, b));
    }
    cleanup();
    refresh();
    return true;
}

bool SurfaceModel::reverseConstraint(int ci, std::string* error)
{
    if (ci < 0 || ci >= static_cast<int>(cons_.size())) return false;
    GtsVertex* a = verts_[cons_[ci].a];
    GtsVertex* b = verts_[cons_[ci].b];
    GtsEdge* c = constraintEdge(a, b);
    if (!c) { if (error) *error = "constraint not found"; return false; }
    {
        FloatingGuard g;
        GtsEdge* r = gts_edge_new(GTS_EDGE_CLASS(gts_constraint_class()), GTS_SEGMENT(c)->v2, GTS_SEGMENT(c)->v1);
        if (c->triangles) gts_edge_replace(c, r);
        gts_object_destroy(GTS_OBJECT(c));
    }
    refresh();
    return true;
}

bool SurfaceModel::setConstraintTag(int ci, const std::string& tag)
{
    if (ci < 0 || ci >= static_cast<int>(cons_.size())) return false;
    cinfo_[key(verts_[cons_[ci].a], verts_[cons_[ci].b])].tag = tag;
    refresh();
    return true;
}

bool SurfaceModel::setConstraintEnds(int ci, int a, int b, std::string* error)
{
    if (ci < 0 || ci >= static_cast<int>(cons_.size())) return false;
    const ConstraintInfo old = cons_[ci];
    if ((old.a == a && old.b == b)) return true;
    if (old.a == b && old.b == a) return reverseConstraint(ci, error);
    const gtsio::Document before = snapshot();
    if (!unconstrain(ci, error)) return false;
    if (addConstraint(a, b, old.tag, error) < 0) {
        rollback(before);
        refresh();
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Vertex edits

int SurfaceModel::addVertex(double x, double y, double z, std::string* error)
{
    for (size_t i = 0; i < verts_.size(); ++i)
        if (GTS_POINT(verts_[i])->x == x && GTS_POINT(verts_[i])->y == y) {
            if (error) *error = "vertex " + std::to_string(i + 1) + " already has these x, y coordinates";
            return -1;
        }
    const int idx = static_cast<int>(verts_.size());
    {
        FloatingGuard g;
        GtsVertex* v = gts_vertex_new(s_->vertex_class, x, y, z);
        if (gts_surface_face_number(s_) > 0 && !insertVertex(v, error)) {
            gts_object_destroy(GTS_OBJECT(v));
            return -1;
        }
        verts_.push_back(v);
        vextra_.push_back({});
        grid_.valid = false;
    }
    if (gts_surface_face_number(s_) == 0 && verts_.size() >= 3) {
        // No surface yet: triangulate as soon as three vertices are not collinear.
        bool collinear = true;
        for (size_t i = 2; i < verts_.size() && collinear; ++i)
            if (orient(verts_[0], verts_[1], verts_[i]) != 0) collinear = false;
        if (!collinear) rebuildCdt(CdtOptions(), nullptr);
    }
    cleanup();
    refresh();
    return idx;
}

bool SurfaceModel::setVertexExtra(int i, const std::string& extra)
{
    if (i < 0 || i >= static_cast<int>(verts_.size())) return false;
    vextra_[i] = extra;
    refresh();
    return true;
}

bool SurfaceModel::moveVertex(int i, double x, double y, double z, std::string* error)
{
    if (i < 0 || i >= static_cast<int>(verts_.size())) return false;
    GtsVertex* v = verts_[i];
    GtsPoint* p = GTS_POINT(v);
    if (p->x == x && p->y == y) { p->z = z; refresh(); return true; }
    for (size_t k = 0; k < verts_.size(); ++k)
        if (static_cast<int>(k) != i && GTS_POINT(verts_[k])->x == x && GTS_POINT(verts_[k])->y == y) {
            if (error) *error = "vertex " + std::to_string(k + 1) + " already has these x, y coordinates";
            return false;
        }
    const double ox = p->x, oy = p->y, oz = p->z;
    grid_.valid = false;
    std::vector<GtsFace*> fs = facesOf(v);
    p->x = x; p->y = y; p->z = z;
    bool fold = false;
    for (GtsFace* f : fs) {
        GtsVertex *a, *b, *c;
        gts_triangle_vertices(GTS_TRIANGLE(f), &a, &b, &c);
        if (orient(a, b, c) <= 0) { fold = true; break; }
    }
    if (!fold && vinfo_[i].boundary) {
        // a boundary vertex must not pull its edges across the rest of the boundary
        for (const EdgeInfo& e : edges_) {
            if (e.faces != 1 || e.a == i || e.b == i) continue;
            for (GtsFace* f : fs) {
                GtsVertex *a, *b, *c;
                gts_triangle_vertices(GTS_TRIANGLE(f), &a, &b, &c);
                for (GtsVertex* o : { a, b, c })
                    if (o != v && properCross(v, o, verts_[e.a], verts_[e.b])) fold = true;
            }
        }
    }
    if (!fold) {
        if (settings_.keepDelaunay) {
            FloatingGuard g;
            std::vector<VPair> q;
            for (GtsFace* f : fs) {
                GtsVertex *a, *b, *c;
                faceVertices(f, &a, &b, &c);
                q.push_back(key(a, b)); q.push_back(key(b, c)); q.push_back(key(c, a));
            }
            lawson(q);
        }
        cleanup();
        refresh();
        return true;
    }
    p->x = ox; p->y = oy; p->z = oz;
    if (!settings_.keepDelaunay) {
        if (error) *error = "moving it there would fold triangles over (turn on Keep Delaunay to let the "
                            "surface re-triangulate around it)";
        return false;
    }
    // Take the vertex out, re-insert it at the new position, re-attach its constraints.
    const gtsio::Document before = snapshot();
    std::string err;
    bool ok = true;
    {
        FloatingGuard g;
        std::vector<Incident> inc = incidentConstraints(v);
        for (const Incident& in : inc) {
            if (GtsEdge* c = constraintEdge(v, in.other)) {
                if (c->triangles) gts_edge_replace(c, gts_edge_new(s_->edge_class, v, in.other));
                gts_object_destroy(GTS_OBJECT(c));
            }
            cinfo_.erase(key(v, in.other));
        }
        std::vector<VPair> chain;
        ok = detachVertex(v, &chain, &err);
        if (ok) {
            if (settings_.keepDelaunay) lawson(chain);
            cleanup();
            p->x = x; p->y = y; p->z = z;
            ok = insertVertex(v, &err);
        }
        for (size_t k = 0; ok && k < inc.size(); ++k) {
            GtsVertex* from = inc[k].outgoing ? v : inc[k].other;
            GtsVertex* to = inc[k].outgoing ? inc[k].other : v;
            if (addConstraintV(from, to, inc[k].info, true, &err) < 0) {
                ok = false;
                err = "a constraint through the vertex cannot follow it: " + err;
            }
        }
    }
    if (!ok) {
        rollback(before);
        refresh();
        if (error) *error = err;
        return false;
    }
    cleanup();
    refresh();
    return true;
}

bool SurfaceModel::deleteVertex(int i, std::string* error, std::string* note)
{
    if (i < 0 || i >= static_cast<int>(verts_.size())) return false;
    GtsVertex* v = verts_[i];
    {
        FloatingGuard g;
        std::vector<Incident> inc = incidentConstraints(v);
        std::vector<VPair> chain;
        if (!detachVertex(v, &chain, error)) return false;
        for (const Incident& in : inc) cinfo_.erase(key(v, in.other));
        gts_object_destroy(GTS_OBJECT(v));                 // also its edges
        verts_.erase(verts_.begin() + i);
        vextra_.erase(vextra_.begin() + i);
        grid_.valid = false;
        if (settings_.keepDelaunay) lawson(chain);
        // A vertex in the middle of a breakline: join the two neighbours again.
        if (inc.size() == 2 && inc[0].other != inc[1].other) {
            GtsVertex* from = inc[0].outgoing ? inc[1].other : inc[0].other;
            GtsVertex* to = inc[0].outgoing ? inc[0].other : inc[1].other;
            std::string e2;
            if (addConstraintV(from, to, inc[0].info, true, &e2) < 0) {
                if (note) *note = "The two constraints through the vertex were not joined again: " + e2 + ".";
            } else if (note) {
                *note = "The two constraints through the vertex were joined into one.";
            }
        }
    }
    cleanup();
    refresh();
    return true;
}

bool SurfaceModel::flipEdge(int ia, int ib, std::string* error)
{
    const int n = static_cast<int>(verts_.size());
    if (ia < 0 || ib < 0 || ia >= n || ib >= n) return false;
    GtsVertex* a = verts_[ia];
    GtsVertex* b = verts_[ib];
    GtsEdge* e = edgeBetween(a, b, true);
    if (!e) { if (error) *error = "not an edge of the surface"; return false; }
    if (GTS_IS_CONSTRAINT(e)) { if (error) *error = "a constraint cannot be flipped (remove the constraint first)"; return false; }
    std::vector<GtsFace*> fs;
    for (GSList* i = e->triangles; i; i = i->next)
        if (GTS_IS_FACE(i->data) && gts_face_has_parent_surface(GTS_FACE(i->data), s_)) fs.push_back(GTS_FACE(i->data));
    if (fs.size() != 2) { if (error) *error = "only an edge between two triangles can be flipped"; return false; }
    GtsVertex *c = nullptr, *d = nullptr;
    for (int k = 0; k < 2; ++k) {
        GtsVertex *x, *y, *z;
        faceVertices(fs[k], &x, &y, &z);
        for (GtsVertex* t : { x, y, z }) if (t != a && t != b) (k == 0 ? c : d) = t;
    }
    if (!c || !d || c == d) { if (error) *error = "unexpected triangles around the edge"; return false; }
    if (edgeBetween(c, d, true)) { if (error) *error = "the opposite vertices are already joined by an edge"; return false; }
    if (!properCross(a, b, c, d)) { if (error) *error = "the two triangles do not form a convex quadrilateral"; return false; }
    {
        FloatingGuard g;
        gts_surface_remove_face(s_, fs[0]);
        gts_surface_remove_face(s_, fs[1]);
        makeFace(c, d, a);
        makeFace(d, c, b);
    }
    cleanup();
    refresh();
    return true;
}

bool SurfaceModel::deleteFace(int t, std::string* error)
{
    if (t < 0 || t >= static_cast<int>(faceOf_.size())) { if (error) *error = "invalid face"; return false; }
    {
        FloatingGuard g;
        gts_surface_remove_face(s_, faceOf_[t]);
    }
    cleanup();
    refresh();
    return true;
}

// ---------------------------------------------------------------------------
// Whole-surface operations

int SurfaceModel::restoreDelaunay()
{
    int flips;
    {
        FloatingGuard g;
        std::vector<GtsEdge*> es;
        gts_surface_foreach_edge(s_, collectEdge, &es);
        std::vector<VPair> q;
        for (GtsEdge* e : es)
            if (!GTS_IS_CONSTRAINT(e)) q.push_back(key(GTS_SEGMENT(e)->v1, GTS_SEGMENT(e)->v2));
        flips = lawson(q);
    }
    cleanup();
    refresh();
    return flips;
}

void SurfaceModel::applyRemovals(const CdtOptions& opt)
{
    if (opt.removeHull) gts_delaunay_remove_hull(s_);
    if (!opt.removeHoles) return;
    std::vector<GtsFace*> faces;
    gts_surface_foreach_face(s_, collectFace, &faces);
    std::unordered_set<GtsFace*> hole;
    std::vector<GtsFace*> stack;
    for (GtsFace* f : faces) {
        GtsTriangle* t = GTS_TRIANGLE(f);
        GtsVertex *a, *b, *c;
        gts_triangle_vertices(t, &a, &b, &c);
        for (GtsEdge* e : { t->e1, t->e2, t->e3 }) {
            if (!GTS_IS_CONSTRAINT(e)) continue;
            GtsSegment* s = GTS_SEGMENT(e);
            GtsVertex* third = (a != s->v1 && a != s->v2) ? a : (b != s->v1 && b != s->v2) ? b : c;
            if (orient(s->v1, s->v2, third) < 0) {              // face on the right: outside
                if (hole.insert(f).second) stack.push_back(f);
                break;
            }
        }
    }
    while (!stack.empty()) {
        GtsFace* f = stack.back();
        stack.pop_back();
        GtsTriangle* t = GTS_TRIANGLE(f);
        for (GtsEdge* e : { t->e1, t->e2, t->e3 }) {
            if (GTS_IS_CONSTRAINT(e)) continue;
            for (GSList* i = e->triangles; i; i = i->next) {
                if (!GTS_IS_FACE(i->data)) continue;
                GtsFace* nf = GTS_FACE(i->data);
                if (nf != f && gts_face_has_parent_surface(nf, s_) && hole.insert(nf).second) stack.push_back(nf);
            }
        }
    }
    for (GtsFace* f : hole) gts_surface_remove_face(s_, f);
}

bool SurfaceModel::rebuildCdt(const CdtOptions& opt, std::string* info)
{
    // what to keep: vertices in order, constraints in order with direction
    struct C { int a, b; CInfo info; };
    std::vector<double> xyz;
    for (GtsVertex* v : verts_) { xyz.push_back(GTS_POINT(v)->x); xyz.push_back(GTS_POINT(v)->y); xyz.push_back(GTS_POINT(v)->z); }
    std::vector<std::string> extras = vextra_;
    std::vector<C> cons;
    {
        std::unordered_map<GtsVertex*, int> vi;
        for (size_t i = 0; i < verts_.size(); ++i) vi[verts_[i]] = static_cast<int>(i);
        for (GtsVertex* v : verts_)
            for (GSList* i = v->segments; i; i = i->next)
                if (GTS_IS_CONSTRAINT(i->data) && GTS_SEGMENT(i->data)->v1 == v) {
                    GtsSegment* s = GTS_SEGMENT(i->data);
                    auto it = cinfo_.find(key(s->v1, s->v2));
                    CInfo ci;
                    if (it != cinfo_.end()) ci = it->second; else ci.seq = ++seq_;
                    cons.push_back({ vi.at(s->v1), vi.at(s->v2), ci });
                }
        std::sort(cons.begin(), cons.end(), [](const C& l, const C& r) { return l.info.seq < r.info.seq; });
    }
    std::vector<std::string> comments = fileComments_;
    destroyAll();
    fileComments_ = comments;

    FloatingGuard g;
    const size_t n = extras.size();
    for (size_t i = 0; i < n; ++i) {
        verts_.push_back(gts_vertex_new(s_->vertex_class, xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
        vextra_.push_back(extras[i]);
    }
    int duplicates = 0, dropped = 0;
    if (n >= 3) {
        GSList* list = nullptr;
        for (GtsVertex* v : verts_) list = g_slist_prepend(list, v);
        GtsTriangle* t = gts_triangle_enclosing(gts_triangle_class(), list, 100.);
        g_slist_free(list);
        GtsVertex *v1, *v2, *v3;
        gts_triangle_vertices(t, &v1, &v2, &v3);
        gts_surface_add_face(s_, gts_face_new(s_->face_class, t->e1, t->e2, t->e3));
        std::vector<GtsVertex*> placed(n);
        for (size_t i = 0; i < n; ++i) {
            GtsVertex* r = gts_delaunay_add_vertex(s_, verts_[i], nullptr);
            placed[i] = r ? r : verts_[i];
            if (r) ++duplicates;
        }
        grid_.valid = false;
        for (const C& c : cons) {
            GtsVertex* a = placed[c.a];
            GtsVertex* b = placed[c.b];
            std::string e;
            if (a == b || addConstraintV(a, b, c.info, false, &e) < 0) ++dropped;
        }
        gts_object_destroy(GTS_OBJECT(v1));
        gts_object_destroy(GTS_OBJECT(v2));
        gts_object_destroy(GTS_OBJECT(v3));
        applyRemovals(opt);
    }
    cleanup();
    refresh();
    int floating = 0;
    for (const auto& c : cons_) if (c.floating) ++floating;
    if (info) {
        *info = std::to_string(tris_.size()) + " triangles, " + std::to_string(cons_.size()) + " constraints.";
        if (duplicates) *info += " " + std::to_string(duplicates) + " vertices with the same x, y as another were left out.";
        if (dropped) *info += " " + std::to_string(dropped) + " zero-length constraints were skipped.";
        if (floating) *info += " " + std::to_string(floating) + " constraints were left out of the surface because a later constraint crosses them (kept, not in the surface).";
    }
    return true;
}

CoarsenResult SurfaceModel::coarsen(const CoarsenOptions& opt)
{
    CoarsenResult res;
    res.trianglesBefore = static_cast<int>(gts_surface_face_number(s_));
    int faces = res.trianglesBefore;
    const double inf = std::numeric_limits<double>::infinity();
    if (verts_.empty()) return res;

    // Removed vertices, in a grid, so a candidate's cost also covers the
    // original points already removed inside its neighbourhood.
    struct P { double x, y, z; };
    std::vector<P> gone;
    double x0 = GTS_POINT(verts_[0])->x, y0 = GTS_POINT(verts_[0])->y, x1 = x0, y1 = y0;
    for (GtsVertex* v : verts_) {
        x0 = std::min(x0, GTS_POINT(v)->x); x1 = std::max(x1, GTS_POINT(v)->x);
        y0 = std::min(y0, GTS_POINT(v)->y); y1 = std::max(y1, GTS_POINT(v)->y);
    }
    const int gn = std::max(1, static_cast<int>(std::sqrt(static_cast<double>(verts_.size())) / 2));
    const double gw = std::max((x1 - x0) / gn, 1e-300), gh = std::max((y1 - y0) / gn, 1e-300);
    std::vector<std::vector<int>> cells(static_cast<size_t>(gn) * gn);
    auto cellOf = [&](double x, double y) {
        const int i = std::clamp(static_cast<int>((x - x0) / gw), 0, gn - 1);
        const int j = std::clamp(static_cast<int>((y - y0) / gh), 0, gn - 1);
        return std::make_pair(i, j);
    };
    auto interp = [](const std::array<GtsVertex*, 3>& t, double x, double y, double* z) {
        const GtsPoint *a = GTS_POINT(t[0]), *b = GTS_POINT(t[1]), *c = GTS_POINT(t[2]);
        const double det = (b->y - c->y) * (a->x - c->x) + (c->x - b->x) * (a->y - c->y);
        if (det == 0) return false;
        const double l1 = ((b->y - c->y) * (x - c->x) + (c->x - b->x) * (y - c->y)) / det;
        const double l2 = ((c->y - a->y) * (x - c->x) + (a->x - c->x) * (y - c->y)) / det;
        const double l3 = 1 - l1 - l2, eps = -1e-12;
        if (l1 < eps || l2 < eps || l3 < eps) return false;
        *z = l1 * a->z + l2 * b->z + l3 * c->z;
        return true;
    };

    FloatingGuard g;
    auto cost = [&](GtsVertex* v) -> double {
        for (GSList* i = v->segments; i; i = i->next)
            if (GTS_IS_CONSTRAINT(i->data)) return inf;
        std::vector<GtsVertex*> ring;
        bool closed, ok;
        linkOf(v, &ring, &closed, &ok);
        if (!ok || !closed || ring.size() < 3) return inf;          // boundary or odd vertex
        std::vector<std::array<GtsVertex*, 3>> tris;
        if (!earClip(ring, true, &tris)) return inf;
        double err = -1, z;
        const GtsPoint* p = GTS_POINT(v);
        for (const auto& t : tris)
            if (interp(t, p->x, p->y, &z)) { err = std::fabs(p->z - z); break; }
        if (err < 0) return inf;
        // removed points inside the ring
        double rx0 = p->x, rx1 = p->x, ry0 = p->y, ry1 = p->y;
        for (GtsVertex* r : ring) {
            rx0 = std::min(rx0, GTS_POINT(r)->x); rx1 = std::max(rx1, GTS_POINT(r)->x);
            ry0 = std::min(ry0, GTS_POINT(r)->y); ry1 = std::max(ry1, GTS_POINT(r)->y);
        }
        const auto c0 = cellOf(rx0, ry0), c1 = cellOf(rx1, ry1);
        for (int j = c0.second; j <= c1.second; ++j)
            for (int i = c0.first; i <= c1.first; ++i)
                for (int k : cells[static_cast<size_t>(j) * gn + i]) {
                    const P& q = gone[k];
                    if (q.x < rx0 || q.x > rx1 || q.y < ry0 || q.y > ry1) continue;
                    for (const auto& t : tris)
                        if (interp(t, q.x, q.y, &z)) { err = std::max(err, std::fabs(q.z - z)); break; }
                }
        return err;
    };

    std::unordered_map<GtsVertex*, unsigned> version;
    using Item = std::tuple<double, unsigned, GtsVertex*>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> heap;
    for (GtsVertex* v : verts_) {
        const double c = cost(v);
        if (c < inf) heap.emplace(c, 0u, v);
    }
    std::unordered_set<GtsVertex*> removed;
    while (!heap.empty()) {
        auto [c, ver, v] = heap.top();
        heap.pop();
        if (removed.count(v) || version[v] != ver) continue;
        if (c > opt.maxError) break;
        if (opt.targetTriangles > 0 && faces <= opt.targetTriangles) break;
        std::vector<GtsVertex*> ring;
        bool closed, ok;
        linkOf(v, &ring, &closed, &ok);
        std::vector<VPair> chain;
        if (!detachVertex(v, &chain, nullptr)) { ++version[v]; continue; }
        const GtsPoint* p = GTS_POINT(v);
        gone.push_back({ p->x, p->y, p->z });
        const auto cell = cellOf(p->x, p->y);
        cells[static_cast<size_t>(cell.second) * gn + cell.first].push_back(static_cast<int>(gone.size()) - 1);
        gts_object_destroy(GTS_OBJECT(v));
        removed.insert(v);
        faces -= 2;
        ++res.removed;
        if (settings_.keepDelaunay) lawson(chain);
        // costs of the neighbours (and theirs, after flips) changed
        std::unordered_set<GtsVertex*> touched(ring.begin(), ring.end());
        for (GtsVertex* r : ring) {
            std::vector<GtsVertex*> rr;
            bool c2, ok2;
            linkOf(r, &rr, &c2, &ok2);
            touched.insert(rr.begin(), rr.end());
        }
        for (GtsVertex* t : touched) {
            if (removed.count(t)) continue;
            const double nc = cost(t);
            const unsigned nv = ++version[t];
            if (nc < inf) heap.emplace(nc, nv, t);
        }
    }
    if (!removed.empty()) {
        std::vector<GtsVertex*> vs;
        std::vector<std::string> ex;
        for (size_t i = 0; i < verts_.size(); ++i)
            if (!removed.count(verts_[i])) { vs.push_back(verts_[i]); ex.push_back(vextra_[i]); }
        verts_.swap(vs);
        vextra_.swap(ex);
        grid_.valid = false;
    }
    cleanup();
    refresh();
    res.trianglesAfter = static_cast<int>(tris_.size());
    // measured on the result (flips after a removal can change it slightly)
    for (const P& q : gone) {
        bool inside = false;
        const double z = interpolateZ(q.x, q.y, &inside);
        if (inside) res.largestError = std::max(res.largestError, std::fabs(q.z - z));
    }
    return res;
}

CheckReport SurfaceModel::check() const
{
    CheckReport r;
    r.vertices = static_cast<int>(verts_.size());
    r.faces = static_cast<int>(tris_.size());
    r.edges = static_cast<int>(edges_.size());
    for (GtsFace* f : faceOf_) {
        GtsVertex *a, *b, *c;
        gts_triangle_vertices(GTS_TRIANGLE(f), &a, &b, &c);
        const double o = orient(a, b, c);
        if (o < 0) ++r.clockwiseFaces;
        if (o == 0) ++r.degenerateFaces;
    }
    std::vector<GtsEdge*> es;
    gts_surface_foreach_edge(s_, collectEdge, &es);
    for (GtsEdge* e : es) {
        std::vector<GtsFace*> fs;
        for (GSList* i = e->triangles; i; i = i->next)
            if (GTS_IS_FACE(i->data) && gts_face_has_parent_surface(GTS_FACE(i->data), s_)) fs.push_back(GTS_FACE(i->data));
        if (fs.size() > 2) ++r.nonManifoldEdges;
        if (fs.size() != 2 || GTS_IS_CONSTRAINT(e)) continue;
        GtsVertex *x, *y, *z, *x2, *y2, *z2, *d = nullptr;
        faceVertices(fs[0], &x, &y, &z);
        faceVertices(fs[1], &x2, &y2, &z2);
        for (GtsVertex* t : { x2, y2, z2 })
            if (t != GTS_SEGMENT(e)->v1 && t != GTS_SEGMENT(e)->v2) d = t;
        if (d && gts_point_in_circle(GTS_POINT(d), GTS_POINT(x), GTS_POINT(y), GTS_POINT(z)) > 0) ++r.delaunayViolations;
    }
    for (const auto& c : cons_) if (c.floating) ++r.floatingConstraints;
    for (const auto& v : vinfo_) if (v.faces == 0) ++r.isolatedVertices;
    std::vector<std::pair<double, double>> xy;
    for (const auto& v : vinfo_) xy.push_back({ v.x, v.y });
    std::sort(xy.begin(), xy.end());
    for (size_t i = 1; i < xy.size(); ++i) if (xy[i] == xy[i - 1]) ++r.duplicateXY;
    return r;
}

} // namespace gtsedit
