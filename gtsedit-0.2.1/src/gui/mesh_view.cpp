// mesh_view.cpp - see mesh_view.h
#include "mesh_view.h"

#include "model/surface_model.h"

#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <limits>

using gtsedit::SurfaceModel;

namespace {

double distToSegment(const QPointF& p, const QPointF& a, const QPointF& b)
{
    const QPointF ab = b - a;
    const double len2 = ab.x() * ab.x() + ab.y() * ab.y();
    double t = len2 > 0 ? ((p.x() - a.x()) * ab.x() + (p.y() - a.y()) * ab.y()) / len2 : 0;
    t = std::clamp(t, 0.0, 1.0);
    const QPointF q = a + t * ab;
    return std::hypot(p.x() - q.x(), p.y() - q.y());
}

QColor heightColor(double t)   // t in [0,1]: blue -> green -> yellow
{
    t = std::clamp(t, 0.0, 1.0);
    const int r = static_cast<int>(255 * std::clamp(2 * t - 0.6, 0.0, 1.0));
    const int g = static_cast<int>(120 + 120 * t);
    const int b = static_cast<int>(230 * (1 - t));
    return QColor(r, g, b, 160);
}

const QColor kSelect(240, 130, 0);
const QColor kConstraint(20, 60, 200);
const QColor kFloating(200, 30, 30);

} // namespace

MeshView::MeshView(QWidget* parent) : QWidget(parent)
{
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(400, 300);
    setAutoFillBackground(true);
    QPalette pal = palette();
    pal.setColor(QPalette::Window, QColor(250, 250, 248));
    setPalette(pal);
}

void MeshView::setModel(const SurfaceModel* m)
{
    model_ = m;
    fitted_ = false;
    sel_ = Selection();
    hover_ = Selection();
    pendingStart_ = -1;
    fitView();
    emit selectionChanged();
}

void MeshView::restoreCursor()
{
    switch (tool_) {
    case Tool::Select:   setCursor(Qt::ArrowCursor); break;
    case Tool::Delete:
    case Tool::FlipEdge: setCursor(Qt::PointingHandCursor); break;
    default:             setCursor(Qt::CrossCursor); break;
    }
}

void MeshView::setTool(Tool t)
{
    tool_ = t;
    pendingStart_ = -1;
    hover_ = Selection();
    restoreCursor();
    switch (t) {
    case Tool::Select:
        emit statusMessage(tr("Select: click a vertex, edge, constraint or face; drag a vertex to move it")); break;
    case Tool::AddVertex:
        emit statusMessage(tr("Add vertex: click inside the surface, on an edge, or outside next to the boundary")); break;
    case Tool::AddConstraint:
        emit statusMessage(tr("Add constraint: click the start vertex, then the end vertex (empty space adds a vertex)")); break;
    case Tool::FlipEdge:
        emit statusMessage(tr("Flip edge: click an edge between two triangles to swap it for the other diagonal")); break;
    case Tool::Delete:
        emit statusMessage(tr("Delete: click a vertex, a constraint (the edge stays) or inside a face")); break;
    }
    update();
}

void MeshView::select(Kind k, int index)
{
    Selection s { index < 0 ? Kind::None : k, index < 0 ? -1 : index };
    if (s == sel_) return;
    sel_ = s;
    emit selectionChanged();
    update();
}

void MeshView::modelChanged()
{
    if (!model_) return;
    auto limit = [&](Kind k) -> int {
        switch (k) {
        case Kind::Vertex:     return static_cast<int>(model_->vertices().size());
        case Kind::Edge:       return static_cast<int>(model_->edges().size());
        case Kind::Face:       return static_cast<int>(model_->triangles().size());
        case Kind::Constraint: return static_cast<int>(model_->constraints().size());
        default:               return 0;
        }
    };
    if (sel_.index >= limit(sel_.kind)) sel_ = Selection();
    if (hover_.index >= limit(hover_.kind)) hover_ = Selection();
    if (pendingStart_ >= static_cast<int>(model_->vertices().size())) pendingStart_ = -1;
    if (!fitted_) fitView();
    emit selectionChanged();
    update();
}

void MeshView::fitView()
{
    if (!model_ || model_->vertices().empty()) { cx_ = cy_ = 0; scale_ = 100; update(); return; }
    double x0 = std::numeric_limits<double>::max(), y0 = x0, x1 = -x0, y1 = -x0;
    for (const auto& p : model_->vertices()) {
        x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
        y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
    }
    cx_ = 0.5 * (x0 + x1);
    cy_ = 0.5 * (y0 + y1);
    const double w = std::max(x1 - x0, 1e-12), h = std::max(y1 - y0, 1e-12);
    scale_ = 0.9 * std::min(width() / w, height() / h);
    if (!std::isfinite(scale_) || scale_ <= 0) scale_ = 100;
    if (model_->vertices().size() == 1) scale_ = 100;
    fitted_ = true;
    update();
}

QPointF MeshView::toScreen(double x, double y) const
{
    return QPointF(width() * 0.5 + (x - cx_) * scale_, height() * 0.5 - (y - cy_) * scale_);
}

QPointF MeshView::toWorld(const QPointF& s) const
{
    return QPointF(cx_ + (s.x() - width() * 0.5) / scale_, cy_ - (s.y() - height() * 0.5) / scale_);
}

int MeshView::pickVertex(const QPointF& s, double radiusPx) const
{
    int best = -1;
    double bestD = radiusPx;
    const auto& vs = model_->vertices();
    for (size_t i = 0; i < vs.size(); ++i) {
        const QPointF q = toScreen(vs[i].x, vs[i].y);
        const double d = std::hypot(q.x() - s.x(), q.y() - s.y());
        if (d <= bestD) { bestD = d; best = static_cast<int>(i); }
    }
    return best;
}

int MeshView::pickConstraint(const QPointF& s, double radiusPx) const
{
    int best = -1;
    double bestD = radiusPx;
    const auto& vs = model_->vertices();
    const auto& cs = model_->constraints();
    for (size_t i = 0; i < cs.size(); ++i) {
        const double d = distToSegment(s, toScreen(vs[cs[i].a].x, vs[cs[i].a].y), toScreen(vs[cs[i].b].x, vs[cs[i].b].y));
        if (d <= bestD) { bestD = d; best = static_cast<int>(i); }
    }
    return best;
}

int MeshView::pickEdge(const QPointF& s, double radiusPx) const
{
    int best = -1;
    double bestD = radiusPx;
    const auto& vs = model_->vertices();
    const auto& es = model_->edges();
    for (size_t i = 0; i < es.size(); ++i) {
        const double d = distToSegment(s, toScreen(vs[es[i].a].x, vs[es[i].a].y), toScreen(vs[es[i].b].x, vs[es[i].b].y));
        if (d <= bestD) { bestD = d; best = static_cast<int>(i); }
    }
    return best;
}

int MeshView::pickFace(const QPointF& s) const
{
    const QPointF w = toWorld(s);
    return model_->triangleAt(w.x(), w.y());
}

MeshView::Selection MeshView::pickAny(const QPointF& s, bool vertices, bool constraints, bool edges, bool faces) const
{
    if (!model_) return {};
    if (vertices)    { const int i = pickVertex(s);     if (i >= 0) return { Kind::Vertex, i }; }
    if (constraints) { const int i = pickConstraint(s); if (i >= 0) return { Kind::Constraint, i }; }
    if (edges)       { const int i = pickEdge(s);       if (i >= 0) return { Kind::Edge, i }; }
    if (faces)       { const int i = pickFace(s);       if (i >= 0) return { Kind::Face, i }; }
    return {};
}

void MeshView::zoomAt(const QPointF& s, double factor)
{
    const QPointF before = toWorld(s);
    scale_ = std::clamp(scale_ * factor, 1e-9, 1e12);
    const QPointF after = toWorld(s);
    cx_ += before.x() - after.x();
    cy_ += before.y() - after.y();
    update();
}

// ---------------------------------------------------------------------------

void MeshView::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    if (!model_) return;
    const auto& vs = model_->vertices();
    const auto& cs = model_->constraints();
    const auto& ts = model_->triangles();
    const auto& es = model_->edges();
    auto S = [&](int i) { return toScreen(vs[i].x, vs[i].y); };

    // faces
    if (fill_) {
        double z0 = 0, z1 = 1;
        if (colorZ_ && !vs.empty()) {
            z0 = z1 = vs[0].z;
            for (const auto& q : vs) { z0 = std::min(z0, q.z); z1 = std::max(z1, q.z); }
            if (z1 == z0) z1 = z0 + 1;
        }
        p.setPen(Qt::NoPen);
        const QColor plain(205, 220, 240, 170);
        for (const auto& t : ts) {
            const QPointF poly[3] = { S(t.a), S(t.b), S(t.c) };
            p.setBrush(colorZ_ ? heightColor(((vs[t.a].z + vs[t.b].z + vs[t.c].z) / 3 - z0) / (z1 - z0)) : plain);
            p.drawPolygon(poly, 3);
        }
    }
    auto highlightFace = [&](int f, const QColor& c) {
        if (f < 0 || f >= static_cast<int>(ts.size())) return;
        const QPointF poly[3] = { S(ts[f].a), S(ts[f].b), S(ts[f].c) };
        QColor fillc = c;
        fillc.setAlpha(110);
        p.setPen(QPen(c, 2));
        p.setBrush(fillc);
        p.drawPolygon(poly, 3);
    };
    if (sel_.kind == Kind::Face) highlightFace(sel_.index, kSelect);
    if (hover_.kind == Kind::Face) highlightFace(hover_.index, QColor(200, 60, 60));

    // edges (constraints are drawn below)
    {
        QVector<QLineF> inner, outer;
        for (const auto& e : es) {
            if (e.constraint >= 0) continue;
            (e.faces == 1 ? outer : inner).append(QLineF(S(e.a), S(e.b)));
        }
        p.setPen(QPen(QColor(115, 125, 140), 1.0));
        p.drawLines(inner);
        p.setPen(QPen(QColor(60, 60, 60), 1.6));
        p.drawLines(outer);
    }
    auto highlightEdge = [&](int e, const QColor& c) {
        if (e < 0 || e >= static_cast<int>(es.size())) return;
        p.setPen(QPen(c, 4));
        p.drawLine(S(es[e].a), S(es[e].b));
    };
    if (sel_.kind == Kind::Edge) highlightEdge(sel_.index, kSelect);
    if (hover_.kind == Kind::Edge) highlightEdge(hover_.index, QColor(200, 60, 60));

    // constraints, with a direction arrow (the domain is on the left)
    for (size_t i = 0; i < cs.size(); ++i) {
        const QPointF a = S(cs[i].a), b = S(cs[i].b);
        const bool sel = sel_.kind == Kind::Constraint && sel_.index == static_cast<int>(i);
        const bool hov = hover_.kind == Kind::Constraint && hover_.index == static_cast<int>(i);
        QPen pen(sel ? kSelect : hov ? QColor(200, 60, 60) : cs[i].floating ? kFloating : kConstraint,
                 sel || hov ? 4.0 : 2.5);
        if (cs[i].floating) pen.setStyle(Qt::DashLine);
        p.setPen(pen);
        p.drawLine(a, b);
        const QPointF d = b - a;
        const double len = std::hypot(d.x(), d.y());
        if (len > 30) {
            const QPointF u = d / len, n(-u.y(), u.x());
            const QPointF m = (a + b) / 2 + u * 5;
            QPainterPath arrow;
            arrow.moveTo(m);
            arrow.lineTo(m - u * 9 + n * 4.5);
            arrow.lineTo(m - u * 9 - n * 4.5);
            arrow.closeSubpath();
            p.fillPath(arrow, pen.color());
        }
    }

    if (tool_ == Tool::AddConstraint && pendingStart_ >= 0) {
        p.setPen(QPen(kConstraint, 1.5, Qt::DashLine));
        p.drawLine(S(pendingStart_), cursor_);
    }

    // vertices: smaller when they are packed tightly on screen
    double x0 = 0, x1 = 0, y0 = 0, y1 = 0;
    for (size_t i = 0; i < vs.size(); ++i) {
        if (i == 0) { x0 = x1 = vs[i].x; y0 = y1 = vs[i].y; }
        x0 = std::min(x0, vs[i].x); x1 = std::max(x1, vs[i].x);
        y0 = std::min(y0, vs[i].y); y1 = std::max(y1, vs[i].y);
    }
    const double spacingPx = vs.size() > 1 ? scale_ * std::sqrt((x1 - x0) * (y1 - y0) / vs.size()) : 100;
    const double half = spacingPx < 8 ? 1.0 : spacingPx < 16 ? 1.75 : 2.5;
    p.setPen(Qt::NoPen);
    for (size_t i = 0; i < vs.size(); ++i) {
        const QPointF s = S(static_cast<int>(i));
        if (s.x() < -10 || s.y() < -10 || s.x() > width() + 10 || s.y() > height() + 10) continue;
        if (vs[i].faces == 0) {
            p.setPen(QPen(kFloating, 1.5));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(s, 4, 4);
            p.setPen(Qt::NoPen);
        } else {
            p.setBrush(QColor(30, 30, 30));
            p.drawRect(QRectF(s.x() - half, s.y() - half, 2 * half, 2 * half));
        }
    }
    auto ring = [&](int i, const QColor& c) {
        if (i < 0 || i >= static_cast<int>(vs.size())) return;
        p.setPen(QPen(c, 2.5));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(S(i), 7, 7);
    };
    ring(pendingStart_, kConstraint);
    if (sel_.kind == Kind::Vertex) ring(sel_.index, kSelect);
    if (hover_.kind == Kind::Vertex) ring(hover_.index, QColor(200, 60, 60));

    if (dragging_ && sel_.kind == Kind::Vertex) {
        p.setPen(QPen(kSelect, 1.5, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(cursor_, 6, 6);
        p.drawLine(S(sel_.index), cursor_);
    }
}

void MeshView::mousePressEvent(QMouseEvent* e)
{
    const QPointF pos = e->position();
    pressPos_ = lastPos_ = cursor_ = pos;
    setFocus();

    if (e->button() == Qt::MiddleButton || e->button() == Qt::RightButton ||
        (e->button() == Qt::LeftButton && (e->modifiers() & Qt::ShiftModifier))) {
        panning_ = true;
        setCursor(Qt::ClosedHandCursor);
        return;
    }
    if (e->button() != Qt::LeftButton || !model_) return;

    const QPointF w = toWorld(pos);
    switch (tool_) {
    case Tool::Select: {
        Selection s = pickAny(pos, true, true, true, true);
        select(s.kind, s.index);
        if (s.kind == Kind::Vertex) dragging_ = true;
        break;
    }
    case Tool::AddVertex:
        emit addVertexRequested(w.x(), w.y());
        break;
    case Tool::AddConstraint: {
        int v = pickVertex(pos);
        if (v < 0 && addVertexHandler) v = addVertexHandler(w.x(), w.y());
        if (v < 0) break;
        if (pendingStart_ < 0) {
            pendingStart_ = v;
            emit statusMessage(tr("Constraint from vertex %1: click the end vertex (Esc to stop)").arg(v + 1));
        } else if (v != pendingStart_) {
            const int a = pendingStart_;
            pendingStart_ = v;              // chain: the end becomes the next start
            emit addConstraintRequested(a, v);
        }
        update();
        break;
    }
    case Tool::FlipEdge: {
        const int ed = pickEdge(pos);
        if (ed >= 0) emit flipRequested(ed);
        break;
    }
    case Tool::Delete: {
        Selection s = pickAny(pos, true, true, false, false);
        if (s.kind == Kind::None && pickEdge(pos) >= 0) {
            emit statusMessage(tr("An edge can't be deleted on its own: delete a face next to it, or flip it"));
            break;
        }
        if (s.kind == Kind::None) s = pickAny(pos, false, false, false, true);
        if (s.kind != Kind::None) emit deleteRequested(s);
        break;
    }
    }
}

void MeshView::mouseMoveEvent(QMouseEvent* e)
{
    const QPointF pos = e->position();
    cursor_ = pos;
    if (panning_) {
        const QPointF d = pos - lastPos_;
        cx_ -= d.x() / scale_;
        cy_ += d.y() / scale_;
        lastPos_ = pos;
    } else if (model_ && !dragging_) {
        Selection h;
        if (tool_ == Tool::FlipEdge) { const int ed = pickEdge(pos); if (ed >= 0) h = { Kind::Edge, ed }; }
        else if (tool_ == Tool::Delete) {
            h = pickAny(pos, true, true, false, false);
            if (h.kind == Kind::None && pickEdge(pos) < 0) h = pickAny(pos, false, false, false, true);
        }
        else if (tool_ == Tool::AddConstraint) { const int v = pickVertex(pos); if (v >= 0) h = { Kind::Vertex, v }; }
        hover_ = h;
    }
    const QPointF w = toWorld(pos);
    emit cursorMoved(w.x(), w.y());
    update();
}

void MeshView::mouseReleaseEvent(QMouseEvent* e)
{
    const QPointF pos = e->position();
    if (panning_) {
        panning_ = false;
        restoreCursor();
        return;
    }
    if (dragging_ && e->button() == Qt::LeftButton) {
        dragging_ = false;
        const QPointF d = pos - pressPos_;
        if (sel_.kind == Kind::Vertex && std::hypot(d.x(), d.y()) > 3) {
            const QPointF w = toWorld(pos);
            emit moveVertexRequested(sel_.index, w.x(), w.y());
        }
        update();
    }
}

void MeshView::leaveEvent(QEvent*)
{
    hover_ = Selection();
    update();
}

void MeshView::wheelEvent(QWheelEvent* e)
{
    zoomAt(e->position(), std::pow(1.2, e->angleDelta().y() / 120.0));
}

void MeshView::keyPressEvent(QKeyEvent* e)
{
    switch (e->key()) {
    case Qt::Key_Escape:
        if (pendingStart_ >= 0) { pendingStart_ = -1; update(); }
        else clearSelection();
        break;
    case Qt::Key_Delete:
    case Qt::Key_Backspace:
        if (sel_.kind != Kind::None) emit deleteRequested(sel_);
        break;
    case Qt::Key_Plus:
    case Qt::Key_Equal:
        zoomAt(QPointF(width() / 2.0, height() / 2.0), 1.25);
        break;
    case Qt::Key_Minus:
        zoomAt(QPointF(width() / 2.0, height() / 2.0), 0.8);
        break;
    default:
        QWidget::keyPressEvent(e);
    }
}

void MeshView::resizeEvent(QResizeEvent*)
{
    if (!fitted_) fitView();
}
