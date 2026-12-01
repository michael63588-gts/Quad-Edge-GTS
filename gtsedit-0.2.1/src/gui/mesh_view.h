// mesh_view.h - top-down (x, y) view of the surface with picking and edit tools.
#pragma once

#include <QPointF>
#include <QWidget>
#include <functional>

namespace gtsedit { class SurfaceModel; }

class MeshView : public QWidget {
    Q_OBJECT
public:
    enum class Tool { Select, AddVertex, AddConstraint, FlipEdge, Delete };
    enum class Kind { None, Vertex, Edge, Face, Constraint };
    struct Selection {
        Kind kind = Kind::None;
        int index = -1;       // vertex, edge, face or constraint index
        bool operator==(const Selection& o) const { return kind == o.kind && index == o.index; }
    };

    explicit MeshView(QWidget* parent = nullptr);

    void setModel(const gtsedit::SurfaceModel* m);
    void setTool(Tool t);
    Tool tool() const { return tool_; }

    const Selection& selection() const { return sel_; }
    void select(Kind k, int index);
    void clearSelection() { select(Kind::None, -1); }

    void setFillTriangles(bool on) { fill_ = on; update(); }
    void setColorByHeight(bool on) { colorZ_ = on; update(); }
    void fitView();
    void modelChanged();          // call after any change; keeps the selection valid

    // Called by the Add-constraint tool for a click on empty space: adds a
    // vertex there and returns its index (or -1).
    std::function<int(double x, double y)> addVertexHandler;

    QPointF toScreen(double x, double y) const;
    QPointF toWorld(const QPointF& s) const;

signals:
    void selectionChanged();
    void addVertexRequested(double x, double y);
    void moveVertexRequested(int vertex, double x, double y);
    void addConstraintRequested(int a, int b);
    void flipRequested(int edge);
    void deleteRequested(MeshView::Selection what);
    void cursorMoved(double x, double y);
    void statusMessage(const QString& text);

protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void wheelEvent(QWheelEvent*) override;
    void keyPressEvent(QKeyEvent*) override;
    void resizeEvent(QResizeEvent*) override;
    void leaveEvent(QEvent*) override;

private:
    int  pickVertex(const QPointF& s, double radiusPx = 8.0) const;
    int  pickConstraint(const QPointF& s, double radiusPx = 6.0) const;
    int  pickEdge(const QPointF& s, double radiusPx = 6.0) const;
    int  pickFace(const QPointF& s) const;
    Selection pickAny(const QPointF& s, bool vertices, bool constraints, bool edges, bool faces) const;
    void zoomAt(const QPointF& s, double factor);
    void restoreCursor();

    const gtsedit::SurfaceModel* model_ = nullptr;
    Tool tool_ = Tool::Select;

    double cx_ = 0, cy_ = 0;      // world point at the widget centre
    double scale_ = 100;          // pixels per world unit
    bool   fitted_ = false;

    Selection sel_;
    Selection hover_;
    int pendingStart_ = -1;       // first vertex of a constraint being added

    bool panning_ = false;
    bool dragging_ = false;
    QPointF pressPos_, lastPos_, cursor_;

    bool fill_ = true;
    bool colorZ_ = false;
};
