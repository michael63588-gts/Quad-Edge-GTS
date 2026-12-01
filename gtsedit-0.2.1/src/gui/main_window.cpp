// main_window.cpp - see main_window.h
#include "main_window.h"

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStatusBar>
#include <QTableWidget>
#include <QToolBar>
#include <QUndoCommand>
#include <QUndoStack>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

using namespace gtsedit;
using Kind = MeshView::Kind;

namespace {

class SnapshotCommand : public QUndoCommand {
public:
    SnapshotCommand(MainWindow* w, gtsio::Document before, gtsio::Document after, const QString& text)
        : QUndoCommand(text), w_(w), before_(std::move(before)), after_(std::move(after)) {}
    void undo() override { w_->restore(before_); }
    void redo() override
    {
        if (first_) { first_ = false; return; }   // already applied when pushed
        w_->restore(after_);
    }
private:
    MainWindow* w_;
    gtsio::Document before_, after_;
    bool first_ = true;
};

QString fromStd(const std::string& s) { return QString::fromStdString(s); }

QDoubleSpinBox* coordBox()
{
    auto* b = new QDoubleSpinBox;
    b->setDecimals(10);
    b->setRange(-1e15, 1e15);
    b->setSingleStep(0.1);
    b->setKeyboardTracking(false);
    return b;
}

QLabel* wrapLabel()
{
    auto* l = new QLabel;
    l->setWordWrap(true);
    l->setTextInteractionFlags(Qt::TextSelectableByMouse);
    return l;
}

enum Col { ColIndex, ColFrom, ColTo, ColTag, ColLength, ColStatus, ColCount };
enum Page { PageNone, PageVertex, PageEdge, PageFace, PageConstraint };

} // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent)
{
    undo_ = new QUndoStack(this);
    undo_->setUndoLimit(200);
    buildUi();
    buildMenus();
    connect(undo_, &QUndoStack::cleanChanged, this, [this] { updateTitle(); });
    view_->setModel(&model_);
    current_ = model_.toDocument();
    refreshAll();
    updateTitle();
    resize(1280, 820);
}

MainWindow::~MainWindow() = default;

void MainWindow::message(const QString& title, const QString& text, bool warning)
{
    statusBar()->showMessage(text, 15000);
    if (quiet_) return;
    if (warning) QMessageBox::warning(this, title, text);
    else QMessageBox::information(this, title, text);
}

// ---------------------------------------------------------------------------
// UI

void MainWindow::buildUi()
{
    view_ = new MeshView(this);
    setCentralWidget(view_);
    view_->addVertexHandler = [this](double x, double y) {
        const int before = static_cast<int>(model_.vertices().size());
        onAddVertex(x, y);
        return static_cast<int>(model_.vertices().size()) > before ? before : -1;
    };
    connect(view_, &MeshView::addVertexRequested, this, &MainWindow::onAddVertex);
    connect(view_, &MeshView::moveVertexRequested, this, &MainWindow::onMoveVertex);
    connect(view_, &MeshView::addConstraintRequested, this, &MainWindow::onAddConstraint);
    connect(view_, &MeshView::flipRequested, this, &MainWindow::onFlip);
    connect(view_, &MeshView::deleteRequested, this, &MainWindow::onDelete);
    connect(view_, &MeshView::selectionChanged, this, [this] {
        refreshSelectionPanel();
        if (updatingTable_) return;
        updatingTable_ = true;
        const auto& s = view_->selection();
        if (s.kind == Kind::Constraint && s.index < table_->rowCount()) {
            table_->selectRow(s.index);
            table_->scrollToItem(table_->item(s.index, 0));
        } else {
            table_->clearSelection();
        }
        updatingTable_ = false;
    });
    connect(view_, &MeshView::statusMessage, this, [this](const QString& t) { statusBar()->showMessage(t); });

    cursorLabel_ = new QLabel;
    countLabel_ = new QLabel;
    statusBar()->addPermanentWidget(countLabel_);
    statusBar()->addPermanentWidget(cursorLabel_);
    connect(view_, &MeshView::cursorMoved, this, [this](double x, double y) {
        bool inside = false;
        const double z = model_.interpolateZ(x, y, &inside);
        cursorLabel_->setText(inside ? QStringLiteral("x %1  y %2  z %3").arg(x, 0, 'g', 8).arg(y, 0, 'g', 8).arg(z, 0, 'g', 6)
                                     : QStringLiteral("x %1  y %2").arg(x, 0, 'g', 8).arg(y, 0, 'g', 8));
    });

    // ---- selection panel
    auto* selDock = new QDockWidget(tr("Selection"), this);
    selDock->setObjectName("selectionDock");
    stack_ = new QStackedWidget;

    noneLabel_ = wrapLabel();
    noneLabel_->setText(tr("Nothing selected.\n\nClick a vertex, an edge, a constraint or inside a face with the Select tool."));
    stack_->addWidget(noneLabel_);

    {   // vertex
        auto* w = new QWidget;
        auto* f = new QFormLayout(w);
        vertexLabel_ = wrapLabel();
        vx_ = coordBox(); vy_ = coordBox(); vz_ = coordBox();
        vextra_ = new QLineEdit;
        vextra_->setPlaceholderText(tr("extra data written after x y z"));
        auto* apply = new QPushButton(tr("Apply"));
        auto* del = new QPushButton(tr("Delete vertex"));
        f->addRow(vertexLabel_);
        f->addRow("x", vx_);
        f->addRow("y", vy_);
        f->addRow("z", vz_);
        f->addRow(tr("Extra"), vextra_);
        auto* row = new QHBoxLayout;
        row->addWidget(apply);
        row->addWidget(del);
        f->addRow(row);
        connect(apply, &QPushButton::clicked, this, &MainWindow::applyVertexPanel);
        connect(vextra_, &QLineEdit::returnPressed, this, &MainWindow::applyVertexPanel);
        connect(del, &QPushButton::clicked, this, [this] { onDelete(view_->selection()); });
        stack_->addWidget(w);
    }
    {   // edge
        auto* w = new QWidget;
        auto* l = new QVBoxLayout(w);
        edgeLabel_ = wrapLabel();
        flipBtn_ = new QPushButton(tr("Flip edge"));
        makeConBtn_ = new QPushButton(tr("Make it a constraint"));
        l->addWidget(edgeLabel_);
        l->addWidget(flipBtn_);
        l->addWidget(makeConBtn_);
        l->addStretch();
        connect(flipBtn_, &QPushButton::clicked, this, [this] { onFlip(view_->selection().index); });
        connect(makeConBtn_, &QPushButton::clicked, this, [this] {
            const int e = view_->selection().index;
            if (e < 0) return;
            const auto ed = model_.edges()[e];
            onAddConstraint(ed.a, ed.b);
        });
        stack_->addWidget(w);
    }
    {   // face
        auto* w = new QWidget;
        auto* l = new QVBoxLayout(w);
        faceLabel_ = wrapLabel();
        auto* del = new QPushButton(tr("Delete face"));
        l->addWidget(faceLabel_);
        l->addWidget(del);
        l->addStretch();
        connect(del, &QPushButton::clicked, this, [this] { onDelete(view_->selection()); });
        stack_->addWidget(w);
    }
    {   // constraint
        auto* w = new QWidget;
        auto* f = new QFormLayout(w);
        conLabel_ = wrapLabel();
        conTag_ = new QLineEdit;
        conTag_->setPlaceholderText(tr("no spaces"));
        auto* rev = new QPushButton(tr("Reverse"));
        rev->setToolTip(tr("Swap the direction (the domain is on the left of a constraint)"));
        auto* rem = new QPushButton(tr("Remove constraint"));
        rem->setToolTip(tr("The edge stays in the surface as a plain edge"));
        f->addRow(conLabel_);
        f->addRow(tr("Tag"), conTag_);
        auto* row = new QHBoxLayout;
        row->addWidget(rev);
        row->addWidget(rem);
        f->addRow(row);
        connect(conTag_, &QLineEdit::editingFinished, this, [this] {
            const int c = view_->selection().index;
            if (view_->selection().kind != Kind::Constraint || c < 0) return;
            const QString t = conTag_->text().trimmed();
            if (t.toStdString() == model_.constraints()[c].tag) return;
            if (t.contains(' ')) { statusBar()->showMessage(tr("A tag cannot contain spaces"), 8000); return; }
            edit(tr("Edit constraint tag"), [&](QString*) { return model_.setConstraintTag(c, t.toStdString()); });
        });
        connect(rev, &QPushButton::clicked, this, [this] {
            const int c = view_->selection().index;
            edit(tr("Reverse constraint"), [&](QString* err) {
                std::string e;
                const bool ok = model_.reverseConstraint(c, &e);
                *err = fromStd(e);
                return ok;
            });
        });
        connect(rem, &QPushButton::clicked, this, [this] { onDelete(view_->selection()); });
        stack_->addWidget(w);
    }
    selDock->setWidget(stack_);
    addDockWidget(Qt::RightDockWidgetArea, selDock);

    // ---- constraint table
    auto* consDock = new QDockWidget(tr("Constraints"), this);
    consDock->setObjectName("constraintDock");
    table_ = new QTableWidget(0, ColCount);
    table_->setHorizontalHeaderLabels({ "#", tr("From"), tr("To"), tr("Tag"), tr("Length"), tr("Status") });
    table_->verticalHeader()->setVisible(false);
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::SingleSelection);
    table_->horizontalHeader()->setSectionResizeMode(ColTag, QHeaderView::Stretch);
    connect(table_, &QTableWidget::cellChanged, this, &MainWindow::onConstraintCellChanged);
    connect(table_, &QTableWidget::itemSelectionChanged, this, &MainWindow::onConstraintRowSelected);
    consDock->setWidget(table_);
    addDockWidget(Qt::RightDockWidgetArea, consDock);
}

void MainWindow::buildMenus()
{
    // works the same on every Qt 6 version (QMenu::addAction overloads changed in 6.3)
    auto item = [this](QMenu* m, const QString& text, const QKeySequence& key, auto&& slot) {
        QAction* a = m->addAction(text);
        if (!key.isEmpty()) a->setShortcut(key);
        connect(a, &QAction::triggered, this, std::forward<decltype(slot)>(slot));
        return a;
    };

    QMenu* file = menuBar()->addMenu(tr("&File"));
    item(file, tr("&New"), QKeySequence::New, [this] { newFile(); });
    item(file, tr("&Open..."), QKeySequence::Open, [this] { open(); });
    item(file, tr("&Save"), QKeySequence::Save, [this] { save(); });
    item(file, tr("Save &As..."), QKeySequence::SaveAs, [this] { saveAs(); });
    file->addSeparator();
    item(file, tr("Export for GTS &delaunay..."), QKeySequence(), [this] { exportDelaunay(); });
    file->addSeparator();
    item(file, tr("E&xit"), QKeySequence::Quit, [this] { close(); });

    QMenu* editMenu = menuBar()->addMenu(tr("&Edit"));
    QAction* undoAct = undo_->createUndoAction(this, tr("&Undo"));
    undoAct->setShortcut(QKeySequence::Undo);
    QAction* redoAct = undo_->createRedoAction(this, tr("&Redo"));
    redoAct->setShortcut(QKeySequence::Redo);
    editMenu->addAction(undoAct);
    editMenu->addAction(redoAct);
    editMenu->addSeparator();
    // Del is handled by the mesh view, so it still edits text in the panels.
    item(editMenu, tr("&Delete selection\tDel"), QKeySequence(), [this] { onDelete(view_->selection()); });
    editMenu->addSeparator();
    keepDelaunayAct_ = editMenu->addAction(tr("&Keep Delaunay while editing"));
    keepDelaunayAct_->setCheckable(true);
    keepDelaunayAct_->setChecked(model_.settings().keepDelaunay);
    keepDelaunayAct_->setToolTip(tr("After adding, moving or deleting a vertex, flip the edges around it "
                                    "back to (constrained) Delaunay. Turn off to edit freely."));
    connect(keepDelaunayAct_, &QAction::toggled, this, [this](bool on) {
        model_.settings().keepDelaunay = on;
        statusBar()->showMessage(on ? tr("Edits keep the surface Delaunay around the edited vertex")
                                    : tr("Free editing: Delaunay is not enforced (Mesh > Restore Delaunay applies it later)"),
                                 8000);
    });

    // tools: one-letter shortcuts only while the view has the focus
    auto viewShortcut = [this](QAction* a, const QString& key) {
        a->setShortcut(QKeySequence(key));
        a->setShortcutContext(Qt::WidgetWithChildrenShortcut);
        view_->addAction(a);
        a->setToolTip(a->text() + " (" + key + ")");
    };
    QToolBar* tb = addToolBar(tr("Tools"));
    tb->setObjectName("tools");
    auto* group = new QActionGroup(this);
    auto tool = [&](const QString& name, const QString& key, MeshView::Tool t) {
        QAction* a = tb->addAction(name);
        a->setCheckable(true);
        group->addAction(a);
        viewShortcut(a, key);
        connect(a, &QAction::triggered, this, [this, t] { view_->setTool(t); });
        return a;
    };
    tool(tr("Select / Move"), "S", MeshView::Tool::Select)->setChecked(true);
    tool(tr("Add vertex"), "V", MeshView::Tool::AddVertex);
    tool(tr("Add constraint"), "C", MeshView::Tool::AddConstraint);
    tool(tr("Flip edge"), "E", MeshView::Tool::FlipEdge);
    tool(tr("Delete"), "D", MeshView::Tool::Delete);
    tb->addSeparator();
    QAction* keep = tb->addAction(tr("Keep Delaunay"));
    keep->setCheckable(true);
    keep->setChecked(keepDelaunayAct_->isChecked());
    connect(keep, &QAction::toggled, keepDelaunayAct_, &QAction::setChecked);
    connect(keepDelaunayAct_, &QAction::toggled, keep, &QAction::setChecked);
    tb->addSeparator();
    QAction* fit = tb->addAction(tr("Fit"));
    viewShortcut(fit, "F");
    connect(fit, &QAction::triggered, view_, &MeshView::fitView);

    QMenu* viewMenu = menuBar()->addMenu(tr("&View"));
    QAction* fill = viewMenu->addAction(tr("Fill triangles"));
    fill->setCheckable(true);
    fill->setChecked(true);
    connect(fill, &QAction::toggled, view_, &MeshView::setFillTriangles);
    QAction* cz = viewMenu->addAction(tr("Colour by height (z)"));
    cz->setCheckable(true);
    connect(cz, &QAction::toggled, view_, &MeshView::setColorByHeight);
    item(viewMenu, tr("Fit to window\tF"), QKeySequence(), [this] { view_->fitView(); });

    QMenu* mesh = menuBar()->addMenu(tr("&Mesh"));
    item(mesh, tr("&Restore Delaunay"), QKeySequence(), [this] { restoreDelaunay(); });
    item(mesh, tr("Re&build constrained Delaunay..."), QKeySequence(), [this] { rebuildCdt(); });
    item(mesh, tr("&Coarsen..."), QKeySequence(), [this] { coarsenDialog(); });
    mesh->addSeparator();
    item(mesh, tr("C&heck surface"), QKeySequence(), [this] { checkSurface(); });

    QMenu* help = menuBar()->addMenu(tr("&Help"));
    item(help, tr("&About"), QKeySequence(), [this] { about(); });
}

// ---------------------------------------------------------------------------
// Undoable edits

void MainWindow::restore(const gtsio::Document& d)
{
    model_.load(d, ImportConstraints::Auto, false, nullptr, nullptr);
    current_ = d;
    view_->modelChanged();
    refreshAll();
}

bool MainWindow::edit(const QString& text, const std::function<bool(QString*)>& fn)
{
    QString error;
    if (!fn(&error)) {
        if (!error.isEmpty()) {
            statusBar()->showMessage(tr("Not done: %1").arg(error), 12000);
            QApplication::beep();
        }
        view_->modelChanged();
        refreshAll();
        return false;
    }
    gtsio::Document after = model_.toDocument();
    undo_->push(new SnapshotCommand(this, current_, after, text));
    current_ = std::move(after);
    view_->modelChanged();
    refreshAll();
    return true;
}

void MainWindow::onAddVertex(double x, double y)
{
    bool inside = false;
    double z = model_.interpolateZ(x, y, &inside);
    if (!inside && !model_.vertices().empty()) {          // outside: z of the nearest vertex
        double best = -1;
        for (const auto& v : model_.vertices()) {
            const double d = std::hypot(v.x - x, v.y - y);
            if (best < 0 || d < best) { best = d; z = v.z; }
        }
    }
    edit(tr("Add vertex"), [&](QString* err) {
        std::string e;
        const int i = model_.addVertex(x, y, z, &e);
        *err = fromStd(e);
        if (i >= 0) {
            view_->modelChanged();
            view_->select(Kind::Vertex, i);
        }
        return i >= 0;
    });
}

void MainWindow::onMoveVertex(int i, double x, double y)
{
    const double z = model_.vertices()[i].z;
    edit(tr("Move vertex"), [&](QString* err) {
        std::string e;
        const bool ok = model_.moveVertex(i, x, y, z, &e);
        *err = fromStd(e);
        return ok;
    });
}

void MainWindow::onAddConstraint(int a, int b)
{
    edit(tr("Add constraint"), [&](QString* err) {
        std::string e;
        const int ci = model_.addConstraint(a, b, {}, &e);
        *err = fromStd(e);
        return ci >= 0;
    });
}

void MainWindow::onFlip(int edge)
{
    if (edge < 0 || edge >= static_cast<int>(model_.edges().size())) return;
    const auto e = model_.edges()[edge];
    edit(tr("Flip edge"), [&](QString* err) {
        std::string s;
        const bool ok = model_.flipEdge(e.a, e.b, &s);
        *err = fromStd(s);
        if (ok) {
            view_->modelChanged();
            view_->clearSelection();
        }
        return ok;
    });
}

void MainWindow::onDelete(MeshView::Selection what)
{
    switch (what.kind) {
    case Kind::Vertex: {
        std::string note;
        if (edit(tr("Delete vertex"), [&](QString* err) {
                std::string e;
                view_->clearSelection();
                const bool ok = model_.deleteVertex(what.index, &e, &note);
                *err = fromStd(e);
                return ok;
            }) && !note.empty())
            statusBar()->showMessage(fromStd(note), 10000);
        break;
    }
    case Kind::Constraint:
        edit(tr("Remove constraint"), [&](QString* err) {
            std::string e;
            view_->clearSelection();
            const bool ok = model_.unconstrain(what.index, &e);
            *err = fromStd(e);
            return ok;
        });
        break;
    case Kind::Face:
        edit(tr("Delete face"), [&](QString* err) {
            std::string e;
            view_->clearSelection();
            const bool ok = model_.deleteFace(what.index, &e);
            *err = fromStd(e);
            return ok;
        });
        break;
    case Kind::Edge:
        statusBar()->showMessage(tr("An edge can't be deleted on its own: delete a face next to it, or flip it"), 8000);
        break;
    default:
        break;
    }
}

void MainWindow::applyVertexPanel()
{
    const auto& s = view_->selection();
    if (s.kind != Kind::Vertex) return;
    const int i = s.index;
    const VertexInfo& v = model_.vertices()[i];
    const double x = vx_->value(), y = vy_->value(), z = vz_->value();
    const std::string extra = vextra_->text().toStdString();
    if (x == v.x && y == v.y && z == v.z && extra == v.extra) return;
    edit(tr("Edit vertex"), [&](QString* err) {
        std::string e;
        model_.setVertexExtra(i, extra);
        const bool ok = model_.moveVertex(i, x, y, z, &e);
        *err = fromStd(e);
        return ok;
    });
}

void MainWindow::onConstraintCellChanged(int row, int column)
{
    if (updatingTable_ || row < 0 || row >= static_cast<int>(model_.constraints().size())) return;
    const ConstraintInfo c = model_.constraints()[row];
    const QString text = table_->item(row, column)->text().trimmed();
    if (column == ColFrom || column == ColTo) {
        bool ok = false;
        const int v = text.toInt(&ok) - 1;
        if (!ok) { refreshConstraintTable(); return; }
        const int a = column == ColFrom ? v : c.a, b = column == ColTo ? v : c.b;
        edit(tr("Edit constraint"), [&](QString* err) {
            std::string e;
            const bool r = model_.setConstraintEnds(row, a, b, &e);
            *err = fromStd(e);
            return r;
        });
    } else if (column == ColTag) {
        if (text.contains(' ')) {
            statusBar()->showMessage(tr("A tag cannot contain spaces"), 8000);
            refreshConstraintTable();
            return;
        }
        edit(tr("Edit constraint tag"), [&](QString*) { return model_.setConstraintTag(row, text.toStdString()); });
    }
}

void MainWindow::onConstraintRowSelected()
{
    if (updatingTable_) return;
    const auto rows = table_->selectionModel()->selectedRows();
    if (rows.isEmpty()) return;
    updatingTable_ = true;
    view_->select(Kind::Constraint, rows.first().row());
    updatingTable_ = false;
}

// ---------------------------------------------------------------------------
// Whole-surface commands

void MainWindow::restoreDelaunay()
{
    int flips = 0;
    edit(tr("Restore Delaunay"), [&](QString*) { flips = model_.restoreDelaunay(); return flips > 0; });
    statusBar()->showMessage(flips ? tr("Restore Delaunay: %n edge(s) flipped", nullptr, flips)
                                   : tr("The surface is already Delaunay (constraints excepted)"), 10000);
}

void MainWindow::rebuildCdt()
{
    QDialog dlg(this);
    dlg.setWindowTitle(tr("Rebuild constrained Delaunay"));
    auto* l = new QVBoxLayout(&dlg);
    auto* text = wrapLabel();
    text->setText(tr("Replaces all faces with the constrained Delaunay triangulation of the vertices and "
                     "constraints (libgts gts_delaunay_*), like the GTS 'delaunay' tool. Deleted faces and "
                     "flipped edges are not kept."));
    auto* hull = new QCheckBox(tr("Remove the convex hull outside constraints (like delaunay -b)"));
    auto* holes = new QCheckBox(tr("Remove holes: faces on the right-hand side of constraints"));
    auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    l->addWidget(text);
    l->addWidget(hull);
    l->addWidget(holes);
    l->addWidget(bb);
    connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (!quiet_ && dlg.exec() != QDialog::Accepted) return;
    CdtOptions o;
    o.removeHull = hull->isChecked();
    o.removeHoles = holes->isChecked();
    std::string info;
    view_->clearSelection();
    edit(tr("Rebuild constrained Delaunay"), [&](QString*) { return model_.rebuildCdt(o, &info); });
    statusBar()->showMessage(tr("Rebuilt: %1").arg(fromStd(info)), 12000);
}

void MainWindow::coarsenDialog()
{
    double z0 = 0, z1 = 0;
    for (size_t i = 0; i < model_.vertices().size(); ++i) {
        const double z = model_.vertices()[i].z;
        if (i == 0) z0 = z1 = z;
        z0 = std::min(z0, z); z1 = std::max(z1, z);
    }
    QDialog dlg(this);
    dlg.setWindowTitle(tr("Coarsen"));
    auto* f = new QFormLayout(&dlg);
    auto* text = wrapLabel();
    text->setText(tr("Removes vertices whose removal keeps every removed vertex within the tolerance (in z) "
                     "of the surface. Boundary vertices and vertices on constraints are kept."));
    auto* tol = new QDoubleSpinBox;
    tol->setDecimals(6);
    tol->setRange(0, 1e12);
    tol->setValue(z1 > z0 ? (z1 - z0) * 0.01 : 0.01);
    auto* target = new QSpinBox;
    target->setRange(0, 1000000000);
    target->setSpecialValueText(tr("no target"));
    auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    f->addRow(text);
    f->addRow(tr("Vertical tolerance"), tol);
    f->addRow(tr("Stop at triangles"), target);
    f->addRow(bb);
    connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (!quiet_ && dlg.exec() != QDialog::Accepted) return;
    CoarsenResult r;
    view_->clearSelection();
    edit(tr("Coarsen"), [&](QString*) {
        r = model_.coarsen({ tol->value(), target->value() });
        return r.removed > 0;
    });
    statusBar()->showMessage(tr("Coarsen: %1 vertices removed, %2 -> %3 triangles, largest z error %4")
                                 .arg(r.removed).arg(r.trianglesBefore).arg(r.trianglesAfter)
                                 .arg(r.largestError, 0, 'g', 6), 15000);
}

void MainWindow::checkSurface()
{
    message(tr("Check surface"), fromStd(model_.check().text()));
}

// ---------------------------------------------------------------------------
// Panels

void MainWindow::refreshSelectionPanel()
{
    const auto& s = view_->selection();
    const auto& vs = model_.vertices();
    switch (s.kind) {
    case Kind::Vertex: {
        const VertexInfo& v = vs[s.index];
        QString state = v.faces == 0 ? tr("isolated (not in any face)") : v.boundary ? tr("on the boundary") : tr("interior");
        vertexLabel_->setText(tr("<b>Vertex %1</b><br>%2, %3 face(s), %4 constraint(s)")
                                  .arg(s.index + 1).arg(state).arg(v.faces).arg(v.constraints));
        const QSignalBlocker b1(vx_), b2(vy_), b3(vz_);
        vx_->setValue(v.x);
        vy_->setValue(v.y);
        vz_->setValue(v.z);
        vextra_->setText(fromStd(v.extra));
        stack_->setCurrentIndex(PageVertex);
        break;
    }
    case Kind::Edge: {
        const EdgeInfo& e = model_.edges()[s.index];
        const double len = std::hypot(vs[e.b].x - vs[e.a].x, vs[e.b].y - vs[e.a].y);
        edgeLabel_->setText(tr("<b>Edge %1 - %2</b><br>%3, length %4%5")
                                .arg(e.a + 1).arg(e.b + 1)
                                .arg(e.faces == 1 ? tr("boundary edge") : tr("between two faces"))
                                .arg(len, 0, 'g', 8)
                                .arg(e.constraint >= 0 ? tr("<br>constraint %1").arg(e.constraint + 1) : QString()));
        flipBtn_->setEnabled(e.faces == 2 && e.constraint < 0);
        makeConBtn_->setEnabled(e.constraint < 0);
        stack_->setCurrentIndex(PageEdge);
        break;
    }
    case Kind::Face: {
        const TriInfo& t = model_.triangles()[s.index];
        faceLabel_->setText(tr("<b>Face</b><br>vertices %1, %2, %3 (counter-clockwise)")
                                .arg(t.a + 1).arg(t.b + 1).arg(t.c + 1));
        stack_->setCurrentIndex(PageFace);
        break;
    }
    case Kind::Constraint: {
        const ConstraintInfo& c = model_.constraints()[s.index];
        const double len = std::hypot(vs[c.b].x - vs[c.a].x, vs[c.b].y - vs[c.a].y);
        conLabel_->setText(tr("<b>Constraint %1</b><br>vertex %2 -> %3, length %4<br>%5")
                               .arg(s.index + 1).arg(c.a + 1).arg(c.b + 1).arg(len, 0, 'g', 8)
                               .arg(c.floating ? tr("<font color=#c81e1e>not part of any face</font>")
                                               : tr("in the surface")));
        conTag_->setText(fromStd(c.tag));
        stack_->setCurrentIndex(PageConstraint);
        break;
    }
    default:
        stack_->setCurrentIndex(PageNone);
    }
}

void MainWindow::refreshConstraintTable()
{
    updatingTable_ = true;
    const auto& cs = model_.constraints();
    const auto& vs = model_.vertices();
    table_->setRowCount(static_cast<int>(cs.size()));
    for (int r = 0; r < static_cast<int>(cs.size()); ++r) {
        const ConstraintInfo& c = cs[r];
        const double len = std::hypot(vs[c.b].x - vs[c.a].x, vs[c.b].y - vs[c.a].y);
        const QString cells[ColCount] = { QString::number(r + 1), QString::number(c.a + 1), QString::number(c.b + 1),
                                          fromStd(c.tag), QString::number(len, 'g', 8),
                                          c.floating ? tr("not in surface") : tr("ok") };
        for (int col = 0; col < ColCount; ++col) {
            QTableWidgetItem* it = table_->item(r, col);
            if (!it) { it = new QTableWidgetItem; table_->setItem(r, col, it); }
            it->setText(cells[col]);
            const bool editable = col == ColFrom || col == ColTo || col == ColTag;
            it->setFlags(editable ? (Qt::ItemIsSelectable | Qt::ItemIsEnabled | Qt::ItemIsEditable)
                                  : (Qt::ItemIsSelectable | Qt::ItemIsEnabled));
        }
    }
    const auto& s = view_->selection();
    if (s.kind == Kind::Constraint && s.index < table_->rowCount()) table_->selectRow(s.index);
    else table_->clearSelection();
    updatingTable_ = false;
}

void MainWindow::refreshAll()
{
    refreshConstraintTable();
    refreshSelectionPanel();
    countLabel_->setText(tr("%1 vertices  %2 faces  %3 constraints")
                             .arg(model_.vertices().size())
                             .arg(model_.triangles().size())
                             .arg(model_.constraints().size()));
}

// ---------------------------------------------------------------------------
// Files

void MainWindow::updateTitle()
{
    const QString name = path_.isEmpty() ? tr("untitled.gts") : QFileInfo(path_).fileName();
    setWindowTitle(name + "[*] - gtsedit");
    setWindowModified(!undo_->isClean());
}

bool MainWindow::maybeSave()
{
    if (undo_->isClean() || quiet_) return true;
    const auto r = QMessageBox::warning(this, tr("gtsedit"), tr("Save changes to the surface?"),
                                        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel);
    if (r == QMessageBox::Save) return save();
    return r == QMessageBox::Discard;
}

void MainWindow::closeEvent(QCloseEvent* e)
{
    if (maybeSave()) e->accept();
    else e->ignore();
}

void MainWindow::newFile()
{
    if (!maybeSave()) return;
    model_.clear();
    path_.clear();
    undo_->clear();
    current_ = model_.toDocument();
    view_->setModel(&model_);
    refreshAll();
    updateTitle();
    statusBar()->showMessage(tr("New surface: add vertices with the Add vertex tool; three make the first triangle"), 10000);
}

void MainWindow::open()
{
    if (!maybeSave()) return;
    const QString p = QFileDialog::getOpenFileName(this, tr("Open GTS surface"), QFileInfo(path_).absolutePath(),
                                                   tr("GTS files (*.gts);;All files (*)"));
    if (!p.isEmpty()) openFile(p);
}

bool MainWindow::openFile(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        message(tr("Open"), tr("Cannot open %1:\n%2").arg(path, f.errorString()), true);
        return false;
    }
    std::istringstream in(f.readAll().toStdString());
    gtsio::Document doc;
    const gtsio::ReadResult r = gtsio::read(in, doc);
    if (!r.ok) {
        message(tr("Open"), tr("%1, line %2:\n%3").arg(QFileInfo(path).fileName()).arg(r.line).arg(fromStd(r.message)), true);
        return false;
    }
    ImportConstraints mode = ImportConstraints::Auto;
    if (SurfaceModel::countMarkedEdges(doc) == 0 && !doc.faces.empty() && !doc.edges.empty()) {
        if (quiet_) {
            mode = ImportConstraints::None;
        } else {
            const QStringList items = { tr("None"), tr("Boundary edges (edges with one face)"), tr("All edges") };
            bool ok = false;
            const QString choice = QInputDialog::getItem(
                this, tr("Constraints"),
                tr("No edges in this file are marked as constraints (C).\nWhich edges should become constraints?"),
                items, 0, false, &ok);
            if (!ok) return false;
            mode = choice == items[1] ? ImportConstraints::BoundaryEdges
                 : choice == items[2] ? ImportConstraints::AllEdges : ImportConstraints::None;
        }
    }
    std::string info, error;
    if (!model_.load(doc, mode, true, &info, &error)) {
        message(tr("Open"), fromStd(error), true);
        return false;
    }
    path_ = path;
    undo_->clear();
    current_ = model_.toDocument();
    view_->setModel(&model_);
    refreshAll();
    updateTitle();
    statusBar()->showMessage(fromStd(info), 20000);
    return true;
}

bool MainWindow::saveFile(const QString& path)
{
    std::ostringstream out;
    gtsio::write(out, model_.toDocument());
    QSaveFile f(path);                       // atomic replace
    const std::string s = out.str();
    if (!f.open(QIODevice::WriteOnly) || f.write(s.data(), static_cast<qint64>(s.size())) < 0 || !f.commit()) {
        message(tr("Save"), tr("Cannot write %1:\n%2").arg(path, f.errorString()), true);
        return false;
    }
    return true;
}

bool MainWindow::save()
{
    if (path_.isEmpty()) return saveAs();
    if (!saveFile(path_)) return false;
    undo_->setClean();
    statusBar()->showMessage(tr("Saved %1").arg(path_), 5000);
    return true;
}

bool MainWindow::saveAs()
{
    QString p = QFileDialog::getSaveFileName(this, tr("Save GTS surface"), path_.isEmpty() ? "untitled.gts" : path_,
                                             tr("GTS files (*.gts);;All files (*)"));
    if (p.isEmpty()) return false;
    if (QFileInfo(p).suffix().isEmpty()) p += ".gts";
    path_ = p;
    updateTitle();
    return save();
}

void MainWindow::exportDelaunay()
{
    const QString p = QFileDialog::getSaveFileName(this, tr("Export vertices and constraints for GTS delaunay"),
                                                   QFileInfo(path_).completeBaseName() + "_constraints.gts",
                                                   tr("GTS files (*.gts);;All files (*)"));
    if (p.isEmpty()) return;
    gtsio::WriteOptions o;
    o.writeExtras = false;
    o.writeHeaderClasses = false;
    o.writeComments = false;
    std::ostringstream out;
    gtsio::write(out, model_.toDelaunayInput(), o);
    QSaveFile f(p);
    const std::string s = out.str();
    if (!f.open(QIODevice::WriteOnly) || f.write(s.data(), static_cast<qint64>(s.size())) < 0 || !f.commit())
        message(tr("Export"), tr("Cannot write %1:\n%2").arg(p, f.errorString()), true);
    else
        statusBar()->showMessage(tr("Exported %1 (run: delaunay < file)").arg(p), 8000);
}

void MainWindow::about()
{
    QMessageBox::about(this, tr("About gtsedit"),
        tr("<b>gtsedit</b> - edit a GTS surface with libgts.<br><br>"
           "The surface is edited in place: add, move and delete vertices, flip edges, delete faces, "
           "add and remove constraints. <i>Keep Delaunay</i> flips edges around each edit back to "
           "constrained Delaunay; <i>Mesh</i> has Restore Delaunay (whole surface), Rebuild constrained "
           "Delaunay and Coarsen.<br><br>"
           "Constraint edges are saved with a trailing <tt>C</tt> or <tt>C:&lt;tag&gt;</tt> on the edge line; "
           "other GTS readers ignore it.<br><br>"
           "Mouse: wheel zooms, middle/right drag (or Shift+left drag) pans.<br>"
           "Keys (in the view): S select, V add vertex, C add constraint, E flip edge, D delete, "
           "F fit, Del delete selection, Esc cancel."));
}
