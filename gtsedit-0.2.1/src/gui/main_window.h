// main_window.h - menus, tool bar, panels and undo for the GTS surface editor.
#pragma once

#include <QMainWindow>
#include <functional>

#include "gtsio/gts_text.h"
#include "mesh_view.h"
#include "model/surface_model.h"

class QAction;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QStackedWidget;
class QTableWidget;
class QUndoStack;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    bool openFile(const QString& path);
    bool saveFile(const QString& path);
    void restore(const gtsio::Document& d);       // used by undo

    // for scripted use and tests: no modal dialogs, files without C markers
    // load with no constraints
    void setQuiet(bool q) { quiet_ = q; }
    MeshView* view() const { return view_; }
    gtsedit::SurfaceModel& model() { return model_; }
    QUndoStack* undoStack() const { return undo_; }

protected:
    void closeEvent(QCloseEvent* e) override;

private:
    void buildUi();
    void buildMenus();
    // Runs an edit; when it returns true it is recorded for undo.
    bool edit(const QString& text, const std::function<bool(QString* error)>& fn);
    void refreshAll();
    void refreshConstraintTable();
    void refreshSelectionPanel();
    void updateTitle();
    bool maybeSave();
    void message(const QString& title, const QString& text, bool warning = false);

    // actions
    void newFile();
    void open();
    bool save();
    bool saveAs();
    void exportDelaunay();
    void restoreDelaunay();
    void rebuildCdt();
    void coarsenDialog();
    void checkSurface();
    void about();

    void onAddVertex(double x, double y);
    void onMoveVertex(int i, double x, double y);
    void onAddConstraint(int a, int b);
    void onFlip(int edge);
    void onDelete(MeshView::Selection what);
    void applyVertexPanel();
    void onConstraintCellChanged(int row, int column);
    void onConstraintRowSelected();

    gtsedit::SurfaceModel model_;
    gtsio::Document current_;            // the state on top of the undo stack
    MeshView* view_ = nullptr;
    QUndoStack* undo_ = nullptr;
    QString path_;
    bool quiet_ = false;
    bool updatingTable_ = false;

    // selection panel
    QStackedWidget* stack_ = nullptr;
    QLabel* noneLabel_ = nullptr;
    QLabel* vertexLabel_ = nullptr;
    QDoubleSpinBox* vx_ = nullptr;
    QDoubleSpinBox* vy_ = nullptr;
    QDoubleSpinBox* vz_ = nullptr;
    QLineEdit* vextra_ = nullptr;
    QLabel* edgeLabel_ = nullptr;
    QPushButton* flipBtn_ = nullptr;
    QPushButton* makeConBtn_ = nullptr;
    QLabel* faceLabel_ = nullptr;
    QLabel* conLabel_ = nullptr;
    QLineEdit* conTag_ = nullptr;

    QTableWidget* table_ = nullptr;
    QAction* keepDelaunayAct_ = nullptr;
    QLabel* cursorLabel_ = nullptr;
    QLabel* countLabel_ = nullptr;
};
