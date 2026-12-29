#pragma once

#include <QMainWindow>

class QListWidget;
class QPlainTextEdit;
class QTimer;
class QTreeWidget;
class QVBoxLayout;
class QWidget;
class FacialRigPanel;
class SequencerPanel;
class ViewportWidget;

extern "C" {
#include "ramanuj/editor/editor.h"
}

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(rmj_editor* ed, QWidget* parent = nullptr);
    ~MainWindow() override;

    void refreshAll();
    void renderViewportNow();
    void appendLogLine(const QString& line);

private slots:
    void onNewProject();
    void onOpenProject();
    void onSaveProject();
    void onImportGlb();
    void onAddEntity();
    void onDeleteEntity();
    void onUndo();
    void onRedo();
    void onPiePlay();
    void onPiePause();
    void onPieStep();
    void onPieStop();
    void onPieTick();
    void onAssignSelectedAsset();
    void onAddBodyComponent();
    void onOutlinerSelectionChanged();

private:
    void buildUi();
    void rebuildOutliner();
    void rebuildContentBrowser();
    void rebuildInspector();
    void addReflectedFieldsFor(const char* compName);
    void updateWindowTitle();

    rmj_editor*     m_ed = nullptr;
    rmj_entity_uuid m_selected = RMJ_ENTITY_UUID_INVALID;

    ViewportWidget* m_viewport = nullptr;
    SequencerPanel* m_sequencer = nullptr;
    FacialRigPanel* m_facial = nullptr;
    QTreeWidget*    m_outliner = nullptr;
    QListWidget*    m_assets = nullptr;
    QWidget*        m_inspectorRoot = nullptr;
    QVBoxLayout*    m_inspectorLayout = nullptr;
    QPlainTextEdit* m_log = nullptr;
    QTimer*         m_pieTimer = nullptr;
    bool            m_piePaused = false;
    bool            m_rebuilding = false;
};
