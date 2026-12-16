#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QTableWidget>
#include <QUndoStack>

#include "EditorCommands.hpp"
#include "ViewportWidget.hpp"

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(rmj_engine* engine, QWidget* parent = nullptr);
    ~MainWindow() override;

    ViewportWidget* viewport() const { return m_viewport; }
    void refreshAllPanels();
    void logMessage(const QString& msg);

    /* Exposed for headless UI verification in --smoke-test */
    void togglePiePlay(bool play);
    bool isPieActive() const { return m_pieSnapshot != nullptr; }
    QUndoStack* undoStack() const { return m_undoStack; }

public slots:
    void onTimeOfDayChanged(int value);
    void onTonemapChanged(int idx);
    void onExposureChanged(int value);
    void onOutlinerFilterChanged(const QString& text);
    void onSpawnAtCamera(int meshKind);
    void onDuplicateSelected();
    void onDeleteSelected();
    void onReloadShaders();
    void onCameraRaycast();
    void onFrameStepped();
    void onShowAbout();

private slots:
    void onNewMap();
    void onOpenMap();
    void onSaveMap();
    void onExportPpm();
    void onResetDemo();

    void onRenderModeChanged(int idx);
    void onResScaleChanged(int idx);
    void onPlayPauseToggled(bool checked);
    void onPieToggled(bool checked);
    void onStepFrame();
    void onBudgetChanged(double ms);

    void onGizmoModeSelected(ViewportWidget::GizmoMode mode);
    void onGridSnapToggled(bool checked);

    void onEntitySelected(int row);
    void onViewportEntityPicked(int entityIdx);
    void onViewportGizmoDragging(int entityIdx);
    void onViewportTransformCommitted(int entityIdx, EntityTransformSnapshot before, EntityTransformSnapshot after);

    void onApplyEntityInspector();
    void onPickMaterialColor();
    void onApplyMaterialEdits();

    void onSpawnEntity();
    void onSpawnLight();
    void onSpawnNpc();
    void onFocusSelected();

    void onSunIntensityChanged(int value);

    void onDamageSelectedNpc();
    void onRagdollSelectedNpc();
    void onBroadcastSound();

    void onGravityChanged(int value);
    void onDebugDrawToggled(bool checked);
    void onDropCrate();
    void onLaunchSphere();

private:
    void setupMenusAndToolbar();
    void setupOutlinerDock();
    void setupDetailsAndSystemsDock();
    void setupProfilerConsoleDock();

    void refreshOutliner();
    void populateEntityInspector();
    void populateMaterialInspector();
    void refreshNpcTable();
    void refreshPhysicsStats();
    void refreshLightingAndHdrStats();
    void refreshProfilerAndConsole();
    void updateMaterialSwatchStyle(rmj_vec3 albedo);

    rmj_engine* m_engine;
    ViewportWidget* m_viewport = nullptr;
    QUndoStack* m_undoStack = nullptr;
    rmj_map* m_pieSnapshot = nullptr;
    rmj_vec3 m_pieSavedCamPos{};
    f32 m_pieSavedCamYaw = 0.0f;
    f32 m_pieSavedCamPitch = 0.0f;

    /* Docks (for Reset Layout) */
    QDockWidget* m_outlinerDock = nullptr;
    QDockWidget* m_detailsDock = nullptr;
    QDockWidget* m_profilerDock = nullptr;

    /* Toolbar controls */
    QPushButton* m_toolSelectBtn = nullptr;
    QPushButton* m_toolMoveBtn = nullptr;
    QPushButton* m_toolScaleBtn = nullptr;
    QCheckBox* m_snapCheck = nullptr;
    QPushButton* m_pieBtn = nullptr;
    QPushButton* m_playPauseBtn = nullptr;
    QComboBox* m_modeCombo = nullptr;
    QComboBox* m_scaleCombo = nullptr;

    /* Left Outliner & Placer */
    QLineEdit* m_outlinerFilter = nullptr;
    QListWidget* m_entityList = nullptr;
    QComboBox* m_spawnMeshCombo = nullptr;
    QComboBox* m_spawnMatCombo = nullptr;
    QDoubleSpinBox* m_spawnX = nullptr;
    QDoubleSpinBox* m_spawnY = nullptr;
    QDoubleSpinBox* m_spawnZ = nullptr;
    QCheckBox* m_spawnDynamic = nullptr;
    QComboBox* m_spawnFactionCombo = nullptr;

    /* Details & PBR Material Tab */
    QLabel* m_selTitleLabel = nullptr;
    QDoubleSpinBox* m_selPosX = nullptr;
    QDoubleSpinBox* m_selPosY = nullptr;
    QDoubleSpinBox* m_selPosZ = nullptr;
    QDoubleSpinBox* m_selRotYaw = nullptr;
    QDoubleSpinBox* m_selRotPitch = nullptr;
    QDoubleSpinBox* m_selRotRoll = nullptr;
    QDoubleSpinBox* m_selScaleX = nullptr;
    QDoubleSpinBox* m_selScaleY = nullptr;
    QDoubleSpinBox* m_selScaleZ = nullptr;
    QCheckBox* m_selStaticCheck = nullptr;
    QComboBox* m_selMatCombo = nullptr;

    QPushButton* m_matColorBtn = nullptr;
    QSlider* m_matRoughSlider = nullptr;
    QLabel* m_matRoughLabel = nullptr;
    QSlider* m_matMetalSlider = nullptr;
    QLabel* m_matMetalLabel = nullptr;
    QDoubleSpinBox* m_matEmitR = nullptr;
    QDoubleSpinBox* m_matEmitG = nullptr;
    QDoubleSpinBox* m_matEmitB = nullptr;
    QDoubleSpinBox* m_matIorSpin = nullptr;

    /* World, Sun & HDR Tab */
    QSlider* m_todSlider = nullptr;
    QLabel* m_todLabel = nullptr;
    QSlider* m_sunIntSlider = nullptr;
    QLabel* m_sunIntLabel = nullptr;
    QComboBox* m_tonemapCombo = nullptr;
    QSlider* m_exposureSlider = nullptr;
    QLabel* m_exposureLabel = nullptr;
    QLabel* m_hdrTelemetryLabel = nullptr;
    QLabel* m_csmTelemetryLabel = nullptr;

    /* NPC & Physics Tabs */
    QTableWidget* m_npcTable = nullptr;
    QLabel* m_physStatsLabel = nullptr;
    QLabel* m_rayResultLabel = nullptr;
    QSlider* m_gravSlider = nullptr;
    QLabel* m_gravLabel = nullptr;
    QCheckBox* m_debugDrawCheck = nullptr;

    /* Bottom Profiler, Memory & Console */
    QProgressBar* m_budgetBar = nullptr;
    QDoubleSpinBox* m_budgetSpin = nullptr;
    QLabel* m_profZonesLabel = nullptr;
    QLabel* m_memoryStatsLabel = nullptr;
    QLabel* m_gpuCapsLabel = nullptr;
    QPlainTextEdit* m_console = nullptr;

    int m_selectedEntityIdx = -1;
    int m_uiUpdateDepth = 0;
    u64 m_uiRefreshCounter = 0;
};
