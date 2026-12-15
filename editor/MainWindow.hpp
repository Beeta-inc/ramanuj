#pragma once

#include <QMainWindow>
#include <QComboBox>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSlider>
#include <QTableWidget>

#include "ViewportWidget.hpp"

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(rmj_engine* engine, QWidget* parent = nullptr);
    ~MainWindow() override = default;

    ViewportWidget* viewport() const { return m_viewport; }
    void refreshAllPanels();
    void logMessage(const QString& msg);

private slots:
    void onNewMap();
    void onOpenMap();
    void onSaveMap();
    void onExportPpm();
    void onResetDemo();

    void onRenderModeChanged(int idx);
    void onResScaleChanged(int idx);
    void onPlayPauseToggled(bool checked);
    void onStepFrame();
    void onTimeOfDayChanged(int value);

    void onEntitySelected(int row);
    void onApplyEntityTransform();
    void onSpawnEntity();
    void onSpawnLight();
    void onSpawnNpc();

    void onDamageSelectedNpc();
    void onRagdollSelectedNpc();
    void onBroadcastSound();

    void onGravityChanged(int value);
    void onDropCrate();
    void onLaunchSphere();
    void onCameraRaycast();

    void onFrameStepped();

private:
    void setupMenusAndToolbar();
    void setupMapBuilderDock();
    void setupNpcDock();
    void setupPhysicsDock();
    void setupConsoleDock();
    void refreshOutliner();
    void refreshNpcTable();
    void refreshPhysicsStats();
    void refreshGpuCaps();

    rmj_engine* m_engine;
    ViewportWidget* m_viewport = nullptr;

    /* Toolbar controls */
    QComboBox* m_modeCombo = nullptr;
    QComboBox* m_scaleCombo = nullptr;
    QPushButton* m_playPauseBtn = nullptr;

    /* Map Builder & Outliner Dock */
    QListWidget* m_entityList = nullptr;
    QDoubleSpinBox* m_selPosX = nullptr;
    QDoubleSpinBox* m_selPosY = nullptr;
    QDoubleSpinBox* m_selPosZ = nullptr;
    QDoubleSpinBox* m_selScaleX = nullptr;
    QDoubleSpinBox* m_selScaleY = nullptr;
    QDoubleSpinBox* m_selScaleZ = nullptr;
    QComboBox* m_selMatCombo = nullptr;
    QSlider* m_todSlider = nullptr;
    QLabel* m_todLabel = nullptr;

    QComboBox* m_spawnMeshCombo = nullptr;
    QComboBox* m_spawnMatCombo = nullptr;
    QDoubleSpinBox* m_spawnX = nullptr;
    QDoubleSpinBox* m_spawnY = nullptr;
    QDoubleSpinBox* m_spawnZ = nullptr;
    QCheckBox* m_spawnDynamic = nullptr;
    QComboBox* m_spawnFactionCombo = nullptr;

    /* NPC Dock */
    QTableWidget* m_npcTable = nullptr;

    /* Physics Dock */
    QLabel* m_physStatsLabel = nullptr;
    QLabel* m_rayResultLabel = nullptr;
    QSlider* m_gravSlider = nullptr;
    QLabel* m_gravLabel = nullptr;

    /* Console & GPU Dock */
    QLabel* m_gpuCapsLabel = nullptr;
    QPlainTextEdit* m_console = nullptr;

    int m_selectedEntityIdx = -1;
    u64 m_uiRefreshCounter = 0;
};
