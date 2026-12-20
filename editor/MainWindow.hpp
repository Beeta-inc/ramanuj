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
#include <QStackedWidget>
#include <QTabWidget>
#include <QTableWidget>
#include <QTreeWidget>
#include <QUndoStack>

#include "EditorCommands.hpp"
#include "ViewportWidget.hpp"

namespace rmj_ui {
class TourOverlayWidget;
class MeshMakerPanel;
class MaterialGraphPanel;
class CharacterRigPanel;
class VfxSystemManager;
class ParticleFxPanel;
class CodePanel;
class SimulationPanel;
}

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(rmj_engine* engine, QWidget* parent = nullptr);
    ~MainWindow() override;

    ViewportWidget* viewport() const { return m_viewport; }
    void refreshAllPanels();
    void logMessage(const QString& msg);

    /* Exposed for headless / automated verification in --smoke-test */
    void togglePiePlay(bool play);
    bool isPieActive() const { return m_pieSnapshot != nullptr; }
    QUndoStack* undoStack() const { return m_undoStack; }
    EditorSelection currentSelection() const { return m_selection; }
    void selectActor(EditorSelection sel);
    u32 importMeshFile(const QString& path, bool spawnIntoScene = true);
    QTabWidget* workspaceTabs() const { return m_workspaceTabs; }
    QTabWidget* bottomTabs() const { return m_bottomTabs; }
    QComboBox* entityMeshCombo() const { return m_entMeshAssetCombo; }
    QTreeWidget* componentTree() const { return m_compTree; }
    rmj_ui::MeshMakerPanel* meshMakerPanel() const { return m_meshMakerPanel; }
    rmj_ui::MaterialGraphPanel* materialGraphPanel() const { return m_materialGraphPanel; }
    rmj_ui::CharacterRigPanel* characterRigPanel() const { return m_metaHumanPanel; }
    rmj_ui::ParticleFxPanel* vfxPanel() const { return m_vfxPanel; }
    rmj_ui::CodePanel* codePanel() const { return m_codePanel; }
    rmj_ui::SimulationPanel* simulationPanel() const { return m_simPanel; }

public slots:
    void onOpenProjectHub();
    void onStartTour();
    void onTimeOfDayChanged(int value);
    void onSunIntensityChanged(int value);
    void onTonemapChanged(int idx);
    void onExposureChanged(int value);
    void onOutlinerFilterChanged(const QString& text);
    void onPlacePresetActor(const QString& presetId);
    void onDuplicateSelected();
    void onDeleteSelected();
    void onSnapSelectedToFloor();
    void onExecuteConsoleCommand();
    void onClearScene();
    void onNewEmptyVoidMap();
    void onClearTerrain();
    void onReloadShaders();
    void onCameraRaycast();
    void onFrameStepped();
    void onShowAbout();
    void onToggleContentDrawer();
    void focusWorkspaceTab(int tabIdx);
    void onGenerateSelectedLod();
    void onApplyPbrTexturePreset();
    void onOpenCommandPalette();
    void onBuildOpenWorld(const QString& name, u32 gridSize, f32 cellSize, u32 biome);
    void onStreamSubLevel();
    void onToggleDriveMode(bool checked);
    void onAtmosphereSettingsChanged();

protected:
    void resizeEvent(QResizeEvent* event) override;

private slots:
    void onNewStudioFloorMap();
    void onOpenMap();
    void onSaveMap();
    void onImportCustomMesh();
    void openImportDialog(const QString& initialPath);
    void onExportPpm();
    void onResetDemo();

    void onRenderModeChanged(int idx);
    void onResScaleChanged(int idx);
    void onPlayPauseToggled(bool checked);
    void onPieToggled(bool checked);
    void onStepFrame();
    void onBudgetChanged(double ms);

    void onOutlinerItemSelected();
    void onOutlinerDoubleClicked(QTreeWidgetItem* item, int column);
    void onOutlinerContextMenu(const QPoint& pos);
    void onViewportSelectionPicked(EditorSelection sel);
    void onViewportActorDragging(EditorSelection sel);
    void onViewportFileDropped(const QString& path);
    void onContentAssetDropped(const QString& token, const QPoint& pos);
    void onEntityTransformCommitted(u32 entityId, EntityTransformSnapshot before, EntityTransformSnapshot after);
    void onLightMovedCommitted(u32 lightIdx, rmj_pt_light before, rmj_pt_light after);
    void onNpcMovedCommitted(u32 npcId, rmj_vec3 beforePos, f32 beforeYaw, rmj_vec3 afterPos, f32 afterYaw);

    void onApplyEntityInspector();
    void onPickMaterialColor();
    void onApplyMaterialEdits();
    void onMakeMaterialUnique();
    void onPickTextureSlot(rmj_tex_channel_kind chan);
    void onClearTextureSlot(rmj_tex_channel_kind chan);

    void onPickLightColor();
    void onApplyLightEdits();

    void onApplyNpcEdits();
    void onDeleteNpcDirect();

    void onFocusSelected();
    void onRebuildTerrain();

    void onDamageSelectedNpc();
    void onRagdollSelectedNpc();
    void onBroadcastSound();

    void onGravityChanged(int value);
    void onDebugDrawToggled(bool checked);
    void onDropCrate();
    void onLaunchSphere();

    void onContentCategoryChanged(int row);
    void onContentItemActivated(QListWidgetItem* item);

private:
    void setupMenusAndToolbar();
    void setupPlaceActorsDock();
    void setupOutlinerDock();
    void setupDetailsAndSystemsDock();
    void setupBottomDrawerDock();
    void setupTourGuide();

    void refreshOutliner();
    void populateInspectorForSelection();
    void populateEntityInspector(u32 entityId);
    void populateMaterialInspector(u32 matId);
    void populateLightInspector(u32 lightIdx);
    void populateNpcInspector(u32 npcId);
    void refreshNpcTable();
    void refreshPhysicsStats();
    void refreshLightingAndHdrStats();
    void refreshProfilerAndConsole();
    void refreshContentBrowser();
    void updateMaterialSwatchStyle(rmj_vec3 albedo);
    void updateLightSwatchStyle(rmj_vec3 color);
    void resetTransientWorldState();
    void resetLayout();

    rmj_engine* m_engine;
    ViewportWidget* m_viewport = nullptr;
    QUndoStack* m_undoStack = nullptr;
    rmj_ui::TourOverlayWidget* m_tourOverlay = nullptr;
    rmj_map* m_pieSnapshot = nullptr;
    rmj_vec3 m_pieSavedCamPos{};
    f32 m_pieSavedCamYaw = 0.0f;
    f32 m_pieSavedCamPitch = 0.0f;

    /* UE5 Top-Level Major Document Tabs & Inner Level Dock Shell */
    QTabWidget* m_workspaceTabs = nullptr;
    QMainWindow* m_levelWindow = nullptr;
    QDockWidget* m_placeDock = nullptr;
    QDockWidget* m_outlinerDock = nullptr;
    QDockWidget* m_detailsDock = nullptr;
    QDockWidget* m_bottomDock = nullptr;

    /* Main Toolbar */
    QComboBox* m_editorModeCombo = nullptr;
    QPushButton* m_importBtn = nullptr;
    QToolButton* m_levelBtn = nullptr;
    QPushButton* m_tourBtn = nullptr;
    QPushButton* m_cmdPaletteBtn = nullptr;
    QPushButton* m_pieBtn = nullptr;
    QPushButton* m_driveBtn = nullptr;
    QPushButton* m_playPauseBtn = nullptr;
    QComboBox* m_modeCombo = nullptr;
    QComboBox* m_scaleCombo = nullptr;

    /* Left Dock: Mode Palette (Place Actors / Landscape Sculpt) */
    QStackedWidget* m_leftModeStack = nullptr;
    QLineEdit* m_placeFilter = nullptr;
    QComboBox* m_placeCategoryCombo = nullptr;
    QListWidget* m_placeList = nullptr;
    QComboBox* m_landscapeOpCombo = nullptr;
    QSlider* m_brushRadSlider = nullptr;
    QSlider* m_brushStrSlider = nullptr;

    /* Right Top Dock: Hierarchical World Outliner */
    QLineEdit* m_outlinerFilter = nullptr;
    QTreeWidget* m_outlinerTree = nullptr;
    QString m_lastOutlinerSig;
    int m_outlinerCategoryFilter = 0;

    /* Right Bottom Dock: Details Stack + World Settings */
    QTabWidget* m_rightTabs = nullptr;
    QStackedWidget* m_detailsStack = nullptr; /* 0=None, 1=Entity, 2=Light, 3=NPC, 4=Terrain */

    /* Details Page 1: Entity */
    QTreeWidget* m_compTree = nullptr;
    QWidget* m_secMesh = nullptr;
    QWidget* m_secTransform = nullptr;
    QWidget* m_secPhysics = nullptr;
    QWidget* m_secMaterial = nullptr;
    QComboBox* m_entMeshAssetCombo = nullptr;
    QLineEdit* m_entNameEdit = nullptr;
    QLabel* m_entMetaLabel = nullptr;
    QLabel* m_entMeshAssetLabel = nullptr;
    QPushButton* m_entGenLodBtn = nullptr;
    QDoubleSpinBox* m_selPosX = nullptr;
    QDoubleSpinBox* m_selPosY = nullptr;
    QDoubleSpinBox* m_selPosZ = nullptr;
    QDoubleSpinBox* m_selRotYaw = nullptr;
    QDoubleSpinBox* m_selRotPitch = nullptr;
    QDoubleSpinBox* m_selRotRoll = nullptr;
    QDoubleSpinBox* m_selScaleX = nullptr;
    QDoubleSpinBox* m_selScaleY = nullptr;
    QDoubleSpinBox* m_selScaleZ = nullptr;
    QCheckBox* m_selHasPhysCheck = nullptr;
    QCheckBox* m_selStaticCheck = nullptr;
    QDoubleSpinBox* m_selMassSpin = nullptr;
    QDoubleSpinBox* m_selRestSpin = nullptr;
    QDoubleSpinBox* m_selFrictionSpin = nullptr;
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
    QDoubleSpinBox* m_matTransmissionSpin = nullptr;
    QDoubleSpinBox* m_matUvScaleX = nullptr;
    QDoubleSpinBox* m_matUvScaleY = nullptr;
    QComboBox* m_matPresetCombo = nullptr;
    QPushButton* m_matTexBtns[5]{};

    /* Details Page 2: Point Light */
    QLabel* m_lightTitleLabel = nullptr;
    QDoubleSpinBox* m_lightPosX = nullptr;
    QDoubleSpinBox* m_lightPosY = nullptr;
    QDoubleSpinBox* m_lightPosZ = nullptr;
    QPushButton* m_lightColorBtn = nullptr;
    QDoubleSpinBox* m_lightIntensitySpin = nullptr;
    QDoubleSpinBox* m_lightRadiusSpin = nullptr;
    QCheckBox* m_lightDisableShadowsCheck = nullptr;

    /* Details Page 3: AI NPC */
    QLabel* m_npcTitleLabel = nullptr;
    QDoubleSpinBox* m_npcPosX = nullptr;
    QDoubleSpinBox* m_npcPosY = nullptr;
    QDoubleSpinBox* m_npcPosZ = nullptr;
    QDoubleSpinBox* m_npcYawSpin = nullptr;
    QLabel* m_npcLiveStatsLabel = nullptr;

    /* Details Page 4: Terrain */
    QLabel* m_terrainInfoLabel = nullptr;

    /* World Settings Tab */
    QSlider* m_todSlider = nullptr;
    QLabel* m_todLabel = nullptr;
    QSlider* m_sunIntSlider = nullptr;
    QLabel* m_sunIntLabel = nullptr;
    QSlider* m_sunAzimuthSlider = nullptr;
    QLabel* m_sunAzimuthLabel = nullptr;
    QCheckBox* m_autoDayCycleCheck = nullptr;
    QSlider* m_fogSlider = nullptr;
    QLabel* m_fogLabel = nullptr;
    QSlider* m_cloudSlider = nullptr;
    QLabel* m_cloudLabel = nullptr;
    QComboBox* m_worldBiomeCombo = nullptr;
    QComboBox* m_worldSizeCombo = nullptr;
    QDoubleSpinBox* m_csmLambdaSpin = nullptr;
    QSlider* m_ptBouncesSlider = nullptr;
    QLabel* m_ptBouncesLabel = nullptr;
    QComboBox* m_tonemapCombo = nullptr;
    QSlider* m_exposureSlider = nullptr;
    QLabel* m_exposureLabel = nullptr;
    QLabel* m_hdrTelemetryLabel = nullptr;
    QLabel* m_csmTelemetryLabel = nullptr;
    QSlider* m_gravSlider = nullptr;
    QLabel* m_gravLabel = nullptr;

    /* Dedicated Full-Height Studio Asset Editor Tabs */
    QTableWidget* m_npcTable = nullptr;
    QLabel* m_physStatsLabel = nullptr;
    QLabel* m_rayResultLabel = nullptr;
    QCheckBox* m_debugDrawCheck = nullptr;
    rmj_ui::VfxSystemManager* m_vfxManager = nullptr;
    rmj_ui::MeshMakerPanel* m_meshMakerPanel = nullptr;
    rmj_ui::MaterialGraphPanel* m_materialGraphPanel = nullptr;
    rmj_ui::CharacterRigPanel* m_metaHumanPanel = nullptr;
    rmj_ui::ParticleFxPanel* m_vfxPanel = nullptr;
    rmj_ui::CodePanel* m_codePanel = nullptr;
    rmj_ui::SimulationPanel* m_simPanel = nullptr;

    /* Bottom Utility Tray: Content Drawer + Output Log + Full Profiler */
    QTabWidget* m_bottomTabs = nullptr;
    QListWidget* m_contentCategories = nullptr;
    QListWidget* m_contentItems = nullptr;
    QLineEdit* m_contentFilter = nullptr;
    QPlainTextEdit* m_console = nullptr;
    QLineEdit* m_consoleCmdEdit = nullptr;
    QProgressBar* m_budgetBar = nullptr;
    QDoubleSpinBox* m_budgetSpin = nullptr;
    QLabel* m_profZonesLabel = nullptr;
    QLabel* m_memoryStatsLabel = nullptr;
    QLabel* m_gpuCapsLabel = nullptr;

    QLineEdit* m_detailsFilter = nullptr;
    QList<QWidget*> m_entitySections;
    QLabel* m_sbBackendLbl = nullptr;
    QLabel* m_sbSceneLbl = nullptr;
    QLabel* m_sbSelLbl = nullptr;

    EditorSelection m_selection{};
    bool m_hasScrubSnap = false;
    u32 m_scrubEntityId = 0;
    EntityTransformSnapshot m_scrubBeforeSnap{};
    int m_uiUpdateDepth = 0;
    u64 m_uiRefreshCounter = 0;
};
