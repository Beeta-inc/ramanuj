#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QFrame>
#include <QImage>
#include <QPoint>
#include <QPushButton>
#include <QTimer>
#include <QWidget>

#include "EditorCommands.hpp"
#include "ramanuj/engine.h"
#include "ramanuj/physics/physics.h"
#include "ramanuj/world/map.h"

namespace rmj_ui {
class VfxSystemManager;
}

class ViewportWidget : public QWidget {
    Q_OBJECT
public:
    enum class GizmoSpace {
        World = 0,
        Local = 1
    };

    enum class GizmoMode {
        Select = 0,
        Move = 1,
        Rotate = 2,
        Scale = 3
    };

    enum class ViewPreset {
        Perspective = 0,
        Top = 1,
        Front = 2,
        Side = 3
    };

    enum class ShadingMode {
        Lit = 0,
        Wireframe = 1,
        Raytrace = 2,
        PathTrace = 3,
        Clay = 4,
        Normals = 5,
        Slope = 6,
        Curvature = 7
    };

    enum class EditorMode {
        Selection = 0,
        Landscape = 1,
        Modeling = 2,
        Chaos = 3
    };

    explicit ViewportWidget(rmj_engine* engine, QWidget* parent = nullptr);

    void setResolutionScale(float scale);
    void setLastRaycastResult(const rmj_physics_hit& hit);
    void setVfxManager(rmj_ui::VfxSystemManager* vfx) { m_vfxManager = vfx; }
    void setEditorMode(EditorMode m) { m_editorMode = m; update(); }
    EditorMode editorMode() const { return m_editorMode; }
    void setLandscapeBrush(int op, float radius, float strength) {
        m_brushOp = op; m_brushRadius = radius; m_brushStrength = strength;
    }
    void requestRedraw(int frames = 2);

    void setSelection(EditorSelection sel);
    EditorSelection selection() const { return m_selection; }

    void setGizmoMode(GizmoMode mode);
    GizmoMode gizmoMode() const { return m_gizmoMode; }

    void setGizmoSpace(GizmoSpace space);
    GizmoSpace gizmoSpace() const { return m_gizmoSpace; }

    void setGridSnap(bool enabled, float moveStep = 0.25f, float rotStepDeg = 15.0f, float scaleStep = 0.25f);
    bool isGridSnapEnabled() const { return m_gridSnap; }
    float snapMoveStep() const { return m_snapMoveStep; }
    float snapRotStepDeg() const { return m_snapRotStepDeg; }
    void setShowGrid(bool show);
    void setShowBounds(bool show);
    void setShowHud(bool show);
    void setPieActive(bool active);
    void setShadingMode(ShadingMode mode);
    void setViewPreset(ViewPreset preset);

    void setActiveVehicle(u32 chassisEntId, const u32 wheelEntIds[4], const rmj_vehicle& veh);
    void clearActiveVehicle();
    bool autoDetectActiveVehicle();
    void setDriveMode(bool on);
    bool isDriveMode() const { return m_driveMode; }
    bool hasActiveVehicle() const { return m_hasVehicle; }
    const rmj_vehicle& activeVehicleState() const { return m_vehicle; }

    void resetCamera();
    void focusOnSelection();
    void focusOnEntityId(u32 entityId);

    /** Exposed for headless / automated testing. */
    EditorSelection pickActorAtScreen(const QPoint& pt) const;

signals:
    void frameStepped();
    void selectionPicked(EditorSelection sel);
    void driveModeToggled(bool enabled);
    void gizmoModeRequested(ViewportWidget::GizmoMode mode);
    void gizmoSpaceChanged(ViewportWidget::GizmoSpace space);
    void shadingModeRequested(ViewportWidget::ShadingMode mode);
    void gridSnapToggled(bool enabled);
    void actorDragging(EditorSelection sel);
    void entityTransformCommitted(u32 entityId, EntityTransformSnapshot before, EntityTransformSnapshot after);
    void lightMovedCommitted(u32 lightIdx, rmj_pt_light before, rmj_pt_light after);
    void npcMovedCommitted(u32 npcId, rmj_vec3 beforePos, f32 beforeYaw, rmj_vec3 afterPos, f32 afterYaw);
    void deleteRequested();
    void duplicateRequested();
    void snapFloorRequested();
    void terrainSculpted();
    void contentDrawerShortcut();
    void commandPaletteShortcut();
    void importRequested();
    void projectHubRequested();
    void quickSpawnRequested(const QString& presetId);
    void contentAssetDropped(const QString& token, const QPoint& pos);
    void fileDropped(const QString& path);

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void focusOutEvent(QFocusEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dragLeaveEvent(QDragLeaveEvent* event) override;
    void dropEvent(QDropEvent* event) override;

private slots:
    void onTick();

private:
    void setupOverlayToolbar();
    void syncOverlayToolbarUi();
    void syncEngineSize();
    bool applyLandscapeBrushAt(const QPoint& pt);
    rmj_key mapQtKey(int key) const;
    void computeCameraMatrices(rmj_mat4& outView, rmj_mat4& outProj, rmj_vec3& outPos) const;
    bool projectWorldToScreen(rmj_vec3 wp, const rmj_mat4& vp, QPointF& outPt, float* outW = nullptr) const;
    bool getSelectionOrigin(rmj_vec3& outPos, rmj_quat* outRot = nullptr) const;
    void computeGizmoAxes(rmj_quat& outRot, rmj_vec3 outDirs[3]) const;
    static void getEntityLocalBounds(const rmj_map* map, const rmj_map_entity& ent, rmj_vec3& bmin, rmj_vec3& bmax);
    int hitTestGizmoAxis(const QPoint& pt) const;
    int hitTestNavGizmo(const QPoint& pt, const rmj_mat4& view) const;

    void drawEditorGrid(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos);
    void drawWireframeScene(QPainter& p, const rmj_mat4& vp);
    void drawLightMarkers(QPainter& p, const rmj_mat4& vp);
    void drawVfxParticles(QPainter& p, const rmj_mat4& vp);
    void drawSelectionAndGizmo(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos);
    void drawAxisTriad(QPainter& p, const rmj_mat4& view);
    void drawHudOverlay(QPainter& p);

    rmj_engine* m_engine;
    rmj_ui::VfxSystemManager* m_vfxManager = nullptr;
    QTimer m_timer;
    rmj_input_state m_input{};
    QPoint m_lastMouse{};
    bool m_hasLastMouse = false;
    bool m_orbitDragging = false;
    bool m_panDragging = false;
    bool m_sculptDragging = false;
    rmj_vec3 m_orbitPivot{};
    QImage m_frameImage;
    float m_resScale = 0.75f;
    bool m_rtFastPreviewActive = false;
    int m_rtSettleCountdown = 0;
    int m_forceRenderFrames = 3;
    float m_camSpeedMult = 1.0f;
    rmj_physics_hit m_lastRayHit{};
    bool m_hasRayHit = false;
    bool m_dragFileHover = false;

    EditorSelection m_selection{};
    EditorMode m_editorMode = EditorMode::Selection;
    int m_brushOp = 0;
    float m_brushRadius = 4.0f;
    float m_brushStrength = 0.25f;
    GizmoMode m_gizmoMode = GizmoMode::Move;
    GizmoSpace m_gizmoSpace = GizmoSpace::World;
    ViewPreset m_viewPreset = ViewPreset::Perspective;
    ShadingMode m_shadingMode = ShadingMode::Lit;

    bool m_gridSnap = false;
    float m_snapMoveStep = 0.25f;
    float m_snapRotStepDeg = 15.0f;
    float m_snapScaleStep = 0.25f;
    bool m_showGrid = false;
    bool m_showBounds = false;
    bool m_showHud = true;
    bool m_pieActive = false;

    int m_hoverAxis = -1;
    int m_hoverNavAxis = -1;
    int m_dragAxis = -1;
    bool m_dragMoved = false;
    QPoint m_dragStartMouse{};
    float m_dragLastDeltaDeg = 0.0f;
    EntityTransformSnapshot m_dragEntitySnap{};
    rmj_pt_light m_dragLightSnap{};
    rmj_vec3 m_dragNpcStartPos{};
    f32 m_dragNpcStartYaw = 0.0f;

    /* UE5-style floating viewport header & empty-canvas quick bar */
    void updateEmptyOverlayVisibility();
    void stepActiveVehicle(f32 dt);
    QFrame* m_overlayBar = nullptr;
    QFrame* m_emptyActionsBar = nullptr;
    QComboBox* m_vpViewCombo = nullptr;
    QComboBox* m_vpShadingCombo = nullptr;
    QComboBox* m_vpSpeedCombo = nullptr;
    QComboBox* m_vpSnapStepCombo = nullptr;
    QPushButton* m_vpSelectBtn = nullptr;
    QPushButton* m_vpMoveBtn = nullptr;
    QPushButton* m_vpRotateBtn = nullptr;
    QPushButton* m_vpScaleBtn = nullptr;
    QPushButton* m_vpSpaceBtn = nullptr;
    QPushButton* m_vpSnapBtn = nullptr;
    QPushButton* m_vpGridBtn = nullptr;
    QPushButton* m_vpBoundsBtn = nullptr;

    /* Chaos 4-Wheel Drivable Vehicle state */
    bool m_hasVehicle = false;
    bool m_driveMode = false;
    u32 m_vehChassisId = 0;
    u32 m_vehWheelIds[4]{};
    rmj_vehicle m_vehicle{};
    bool m_driveKeys[6]{}; /* 0:W/Up, 1:S/Down, 2:A/Left, 3:D/Right, 4:Space(Handbrake), 5:Shift(Nitro) */
};
