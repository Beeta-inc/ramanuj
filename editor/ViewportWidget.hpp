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

class ViewportWidget : public QWidget {
    Q_OBJECT
public:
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
        PathTrace = 3
    };

    explicit ViewportWidget(rmj_engine* engine, QWidget* parent = nullptr);

    void setResolutionScale(float scale);
    void setLastRaycastResult(const rmj_physics_hit& hit);

    void setSelection(EditorSelection sel);
    EditorSelection selection() const { return m_selection; }

    void setGizmoMode(GizmoMode mode);
    GizmoMode gizmoMode() const { return m_gizmoMode; }

    void setGridSnap(bool enabled, float moveStep = 0.25f, float rotStepDeg = 15.0f);
    bool isGridSnapEnabled() const { return m_gridSnap; }
    void setShowGrid(bool show);
    void setShowBounds(bool show);
    void setShowHud(bool show);
    void setPieActive(bool active);
    void setShadingMode(ShadingMode mode);
    void setViewPreset(ViewPreset preset);

    void resetCamera();
    void focusOnSelection();
    void focusOnEntityId(u32 entityId);

    /** Exposed for headless / automated testing. */
    EditorSelection pickActorAtScreen(const QPoint& pt) const;

signals:
    void frameStepped();
    void selectionPicked(EditorSelection sel);
    void gizmoModeRequested(ViewportWidget::GizmoMode mode);
    void shadingModeRequested(ViewportWidget::ShadingMode mode);
    void gridSnapToggled(bool enabled);
    void actorDragging(EditorSelection sel);
    void entityTransformCommitted(u32 entityId, EntityTransformSnapshot before, EntityTransformSnapshot after);
    void lightMovedCommitted(u32 lightIdx, rmj_pt_light before, rmj_pt_light after);
    void npcMovedCommitted(u32 npcId, rmj_vec3 beforePos, f32 beforeYaw, rmj_vec3 afterPos, f32 afterYaw);
    void deleteRequested();
    void duplicateRequested();
    void contentDrawerShortcut();

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private slots:
    void onTick();

private:
    void setupOverlayToolbar();
    void syncOverlayToolbarUi();
    void syncEngineSize();
    rmj_key mapQtKey(int key) const;
    void computeCameraMatrices(rmj_mat4& outView, rmj_mat4& outProj, rmj_vec3& outPos) const;
    bool projectWorldToScreen(rmj_vec3 wp, const rmj_mat4& vp, QPointF& outPt, float* outW = nullptr) const;
    bool getSelectionOrigin(rmj_vec3& outPos, rmj_quat* outRot = nullptr) const;
    int hitTestGizmoAxis(const QPoint& pt) const;

    void drawEditorGrid(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos);
    void drawWireframeScene(QPainter& p, const rmj_mat4& vp);
    void drawLightMarkers(QPainter& p, const rmj_mat4& vp);
    void drawSelectionAndGizmo(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos);
    void drawAxisTriad(QPainter& p, const rmj_mat4& view);
    void drawHudOverlay(QPainter& p);

    rmj_engine* m_engine;
    QTimer m_timer;
    rmj_input_state m_input{};
    QPoint m_lastMouse{};
    bool m_hasLastMouse = false;
    QImage m_frameImage;
    float m_resScale = 0.75f;
    float m_camSpeedMult = 1.0f;
    rmj_physics_hit m_lastRayHit{};
    bool m_hasRayHit = false;

    EditorSelection m_selection{};
    GizmoMode m_gizmoMode = GizmoMode::Move;
    ViewPreset m_viewPreset = ViewPreset::Perspective;
    ShadingMode m_shadingMode = ShadingMode::Lit;

    bool m_gridSnap = false;
    float m_snapMoveStep = 0.25f;
    float m_snapRotStepDeg = 15.0f;
    bool m_showGrid = true;
    bool m_showBounds = false;
    bool m_showHud = true;
    bool m_pieActive = false;

    int m_hoverAxis = -1;
    int m_dragAxis = -1;
    QPoint m_dragStartMouse{};
    float m_dragLastDeltaDeg = 0.0f;
    EntityTransformSnapshot m_dragEntitySnap{};
    rmj_pt_light m_dragLightSnap{};
    rmj_vec3 m_dragNpcStartPos{};
    f32 m_dragNpcStartYaw = 0.0f;

    /* UE5-style floating viewport header toolbar */
    QFrame* m_overlayBar = nullptr;
    QComboBox* m_vpViewCombo = nullptr;
    QComboBox* m_vpShadingCombo = nullptr;
    QComboBox* m_vpSpeedCombo = nullptr;
    QPushButton* m_vpSelectBtn = nullptr;
    QPushButton* m_vpMoveBtn = nullptr;
    QPushButton* m_vpRotateBtn = nullptr;
    QPushButton* m_vpScaleBtn = nullptr;
    QPushButton* m_vpSnapBtn = nullptr;
    QPushButton* m_vpGridBtn = nullptr;
    QPushButton* m_vpBoundsBtn = nullptr;
};
