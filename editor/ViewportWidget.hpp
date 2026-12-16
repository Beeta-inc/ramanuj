#pragma once

#include <QWidget>
#include <QTimer>
#include <QImage>
#include "EditorCommands.hpp"
#include "ramanuj/engine.h"

class ViewportWidget : public QWidget {
    Q_OBJECT
public:
    enum class GizmoMode { Select = 0, Move = 1, Scale = 2 };

    explicit ViewportWidget(rmj_engine* engine, QWidget* parent = nullptr);
    ~ViewportWidget() override = default;

    void setResolutionScale(float scale);
    float resolutionScale() const { return m_resScale; }
    void setLastRaycastResult(const rmj_physics_hit& hit);

    void setSelectedEntityIndex(int idx);
    int selectedEntityIndex() const { return m_selectedEntityIdx; }

    void setGizmoMode(GizmoMode mode);
    GizmoMode gizmoMode() const { return m_gizmoMode; }

    void setGridSnap(bool enabled, float step = 0.25f);
    void setPieActive(bool active);
    void setShowHud(bool show);
    void focusOnEntity(int idx);
    void resetCamera();

signals:
    void frameStepped();
    void entityPicked(int entityIndex);
    void gizmoModeRequested(ViewportWidget::GizmoMode mode);
    void entityTransformCommitted(int entityIndex, EntityTransformSnapshot before, EntityTransformSnapshot after);
    void entityDragging(int entityIndex);
    void deleteRequested();
    void duplicateRequested();
    void renderModeShortcut(int modeIdx);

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
    rmj_key mapQtKey(int key) const;
    void syncEngineSize();
    void computeCameraMatrices(rmj_mat4& outView, rmj_mat4& outProj, rmj_vec3& outPos) const;
    bool projectWorldToScreen(rmj_vec3 wp, const rmj_mat4& vp, QPointF& outPt, float* outW = nullptr) const;
    int pickEntityAtScreen(const QPoint& pt) const;
    int hitTestGizmoAxis(const QPoint& pt) const;

    void drawSelectionBoundsAndGizmo(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos);
    void drawAxisTriad(QPainter& p, const rmj_mat4& view);
    void drawHudOverlay(QPainter& p);

    rmj_engine* m_engine;
    QTimer m_timer;
    QImage m_frameImage;
    rmj_input_state m_input{};
    QPoint m_lastMouse;
    bool m_hasLastMouse = false;
    float m_resScale = 0.75f;
    rmj_physics_hit m_lastRayHit{};
    bool m_hasRayHit = false;

    int m_selectedEntityIdx = -1;
    GizmoMode m_gizmoMode = GizmoMode::Move;
    bool m_gridSnap = false;
    float m_snapStep = 0.25f;
    bool m_pieActive = false;
    bool m_showHud = true;

    int m_hoverAxis = -1;   /* -1=none, 0=X, 1=Y, 2=Z */
    int m_dragAxis = -1;
    QPoint m_dragStartMouse;
    EntityTransformSnapshot m_dragStartSnap{};
};
