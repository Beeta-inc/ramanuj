#pragma once

#include <QWidget>
#include <QPoint>

extern "C" {
#include "ramanuj/editor/editor.h"
}

class ViewportWidget : public QWidget {
    Q_OBJECT
public:
    explicit ViewportWidget(rmj_editor* ed, QWidget* parent = nullptr);

    void setSelectedEntity(rmj_entity_uuid uuid);
    void refreshScene();

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    rmj_editor*     m_ed = nullptr;
    rmj_entity_uuid m_selected = RMJ_ENTITY_UUID_INVALID;

    float m_yaw = 0.6f;
    float m_pitch = 0.42f;
    float m_distance = 12.0f;
    float m_targetX = 0.0f;
    float m_targetY = 1.0f;
    float m_targetZ = 0.0f;
    QPoint m_lastMouse;
};
