#pragma once

#include <QWidget>
#include <QTimer>
#include <QImage>
#include <QElapsedTimer>

#include "ramanuj/engine.h"

class ViewportWidget : public QWidget {
    Q_OBJECT
public:
    explicit ViewportWidget(rmj_engine* engine, QWidget* parent = nullptr);
    ~ViewportWidget() override = default;

    void setResolutionScale(float scale);
    float resolutionScale() const { return m_resScale; }
    void setLastRaycastResult(const rmj_physics_hit& hit);

signals:
    void frameStepped();

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;

private slots:
    void onTick();

private:
    rmj_key mapQtKey(int key) const;
    void syncEngineSize();

    rmj_engine* m_engine;
    QTimer m_timer;
    QImage m_frameImage;
    rmj_input_state m_input{};
    QPoint m_lastMouse;
    bool m_hasLastMouse = false;
    float m_resScale = 0.75f;
    rmj_physics_hit m_lastRayHit{};
    bool m_hasRayHit = false;
};
