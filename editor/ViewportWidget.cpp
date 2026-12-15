#include "ViewportWidget.hpp"

#include <QPainter>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QResizeEvent>
#include <cstring>

ViewportWidget::ViewportWidget(rmj_engine* engine, QWidget* parent)
    : QWidget(parent), m_engine(engine) {
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setMinimumSize(320, 240);

    std::memset(&m_input, 0, sizeof(m_input));
    std::memset(&m_lastRayHit, 0, sizeof(m_lastRayHit));

    connect(&m_timer, &QTimer::timeout, this, &ViewportWidget::onTick);
    m_timer.start(16);
}

void ViewportWidget::setResolutionScale(float scale) {
    m_resScale = RMJ_CLAMP(scale, 0.25f, 1.0f);
    syncEngineSize();
}

void ViewportWidget::setLastRaycastResult(const rmj_physics_hit& hit) {
    m_lastRayHit = hit;
    m_hasRayHit = true;
}

void ViewportWidget::syncEngineSize() {
    if (!m_engine) return;
    u32 w = (u32)(width() * m_resScale);
    u32 h = (u32)(height() * m_resScale);
    if (w < 64) w = 64;
    if (h < 64) h = 64;
    rmj_engine_resize(m_engine, w, h);
}

void ViewportWidget::onTick() {
    if (!m_engine) return;
    rmj_engine_inject_input(m_engine, &m_input);
    m_input.mouse_dx = 0.0f;
    m_input.mouse_dy = 0.0f;

    rmj_engine_step(m_engine, 0.016f);

    u32 fw = 0, fh = 0;
    const u8* rgba = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(m_engine), &fw, &fh);
    if (rgba && fw > 0 && fh > 0) {
        QImage img(rgba, (int)fw, (int)fh, (int)(fw * 4), QImage::Format_RGBA8888);
        m_frameImage = img.copy();
    }

    emit frameStepped();
    update();
}

void ViewportWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);
    QPainter p(this);
    p.fillRect(rect(), QColor(18, 22, 30));

    if (!m_frameImage.isNull()) {
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        p.drawImage(rect(), m_frameImage);
    }

    if (!m_engine) return;
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    rmj_vec3 cpos{};
    f32 cyaw = 0.0f, cpitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cpos, &cyaw, &cpitch);

    const char* modeStr = "Raster";
    if (st.active_mode == RMJ_RENDER_RAYTRACE) modeStr = "Raytrace (BVH/RT)";
    else if (st.active_mode == RMJ_RENDER_PATHTRACE) modeStr = "Path Trace (MC GI)";

    const char* backStr = (st.active_backend == RMJ_BACKEND_VULKAN) ? "Vulkan" : "OpenGL";

    /* Translucent HUD bar */
    QRect hudRect(10, 10, 520, 74);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(12, 16, 22, 185));
    p.drawRoundedRect(hudRect, 6, 6);

    p.setPen(QColor(228, 236, 245));
    QFont f = font();
    f.setFamily("Monospace");
    f.setPointSize(9);
    p.setFont(f);

    QString line1 = QString("Backend: %1 | Mode: %2 | FPS: %3 (%4 ms)")
                        .arg(backStr)
                        .arg(modeStr)
                        .arg(st.fps, 0, 'f', 1)
                        .arg(st.frame_time_ms, 0, 'f', 2);
    QString line2 = QString("GPU: %1 | hwRT: %2 | PT spp: %3 | %4")
                        .arg(QString::fromUtf8(st.gpu.device_name).left(32))
                        .arg(st.gpu.supports_ray_tracing_pipeline ? "YES" : "Fallback")
                        .arg(st.pt_samples)
                        .arg(rmj_engine_is_paused(m_engine) ? "PAUSED" : "RUNNING");
    QString line3 = QString("Cam: (%1, %2, %3) | Bodies: %4 | NPCs: %5 (L0:%6 L1:%7 L2:%8)")
                        .arg(cpos.x, 0, 'f', 1)
                        .arg(cpos.y, 0, 'f', 1)
                        .arg(cpos.z, 0, 'f', 1)
                        .arg(st.physics.body_count)
                        .arg(st.npc.total_npcs)
                        .arg(st.npc.lod0_count)
                        .arg(st.npc.lod1_count)
                        .arg(st.npc.lod2_count);

    p.drawText(20, 29, line1);
    p.drawText(20, 49, line2);
    p.drawText(20, 69, line3);

    /* Center crosshair */
    int cx = width() / 2;
    int cy = height() / 2;
    p.setPen(QPen(QColor(255, 255, 255, 140), 1));
    p.drawLine(cx - 6, cy, cx + 6, cy);
    p.drawLine(cx, cy - 6, cx, cy + 6);

    if (m_hasRayHit) {
        QString rtxt = m_lastRayHit.hit
            ? QString("Last Raycast Hit -> Body #%1 @ %2 m")
                  .arg(m_lastRayHit.body_id)
                  .arg(m_lastRayHit.distance, 0, 'f', 2)
            : QString("Last Raycast -> No hit");
        p.setPen(QColor(120, 235, 175));
        p.drawText(14, height() - 14, rtxt);
    }
}

void ViewportWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    syncEngineSize();
}

rmj_key ViewportWidget::mapQtKey(int key) const {
    switch (key) {
        case Qt::Key_W: return RMJ_KEY_W;
        case Qt::Key_A: return RMJ_KEY_A;
        case Qt::Key_S: return RMJ_KEY_S;
        case Qt::Key_D: return RMJ_KEY_D;
        case Qt::Key_Q: return RMJ_KEY_Q;
        case Qt::Key_E: return RMJ_KEY_E;
        case Qt::Key_Shift: return RMJ_KEY_SHIFT;
        case Qt::Key_1: return RMJ_KEY_1;
        case Qt::Key_2: return RMJ_KEY_2;
        case Qt::Key_3: return RMJ_KEY_3;
        default: return RMJ_KEY_NONE;
    }
}

void ViewportWidget::keyPressEvent(QKeyEvent* event) {
    rmj_key k = mapQtKey(event->key());
    if (k != RMJ_KEY_NONE) m_input.keys[k] = true;
    QWidget::keyPressEvent(event);
}

void ViewportWidget::keyReleaseEvent(QKeyEvent* event) {
    rmj_key k = mapQtKey(event->key());
    if (k != RMJ_KEY_NONE) m_input.keys[k] = false;
    QWidget::keyReleaseEvent(event);
}

void ViewportWidget::mousePressEvent(QMouseEvent* event) {
    setFocus();
    if (event->button() == Qt::LeftButton) m_input.mouse_left = true;
    if (event->button() == Qt::RightButton) {
        m_input.mouse_right = true;
        m_lastMouse = event->pos();
        m_hasLastMouse = true;
    }
    QWidget::mousePressEvent(event);
}

void ViewportWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton) m_input.mouse_left = false;
    if (event->button() == Qt::RightButton) {
        m_input.mouse_right = false;
        m_hasLastMouse = false;
    }
    QWidget::mouseReleaseEvent(event);
}

void ViewportWidget::mouseMoveEvent(QMouseEvent* event) {
    if (m_input.mouse_right && m_hasLastMouse) {
        QPoint delta = event->pos() - m_lastMouse;
        m_input.mouse_dx += (float)delta.x();
        m_input.mouse_dy += (float)delta.y();
        m_lastMouse = event->pos();
    }
    QWidget::mouseMoveEvent(event);
}
