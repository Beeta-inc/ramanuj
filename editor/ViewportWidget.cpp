#include "ViewportWidget.hpp"

#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QResizeEvent>
#include <QWheelEvent>
#include <cmath>
#include <cstring>

ViewportWidget::ViewportWidget(rmj_engine* engine, QWidget* parent)
    : QWidget(parent), m_engine(engine) {
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setMinimumSize(400, 260);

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

void ViewportWidget::setSelectedEntityIndex(int idx) {
    m_selectedEntityIdx = idx;
    update();
}

void ViewportWidget::setGizmoMode(GizmoMode mode) {
    m_gizmoMode = mode;
    update();
}

void ViewportWidget::setGridSnap(bool enabled, float step) {
    m_gridSnap = enabled;
    if (step > 0.01f) m_snapStep = step;
}

void ViewportWidget::setPieActive(bool active) {
    m_pieActive = active;
    update();
}

void ViewportWidget::setShowHud(bool show) {
    m_showHud = show;
    update();
}

void ViewportWidget::resetCamera() {
    if (!m_engine) return;
    rmj_engine_set_camera(m_engine, rmj_v3(0.0f, 3.2f, 9.5f), 0.0f, -0.18f);
}

void ViewportWidget::focusOnEntity(int idx) {
    if (!m_engine) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || idx < 0 || (u32)idx >= map->entity_count) return;
    const rmj_map_entity& ent = map->entities[idx];
    float extent = RMJ_MAX(ent.scale.x, RMJ_MAX(ent.scale.y, ent.scale.z));
    float dist = RMJ_CLAMP(extent * 2.2f + 2.0f, 3.5f, 32.0f);
    rmj_vec3 camPos = rmj_v3(ent.pos.x, ent.pos.y + dist * 0.45f, ent.pos.z + dist);
    rmj_engine_set_camera(m_engine, camPos, 0.0f, -0.35f);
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

void ViewportWidget::computeCameraMatrices(rmj_mat4& outView, rmj_mat4& outProj, rmj_vec3& outPos) const {
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &outPos, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, rmj_v3(0, 1, 0)));
    rmj_vec3 up = rmj_v3_cross(right, fwd);
    f32 aspect = (f32)RMJ_MAX(1, width()) / (f32)RMJ_MAX(1, height());
    f32 fov = 60.0f * (RMJ_PI / 180.0f);
    outView = rmj_mat4_look_at(outPos, rmj_v3_add(outPos, fwd), up);
    outProj = rmj_mat4_perspective(fov, aspect, 0.1f, 300.0f);
}

bool ViewportWidget::projectWorldToScreen(rmj_vec3 wp, const rmj_mat4& vp, QPointF& outPt, float* outW) const {
    rmj_vec4 c = rmj_mat4_mul_v4(vp, rmj_v4(wp.x, wp.y, wp.z, 1.0f));
    if (outW) *outW = c.w;
    if (c.w <= 0.05f) return false;
    float iw = 1.0f / c.w;
    float sx = (c.x * iw * 0.5f + 0.5f) * (float)width();
    float sy = (0.5f - c.y * iw * 0.5f) * (float)height();
    outPt = QPointF(sx, sy);
    return true;
}

static float distPointToSegment(const QPointF& pt, const QPointF& a, const QPointF& b) {
    QPointF ab = b - a;
    float len2 = (float)(ab.x() * ab.x() + ab.y() * ab.y());
    if (len2 < 1e-4f) {
        QPointF d = pt - a;
        return std::sqrt((float)(d.x() * d.x() + d.y() * d.y()));
    }
    QPointF ap = pt - a;
    float t = (float)((ap.x() * ab.x() + ap.y() * ab.y()) / len2);
    t = RMJ_CLAMP(t, 0.0f, 1.0f);
    QPointF proj = a + ab * (double)t;
    QPointF d = pt - proj;
    return std::sqrt((float)(d.x() * d.x() + d.y() * d.y()));
}

int ViewportWidget::hitTestGizmoAxis(const QPoint& pt) const {
    if (!m_engine || m_gizmoMode == GizmoMode::Select) return -1;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) return -1;

    const rmj_map_entity& ent = map->entities[m_selectedEntityIdx];
    rmj_mat4 view{}, proj{};
    rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 vp = rmj_mat4_mul(proj, view);

    float camDist = rmj_v3_len(rmj_v3_sub(ent.pos, camPos));
    float axisLen = RMJ_CLAMP(camDist * 0.18f, 0.5f, 15.0f);

    QPointF pOrigin;
    if (!projectWorldToScreen(ent.pos, vp, pOrigin)) return -1;

    static const rmj_vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    int bestAxis = -1;
    float bestDist = 14.0f;
    for (int a = 0; a < 3; ++a) {
        QPointF pTip;
        if (!projectWorldToScreen(rmj_v3_add(ent.pos, rmj_v3_scale(axes[a], axisLen)), vp, pTip)) continue;
        float d = distPointToSegment(QPointF(pt), pOrigin, pTip);
        if (d < bestDist) {
            bestDist = d;
            bestAxis = a;
        }
    }
    return bestAxis;
}

static bool rayIntersectsLocalAABB(rmj_vec3 ro, rmj_vec3 rd, rmj_vec3 bmin, rmj_vec3 bmax, float* outT) {
    float tmin = 0.05f, tmax = 500.0f;
    const float* o = &ro.x;
    const float* d = &rd.x;
    const float* mn = &bmin.x;
    const float* mx = &bmax.x;
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(d[i]) < 1e-6f) {
            if (o[i] < mn[i] || o[i] > mx[i]) return false;
        } else {
            float invD = 1.0f / d[i];
            float t1 = (mn[i] - o[i]) * invD;
            float t2 = (mx[i] - o[i]) * invD;
            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
            tmin = RMJ_MAX(tmin, t1);
            tmax = RMJ_MIN(tmax, t2);
            if (tmin > tmax) return false;
        }
    }
    *outT = tmin;
    return true;
}

int ViewportWidget::pickEntityAtScreen(const QPoint& pt) const {
    if (!m_engine) return -1;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || map->entity_count == 0) return -1;

    rmj_mat4 view{}, proj{};
    rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 invVP = rmj_mat4_inverse(rmj_mat4_mul(proj, view));

    float nx = 2.0f * ((float)pt.x() / (float)RMJ_MAX(1, width())) - 1.0f;
    float ny = 1.0f - 2.0f * ((float)pt.y() / (float)RMJ_MAX(1, height()));
    rmj_vec4 farW = rmj_mat4_mul_v4(invVP, rmj_v4(nx, ny, 1.0f, 1.0f));
    if (std::fabs(farW.w) < 1e-6f) return -1;
    rmj_vec3 farP = rmj_v3(farW.x / farW.w, farW.y / farW.w, farW.z / farW.w);
    rmj_vec3 rayDir = rmj_v3_norm(rmj_v3_sub(farP, camPos));

    int bestObjIdx = -1;
    float bestObjT = 1e9f;
    int bestPlaneIdx = -1;
    float bestPlaneT = 1e9f;

    for (u32 i = 0; i < map->entity_count; ++i) {
        const rmj_map_entity& ent = map->entities[i];
        rmj_mat4 model = rmj_mat4_trs(ent.pos, ent.rot, ent.scale);
        rmj_mat4 invM = rmj_mat4_inverse(model);
        rmj_vec4 lo = rmj_mat4_mul_v4(invM, rmj_v4(camPos.x, camPos.y, camPos.z, 1.0f));
        rmj_vec4 ld = rmj_mat4_mul_v4(invM, rmj_v4(rayDir.x, rayDir.y, rayDir.z, 0.0f));

        rmj_vec3 bmin = (ent.mesh_kind == RMJ_MESH_PLANE)
            ? rmj_v3(-0.5f, -0.05f, -0.5f)
            : rmj_v3(-0.5f, -0.5f, -0.5f);
        rmj_vec3 bmax = (ent.mesh_kind == RMJ_MESH_PLANE)
            ? rmj_v3(0.5f, 0.05f, 0.5f)
            : rmj_v3(0.5f, 0.5f, 0.5f);

        float t = 0.0f;
        if (rayIntersectsLocalAABB(rmj_v3(lo.x, lo.y, lo.z), rmj_v3(ld.x, ld.y, ld.z), bmin, bmax, &t)) {
            if (ent.mesh_kind == RMJ_MESH_PLANE) {
                if (t < bestPlaneT) { bestPlaneT = t; bestPlaneIdx = (int)i; }
            } else {
                if (t < bestObjT) { bestObjT = t; bestObjIdx = (int)i; }
            }
        }
    }
    return (bestObjIdx >= 0) ? bestObjIdx : bestPlaneIdx;
}

void ViewportWidget::drawSelectionBoundsAndGizmo(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) return;
    const rmj_map_entity& ent = map->entities[m_selectedEntityIdx];

    /* 1. Selected OBB Wireframe */
    rmj_mat4 model = rmj_mat4_trs(ent.pos, ent.rot, ent.scale);
    float hy = (ent.mesh_kind == RMJ_MESH_PLANE) ? 0.02f : 0.5f;
    rmj_vec3 lc[8] = {
        {-0.5f, -hy, -0.5f}, { 0.5f, -hy, -0.5f}, { 0.5f,  hy, -0.5f}, {-0.5f,  hy, -0.5f},
        {-0.5f, -hy,  0.5f}, { 0.5f, -hy,  0.5f}, { 0.5f,  hy,  0.5f}, {-0.5f,  hy,  0.5f}
    };
    QPointF sc[8];
    bool ok[8]{};
    for (int i = 0; i < 8; ++i) {
        rmj_vec4 w4 = rmj_mat4_mul_v4(model, rmj_v4(lc[i].x, lc[i].y, lc[i].z, 1.0f));
        ok[i] = projectWorldToScreen(rmj_v3(w4.x, w4.y, w4.z), vp, sc[i]);
    }
    static const int edges[12][2] = {
        {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
    };
    p.setPen(QPen(QColor(251, 191, 36, 220), 1.5, Qt::SolidLine));
    for (int e = 0; e < 12; ++e) {
        int a = edges[e][0], b = edges[e][1];
        if (ok[a] && ok[b]) p.drawLine(sc[a], sc[b]);
    }

    /* 2. 3D Gizmo Axes (Move / Scale) */
    if (m_gizmoMode == GizmoMode::Select) return;
    QPointF pO;
    if (!projectWorldToScreen(ent.pos, vp, pO)) return;

    float camDist = rmj_v3_len(rmj_v3_sub(ent.pos, camPos));
    float axisLen = RMJ_CLAMP(camDist * 0.18f, 0.5f, 15.0f);
    static const rmj_vec3 dirs[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    static const char* names[3] = {"X", "Y", "Z"};
    const QColor baseCols[3] = {QColor(239, 68, 68), QColor(34, 197, 94), QColor(59, 130, 246)};

    for (int a = 0; a < 3; ++a) {
        QPointF pTip;
        if (!projectWorldToScreen(rmj_v3_add(ent.pos, rmj_v3_scale(dirs[a], axisLen)), vp, pTip)) continue;
        bool active = (m_dragAxis == a || m_hoverAxis == a);
        QColor col = active ? QColor(253, 224, 71) : baseCols[a];
        p.setPen(QPen(col, active ? 3.5 : 2.5));
        p.drawLine(pO, pTip);

        p.setBrush(col);
        p.setPen(Qt::NoPen);
        if (m_gizmoMode == GizmoMode::Scale) {
            p.drawRect(QRectF(pTip.x() - 4.5, pTip.y() - 4.5, 9.0, 9.0));
        } else {
            p.drawEllipse(pTip, 5.0, 5.0);
        }
        p.setPen(col);
        p.drawText(pTip + QPointF(7, -4), names[a]);
    }
    p.setBrush(QColor(255, 255, 255));
    p.setPen(QPen(QColor(20, 24, 32), 1.5));
    p.drawEllipse(pO, 5.0, 5.0);
}

void ViewportWidget::drawAxisTriad(QPainter& p, const rmj_mat4& view) {
    QPointF center(width() - 44.0, height() - 44.0);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(12, 16, 22, 175));
    p.drawEllipse(center, 30.0, 30.0);

    const QColor cols[3] = {QColor(239, 68, 68), QColor(34, 197, 94), QColor(59, 130, 246)};
    const char* labels[3] = {"X", "Y", "Z"};
    for (int a = 0; a < 3; ++a) {
        rmj_vec3 vx = rmj_v3(view.m[a * 4 + 0], view.m[a * 4 + 1], view.m[a * 4 + 2]);
        QPointF tip = center + QPointF(vx.x * 20.0, -vx.y * 20.0);
        p.setPen(QPen(cols[a], 2.0));
        p.drawLine(center, tip);
        p.drawText(tip + QPointF(3, 4), labels[a]);
    }
}

void ViewportWidget::drawHudOverlay(QPainter& p) {
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    rmj_vec3 cpos{};
    f32 cyaw = 0.0f, cpitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cpos, &cyaw, &cpitch);

    if (m_pieActive) {
        p.setPen(QPen(QColor(16, 185, 129), 3));
        p.setBrush(Qt::NoBrush);
        p.drawRect(rect().adjusted(1, 1, -2, -2));

        QRect pieBadge(width() / 2 - 140, 10, 280, 26);
        p.setPen(QPen(QColor(16, 185, 129), 1));
        p.setBrush(QColor(12, 42, 32, 215));
        p.drawRoundedRect(pieBadge, 13, 13);
        p.setPen(QColor(167, 243, 208));
        p.drawText(pieBadge, Qt::AlignCenter, "▶ PIE RUNNING — Stop to Rollback");
    }

    if (!m_showHud) return;

    const char* modeStr = "Raster PBR+CSM";
    if (st.active_mode == RMJ_RENDER_RAYTRACE) modeStr = "Raytrace (BVH/RT)";
    else if (st.active_mode == RMJ_RENDER_PATHTRACE) modeStr = "Path Trace (MC GI)";
    const char* backStr = (st.active_backend == RMJ_BACKEND_VULKAN) ? "Vulkan" : "OpenGL";

    QRect hudRect(12, 12, 440, 74);
    p.setPen(QPen(QColor(46, 56, 74, 200), 1));
    p.setBrush(QColor(13, 17, 24, 195));
    p.drawRoundedRect(hudRect, 7, 7);

    QFont f = font();
    f.setFamily("Monospace");
    f.setPointSize(8);
    p.setFont(f);

    QString l1 = QString("%1 | %2 | %3 FPS (%4 / %5 ms)")
                     .arg(backStr).arg(modeStr)
                     .arg(st.fps, 0, 'f', 1)
                     .arg(st.frame_time_ms, 0, 'f', 2)
                     .arg(st.profiler.budget_ms, 0, 'f', 1);
    QString l2 = QString("Cull: %1/%2 vis (F:%3 O:%4) | Bodies:%5 | NPC:%6")
                     .arg(st.cull.visible_instances).arg(st.cull.total_instances)
                     .arg(st.cull.frustum_culled).arg(st.cull.occlusion_culled)
                     .arg(st.physics.body_count).arg(st.npc.total_npcs);
    QString l3 = QString("Cam:(%1,%2,%3) | %4 | PT spp:%5")
                     .arg(cpos.x, 0, 'f', 1).arg(cpos.y, 0, 'f', 1).arg(cpos.z, 0, 'f', 1)
                     .arg(rmj_engine_is_paused(m_engine) ? "EDIT PAUSED" : "SIM LIVE")
                     .arg(st.pt_samples);

    p.setPen(QColor(226, 232, 240));
    p.drawText(22, 31, l1);
    p.setPen(QColor(148, 163, 184));
    p.drawText(22, 51, l2);
    p.setPen(rmj_engine_is_paused(m_engine) ? QColor(251, 191, 36) : QColor(52, 211, 153));
    p.drawText(22, 71, l3);

    /* Subtle shortcut footer */
    QString hint = "WASD+QE Fly | RMB Look | LMB Pick/Gizmo | Q/W/E Tool | F Focus | Del/Ctrl+D | Ctrl+Z/Y";
    QRect hintRect(12, height() - 28, width() - 105, 20);
    p.setPen(QColor(148, 163, 184, 210));
    p.drawText(hintRect, Qt::AlignLeft | Qt::AlignVCenter, hint);

    if (m_hasRayHit) {
        QString rtxt = m_lastRayHit.hit
            ? QString("Ray Hit Body #%1 @ %2m").arg(m_lastRayHit.body_id).arg(m_lastRayHit.distance, 0, 'f', 2)
            : QString("Ray -> Miss");
        p.setPen(QColor(110, 231, 183));
        p.drawText(12, height() - 34, rtxt);
    }
}

void ViewportWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);
    QPainter p(this);
    p.fillRect(rect(), QColor(14, 17, 23));

    if (!m_frameImage.isNull()) {
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        p.drawImage(rect(), m_frameImage);
    }

    if (!m_engine) return;
    rmj_mat4 view{}, proj{};
    rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 vp = rmj_mat4_mul(proj, view);

    p.setRenderHint(QPainter::Antialiasing, true);
    drawSelectionBoundsAndGizmo(p, vp, camPos);
    drawAxisTriad(p, view);
    drawHudOverlay(p);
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
    bool noMods = (event->modifiers() == Qt::NoModifier || event->modifiers() == Qt::KeypadModifier);
    if (!m_input.mouse_right && noMods) {
        if (event->key() == Qt::Key_Q) { emit gizmoModeRequested(GizmoMode::Select); return; }
        if (event->key() == Qt::Key_W) { emit gizmoModeRequested(GizmoMode::Move); return; }
        if (event->key() == Qt::Key_E) { emit gizmoModeRequested(GizmoMode::Scale); return; }
        if (event->key() == Qt::Key_F) { focusOnEntity(m_selectedEntityIdx); return; }
        if (event->key() == Qt::Key_Delete) { emit deleteRequested(); return; }
    }
    if ((event->modifiers() & Qt::ControlModifier) && event->key() == Qt::Key_D) {
        emit duplicateRequested();
        return;
    }
    if (event->key() == Qt::Key_1) emit renderModeShortcut(0);
    if (event->key() == Qt::Key_2) emit renderModeShortcut(1);
    if (event->key() == Qt::Key_3) emit renderModeShortcut(2);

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
    if (event->button() == Qt::RightButton) {
        m_input.mouse_right = true;
        m_lastMouse = event->pos();
        m_hasLastMouse = true;
    } else if (event->button() == Qt::LeftButton) {
        m_input.mouse_left = true;
        int axis = hitTestGizmoAxis(event->pos());
        if (axis >= 0 && m_selectedEntityIdx >= 0) {
            rmj_map* map = rmj_engine_get_map(m_engine);
            if (map && (u32)m_selectedEntityIdx < map->entity_count) {
                const rmj_map_entity& ent = map->entities[m_selectedEntityIdx];
                m_dragAxis = axis;
                m_dragStartMouse = event->pos();
                m_dragStartSnap = {ent.pos, ent.rot, ent.scale, ent.material_id, ent.is_static};
                setCursor(Qt::SizeAllCursor);
            }
        } else {
            int picked = pickEntityAtScreen(event->pos());
            m_selectedEntityIdx = picked;
            emit entityPicked(picked);
            update();
        }
    }
    QWidget::mousePressEvent(event);
}

void ViewportWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::RightButton) {
        m_input.mouse_right = false;
        m_hasLastMouse = false;
    } else if (event->button() == Qt::LeftButton) {
        m_input.mouse_left = false;
        if (m_dragAxis >= 0) {
            rmj_map* map = rmj_engine_get_map(m_engine);
            if (map && m_selectedEntityIdx >= 0 && (u32)m_selectedEntityIdx < map->entity_count) {
                const rmj_map_entity& ent = map->entities[m_selectedEntityIdx];
                EntityTransformSnapshot after = {ent.pos, ent.rot, ent.scale, ent.material_id, ent.is_static};
                emit entityTransformCommitted(m_selectedEntityIdx, m_dragStartSnap, after);
            }
            m_dragAxis = -1;
            unsetCursor();
            update();
        }
    }
    QWidget::mouseReleaseEvent(event);
}

void ViewportWidget::mouseMoveEvent(QMouseEvent* event) {
    if (m_input.mouse_right && m_hasLastMouse) {
        QPoint delta = event->pos() - m_lastMouse;
        m_input.mouse_dx += (float)delta.x();
        m_input.mouse_dy += (float)delta.y();
        m_lastMouse = event->pos();
    } else if (m_dragAxis >= 0 && m_selectedEntityIdx >= 0) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (map && (u32)m_selectedEntityIdx < map->entity_count) {
            rmj_map_entity& ent = map->entities[m_selectedEntityIdx];
            rmj_mat4 view{}, proj{};
            rmj_vec3 camPos{};
            computeCameraMatrices(view, proj, camPos);
            rmj_mat4 vp = rmj_mat4_mul(proj, view);

            static const rmj_vec3 dirs[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
            QPointF s0, s1;
            if (projectWorldToScreen(m_dragStartSnap.pos, vp, s0) &&
                projectWorldToScreen(rmj_v3_add(m_dragStartSnap.pos, dirs[m_dragAxis]), vp, s1)) {
                QPointF axis2D = s1 - s0;
                float axisPx = std::sqrt((float)(axis2D.x() * axis2D.x() + axis2D.y() * axis2D.y()));
                if (axisPx > 2.0f) {
                    QPointF mouseDelta = QPointF(event->pos() - m_dragStartMouse);
                    float worldDelta = (float)((mouseDelta.x() * axis2D.x() + mouseDelta.y() * axis2D.y()) / (axisPx * axisPx));
                    if (m_gridSnap) {
                        worldDelta = std::round(worldDelta / m_snapStep) * m_snapStep;
                    }
                    if (m_gizmoMode == GizmoMode::Move) {
                        ent.pos = rmj_v3_add(m_dragStartSnap.pos, rmj_v3_scale(dirs[m_dragAxis], worldDelta));
                    } else if (m_gizmoMode == GizmoMode::Scale) {
                        rmj_vec3 sc = m_dragStartSnap.scale;
                        float* c = &sc.x;
                        c[m_dragAxis] = RMJ_MAX(0.1f, c[m_dragAxis] + worldDelta);
                        ent.scale = sc;
                    }
                    rmj_map_sync_entity_to_physics(&ent, phys);
                    rmj_engine_mark_scene_dirty(m_engine);
                    emit entityDragging(m_selectedEntityIdx);
                    update();
                }
            }
        }
    } else {
        int h = hitTestGizmoAxis(event->pos());
        if (h != m_hoverAxis) {
            m_hoverAxis = h;
            if (h >= 0) setCursor(Qt::PointingHandCursor);
            else unsetCursor();
            update();
        }
    }
    QWidget::mouseMoveEvent(event);
}

void ViewportWidget::wheelEvent(QWheelEvent* event) {
    if (!m_engine) return;
    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    float step = (float)event->angleDelta().y() * 0.01f;
    cam = rmj_v3_add(cam, rmj_v3_scale(fwd, step));
    rmj_engine_set_camera(m_engine, cam, yaw, pitch);
    event->accept();
}
