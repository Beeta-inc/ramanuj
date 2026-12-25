#include "ViewportWidget.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <vector>

ViewportWidget::ViewportWidget(rmj_editor* ed, QWidget* parent)
    : QWidget(parent), m_ed(ed) {
    setMinimumSize(480, 320);
    setAutoFillBackground(true);
    setMouseTracking(false);
}

void ViewportWidget::setSelectedEntity(rmj_entity_uuid uuid) {
    m_selected = uuid;
    update();
}

void ViewportWidget::refreshScene() {
    update();
}

void ViewportWidget::paintEvent(QPaintEvent* /*event*/) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), QColor(24, 27, 34));

    const float w = static_cast<float>(width());
    const float h = static_cast<float>(height());
    if (w < 8.0f || h < 8.0f) return;

    const float cp = std::cos(m_pitch);
    const rmj_vec3 camPos = rmj_v3(
        m_targetX + m_distance * cp * std::sin(m_yaw),
        m_targetY + m_distance * std::sin(m_pitch),
        m_targetZ + m_distance * cp * std::cos(m_yaw)
    );
    const rmj_vec3 target = rmj_v3(m_targetX, m_targetY, m_targetZ);
    const rmj_mat4 view = rmj_mat4_look_at_rh(camPos, target, rmj_v3(0.0f, 1.0f, 0.0f));
    const rmj_mat4 proj = rmj_mat4_perspective_vk(1.04719755f, w / h, 0.1f, 500.0f);
    const rmj_mat4 vp = rmj_mat4_mul(proj, view);

    auto project = [&](rmj_vec3 world, QPointF& outPt, float& outZ) -> bool {
        const rmj_vec4 clip = rmj_mat4_mul_v4(vp, rmj_v4(world.x, world.y, world.z, 1.0f));
        if (clip.w <= 0.05f) return false;
        const float nx = clip.x / clip.w;
        const float ny = clip.y / clip.w;
        outZ = clip.z / clip.w;
        outPt = QPointF((nx * 0.5f + 0.5f) * w, (0.5f - ny * 0.5f) * h);
        return true;
    };

    /* Ground grid */
    p.setPen(QPen(QColor(48, 53, 64), 1.0));
    for (int i = -10; i <= 10; ++i) {
        QPointF a, b;
        float za = 0.0f, zb = 0.0f;
        const float fi = static_cast<float>(i);
        if (project(rmj_v3(fi, 0.0f, -10.0f), a, za) && project(rmj_v3(fi, 0.0f, 10.0f), b, zb)) {
            p.drawLine(a, b);
        }
        if (project(rmj_v3(-10.0f, 0.0f, fi), a, za) && project(rmj_v3(10.0f, 0.0f, fi), b, zb)) {
            p.drawLine(a, b);
        }
    }

    /* World origin axes */
    QPointF o, ax, ay, az;
    float zo = 0.0f, zx = 0.0f, zy = 0.0f, zz = 0.0f;
    if (project(rmj_v3(0, 0, 0), o, zo)) {
        if (project(rmj_v3(2, 0, 0), ax, zx)) { p.setPen(QPen(QColor(235, 87, 87), 2.0)); p.drawLine(o, ax); }
        if (project(rmj_v3(0, 2, 0), ay, zy)) { p.setPen(QPen(QColor(111, 207, 151), 2.0)); p.drawLine(o, ay); }
        if (project(rmj_v3(0, 0, -2), az, zz)) { p.setPen(QPen(QColor(86, 156, 214), 2.0)); p.drawLine(o, az); }
    }

    /* Draw real authored entities & imported cooked meshes */
    if (!m_ed) return;
    const rmj_asset_manager* amgr = rmj_editor_assets(m_ed);
    const rmj_u32 ecount = rmj_editor_entity_count(m_ed);
    struct Tri2D { QPointF p0, p1, p2; float depth; bool selected; float shade; };
    std::vector<Tri2D> tris;
    const rmj_vec3 sun = rmj_v3_norm_fallback(rmj_v3(0.45f, 0.8f, 0.35f), rmj_v3(0, 1, 0));

    for (rmj_u32 i = 0U; i < ecount; ++i) {
        const rmj_entity_uuid uuid = rmj_editor_entity_uuid_at(m_ed, i);
        rmj_mat4 world = rmj_mat4_id();
        if (!rmj_editor_entity_get_world_matrix(m_ed, uuid, &world)) continue;
        const bool isSel = (uuid == m_selected);

        rmj_u32 drewTris = 0U;
        if (rmj_editor_entity_has_component(m_ed, uuid, RMJ_EDITOR_COMP_MESH) && amgr) {
            rmj_variant vMesh = {}, vVis = {};
            const bool visOk = rmj_result_is_ok(rmj_editor_entity_get_property(
                m_ed, uuid, RMJ_EDITOR_COMP_MESH, "visible", &vVis)) && vVis.type == RMJ_FIELD_BOOL;
            const bool vis = !visOk || vVis.val.b;
            if (vis && rmj_result_is_ok(rmj_editor_entity_get_property(
                    m_ed, uuid, RMJ_EDITOR_COMP_MESH, "mesh_id", &vMesh)) &&
                vMesh.type == RMJ_FIELD_ASSET_ID && vMesh.val.u64 != 0ULL) {
                const rmj_asset_h ah = rmj_asset_find_by_id(amgr, rmj_asset_id{ vMesh.val.u64 });
                if (rmj_handle_is_valid(ah.handle) &&
                    rmj_asset_get_type(amgr, ah) == RMJ_ASSET_MESH &&
                    rmj_asset_get_state(amgr, ah) == RMJ_ASSET_STATE_READY) {
                    const auto* mp = static_cast<const rmj_mesh_payload*>(rmj_asset_get_payload(amgr, ah));
                    if (mp && mp->vertices && mp->indices && mp->vertex_count > 0U && mp->index_count >= 3U) {
                        for (rmj_u32 t = 0U; t + 2U < mp->index_count; t += 3U) {
                            const rmj_u32 i0 = mp->indices[t];
                            const rmj_u32 i1 = mp->indices[t + 1U];
                            const rmj_u32 i2 = mp->indices[t + 2U];
                            if (i0 >= mp->vertex_count || i1 >= mp->vertex_count || i2 >= mp->vertex_count) continue;
                            const rmj_vec3 w0 = rmj_mat4_transform_point(world, mp->vertices[i0].pos);
                            const rmj_vec3 w1 = rmj_mat4_transform_point(world, mp->vertices[i1].pos);
                            const rmj_vec3 w2 = rmj_mat4_transform_point(world, mp->vertices[i2].pos);
                            QPointF s0, s1, s2;
                            float z0 = 0, z1 = 0, z2 = 0;
                            if (project(w0, s0, z0) && project(w1, s1, z1) && project(w2, s2, z2)) {
                                const rmj_vec3 fn = rmj_v3_norm_fallback(
                                    rmj_v3_cross(rmj_v3_sub(w1, w0), rmj_v3_sub(w2, w0)),
                                    rmj_v3(0, 1, 0));
                                const float ndl = RMJ_CLAMP(std::fabs(rmj_v3_dot(fn, sun)), 0.2f, 1.0f);
                                tris.push_back({ s0, s1, s2, (z0 + z1 + z2) / 3.0f, isSel, ndl });
                                drewTris++;
                            }
                        }
                    }
                }
            }
        }
        (void)drewTris;
    }

    std::sort(tris.begin(), tris.end(), [](const Tri2D& a, const Tri2D& b) { return a.depth > b.depth; });
    for (const auto& t : tris) {
        const QColor fill = t.selected
            ? QColor(static_cast<int>(240 * t.shade), static_cast<int>(160 * t.shade), static_cast<int>(70 * t.shade))
            : QColor(static_cast<int>(130 * t.shade), static_cast<int>(165 * t.shade), static_cast<int>(215 * t.shade));
        p.setBrush(fill);
        p.setPen(QPen(t.selected ? QColor(255, 210, 110) : QColor(45, 58, 78), 1.0));
        QPolygonF poly;
        poly << t.p0 << t.p1 << t.p2;
        p.drawPolygon(poly);
    }

    /* Draw entity markers/labels on top of geometry so selected pivots stay visible */
    for (rmj_u32 i = 0U; i < ecount; ++i) {
        const rmj_entity_uuid uuid = rmj_editor_entity_uuid_at(m_ed, i);
        rmj_mat4 world = rmj_mat4_id();
        if (!rmj_editor_entity_get_world_matrix(m_ed, uuid, &world)) continue;
        const bool isSel = (uuid == m_selected);
        const rmj_vec3 center = rmj_v3(world.m[12], world.m[13], world.m[14]);
        QPointF sc;
        float zc = 0.0f;
        if (project(center, sc, zc)) {
            p.setBrush(isSel ? QColor(242, 153, 74) : QColor(180, 190, 210));
            p.setPen(QPen(Qt::black, 1.0));
            p.drawEllipse(sc, isSel ? 5.5 : 3.5, isSel ? 5.5 : 3.5);
            const char* nm = rmj_editor_entity_name(m_ed, uuid);
            if (nm) {
                p.setPen(isSel ? QColor(255, 200, 120) : QColor(190, 198, 212));
                p.drawText(sc + QPointF(8.0, -6.0), QString::fromUtf8(nm));
            }
        }
    }

    /* HUD overlay */
    p.setPen(QColor(170, 180, 196));
    const QString mode = rmj_editor_is_pie_active(m_ed) ? "PIE RUNNING" : "EDIT";
    p.drawText(12, 20, QString("Ramanuj Viewport [%1] | Entities: %2 | LMB Orbit, RMB Pan, Wheel Zoom")
               .arg(mode).arg(ecount));
}

void ViewportWidget::mousePressEvent(QMouseEvent* event) {
    m_lastMouse = event->pos();
}

void ViewportWidget::mouseMoveEvent(QMouseEvent* event) {
    const QPoint d = event->pos() - m_lastMouse;
    m_lastMouse = event->pos();
    if (d.manhattanLength() > 200) return; /* ignore stale jump when drag enters widget */
    if (event->buttons() & Qt::LeftButton) {
        m_yaw -= static_cast<float>(d.x()) * 0.008f;
        m_pitch = RMJ_CLAMP(m_pitch + static_cast<float>(d.y()) * 0.008f, -1.45f, 1.45f);
        update();
    } else if (event->buttons() & Qt::RightButton) {
        const float cp = std::cos(m_pitch);
        const rmj_vec3 fwd = rmj_v3_norm_fallback(
            rmj_v3(-cp * std::sin(m_yaw), -std::sin(m_pitch), -cp * std::cos(m_yaw)),
            rmj_v3(0.0f, 0.0f, -1.0f));
        const rmj_vec3 right = rmj_v3_norm_fallback(rmj_v3_cross(fwd, rmj_v3(0.0f, 1.0f, 0.0f)), rmj_v3(1.0f, 0.0f, 0.0f));
        const rmj_vec3 up = rmj_v3_cross(right, fwd);
        const float panScale = m_distance * 0.0015f;
        m_targetX += (-right.x * static_cast<float>(d.x()) + up.x * static_cast<float>(d.y())) * panScale;
        m_targetY += (-right.y * static_cast<float>(d.x()) + up.y * static_cast<float>(d.y())) * panScale;
        m_targetZ += (-right.z * static_cast<float>(d.x()) + up.z * static_cast<float>(d.y())) * panScale;
        update();
    }
}

void ViewportWidget::wheelEvent(QWheelEvent* event) {
    const float delta = static_cast<float>(event->angleDelta().y()) / 120.0f;
    m_distance = RMJ_CLAMP(m_distance - delta * 1.2f, 1.5f, 150.0f);
    update();
}
