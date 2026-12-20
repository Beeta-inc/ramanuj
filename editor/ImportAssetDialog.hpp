#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMimeData>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QPushButton>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "StudioIcons.hpp"
#include "StudioWidgets.hpp"
#include "ramanuj/render/mesh.h"

namespace rmj_ui {

struct MeshImportOptions {
    QString filePath;
    QString assetName;
    bool convertZUpToYUp = false;
    double unitScale = 1.0;
    int pivotMode = 2; /* 0=Keep, 1=Center, 2=GroundY0, 3=Fit2mAndGround */
    bool optimizeCache = true;
    int lodChainMode = 1; /* 0=None, 1=LOD1 (50%), 2=LOD1 (50%) + LOD2 (25%) */
    int materialPresetIdx = 0;
    bool spawnInScene = true;
    bool spawnAtOrigin = false;
    bool staticMobility = true;
    bool generateCollider = true;
};

class MeshPreviewCanvas : public QWidget {
public:
    enum class PreviewMode {
        Shaded = 0,
        ShadedWire = 1,
        Wireframe = 2,
        Normals = 3
    };

    explicit MeshPreviewCanvas(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(430, 380);
        setMouseTracking(true);
        connect(&m_spinTimer, &QTimer::timeout, this, [this]() {
            if (m_autoSpin && !m_dragging && m_mesh && m_mesh->vertex_count > 0U) {
                m_yaw += 0.014f;
                update();
            }
        });
        m_spinTimer.setInterval(30);
    }

    void setPreviewMesh(const rmj_mesh_asset* mesh) {
        m_mesh = mesh;
        if (m_mesh && m_mesh->vertex_count > 0U) {
            rmj_vec3 ext = rmj_v3_sub(m_mesh->bounds.max, m_mesh->bounds.min);
            float maxExt = RMJ_MAX(0.2f, RMJ_MAX(ext.x, RMJ_MAX(ext.y, ext.z)));
            m_camDist = maxExt * 1.95f;
        } else {
            m_camDist = 4.0f;
        }
        update();
    }

    void setPreviewMode(PreviewMode mode) {
        m_mode = mode;
        update();
    }

    void setAutoSpin(bool spin) { m_autoSpin = spin; }
    void setShowGrid(bool grid) { m_showGrid = grid; update(); }
    void setShowBounds(bool b) { m_showBounds = b; update(); }

    void resetOrbit() {
        m_yaw = 0.65f;
        m_pitch = 0.36f;
        if (m_mesh && m_mesh->vertex_count > 0U) {
            rmj_vec3 ext = rmj_v3_sub(m_mesh->bounds.max, m_mesh->bounds.min);
            m_camDist = RMJ_MAX(0.2f, RMJ_MAX(ext.x, RMJ_MAX(ext.y, ext.z))) * 1.95f;
        } else {
            m_camDist = 4.0f;
        }
        update();
    }

protected:
    void showEvent(QShowEvent* e) override {
        QWidget::showEvent(e);
        if (!m_spinTimer.isActive()) m_spinTimer.start();
    }

    void hideEvent(QHideEvent* e) override {
        m_spinTimer.stop();
        QWidget::hideEvent(e);
    }

    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton || e->button() == Qt::RightButton) {
            m_dragging = true;
            m_lastPt = e->pos();
            setCursor(Qt::ClosedHandCursor);
        }
        QWidget::mousePressEvent(e);
    }

    void mouseReleaseEvent(QMouseEvent* e) override {
        if (m_dragging) {
            m_dragging = false;
            unsetCursor();
        }
        QWidget::mouseReleaseEvent(e);
    }

    void mouseMoveEvent(QMouseEvent* e) override {
        if (m_dragging) {
            QPoint d = e->pos() - m_lastPt;
            m_lastPt = e->pos();
            m_yaw -= (float)d.x() * 0.012f;
            m_pitch = RMJ_CLAMP(m_pitch + (float)d.y() * 0.010f, -1.42f, 1.42f);
            update();
        }
        QWidget::mouseMoveEvent(e);
    }

    void wheelEvent(QWheelEvent* e) override {
        float factor = (e->angleDelta().y() > 0) ? 0.88f : 1.14f;
        m_camDist = RMJ_CLAMP(m_camDist * factor, 0.25f, 250.0f);
        update();
        e->accept();
    }

    void paintEvent(QPaintEvent* e) override {
        Q_UNUSED(e);
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        QRadialGradient bg(width() * 0.5, height() * 0.42, std::max(width(), height()) * 0.72);
        bg.setColorAt(0.0, QColor(34, 41, 54));
        bg.setColorAt(1.0, QColor(12, 14, 19));
        p.fillRect(rect(), bg);

        rmj_vec3 target = rmj_v3(0.0f, 0.0f, 0.0f);
        if (m_mesh && m_mesh->vertex_count > 0U) {
            target = rmj_v3_scale(rmj_v3_add(m_mesh->bounds.min, m_mesh->bounds.max), 0.5f);
        }

        rmj_vec3 camPos = rmj_v3(
            target.x + m_camDist * std::cos(m_pitch) * std::sin(m_yaw),
            target.y + m_camDist * std::sin(m_pitch),
            target.z + m_camDist * std::cos(m_pitch) * std::cos(m_yaw)
        );
        rmj_mat4 view = rmj_mat4_look_at(camPos, target, rmj_v3(0, 1, 0));
        float aspect = (float)std::max(1, width()) / (float)std::max(1, height());
        rmj_mat4 proj = rmj_mat4_perspective(45.0f * (RMJ_PI / 180.0f), aspect, 0.05f, 1000.0f);
        rmj_mat4 vp = rmj_mat4_mul(proj, view);

        auto projectPt = [this, &vp](rmj_vec3 wp, QPointF& out, float* outDepth = nullptr) -> bool {
            rmj_vec4 c = rmj_mat4_mul_v4(vp, rmj_v4(wp.x, wp.y, wp.z, 1.0f));
            if (c.w <= 0.02f) return false;
            float nx = c.x / c.w;
            float ny = c.y / c.w;
            out.setX((double)(nx * 0.5f + 0.5f) * width());
            out.setY((double)(0.5f - ny * 0.5f) * height());
            if (outDepth) *outDepth = c.w;
            return true;
        };

        if (m_showGrid) {
            float gStep = RMJ_MAX(0.5f, std::pow(2.0f, std::floor(std::log2(RMJ_MAX(0.5f, m_camDist * 0.25f)))) * 0.5f);
            for (int i = -6; i <= 6; ++i) {
                QPointF a, b;
                bool isZAxis = (i == 0);
                p.setPen(QPen(isZAxis ? QColor(59, 130, 246, 155) : QColor(75, 85, 99, 68), isZAxis ? 1.4 : 1.0));
                if (projectPt(rmj_v3(i * gStep, 0.0f, -6 * gStep), a) &&
                    projectPt(rmj_v3(i * gStep, 0.0f,  6 * gStep), b)) {
                    p.drawLine(a, b);
                }
                p.setPen(QPen(isZAxis ? QColor(239, 68, 68, 155) : QColor(75, 85, 99, 68), isZAxis ? 1.4 : 1.0));
                if (projectPt(rmj_v3(-6 * gStep, 0.0f, i * gStep), a) &&
                    projectPt(rmj_v3( 6 * gStep, 0.0f, i * gStep), b)) {
                    p.drawLine(a, b);
                }
            }
            QPointF o0, oy;
            if (projectPt(rmj_v3(0, 0, 0), o0) && projectPt(rmj_v3(0, gStep * 2.0f, 0), oy)) {
                p.setPen(QPen(QColor(34, 197, 94, 185), 1.6));
                p.drawLine(o0, oy);
            }
        }

        if (!m_mesh || m_mesh->vertex_count == 0U || m_mesh->index_count < 3U) {
            p.setPen(QColor(156, 163, 175));
            p.drawText(rect(), Qt::AlignCenter,
                       "Drop a .obj / .glb / .gltf file here or click Browse\nto inspect geometry, coordinate space, LODs & colliders.");
            return;
        }

        struct TriDraw {
            QPointF pts[3];
            float depth;
            QColor fill;
        };
        u32 triCount = m_mesh->index_count / 3U;
        u32 step = (triCount > 2400U) ? (triCount / 2400U) : 1U;
        std::vector<TriDraw> tris;
        tris.reserve(std::min<u32>(triCount, 2400U));

        rmj_vec3 keyDir = rmj_v3_norm(rmj_v3(0.55f, 0.80f, 0.45f));
        rmj_vec3 rimDir = rmj_v3_norm(rmj_v3(-0.65f, 0.35f, -0.60f));
        rmj_vec3 viewDir = rmj_v3_norm(rmj_v3_sub(camPos, target));

        for (u32 t = 0; t < triCount; t += step) {
            u32 i0 = m_mesh->indices[t * 3 + 0];
            u32 i1 = m_mesh->indices[t * 3 + 1];
            u32 i2 = m_mesh->indices[t * 3 + 2];
            if (i0 >= m_mesh->vertex_count || i1 >= m_mesh->vertex_count || i2 >= m_mesh->vertex_count) continue;

            const rmj_vertex& v0 = m_mesh->vertices[i0];
            const rmj_vertex& v1 = m_mesh->vertices[i1];
            const rmj_vertex& v2 = m_mesh->vertices[i2];

            QPointF s0, s1, s2;
            float d0 = 0, d1 = 0, d2 = 0;
            if (!projectPt(v0.pos, s0, &d0) || !projectPt(v1.pos, s1, &d1) || !projectPt(v2.pos, s2, &d2)) {
                continue;
            }
            rmj_vec3 e1 = rmj_v3_sub(v1.pos, v0.pos);
            rmj_vec3 e2 = rmj_v3_sub(v2.pos, v0.pos);
            rmj_vec3 fn = rmj_v3_norm(rmj_v3_cross(e1, e2));

            QColor col;
            if (m_mode == PreviewMode::Normals) {
                col = QColor(
                    RMJ_CLAMP((int)((fn.x * 0.5f + 0.5f) * 235.0f), 20, 245),
                    RMJ_CLAMP((int)((fn.y * 0.5f + 0.5f) * 235.0f), 20, 245),
                    RMJ_CLAMP((int)((fn.z * 0.5f + 0.5f) * 235.0f), 20, 245),
                    236
                );
            } else {
                float ndl = RMJ_MAX(0.0f, rmj_v3_dot(fn, keyDir));
                float rim = std::pow(RMJ_MAX(0.0f, 1.0f - std::fabs(rmj_v3_dot(fn, viewDir))), 2.2f);
                float back = RMJ_MAX(0.0f, rmj_v3_dot(fn, rimDir)) * 0.35f;
                int r = RMJ_CLAMP((int)(46.0f + ndl * 136.0f + back * 40.0f + rim * 36.0f), 28, 240);
                int g = RMJ_CLAMP((int)(54.0f + ndl * 144.0f + back * 60.0f + rim * 58.0f), 32, 245);
                int b = RMJ_CLAMP((int)(68.0f + ndl * 156.0f + back * 95.0f + rim * 92.0f), 40, 255);
                col = QColor(r, g, b, 232);
            }
            tris.push_back({{s0, s1, s2}, (d0 + d1 + d2) / 3.0f, col});
        }

        if (m_mode != PreviewMode::Wireframe) {
            std::sort(tris.begin(), tris.end(), [](const TriDraw& a, const TriDraw& b) {
                return a.depth > b.depth;
            });
            const bool showWireOverlay = (m_mode == PreviewMode::ShadedWire);
            for (const TriDraw& tr : tris) {
                p.setBrush(tr.fill);
                p.setPen(showWireOverlay
                             ? QPen(QColor(96, 165, 250, 145), 0.9)
                             : QPen(QColor(22, 26, 34, m_mode == PreviewMode::Normals ? 55 : 85), 0.65));
                QPolygonF poly;
                poly << tr.pts[0] << tr.pts[1] << tr.pts[2];
                p.drawPolygon(poly);
            }
        } else {
            p.setBrush(Qt::NoBrush);
            p.setPen(QPen(QColor(96, 165, 250, 190), 1.05));
            for (const TriDraw& tr : tris) {
                p.drawLine(tr.pts[0], tr.pts[1]);
                p.drawLine(tr.pts[1], tr.pts[2]);
                p.drawLine(tr.pts[2], tr.pts[0]);
            }
        }

        if (m_showBounds) {
            const rmj_vec3 bmin = m_mesh->bounds.min;
            const rmj_vec3 bmax = m_mesh->bounds.max;
            rmj_vec3 corners[8] = {
                {bmin.x, bmin.y, bmin.z}, {bmax.x, bmin.y, bmin.z}, {bmax.x, bmax.y, bmin.z}, {bmin.x, bmax.y, bmin.z},
                {bmin.x, bmin.y, bmax.z}, {bmax.x, bmin.y, bmax.z}, {bmax.x, bmax.y, bmax.z}, {bmin.x, bmax.y, bmax.z}
            };
            QPointF sc[8];
            bool ok[8]{};
            for (int i = 0; i < 8; ++i) ok[i] = projectPt(corners[i], sc[i]);
            static const int edges[12][2] = {
                {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
            };
            p.setPen(QPen(QColor(251, 191, 36, 180), 1.1, Qt::DashLine));
            for (int k = 0; k < 12; ++k) {
                if (ok[edges[k][0]] && ok[edges[k][1]]) p.drawLine(sc[edges[k][0]], sc[edges[k][1]]);
            }
        }

        QRect tipPill(10, height() - 28, 224, 20);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(12, 14, 18, 195));
        p.drawRoundedRect(tipPill, 4, 4);
        p.setPen(QColor(180, 190, 206));
        QFont tf = font();
        tf.setPointSize(8);
        p.setFont(tf);
        p.drawText(tipPill, Qt::AlignCenter, "Drag to Orbit · Scroll to Zoom");
    }

private:
    const rmj_mesh_asset* m_mesh = nullptr;
    QTimer m_spinTimer;
    float m_yaw = 0.65f;
    float m_pitch = 0.36f;
    float m_camDist = 4.0f;
    PreviewMode m_mode = PreviewMode::Shaded;
    bool m_showGrid = true;
    bool m_showBounds = true;
    bool m_autoSpin = true;
    bool m_dragging = false;
    QPoint m_lastPt{};
};

inline void applyMeshTransformPipeline(
    const rmj_mesh_asset& src,
    const MeshImportOptions& opts,
    rmj_mesh_asset* dst
) {
    if (!dst) return;
    rmj_mesh_asset_free(dst);
    if (!rmj_mesh_asset_clone(dst, &src)) return;

    const QByteArray nm = opts.assetName.trimmed().toUtf8();
    if (!nm.isEmpty()) {
        std::snprintf(dst->name, sizeof(dst->name), "%s", nm.constData());
    }

    const f32 sc = (f32)RMJ_CLAMP(opts.unitScale, 0.0001, 1000.0);
    for (u32 i = 0; i < dst->vertex_count; ++i) {
        rmj_vec3 pos = dst->vertices[i].pos;
        rmj_vec3 nrm = dst->vertices[i].normal;
        if (opts.convertZUpToYUp) {
            pos = rmj_v3(pos.x, pos.z, -pos.y);
            nrm = rmj_v3(nrm.x, nrm.z, -nrm.y);
        }
        dst->vertices[i].pos = rmj_v3_scale(pos, sc);
        dst->vertices[i].normal = rmj_v3_norm(nrm);
    }
    rmj_mesh_recompute_bounds(dst);

    if (opts.pivotMode > 0 && dst->vertex_count > 0U) {
        rmj_vec3 bmin = dst->bounds.min;
        rmj_vec3 bmax = dst->bounds.max;
        rmj_vec3 ctr = rmj_v3_scale(rmj_v3_add(bmin, bmax), 0.5f);
        f32 extraScale = 1.0f;
        if (opts.pivotMode == 3) {
            rmj_vec3 ext = rmj_v3_sub(bmax, bmin);
            f32 maxE = RMJ_MAX(1e-4f, RMJ_MAX(ext.x, RMJ_MAX(ext.y, ext.z)));
            extraScale = 2.0f / maxE;
        }
        rmj_vec3 shift = (opts.pivotMode == 1)
            ? ctr
            : rmj_v3(ctr.x, bmin.y, ctr.z);
        for (u32 i = 0; i < dst->vertex_count; ++i) {
            dst->vertices[i].pos = rmj_v3_scale(rmj_v3_sub(dst->vertices[i].pos, shift), extraScale);
        }
        rmj_mesh_recompute_bounds(dst);
    }

    if (opts.optimizeCache) {
        rmj_mesh_optimize_vertex_cache(dst);
    }
}

class AssetImportDialog : public QDialog {
public:
    explicit AssetImportDialog(const QString& initialPath = QString(), QWidget* parent = nullptr)
        : QDialog(parent) {
        setWindowTitle("Ramanuj Asset Studio — Blender / glTF 3D Mesh Importer");
        resize(1040, 680);
        setModal(true);
        setAcceptDrops(true);

        std::memset(&m_rawMesh, 0, sizeof(m_rawMesh));
        std::memset(&m_previewMesh, 0, sizeof(m_previewMesh));
        std::memset(&m_displayMesh, 0, sizeof(m_displayMesh));

        auto* rootV = new QVBoxLayout(this);
        rootV->setContentsMargins(12, 12, 12, 12);
        rootV->setSpacing(10);

        /* Top File Picker Bar */
        auto* topCard = new QFrame(this);
        topCard->setObjectName("ueSection");
        auto* topH = new QHBoxLayout(topCard);
        topH->setContentsMargins(10, 8, 10, 8);
        topH->setSpacing(8);
        topH->addWidget(new QLabel("3D Source File:", topCard));
        m_pathEdit = new QLineEdit(topCard);
        m_pathEdit->setPlaceholderText("Drop a .obj / .glb / .gltf anywhere here or click Browse...");
        m_pathEdit->setReadOnly(true);
        topH->addWidget(m_pathEdit, 1);

        m_formatBadge = new QLabel("NO FILE", topCard);
        m_formatBadge->setStyleSheet(
            "background-color: #1f2430; color: #9ca3af; border: 1px solid #32394a; "
            "border-radius: 3px; padding: 3px 8px; font-weight: 700; font-size: 10px;"
        );
        topH->addWidget(m_formatBadge);

        auto* browseBtn = new QPushButton("Browse...", topCard);
        browseBtn->setIcon(makeStudioIcon(StudioIcon::Content));
        connect(browseBtn, &QPushButton::clicked, this, [this]() {
            QString path = QFileDialog::getOpenFileName(
                this, "Select 3D Mesh (.obj / .glb / .gltf)", QString(),
                "3D Meshes (*.obj *.glb *.gltf);;All Files (*)");
            if (!path.isEmpty()) loadSourceFile(path);
        });
        topH->addWidget(browseBtn);
        rootV->addWidget(topCard);

        auto* mainH = new QHBoxLayout();
        mainH->setSpacing(10);

        /* Left Pane: Live Preview + Shading + LOD Tier Inspector */
        auto* leftFrame = new QFrame(this);
        leftFrame->setObjectName("ueSection");
        auto* leftV = new QVBoxLayout(leftFrame);
        leftV->setContentsMargins(8, 8, 8, 8);
        leftV->setSpacing(6);

        auto* prevBar = new QHBoxLayout();
        prevBar->setSpacing(4);
        auto* prevTitle = new QLabel("LOOK-DEV PREVIEW", leftFrame);
        prevTitle->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px; letter-spacing: 0.4px;");
        prevBar->addWidget(prevTitle);
        prevBar->addStretch(1);

        m_shadedBtn = new QPushButton("Shaded", leftFrame);
        m_shadedWireBtn = new QPushButton("Wire+Shd", leftFrame);
        m_wireBtn = new QPushButton("Wire", leftFrame);
        m_normalsBtn = new QPushButton("Normals", leftFrame);
        for (auto* b : {m_shadedBtn, m_shadedWireBtn, m_wireBtn, m_normalsBtn}) b->setCheckable(true);
        m_shadedBtn->setChecked(true);
        auto setMode = [this](MeshPreviewCanvas::PreviewMode m) {
            m_shadedBtn->setChecked(m == MeshPreviewCanvas::PreviewMode::Shaded);
            m_shadedWireBtn->setChecked(m == MeshPreviewCanvas::PreviewMode::ShadedWire);
            m_wireBtn->setChecked(m == MeshPreviewCanvas::PreviewMode::Wireframe);
            m_normalsBtn->setChecked(m == MeshPreviewCanvas::PreviewMode::Normals);
            m_canvas->setPreviewMode(m);
        };
        connect(m_shadedBtn, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::Shaded); });
        connect(m_shadedWireBtn, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::ShadedWire); });
        connect(m_wireBtn, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::Wireframe); });
        connect(m_normalsBtn, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::Normals); });
        prevBar->addWidget(m_shadedBtn);
        prevBar->addWidget(m_shadedWireBtn);
        prevBar->addWidget(m_wireBtn);
        prevBar->addWidget(m_normalsBtn);

        auto* spinBtn = new QPushButton("Spin", leftFrame);
        spinBtn->setCheckable(true);
        spinBtn->setChecked(true);
        spinBtn->setIcon(makeStudioIcon(StudioIcon::Rotate));
        connect(spinBtn, &QPushButton::toggled, this, [this](bool on) { m_canvas->setAutoSpin(on); });
        prevBar->addWidget(spinBtn);

        auto* resetOrbBtn = new QPushButton("Reset", leftFrame);
        resetOrbBtn->setIcon(makeStudioIcon(StudioIcon::CamReset));
        connect(resetOrbBtn, &QPushButton::clicked, this, [this]() { m_canvas->resetOrbit(); });
        prevBar->addWidget(resetOrbBtn);
        leftV->addLayout(prevBar);

        /* LOD Preview & Overlay Bar */
        auto* lodBar = new QHBoxLayout();
        lodBar->setSpacing(4);
        auto* lodLbl = new QLabel("Inspect LOD:", leftFrame);
        lodLbl->setStyleSheet("color: #9ca3af; font-size: 10px; font-weight: 700;");
        lodBar->addWidget(lodLbl);
        m_lod0Btn = new QPushButton("LOD0 (100%)", leftFrame);
        m_lod1Btn = new QPushButton("LOD1 (50%)", leftFrame);
        m_lod2Btn = new QPushButton("LOD2 (25%)", leftFrame);
        for (auto* b : {m_lod0Btn, m_lod1Btn, m_lod2Btn}) b->setCheckable(true);
        m_lod0Btn->setChecked(true);
        auto setLodView = [this](int tier) {
            m_inspectLodTier = tier;
            m_lod0Btn->setChecked(tier == 0);
            m_lod1Btn->setChecked(tier == 1);
            m_lod2Btn->setChecked(tier == 2);
            updateDisplayMeshLod();
        };
        connect(m_lod0Btn, &QPushButton::clicked, this, [setLodView]() { setLodView(0); });
        connect(m_lod1Btn, &QPushButton::clicked, this, [setLodView]() { setLodView(1); });
        connect(m_lod2Btn, &QPushButton::clicked, this, [setLodView]() { setLodView(2); });
        lodBar->addWidget(m_lod0Btn);
        lodBar->addWidget(m_lod1Btn);
        lodBar->addWidget(m_lod2Btn);
        lodBar->addStretch(1);

        auto* bndBtn = new QPushButton("Bounds", leftFrame);
        bndBtn->setCheckable(true);
        bndBtn->setChecked(true);
        bndBtn->setIcon(makeStudioIcon(StudioIcon::Bounds));
        connect(bndBtn, &QPushButton::toggled, this, [this](bool on) { m_canvas->setShowBounds(on); });
        lodBar->addWidget(bndBtn);
        leftV->addLayout(lodBar);

        m_canvas = new MeshPreviewCanvas(leftFrame);
        leftV->addWidget(m_canvas, 1);

        m_statsLabel = new QLabel("Load a mesh to inspect vertices, triangles, UVs, and world bounds.", leftFrame);
        m_statsLabel->setWordWrap(true);
        m_statsLabel->setStyleSheet("color: #cbd5e1; background: #101319; border: 1px solid #262b38; border-radius: 4px; padding: 6px 8px; font-family: Monospace; font-size: 10px;");
        leftV->addWidget(m_statsLabel);
        mainH->addWidget(leftFrame, 1);

        /* Right Pane: Presets + Pipeline Inspector */
        auto* rightCol = new QVBoxLayout();
        rightCol->setSpacing(7);

        /* Import Profile Presets Bar */
        auto* presetCard = new QFrame(this);
        presetCard->setObjectName("ueSection");
        auto* pv = new QHBoxLayout(presetCard);
        pv->setContentsMargins(8, 6, 8, 6);
        pv->setSpacing(4);
        auto* pLbl = new QLabel("Preset:", presetCard);
        pLbl->setStyleSheet("color: #93c5fd; font-weight: 700; font-size: 10px;");
        pv->addWidget(pLbl);
        auto* pGame = new QPushButton("glTF Game", presetCard);
        auto* pBlender = new QPushButton("Blender Z-Up", presetCard);
        auto* pCad = new QPushButton("CAD mm→m", presetCard);
        connect(pGame, &QPushButton::clicked, this, [this]() {
            m_axisCombo->setCurrentIndex(0);
            m_unitCombo->setCurrentIndex(0);
            m_pivotCombo->setCurrentIndex(2);
            m_optCacheCheck->setChecked(true);
            m_lodChainCombo->setCurrentIndex(1);
            m_colliderCombo->setCurrentIndex(0);
        });
        connect(pBlender, &QPushButton::clicked, this, [this]() {
            m_axisCombo->setCurrentIndex(1);
            m_unitCombo->setCurrentIndex(0);
            m_pivotCombo->setCurrentIndex(2);
            m_optCacheCheck->setChecked(true);
            m_lodChainCombo->setCurrentIndex(2);
            m_colliderCombo->setCurrentIndex(0);
        });
        connect(pCad, &QPushButton::clicked, this, [this]() {
            m_axisCombo->setCurrentIndex(1);
            m_unitCombo->setCurrentIndex(2);
            m_pivotCombo->setCurrentIndex(3);
            m_optCacheCheck->setChecked(true);
            m_lodChainCombo->setCurrentIndex(1);
            m_colliderCombo->setCurrentIndex(0);
        });
        pv->addWidget(pGame, 1);
        pv->addWidget(pBlender, 1);
        pv->addWidget(pCad, 1);
        rightCol->addWidget(presetCard);

        auto makeGroup = [this](const QString& title, QFormLayout** outForm) {
            auto* f = new QFrame(this);
            f->setObjectName("ueSection");
            auto* v = new QVBoxLayout(f);
            v->setContentsMargins(0, 0, 0, 0);
            v->setSpacing(0);
            auto* hdr = new QLabel("  " + title, f);
            hdr->setStyleSheet("background: #20242d; color: #e4e6eb; border-bottom: 1px solid #14161a; padding: 5px 8px; font-weight: 700; font-size: 11px;");
            v->addWidget(hdr);
            auto* body = new QWidget(f);
            auto* fl = new QFormLayout(body);
            fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            fl->setContentsMargins(10, 7, 10, 7);
            fl->setSpacing(6);
            v->addWidget(body);
            if (outForm) *outForm = fl;
            return f;
        };

        QFormLayout* idF = nullptr;
        rightCol->addWidget(makeGroup("Asset Identity", &idF));
        m_nameEdit = new QLineEdit(this);
        m_nameEdit->setPlaceholderText("ImportedMesh");
        idF->addRow("Asset Name:", m_nameEdit);

        QFormLayout* trF = nullptr;
        rightCol->addWidget(makeGroup("Transform + Coordinate Space", &trF));
        m_axisCombo = new QComboBox(this);
        m_axisCombo->addItem("Y-Up (Ramanuj / glTF Standard)", false);
        m_axisCombo->addItem("Z-Up -> Y-Up (-90° X, Blender Export)", true);
        trF->addRow("Up Axis:", m_axisCombo);

        auto* unitRow = new QHBoxLayout();
        m_unitCombo = new QComboBox(this);
        m_unitCombo->addItem("Meters (1.0x)", 1.0);
        m_unitCombo->addItem("Centimeters (0.01x)", 0.01);
        m_unitCombo->addItem("Millimeters (0.001x)", 0.001);
        m_unitCombo->addItem("Inches (0.0254x)", 0.0254);
        m_customScaleSpin = new ScrubDoubleSpinBox(this);
        m_customScaleSpin->setRange(0.0001, 1000.0);
        m_customScaleSpin->setDecimals(4);
        m_customScaleSpin->setSingleStep(0.1);
        m_customScaleSpin->setValue(1.0);
        m_customScaleSpin->setMinimumWidth(82);
        unitRow->addWidget(m_unitCombo, 1);
        unitRow->addWidget(m_customScaleSpin);
        trF->addRow("Unit Scale:", unitRow);

        m_pivotCombo = new QComboBox(this);
        m_pivotCombo->addItem("Keep Source Origin", 0);
        m_pivotCombo->addItem("Center Bounds at (0,0,0)", 1);
        m_pivotCombo->addItem("Bottom-Center on Floor (Y=0)", 2);
        m_pivotCombo->addItem("Auto-Fit 2.0m + Floor (Y=0)", 3);
        m_pivotCombo->setCurrentIndex(2);
        trF->addRow("Pivot:", m_pivotCombo);

        QFormLayout* geoF = nullptr;
        rightCol->addWidget(makeGroup("Geometry + Multi-LOD Pipeline", &geoF));
        m_optCacheCheck = new QCheckBox("Optimize Vertex Cache (FIFO)", this);
        m_optCacheCheck->setChecked(true);
        geoF->addRow("Cache:", m_optCacheCheck);

        m_lodChainCombo = new QComboBox(this);
        m_lodChainCombo->addItem("LOD0 Only (Full Resolution)", 0);
        m_lodChainCombo->addItem("LOD0 + LOD1 (50% Decimated)", 1);
        m_lodChainCombo->addItem("Full Chain: LOD0 + 50% LOD1 + 25% LOD2", 2);
        m_lodChainCombo->setCurrentIndex(1);
        geoF->addRow("LOD Chain:", m_lodChainCombo);

        m_matPresetCombo = new QComboBox(this);
        m_matPresetCombo->addItem("Default Level Slot 0", 0);
        m_matPresetCombo->addItem("M_ObsidianSlate (Architectural)", 1);
        m_matPresetCombo->addItem("M_BrushedSteel (Metallic)", 2);
        m_matPresetCombo->addItem("M_ChromeMirror (Reflective)", 3);
        m_matPresetCombo->addItem("M_MatteCrimson (Accent Clay)", 4);
        m_matPresetCombo->addItem("M_AnodizedTeal (Studio PBR)", 5);
        m_matPresetCombo->addItem("M_BurnishedGold (Warm Metal)", 6);
        geoF->addRow("Material:", m_matPresetCombo);

        QFormLayout* spF = nullptr;
        rightCol->addWidget(makeGroup("Scene Placement + Collider", &spF));
        m_spawnCheck = new QCheckBox("Spawn Actor into Scene", this);
        m_spawnCheck->setChecked(true);
        m_spawnLocCombo = new QComboBox(this);
        m_spawnLocCombo->addItem("In Front of Camera", false);
        m_spawnLocCombo->addItem("World Origin (0, 0, 0)", true);
        m_mobilityCombo = new QComboBox(this);
        m_mobilityCombo->addItem("Static Mesh (Level Geometry)", true);
        m_mobilityCombo->addItem("Dynamic Physics Prop (5.0kg)", false);
        m_colliderCombo = new QComboBox(this);
        m_colliderCombo->addItem("Box Bounds Collider (Physics)", true);
        m_colliderCombo->addItem("Visual Mesh Only (No Collider)", false);
        spF->addRow("Spawn:", m_spawnCheck);
        spF->addRow("Location:", m_spawnLocCombo);
        spF->addRow("Mobility:", m_mobilityCombo);
        spF->addRow("Collider:", m_colliderCombo);

        rightCol->addStretch(1);

        auto* btnRow = new QHBoxLayout();
        auto* cancelBtn = new QPushButton("Cancel", this);
        connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
        m_importBtn = new QPushButton("Import Asset", this);
        m_importBtn->setIcon(makeStudioIcon(StudioIcon::Import, Qt::white));
        m_importBtn->setObjectName("accentBtn");
        m_importBtn->setEnabled(false);
        m_importBtn->setMinimumHeight(32);
        connect(m_importBtn, &QPushButton::clicked, this, &QDialog::accept);
        btnRow->addWidget(cancelBtn);
        btnRow->addWidget(m_importBtn, 1);
        rightCol->addLayout(btnRow);

        auto* rightHolder = new QWidget(this);
        rightHolder->setLayout(rightCol);
        rightHolder->setFixedWidth(420);
        mainH->addWidget(rightHolder);
        rootV->addLayout(mainH, 1);

        connect(m_unitCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
            m_customScaleSpin->setValue(m_unitCombo->itemData(idx).toDouble());
        });
        connect(m_axisCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { rebuildPreview(); });
        connect(m_customScaleSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { rebuildPreview(); });
        connect(m_pivotCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { rebuildPreview(); });
        connect(m_optCacheCheck, &QCheckBox::toggled, this, [this](bool) { rebuildPreview(); });

        if (!initialPath.isEmpty()) {
            loadSourceFile(initialPath);
        }
    }

    ~AssetImportDialog() override {
        rmj_mesh_asset_free(&m_rawMesh);
        rmj_mesh_asset_free(&m_previewMesh);
        rmj_mesh_asset_free(&m_displayMesh);
    }

    bool hasValidMesh() const { return m_hasRaw && m_previewMesh.vertex_count > 0U; }

    MeshImportOptions options() const {
        MeshImportOptions o;
        o.filePath = m_pathEdit->text();
        o.assetName = m_nameEdit->text().trimmed();
        o.convertZUpToYUp = m_axisCombo->currentData().toBool();
        o.unitScale = m_customScaleSpin->value();
        o.pivotMode = m_pivotCombo->currentData().toInt();
        o.optimizeCache = m_optCacheCheck->isChecked();
        o.lodChainMode = m_lodChainCombo->currentData().toInt();
        o.materialPresetIdx = m_matPresetCombo->currentData().toInt();
        o.spawnInScene = m_spawnCheck->isChecked();
        o.spawnAtOrigin = m_spawnLocCombo->currentData().toBool();
        o.staticMobility = m_mobilityCombo->currentData().toBool();
        o.generateCollider = m_colliderCombo->currentData().toBool();
        return o;
    }

    const rmj_mesh_asset& rawMesh() const { return m_rawMesh; }

    bool loadSourceFile(const QString& path) {
        rmj_mesh_asset loaded{};
        if (!rmj_mesh_load_file(path.toUtf8().constData(), &loaded)) {
            m_hasRaw = false;
            m_importBtn->setEnabled(false);
            m_formatBadge->setText("LOAD ERROR");
            m_statsLabel->setText("Failed to parse mesh file. Supported formats: Wavefront .obj, Binary .glb, glTF 2.0 .gltf.");
            return false;
        }
        rmj_mesh_asset_free(&m_rawMesh);
        m_rawMesh = loaded;
        m_hasRaw = true;

        QFileInfo fi(path);
        m_pathEdit->setText(path);
        m_nameEdit->setText(fi.completeBaseName());

        QString ext = fi.suffix().toUpper();
        m_formatBadge->setText(ext.isEmpty() ? "MESH" : ext);
        m_formatBadge->setStyleSheet(
            "background-color: #163024; color: #6ee7b7; border: 1px solid #2b6e4e; "
            "border-radius: 3px; padding: 3px 8px; font-weight: 800; font-size: 10px;"
        );
        m_importBtn->setEnabled(true);
        rebuildPreview();
        m_canvas->resetOrbit();
        return true;
    }

protected:
    void dragEnterEvent(QDragEnterEvent* e) override {
        if (e->mimeData() && e->mimeData()->hasUrls()) {
            e->acceptProposedAction();
        }
    }

    void dropEvent(QDropEvent* e) override {
        if (!e->mimeData() || !e->mimeData()->hasUrls()) return;
        for (const QUrl& u : e->mimeData()->urls()) {
            QString lp = u.toLocalFile();
            if (!lp.isEmpty() && loadSourceFile(lp)) {
                e->acceptProposedAction();
                return;
            }
        }
    }

private:
    void rebuildPreview() {
        if (!m_hasRaw) return;
        MeshImportOptions opts = options();
        opts.optimizeCache = false;
        applyMeshTransformPipeline(m_rawMesh, opts, &m_previewMesh);
        updateDisplayMeshLod();
    }

    void updateDisplayMeshLod() {
        if (!m_hasRaw || m_previewMesh.vertex_count == 0U) return;
        rmj_mesh_asset_free(&m_displayMesh);
        if (m_inspectLodTier == 1) {
            if (!rmj_mesh_generate_lod(&m_previewMesh, 0.50f, &m_displayMesh)) {
                rmj_mesh_asset_clone(&m_displayMesh, &m_previewMesh);
            }
        } else if (m_inspectLodTier == 2) {
            if (!rmj_mesh_generate_lod(&m_previewMesh, 0.25f, &m_displayMesh)) {
                rmj_mesh_asset_clone(&m_displayMesh, &m_previewMesh);
            }
        } else {
            rmj_mesh_asset_clone(&m_displayMesh, &m_previewMesh);
        }
        m_canvas->setPreviewMesh(&m_displayMesh);

        rmj_vec3 ext = rmj_v3_sub(m_displayMesh.bounds.max, m_displayMesh.bounds.min);
        bool hasUv = false;
        for (u32 i = 0; i < RMJ_MIN(m_displayMesh.vertex_count, 32U); ++i) {
            if (std::fabs(m_displayMesh.vertices[i].uv.x) > 1e-4f ||
                std::fabs(m_displayMesh.vertices[i].uv.y) > 1e-4f) {
                hasUv = true;
                break;
            }
        }
        u32 baseTris = m_previewMesh.index_count / 3U;
        u32 curTris = m_displayMesh.index_count / 3U;
        m_statsLabel->setText(
            QString("LOD%1 · Verts: %2 · Tris: %3/%4 · UVs: %5 · Cache: %6\nSize: %7m x %8m x %9m  (MinY: %10m  MaxY: %11m)")
                .arg(m_inspectLodTier)
                .arg(m_displayMesh.vertex_count)
                .arg(curTris).arg(baseTris)
                .arg(hasUv ? "Present" : "Planar/Auto")
                .arg(m_optCacheCheck->isChecked() ? "FIFO" : "Off")
                .arg(ext.x, 0, 'f', 2).arg(ext.y, 0, 'f', 2).arg(ext.z, 0, 'f', 2)
                .arg(m_displayMesh.bounds.min.y, 0, 'f', 2)
                .arg(m_displayMesh.bounds.max.y, 0, 'f', 2)
        );
    }

    rmj_mesh_asset m_rawMesh{};
    rmj_mesh_asset m_previewMesh{};
    rmj_mesh_asset m_displayMesh{};
    bool m_hasRaw = false;
    int m_inspectLodTier = 0;

    QLineEdit* m_pathEdit = nullptr;
    QLabel* m_formatBadge = nullptr;
    QLineEdit* m_nameEdit = nullptr;
    QComboBox* m_axisCombo = nullptr;
    QComboBox* m_unitCombo = nullptr;
    QDoubleSpinBox* m_customScaleSpin = nullptr;
    QComboBox* m_pivotCombo = nullptr;
    QCheckBox* m_optCacheCheck = nullptr;
    QComboBox* m_lodChainCombo = nullptr;
    QComboBox* m_matPresetCombo = nullptr;
    QCheckBox* m_spawnCheck = nullptr;
    QComboBox* m_spawnLocCombo = nullptr;
    QComboBox* m_mobilityCombo = nullptr;
    QComboBox* m_colliderCombo = nullptr;
    QPushButton* m_shadedBtn = nullptr;
    QPushButton* m_shadedWireBtn = nullptr;
    QPushButton* m_wireBtn = nullptr;
    QPushButton* m_normalsBtn = nullptr;
    QPushButton* m_lod0Btn = nullptr;
    QPushButton* m_lod1Btn = nullptr;
    QPushButton* m_lod2Btn = nullptr;
    QPushButton* m_importBtn = nullptr;
    MeshPreviewCanvas* m_canvas = nullptr;
    QLabel* m_statsLabel = nullptr;
};

} // namespace rmj_ui
