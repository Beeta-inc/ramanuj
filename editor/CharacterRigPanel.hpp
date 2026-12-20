#pragma once

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidget>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

#include "StudioIcons.hpp"
#include "ramanuj/npc/npc.h"
#include "ramanuj/render/mesh.h"

namespace rmj_ui {

/**
 * Real-time CPU-skinned 7-bone 3D character rig preview canvas supporting
 * live animation playback (Bind / Walk / Run / Combat) and skeleton wireframe overlay.
 */
class CharacterRigPreviewCanvas : public QWidget {
public:
    explicit CharacterRigPreviewCanvas(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(250, 150);
        setMouseTracking(true);
        std::memset(&m_mesh, 0, sizeof(m_mesh));
        connect(&m_animTimer, &QTimer::timeout, this, [this]() {
            if (!isVisible()) return;
            bool needPaint = false;
            if (m_animMode > 0) {
                m_phase += (m_animMode == 2 ? 0.14f : 0.08f);
                needPaint = true;
            }
            if (m_autoSpin && !m_dragging) {
                m_yaw += 0.014f;
                needPaint = true;
            }
            if (needPaint) update();
        });
        m_animTimer.start(30);
    }

    ~CharacterRigPreviewCanvas() override {
        rmj_mesh_asset_free(&m_mesh);
    }

    void setCharacterRigMesh(const rmj_mesh_asset& src) {
        rmj_mesh_asset_free(&m_mesh);
        rmj_mesh_asset_clone(&m_mesh, &src);
        update();
    }

    void setAnimMode(int mode) { m_animMode = mode; update(); }
    void setShowSkeleton(bool show) { m_showSkeleton = show; update(); }
    void setAutoSpin(bool spin) { m_autoSpin = spin; }

protected:
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton || e->button() == Qt::RightButton) {
            m_dragging = true;
            m_lastPt = e->pos();
            setCursor(Qt::ClosedHandCursor);
        }
        QWidget::mousePressEvent(e);
    }

    void mouseReleaseEvent(QMouseEvent* e) override {
        if (m_dragging) { m_dragging = false; unsetCursor(); }
        QWidget::mouseReleaseEvent(e);
    }

    void mouseMoveEvent(QMouseEvent* e) override {
        if (m_dragging) {
            QPoint d = e->pos() - m_lastPt;
            m_lastPt = e->pos();
            m_yaw -= (float)d.x() * 0.012f;
            m_pitch = RMJ_CLAMP(m_pitch + (float)d.y() * 0.010f, -1.2f, 1.2f);
            update();
        }
        QWidget::mouseMoveEvent(e);
    }

    void wheelEvent(QWheelEvent* e) override {
        m_dist = RMJ_CLAMP(m_dist * (e->angleDelta().y() > 0 ? 0.9f : 1.1f), 1.4f, 8.0f);
        update();
        e->accept();
    }

    void paintEvent(QPaintEvent* e) override {
        Q_UNUSED(e);
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        QRadialGradient bg(width() * 0.5, height() * 0.42, std::max(width(), height()) * 0.72);
        bg.setColorAt(0.0, QColor(34, 42, 56));
        bg.setColorAt(1.0, QColor(12, 14, 19));
        p.fillRect(rect(), bg);

        rmj_vec3 target = rmj_v3(0.0f, 0.12f, 0.0f);
        rmj_vec3 camPos = rmj_v3(
            target.x + m_dist * std::cos(m_pitch) * std::sin(m_yaw),
            target.y + m_dist * std::sin(m_pitch),
            target.z + m_dist * std::cos(m_pitch) * std::cos(m_yaw)
        );
        rmj_mat4 view = rmj_mat4_look_at(camPos, target, rmj_v3(0, 1, 0));
        float aspect = (float)std::max(1, width()) / (float)std::max(1, height());
        rmj_mat4 proj = rmj_mat4_perspective(40.0f * (RMJ_PI / 180.0f), aspect, 0.05f, 100.0f);
        rmj_mat4 vp = rmj_mat4_mul(proj, view);

        auto projectPt = [this, &vp](rmj_vec3 wp, QPointF& out, float* outD = nullptr) -> bool {
            rmj_vec4 c = rmj_mat4_mul_v4(vp, rmj_v4(wp.x, wp.y, wp.z, 1.0f));
            if (c.w <= 0.05f) return false;
            out.setX((double)((c.x / c.w) * 0.5f + 0.5f) * width());
            out.setY((double)(0.5f - (c.y / c.w) * 0.5f) * height());
            if (outD) *outD = c.w;
            return true;
        };

        /* Ground Disc Grid */
        for (int i = -4; i <= 4; ++i) {
            QPointF a, b;
            p.setPen(QPen(i == 0 ? QColor(59, 130, 246, 130) : QColor(75, 85, 99, 65), 1.0));
            if (projectPt(rmj_v3(i * 0.35f, -0.85f, -1.4f), a) && projectPt(rmj_v3(i * 0.35f, -0.85f, 1.4f), b)) p.drawLine(a, b);
            p.setPen(QPen(i == 0 ? QColor(239, 68, 68, 130) : QColor(75, 85, 99, 65), 1.0));
            if (projectPt(rmj_v3(-1.4f, -0.85f, i * 0.35f), a) && projectPt(rmj_v3(1.4f, -0.85f, i * 0.35f), b)) p.drawLine(a, b);
        }

        if (m_mesh.vertex_count == 0U || m_mesh.index_count < 3U) return;

        /* Compute Live 7-Bone Pose Skinning Matrices (matches rmj_npc_collect_skinned_instances) */
        static const rmj_vec3 kBind[7] = {
            {0.00f, 0.00f, 0.0f}, {0.00f, 0.38f, 0.0f}, {0.00f, 0.80f, 0.0f},
            {-0.36f, 0.35f, 0.0f}, {0.36f, 0.35f, 0.0f},
            {-0.16f, -0.45f, 0.0f}, {0.16f, -0.45f, 0.0f}
        };
        rmj_vec3 bPos[7];
        rmj_quat bRot[7];
        float swing = (m_animMode == 0) ? 0.0f : std::sin(m_phase) * (m_animMode == 2 ? 0.58f : 0.35f);
        float bob   = (m_animMode == 0) ? 0.0f : std::fabs(std::cos(m_phase)) * 0.045f;
        for (int b = 0; b < 7; ++b) {
            bPos[b] = rmj_v3_add(kBind[b], rmj_v3(0, bob, 0));
            bRot[b] = rmj_quat_identity();
        }
        if (m_animMode == 3) { /* Combat Alert Stance */
            bRot[1] = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), 0.28f);
            bRot[2] = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), -0.18f);
            bRot[3] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), -0.75f);
            bRot[4] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), -0.95f);
        } else if (m_animMode > 0) {
            bRot[1] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), m_animMode == 2 ? 0.14f : 0.04f);
            bRot[3] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0),  swing);
            bRot[4] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), -swing);
            bRot[5] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), -swing * 0.9f);
            bRot[6] = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0),  swing * 0.9f);
        }
        rmj_mat4 skinM[7];
        for (int b = 0; b < 7; ++b) {
            rmj_mat4 invB = rmj_mat4_translate(rmj_v3_scale(kBind[b], -1.0f));
            rmj_mat4 pose = rmj_mat4_mul(rmj_mat4_translate(bPos[b]), rmj_mat4_from_quat(bRot[b]));
            skinM[b] = rmj_mat4_mul(pose, invB);
        }

        std::vector<rmj_vec3> posedPos(m_mesh.vertex_count);
        for (u32 i = 0; i < m_mesh.vertex_count; ++i) {
            const rmj_vertex& v = m_mesh.vertices[i];
            int j0 = RMJ_CLAMP((int)v.joints[0], 0, 6);
            int j1 = RMJ_CLAMP((int)v.joints[1], 0, 6);
            f32 w0 = v.weights.x, w1 = v.weights.y;
            if (w0 + w1 < 1e-4f) { w0 = 1.0f; w1 = 0.0f; }
            rmj_vec4 p4 = rmj_v4(v.pos.x, v.pos.y, v.pos.z, 1.0f);
            rmj_vec4 s0 = rmj_mat4_mul_v4(skinM[j0], p4);
            rmj_vec4 s1 = rmj_mat4_mul_v4(skinM[j1], p4);
            posedPos[i] = rmj_v3(s0.x * w0 + s1.x * w1, s0.y * w0 + s1.y * w1, s0.z * w0 + s1.z * w1);
        }

        struct Tri { QPointF pts[3]; float depth; QColor col; };
        u32 tcnt = m_mesh.index_count / 3U;
        std::vector<Tri> tris;
        tris.reserve(tcnt);
        rmj_vec3 keyDir = rmj_v3_norm(rmj_v3(0.55f, 0.78f, 0.50f));
        for (u32 t = 0; t < tcnt; ++t) {
            u32 i0 = m_mesh.indices[t * 3 + 0];
            u32 i1 = m_mesh.indices[t * 3 + 1];
            u32 i2 = m_mesh.indices[t * 3 + 2];
            if (i0 >= m_mesh.vertex_count || i1 >= m_mesh.vertex_count || i2 >= m_mesh.vertex_count) continue;
            QPointF s0, s1, s2; float d0 = 0, d1 = 0, d2 = 0;
            if (!projectPt(posedPos[i0], s0, &d0) || !projectPt(posedPos[i1], s1, &d1) || !projectPt(posedPos[i2], s2, &d2)) continue;
            rmj_vec3 fn = rmj_v3_norm(rmj_v3_cross(rmj_v3_sub(posedPos[i1], posedPos[i0]), rmj_v3_sub(posedPos[i2], posedPos[i0])));
            float ndl = RMJ_CLAMP(rmj_v3_dot(fn, keyDir) * 0.55f + 0.45f, 0.16f, 1.0f);
            rmj_vec4 vc = m_mesh.vertices[i0].color;
            QColor col(
                RMJ_CLAMP((int)(vc.x * ndl * 245.0f), 12, 255),
                RMJ_CLAMP((int)(vc.y * ndl * 245.0f), 12, 255),
                RMJ_CLAMP((int)(vc.z * ndl * 245.0f), 12, 255),
                240
            );
            tris.push_back({{s0, s1, s2}, (d0 + d1 + d2) / 3.0f, col});
        }
        std::sort(tris.begin(), tris.end(), [](const Tri& a, const Tri& b) { return a.depth > b.depth; });
        for (const Tri& tr : tris) {
            p.setBrush(tr.col);
            p.setPen(QPen(QColor(18, 22, 28, 60), 0.5));
            QPolygonF poly; poly << tr.pts[0] << tr.pts[1] << tr.pts[2];
            p.drawPolygon(poly);
        }

        if (m_showSkeleton) {
            static const int links[6][2] = {{0,1},{1,2},{1,3},{1,4},{0,5},{0,6}};
            QPointF jpts[7]; bool jok[7]{};
            for (int b = 0; b < 7; ++b) jok[b] = projectPt(bPos[b], jpts[b]);
            p.setPen(QPen(QColor(244, 114, 182, 220), 2.0));
            for (int l = 0; l < 6; ++l) {
                if (jok[links[l][0]] && jok[links[l][1]]) p.drawLine(jpts[links[l][0]], jpts[links[l][1]]);
            }
            p.setBrush(QColor(253, 224, 71));
            for (int b = 0; b < 7; ++b) {
                if (jok[b]) p.drawEllipse(jpts[b], 3.5, 3.5);
            }
        }
    }

private:
    rmj_mesh_asset m_mesh{};
    QTimer m_animTimer;
    float m_yaw = 0.35f;
    float m_pitch = 0.14f;
    float m_dist = 3.1f;
    float m_phase = 0.0f;
    int m_animMode = 1; /* 0=Bind, 1=Walk, 2=Run, 3=Combat */
    bool m_showSkeleton = true;
    bool m_autoSpin = false;
    bool m_dragging = false;
    QPoint m_lastPt{};
};

struct CharacterRigSpawnRequest {
    rmj_metahuman_dna dna{};
    rmj_mesh_asset compiledMesh{};
    bool spawnAsAiNpc = false;
    rmj_npc_faction faction = RMJ_FACTION_GUARD;
};

/**
 * Procedural 7-bone Humanoid Character Rig & Material Composer.
 * Generates real 7-bone GPU-skinned rmj_mesh_asset meshes and binds them to static Actors or live AI NPCs.
 */
class CharacterRigPanel : public QWidget {
public:
    using SpawnCallback = std::function<void(const CharacterRigSpawnRequest&)>;

    explicit CharacterRigPanel(QWidget* parent = nullptr) : QWidget(parent) {
        m_dna = rmj_metahuman_default_dna();

        auto* mainH = new QHBoxLayout(this);
        mainH->setContentsMargins(6, 6, 6, 6);
        mainH->setSpacing(10);

        /* Left: Live Rigged 3D Preview */
        auto* leftCard = new QFrame(this);
        leftCard->setObjectName("ueSection");
        auto* lv = new QVBoxLayout(leftCard);
        lv->setContentsMargins(6, 6, 6, 6);
        lv->setSpacing(4);

        auto* bar = new QHBoxLayout();
        bar->setSpacing(4);
        auto* hdr = new QLabel("METAHUMAN RIG PREVIEW (7-BONE SKINNED)", leftCard);
        hdr->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        bar->addWidget(hdr);
        bar->addStretch(1);

        auto* animCombo = new QComboBox(leftCard);
        animCombo->addItem("Anim: Walk Cycle", 1);
        animCombo->addItem("Anim: Sprint",     2);
        animCombo->addItem("Anim: Combat",     3);
        animCombo->addItem("Pose: Bind T-Rest",0);
        connect(animCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, animCombo](int idx) {
            m_canvas->setAnimMode(animCombo->itemData(idx).toInt());
        });
        bar->addWidget(animCombo);

        auto* skelBtn = new QPushButton("Skeleton", leftCard);
        skelBtn->setCheckable(true);
        skelBtn->setChecked(true);
        connect(skelBtn, &QPushButton::toggled, this, [this](bool on) { m_canvas->setShowSkeleton(on); });
        bar->addWidget(skelBtn);
        lv->addLayout(bar);

        m_canvas = new CharacterRigPreviewCanvas(leftCard);
        lv->addWidget(m_canvas, 1);

        m_statsLbl = new QLabel("-", leftCard);
        m_statsLbl->setStyleSheet("color: #cbd5e1; background: #101319; border: 1px solid #262b38; border-radius: 3px; padding: 4px 6px; font-family: Monospace; font-size: 10px;");
        lv->addWidget(m_statsLbl);
        mainH->addWidget(leftCard, 1);

        /* Right: Scrollable DNA Morphology, Groom & Rig Controls */
        auto* rightScroll = new QScrollArea(this);
        rightScroll->setWidgetResizable(true);
        rightScroll->setFrameShape(QFrame::NoFrame);
        rightScroll->setMinimumWidth(370);
        rightScroll->setMaximumWidth(510);
        auto* rightCard = new QFrame(rightScroll);
        rightCard->setObjectName("ueSection");
        auto* rv = new QVBoxLayout(rightCard);
        rv->setContentsMargins(12, 10, 12, 10);
        rv->setSpacing(8);

        auto* rHdrRow = new QHBoxLayout();
        auto* rHdr = new QLabel("Character Rig & Surface Composer", rightCard);
        rHdr->setStyleSheet("color: #e2e8f0; font-weight: 800; font-size: 11px;");
        rHdrRow->addWidget(rHdr);
        rHdrRow->addStretch(1);

        auto* pHero  = new QPushButton("Agent", rightCard);
        auto* pHeavy = new QPushButton("Heavy Guard", rightCard);
        auto* pStealth = new QPushButton("Spec-Ops", rightCard);
        for (auto* pb : {pHero, pHeavy, pStealth}) pb->setObjectName("filterPill");
        connect(pHero, &QPushButton::clicked, this, [this]() { applyDnaPreset(0); });
        connect(pHeavy, &QPushButton::clicked, this, [this]() { applyDnaPreset(1); });
        connect(pStealth, &QPushButton::clicked, this, [this]() { applyDnaPreset(2); });
        rHdrRow->addWidget(pHero); rHdrRow->addWidget(pHeavy); rHdrRow->addWidget(pStealth);
        rv->addLayout(rHdrRow);

        auto* fl = new QFormLayout();
        fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        fl->setSpacing(5);

        m_nameEdit = new QLineEdit("MH_Sentinel", rightCard);
        fl->addRow("Identity:", m_nameEdit);

        auto makeDnaSlider = [this, rightCard](int lo, int hi, int val) {
            auto* s = new QSlider(Qt::Horizontal, rightCard);
            s->setRange(lo, hi);
            s->setValue(val);
            connect(s, &QSlider::valueChanged, this, [this](int) { rebuildCharacterRig(); });
            return s;
        };

        auto* morphRow1 = new QHBoxLayout();
        m_heightSl   = makeDnaSlider(80, 125, 100);
        m_shoulderSl = makeDnaSlider(80, 138, 105);
        morphRow1->addWidget(new QLabel("H:", rightCard)); morphRow1->addWidget(m_heightSl, 1);
        morphRow1->addWidget(new QLabel("Shd:", rightCard)); morphRow1->addWidget(m_shoulderSl, 1);
        fl->addRow("Height / Shd:", morphRow1);

        auto* morphRow2 = new QHBoxLayout();
        m_bulkSl = makeDnaSlider(78, 140, 100);
        m_limbSl = makeDnaSlider(78, 135, 100);
        m_headSl = makeDnaSlider(85, 122, 100);
        morphRow2->addWidget(new QLabel("Bulk:", rightCard)); morphRow2->addWidget(m_bulkSl, 1);
        morphRow2->addWidget(new QLabel("Limb:", rightCard)); morphRow2->addWidget(m_limbSl, 1);
        morphRow2->addWidget(new QLabel("Head:", rightCard)); morphRow2->addWidget(m_headSl, 1);
        fl->addRow("Anatomy:", morphRow2);

        m_groomCombo = new QComboBox(rightCard);
        m_groomCombo->addItem("Short Tapered Crop", 0);
        m_groomCombo->addItem("Swept Studio Hair", 1);
        m_groomCombo->addItem("Sculpted Crest", 2);
        m_groomCombo->addItem("Tactical Helmet + Visor", 3);
        m_groomCombo->setCurrentIndex(1);
        connect(m_groomCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { rebuildCharacterRig(); });
        fl->addRow("Groom / Head:", m_groomCombo);

        auto* colRow = new QHBoxLayout();
        colRow->setSpacing(4);
        auto makeColBtn = [this, rightCard](const QString& label, rmj_vec4& target) {
            auto* b = new QPushButton(label, rightCard);
            connect(b, &QPushButton::clicked, this, [this, &target, label]() {
                QColor init((int)(target.x * 255), (int)(target.y * 255), (int)(target.z * 255));
                QColor c = QColorDialog::getColor(init, this, "Pick " + label + " Color");
                if (c.isValid()) {
                    target = rmj_v4((f32)c.redF(), (f32)c.greenF(), (f32)c.blueF(), 1.0f);
                    rebuildCharacterRig();
                }
            });
            return b;
        };
        colRow->addWidget(makeColBtn("Skin", m_dna.skin_color), 1);
        colRow->addWidget(makeColBtn("Jacket", m_dna.jacket_color), 1);
        colRow->addWidget(makeColBtn("Trousers", m_dna.trouser_color), 1);
        colRow->addWidget(makeColBtn("Hair", m_dna.hair_color), 1);
        colRow->addWidget(makeColBtn("Accent", m_dna.accent_color), 1);
        fl->addRow("Palette:", colRow);

        m_factionCombo = new QComboBox(rightCard);
        m_factionCombo->addItem("AI Guard (Allied Patrol)", (int)RMJ_FACTION_GUARD);
        m_factionCombo->addItem("AI Raider (Hostile Combatant)", (int)RMJ_FACTION_RAIDER);
        m_factionCombo->addItem("AI Civilian (Artisan)", (int)RMJ_FACTION_CIVILIAN);
        fl->addRow("NPC Role:", m_factionCombo);

        rv->addLayout(fl);
        rv->addStretch(1);

        auto* spawnRow = new QHBoxLayout();
        spawnRow->setSpacing(6);
        auto* spMeshBtn = new QPushButton("Spawn Skinned Rig", rightCard);
        spMeshBtn->setIcon(makeStudioIcon(StudioIcon::Mesh3D));
        connect(spMeshBtn, &QPushButton::clicked, this, [this]() { emitSpawn(false); });

        auto* spNpcBtn = new QPushButton("Spawn AI Character", rightCard);
        spNpcBtn->setObjectName("accentBtn");
        spNpcBtn->setIcon(makeStudioIcon(StudioIcon::NpcPawn, Qt::white));
        connect(spNpcBtn, &QPushButton::clicked, this, [this]() { emitSpawn(true); });
        spawnRow->addWidget(spMeshBtn);
        spawnRow->addWidget(spNpcBtn, 1);
        rv->addLayout(spawnRow);
        rightScroll->setWidget(rightCard);
        mainH->addWidget(rightScroll);

        rebuildCharacterRig();
    }

    void setSpawnCallback(SpawnCallback cb) { m_onSpawn = std::move(cb); }

private:
    void applyDnaPreset(int p) {
        const QSignalBlocker bName(m_nameEdit);
        const QSignalBlocker bH(m_heightSl);
        const QSignalBlocker bS(m_shoulderSl);
        const QSignalBlocker bB(m_bulkSl);
        const QSignalBlocker bL(m_limbSl);
        const QSignalBlocker bHd(m_headSl);
        const QSignalBlocker bG(m_groomCombo);
        if (p == 0) {
            m_nameEdit->setText("Rig_FieldAgent");
            m_heightSl->setValue(100); m_shoulderSl->setValue(104); m_bulkSl->setValue(96); m_limbSl->setValue(98); m_headSl->setValue(100);
            m_groomCombo->setCurrentIndex(1);
            m_dna.skin_color    = rmj_v4(0.90f, 0.72f, 0.60f, 1.0f);
            m_dna.jacket_color  = rmj_v4(0.20f, 0.34f, 0.54f, 1.0f);
            m_dna.trouser_color = rmj_v4(0.16f, 0.19f, 0.24f, 1.0f);
            m_dna.hair_color    = rmj_v4(0.14f, 0.10f, 0.08f, 1.0f);
            m_dna.accent_color  = rmj_v4(0.25f, 0.72f, 0.96f, 1.0f);
        } else if (p == 1) {
            m_nameEdit->setText("Rig_Vanguard");
            m_heightSl->setValue(112); m_shoulderSl->setValue(128); m_bulkSl->setValue(126); m_limbSl->setValue(120); m_headSl->setValue(98);
            m_groomCombo->setCurrentIndex(3);
            m_dna.skin_color    = rmj_v4(0.84f, 0.66f, 0.54f, 1.0f);
            m_dna.jacket_color  = rmj_v4(0.28f, 0.30f, 0.34f, 1.0f);
            m_dna.trouser_color = rmj_v4(0.20f, 0.22f, 0.25f, 1.0f);
            m_dna.hair_color    = rmj_v4(0.18f, 0.20f, 0.24f, 1.0f);
            m_dna.accent_color  = rmj_v4(0.96f, 0.58f, 0.18f, 1.0f);
        } else {
            m_nameEdit->setText("Rig_SpecOps");
            m_heightSl->setValue(102); m_shoulderSl->setValue(108); m_bulkSl->setValue(98); m_limbSl->setValue(102); m_headSl->setValue(100);
            m_groomCombo->setCurrentIndex(2);
            m_dna.skin_color    = rmj_v4(0.76f, 0.58f, 0.48f, 1.0f);
            m_dna.jacket_color  = rmj_v4(0.14f, 0.16f, 0.20f, 1.0f);
            m_dna.trouser_color = rmj_v4(0.12f, 0.14f, 0.17f, 1.0f);
            m_dna.hair_color    = rmj_v4(0.85f, 0.24f, 0.24f, 1.0f);
            m_dna.accent_color  = rmj_v4(0.20f, 0.90f, 0.62f, 1.0f);
        }
        rebuildCharacterRig();
    }

    void syncDnaFromUi() {
        m_dna.height_scale   = (f32)m_heightSl->value() / 100.0f;
        m_dna.shoulder_width = (f32)m_shoulderSl->value() / 100.0f;
        m_dna.torso_bulk     = (f32)m_bulkSl->value() / 100.0f;
        m_dna.limb_thickness = (f32)m_limbSl->value() / 100.0f;
        m_dna.head_scale     = (f32)m_headSl->value() / 100.0f;
        m_dna.groom_style    = (u32)m_groomCombo->currentData().toUInt();
        QByteArray nm = m_nameEdit->text().trimmed().toUtf8();
        std::snprintf(m_dna.name, sizeof(m_dna.name), "%s", nm.isEmpty() ? "CharacterRig" : nm.constData());
    }

    void rebuildCharacterRig() {
        syncDnaFromUi();
        rmj_mesh_asset mesh{};
        if (rmj_mesh_build_metahuman(&m_dna, &mesh)) {
            m_canvas->setCharacterRigMesh(mesh);
            rmj_vec3 ext = rmj_v3_sub(mesh.bounds.max, mesh.bounds.min);
            m_statsLbl->setText(
                QString("%1  |  Verts: %2  |  Tris: %3  |  Bones: 7  |  Height: %4m")
                    .arg(QString::fromUtf8(mesh.name))
                    .arg(mesh.vertex_count).arg(mesh.index_count / 3U)
                    .arg(ext.y, 0, 'f', 2));
            rmj_mesh_asset_free(&mesh);
        }
    }

    void emitSpawn(bool asNpc) {
        if (!m_onSpawn) return;
        syncDnaFromUi();
        CharacterRigSpawnRequest req{};
        req.dna = m_dna;
        req.spawnAsAiNpc = asNpc;
        req.faction = (rmj_npc_faction)m_factionCombo->currentData().toInt();
        if (rmj_mesh_build_metahuman(&m_dna, &req.compiledMesh)) {
            m_onSpawn(req);
            rmj_mesh_asset_free(&req.compiledMesh);
        }
    }

    rmj_metahuman_dna m_dna{};
    CharacterRigPreviewCanvas* m_canvas = nullptr;
    QLabel* m_statsLbl = nullptr;
    QLineEdit* m_nameEdit = nullptr;
    QSlider* m_heightSl = nullptr;
    QSlider* m_shoulderSl = nullptr;
    QSlider* m_bulkSl = nullptr;
    QSlider* m_limbSl = nullptr;
    QSlider* m_headSl = nullptr;
    QComboBox* m_groomCombo = nullptr;
    QComboBox* m_factionCombo = nullptr;
    SpawnCallback m_onSpawn;
};

} // namespace rmj_ui
