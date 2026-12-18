#pragma once

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QWidget>
#include <functional>

#include "StudioIcons.hpp"
#include "ramanuj/engine.h"

namespace rmj_ui {

/**
 * Unreal Engine Chaos Physics & AI Simulation Studio Panel.
 */
class SimulationPanel : public QWidget {
public:
    explicit SimulationPanel(rmj_engine* engine, QWidget* parent = nullptr)
        : QWidget(parent), m_engine(engine) {
        auto* h = new QHBoxLayout(this);
        h->setContentsMargins(6, 6, 6, 6);
        h->setSpacing(10);

        /* Left: Chaos Physics Solver & Force Impulse Controls */
        auto* physCard = new QFrame(this);
        physCard->setObjectName("ueSection");
        physCard->setFixedWidth(430);
        auto* pv = new QVBoxLayout(physCard);
        pv->setContentsMargins(10, 8, 10, 8);
        pv->setSpacing(6);

        auto* ph = new QLabel("CHAOS PHYSICS & RIGID-BODY SOLVER", physCard);
        ph->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        pv->addWidget(ph);

        auto* fl = new QFormLayout();
        fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        fl->setSpacing(6);

        auto* gRow = new QHBoxLayout();
        m_gravSlider = new QSlider(Qt::Horizontal, physCard);
        m_gravSlider->setRange(-250, 50);
        m_gravSlider->setValue(-98);
        m_gravLabel = new QLabel("-9.80 m/s²", physCard);
        m_gravLabel->setMinimumWidth(68);
        connect(m_gravSlider, &QSlider::valueChanged, this, [this](int val) {
            f32 gy = (f32)val / 10.0f;
            rmj_physics_set_gravity(rmj_engine_get_physics(m_engine), rmj_v3(0.0f, gy, 0.0f));
            m_gravLabel->setText(QString("%1 m/s²").arg(gy, 0, 'f', 2));
        });
        gRow->addWidget(m_gravSlider, 1);
        gRow->addWidget(m_gravLabel);
        fl->addRow("Gravity Y:", gRow);

        auto* gpRow = new QHBoxLayout();
        auto* gEarth = new QPushButton("Earth -9.8", physCard);
        auto* gMoon  = new QPushButton("Moon -1.6", physCard);
        auto* gZero  = new QPushButton("Zero-G 0", physCard);
        for (auto* b : {gEarth, gMoon, gZero}) b->setObjectName("filterPill");
        connect(gEarth, &QPushButton::clicked, this, [this]() { m_gravSlider->setValue(-98); });
        connect(gMoon,  &QPushButton::clicked, this, [this]() { m_gravSlider->setValue(-16); });
        connect(gZero,  &QPushButton::clicked, this, [this]() { m_gravSlider->setValue(0); });
        gpRow->addWidget(gEarth, 1); gpRow->addWidget(gMoon, 1); gpRow->addWidget(gZero, 1);
        fl->addRow("Presets:", gpRow);

        m_debugDrawCheck = new QCheckBox("Render Skeleton Bones, Vision Cones & Nav Debug", physCard);
        m_debugDrawCheck->setChecked(true);
        connect(m_debugDrawCheck, &QCheckBox::toggled, this, [this](bool on) {
            rmj_engine_set_debug_draw(m_engine, on);
            if (m_onRedraw) m_onRedraw();
        });
        fl->addRow("Debug Draw:", m_debugDrawCheck);
        pv->addLayout(fl);

        auto* actRow1 = new QHBoxLayout();
        auto* drpBtn = new QPushButton("Drop Crate", physCard);
        auto* sphBtn = new QPushButton("Launch Chrome Orb", physCard);
        auto* rayBtn = new QPushButton("Camera Raycast", physCard);
        connect(drpBtn, &QPushButton::clicked, this, [this]() { if (m_onDropCrate) m_onDropCrate(); });
        connect(sphBtn, &QPushButton::clicked, this, [this]() { if (m_onLaunchSphere) m_onLaunchSphere(); });
        connect(rayBtn, &QPushButton::clicked, this, [this]() { if (m_onRaycast) m_onRaycast(); });
        actRow1->addWidget(drpBtn, 1); actRow1->addWidget(sphBtn, 1); actRow1->addWidget(rayBtn, 1);
        pv->addLayout(actRow1);

        auto* actRow2 = new QHBoxLayout();
        auto* blastBtn = new QPushButton("Radial Impulse Wave (Camera Focus)", physCard);
        blastBtn->setObjectName("accentBtn");
        blastBtn->setIcon(makeStudioIcon(StudioIcon::Command, Qt::white));
        connect(blastBtn, &QPushButton::clicked, this, [this]() { triggerRadialBlast(); });
        actRow2->addWidget(blastBtn, 1);
        pv->addLayout(actRow2);

        m_physStatsLabel = new QLabel("Bodies: 0", physCard);
        m_physStatsLabel->setWordWrap(true);
        m_physStatsLabel->setStyleSheet("color: #cbd5e1; background: #101319; border: 1px solid #262b38; border-radius: 3px; padding: 5px 7px; font-family: Monospace; font-size: 10px;");
        pv->addWidget(m_physStatsLabel);

        m_rayLabel = new QLabel("Raycast: idle", physCard);
        m_rayLabel->setStyleSheet("color: #6ee7b7; font-size: 10px;");
        pv->addWidget(m_rayLabel);
        pv->addStretch(1);
        h->addWidget(physCard);

        /* Right: Multi-Layer AI & Crowd Simulation Roster */
        auto* npcCard = new QFrame(this);
        npcCard->setObjectName("ueSection");
        auto* nv = new QVBoxLayout(npcCard);
        nv->setContentsMargins(10, 8, 10, 8);
        nv->setSpacing(6);

        auto* nh = new QLabel("AI CROWD, LOD & PERCEPTION ROSTER", npcCard);
        nh->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        nv->addWidget(nh);

        m_npcTable = new QTableWidget(0, 7, npcCard);
        m_npcTable->setHorizontalHeaderLabels({"ID", "Name", "Faction", "LOD", "HP", "Alert", "Goal"});
        m_npcTable->horizontalHeader()->setStretchLastSection(true);
        m_npcTable->setSelectionBehavior(QAbstractItemView::SelectRows);
        m_npcTable->setSelectionMode(QAbstractItemView::SingleSelection);
        m_npcTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
        nv->addWidget(m_npcTable, 1);

        auto* nRow = new QHBoxLayout();
        auto* dmgBtn = new QPushButton("Headshot 2.5x", npcCard);
        auto* ragBtn = new QPushButton("Trigger Ragdoll", npcCard);
        auto* sndBtn = new QPushButton("Emit Sound Stimulus", npcCard);
        connect(dmgBtn, &QPushButton::clicked, this, [this]() { if (m_onDamageNpc) m_onDamageNpc(); });
        connect(ragBtn, &QPushButton::clicked, this, [this]() { if (m_onRagdollNpc) m_onRagdollNpc(); });
        connect(sndBtn, &QPushButton::clicked, this, [this]() { if (m_onSound) m_onSound(); });
        nRow->addWidget(dmgBtn, 1); nRow->addWidget(ragBtn, 1); nRow->addWidget(sndBtn, 1);
        nv->addLayout(nRow);
        h->addWidget(npcCard, 1);
    }

    QTableWidget* npcTable() const { return m_npcTable; }
    QLabel* physStatsLabel() const { return m_physStatsLabel; }
    QLabel* rayLabel() const { return m_rayLabel; }
    QSlider* gravSlider() const { return m_gravSlider; }
    QLabel* gravLabel() const { return m_gravLabel; }
    QCheckBox* debugDrawCheck() const { return m_debugDrawCheck; }

    void setCallbacks(
        std::function<void()> onDropCrate,
        std::function<void()> onLaunchSphere,
        std::function<void()> onRaycast,
        std::function<void()> onDamageNpc,
        std::function<void()> onRagdollNpc,
        std::function<void()> onSound,
        std::function<void()> onRedraw,
        std::function<void(const QString&)> onLog
    ) {
        m_onDropCrate = std::move(onDropCrate);
        m_onLaunchSphere = std::move(onLaunchSphere);
        m_onRaycast = std::move(onRaycast);
        m_onDamageNpc = std::move(onDamageNpc);
        m_onRagdollNpc = std::move(onRagdollNpc);
        m_onSound = std::move(onSound);
        m_onRedraw = std::move(onRedraw);
        m_onLog = std::move(onLog);
    }

private:
    void triggerRadialBlast() {
        if (!m_engine) return;
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
        rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
        rmj_vec3 fwd = rmj_v3_norm(rmj_v3(-std::sin(yaw)*std::cos(pitch), std::sin(pitch), -std::cos(yaw)*std::cos(pitch)));
        rmj_vec3 origin = rmj_v3_add(cam, rmj_v3_scale(fwd, 5.0f));
        origin.y = RMJ_MAX(origin.y, 0.5f);

        u32 hitCount = 0U;
        if (phys) {
            u32 cnt = rmj_physics_body_count(phys);
            for (u32 i = 0; i < cnt; ++i) {
                rmj_rigid_body* rb = rmj_physics_body_at(phys, i);
                if (!rb || (rb->flags & RMJ_BODY_STATIC)) continue;
                rmj_vec3 diff = rmj_v3_sub(rb->pos, origin);
                f32 dist = rmj_v3_len(diff);
                if (dist < 14.0f) {
                    rmj_vec3 dir = (dist > 0.05f) ? rmj_v3_scale(diff, 1.0f / dist) : rmj_v3(0.0f, 1.0f, 0.0f);
                    dir = rmj_v3_norm(rmj_v3_add(dir, rmj_v3(0.0f, 0.55f, 0.0f)));
                    f32 mag = (1.0f - dist / 14.0f) * 32.0f;
                    rmj_physics_apply_impulse(phys, rb->id, rmj_v3_scale(dir, mag), rb->pos);
                    ++hitCount;
                }
            }
        }
        rmj_npc_emit_sound_event(rmj_engine_get_npcs(m_engine), origin, 24.0f, 9998U, RMJ_FACTION_RAIDER);
        if (m_onRedraw) m_onRedraw();
        if (m_onLog) m_onLog(QString("Radial Impulse Blast @ (%1, %2, %3) energized %4 dynamic bodies + alerted AI.")
                                 .arg(origin.x,0,'f',1).arg(origin.y,0,'f',1).arg(origin.z,0,'f',1).arg(hitCount));
    }

    rmj_engine* m_engine;
    QSlider* m_gravSlider = nullptr;
    QLabel* m_gravLabel = nullptr;
    QCheckBox* m_debugDrawCheck = nullptr;
    QTableWidget* m_npcTable = nullptr;
    QLabel* m_physStatsLabel = nullptr;
    QLabel* m_rayLabel = nullptr;

    std::function<void()> m_onDropCrate;
    std::function<void()> m_onLaunchSphere;
    std::function<void()> m_onRaycast;
    std::function<void()> m_onDamageNpc;
    std::function<void()> m_onRagdollNpc;
    std::function<void()> m_onSound;
    std::function<void()> m_onRedraw;
    std::function<void(const QString&)> m_onLog;
};

} // namespace rmj_ui
