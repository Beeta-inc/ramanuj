#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QWidget>
#include <cmath>
#include <functional>

#include "StudioIcons.hpp"
#include "StudioWidgets.hpp"
#include "ramanuj/engine.h"

namespace rmj_ui {

/**
 * Full-Height Unreal Engine Chaos Physics (Joints/Impulses) & Multi-Layer AI Studio Panel.
 */
class SimulationPanel : public QWidget {
public:
    explicit SimulationPanel(rmj_engine* engine, QWidget* parent = nullptr)
        : QWidget(parent), m_engine(engine) {
        auto* h = new QHBoxLayout(this);
        h->setContentsMargins(8, 8, 8, 8);
        h->setSpacing(10);

        /* Left Scrollable Column: Chaos Solver + Constraints + AI Factions */
        auto* leftScroll = new QScrollArea(this);
        leftScroll->setWidgetResizable(true);
        leftScroll->setFrameShape(QFrame::NoFrame);
        leftScroll->setMinimumWidth(370);
        leftScroll->setMaximumWidth(470);

        auto* leftHost = new QWidget(leftScroll);
        auto* lv = new QVBoxLayout(leftHost);
        lv->setContentsMargins(0, 0, 4, 0);
        lv->setSpacing(8);

        /* 1. Chaos Solver */
        auto* physCard = new QFrame(leftHost);
        physCard->setObjectName("ueSection");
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

        m_debugDrawCheck = new QCheckBox("Render Skeleton Bones, Vision Cones && Nav Debug", physCard);
        m_debugDrawCheck->setChecked(true);
        connect(m_debugDrawCheck, &QCheckBox::toggled, this, [this](bool on) {
            rmj_engine_set_debug_draw(m_engine, on);
            if (m_onRedraw) m_onRedraw();
        });
        fl->addRow("Debug Draw:", m_debugDrawCheck);
        pv->addLayout(fl);

        auto* actRow1 = new QHBoxLayout();
        auto* drpBtn = new QPushButton("Drop Crate", physCard);
        auto* sphBtn = new QPushButton("Launch Orb", physCard);
        auto* rayBtn = new QPushButton("Raycast", physCard);
        connect(drpBtn, &QPushButton::clicked, this, [this]() { if (m_onDropCrate) m_onDropCrate(); });
        connect(sphBtn, &QPushButton::clicked, this, [this]() { if (m_onLaunchSphere) m_onLaunchSphere(); });
        connect(rayBtn, &QPushButton::clicked, this, [this]() { if (m_onRaycast) m_onRaycast(); });
        actRow1->addWidget(drpBtn, 1); actRow1->addWidget(sphBtn, 1); actRow1->addWidget(rayBtn, 1);
        pv->addLayout(actRow1);

        auto* blastBtn = new QPushButton("Radial Impulse Wave (Camera Focus)", physCard);
        blastBtn->setObjectName("accentBtn");
        blastBtn->setIcon(makeStudioIcon(StudioIcon::Command, Qt::white));
        connect(blastBtn, &QPushButton::clicked, this, [this]() { triggerRadialBlast(); });
        pv->addWidget(blastBtn);

        m_physStatsLabel = new QLabel("Bodies: 0", physCard);
        m_physStatsLabel->setWordWrap(true);
        m_physStatsLabel->setStyleSheet("color: #cbd5e1; background: #101319; border: 1px solid #262b38; border-radius: 3px; padding: 5px 7px; font-family: Monospace; font-size: 10px;");
        pv->addWidget(m_physStatsLabel);

        m_rayLabel = new QLabel("Raycast: idle", physCard);
        m_rayLabel->setStyleSheet("color: #6ee7b7; font-size: 10px;");
        pv->addWidget(m_rayLabel);
        lv->addWidget(physCard);

        /* 2. Chaos Constraints / PhAT Joints (rmj_joint) */
        auto* jntCard = new QFrame(leftHost);
        jntCard->setObjectName("ueSection");
        auto* jv = new QVBoxLayout(jntCard);
        jv->setContentsMargins(10, 8, 10, 8);
        jv->setSpacing(6);
        auto* jh = new QLabel("PHYSICS CONSTRAINTS (CHAOS JOINTS)", jntCard);
        jh->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        jv->addWidget(jh);

        auto* jfl = new QFormLayout();
        jfl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        jfl->setSpacing(5);
        m_jointTypeCombo = new QComboBox(jntCard);
        m_jointTypeCombo->addItem("Ball & Socket", (int)RMJ_JOINT_BALL_SOCKET);
        m_jointTypeCombo->addItem("Fixed Distance", (int)RMJ_JOINT_DISTANCE);
        m_jointTypeCombo->addItem("Hinge Axis Y", (int)RMJ_JOINT_HINGE);
        jfl->addRow("Joint Type:", m_jointTypeCombo);

        m_jointEntA = new QComboBox(jntCard);
        m_jointEntB = new QComboBox(jntCard);
        jfl->addRow("Actor A:", m_jointEntA);
        jfl->addRow("Actor B:", m_jointEntB);

        m_jointStiffSpin = new ScrubDoubleSpinBox(jntCard);
        m_jointStiffSpin->setRange(0.05, 1.0);
        m_jointStiffSpin->setSingleStep(0.05);
        m_jointStiffSpin->setValue(0.85);
        jfl->addRow("Stiffness:", m_jointStiffSpin);
        jv->addLayout(jfl);

        auto* addJntBtn = new QPushButton("+ Add Physics Constraint", jntCard);
        connect(addJntBtn, &QPushButton::clicked, this, [this]() { createPhysicsJoint(); });
        jv->addWidget(addJntBtn);
        lv->addWidget(jntCard);

        /* 3. Multi-Layer AI Faction Relation Matrix */
        auto* facCard = new QFrame(leftHost);
        facCard->setObjectName("ueSection");
        auto* fv = new QVBoxLayout(facCard);
        fv->setContentsMargins(10, 8, 10, 8);
        fv->setSpacing(6);
        auto* fh = new QLabel("AI FACTION RELATION MATRIX", facCard);
        fh->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        fv->addWidget(fh);

        auto makeRelCombo = [this, facCard](rmj_npc_faction a, rmj_npc_faction b, int initIdx) {
            auto* cb = new QComboBox(facCard);
            cb->addItem("Hostile (-1.0)", -1.0f);
            cb->addItem("Neutral (0.0)", 0.0f);
            cb->addItem("Allied (+1.0)", 1.0f);
            cb->setCurrentIndex(initIdx);
            connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, cb, a, b](int) {
                rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
                if (!nw) return;
                f32 rel = cb->currentData().toFloat();
                rmj_npc_set_faction_relation(nw, a, b, rel);
                rmj_npc_set_faction_relation(nw, b, a, rel);
                if (m_onLog) m_onLog(QString("Updated Faction Relation -> %1").arg(cb->currentText()));
            });
            return cb;
        };

        auto* rfl = new QFormLayout();
        rfl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        rfl->addRow("Guard <-> Raider:",   makeRelCombo(RMJ_FACTION_GUARD, RMJ_FACTION_RAIDER, 0));
        rfl->addRow("Guard <-> Civilian:", makeRelCombo(RMJ_FACTION_GUARD, RMJ_FACTION_CIVILIAN, 2));
        rfl->addRow("Raider <-> Civilian:", makeRelCombo(RMJ_FACTION_RAIDER, RMJ_FACTION_CIVILIAN, 1));
        fv->addLayout(rfl);
        lv->addWidget(facCard);

        lv->addStretch(1);
        leftScroll->setWidget(leftHost);
        h->addWidget(leftScroll);

        /* Right: Multi-Layer AI & Crowd Simulation Roster */
        auto* npcCard = new QFrame(this);
        npcCard->setObjectName("ueSection");
        auto* nv = new QVBoxLayout(npcCard);
        nv->setContentsMargins(10, 8, 10, 8);
        nv->setSpacing(6);

        auto* nh = new QLabel("AI CROWD, LOD, VISION PERCEPTION & COGNITION ROSTER", npcCard);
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

        refreshEntityCombos();
    }

    QTableWidget* npcTable() const { return m_npcTable; }
    QLabel* physStatsLabel() const { return m_physStatsLabel; }
    QLabel* rayLabel() const { return m_rayLabel; }
    QSlider* gravSlider() const { return m_gravSlider; }
    QLabel* gravLabel() const { return m_gravLabel; }
    QCheckBox* debugDrawCheck() const { return m_debugDrawCheck; }

    void refreshEntityCombos() {
        if (!m_engine || !m_jointEntA || !m_jointEntB) return;
        const rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map) return;
        m_jointEntA->clear();
        m_jointEntB->clear();
        for (u32 i = 0; i < map->entity_count; ++i) {
            const rmj_map_entity& e = map->entities[i];
            if (!e.has_physics || e.physics_body_id == 0U) continue;
            QString lbl = QString("#%1 %2 (Body %3)")
                .arg(e.id).arg(e.name[0] ? QString::fromUtf8(e.name) : "Actor").arg(e.physics_body_id);
            m_jointEntA->addItem(lbl, e.physics_body_id);
            m_jointEntB->addItem(lbl, e.physics_body_id);
        }
        if (m_jointEntB->count() > 1) m_jointEntB->setCurrentIndex(1);
    }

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
    void createPhysicsJoint() {
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!phys || m_jointEntA->count() == 0 || m_jointEntB->count() == 0) return;
        u32 ba = m_jointEntA->currentData().toUInt();
        u32 bb = m_jointEntB->currentData().toUInt();
        if (ba == 0U || bb == 0U || ba == bb) {
            if (m_onLog) m_onLog("Select two distinct physics actors to link with a Chaos Joint.");
            return;
        }
        rmj_rigid_body* rba = rmj_physics_get_body(phys, ba);
        rmj_rigid_body* rbb = rmj_physics_get_body(phys, bb);
        f32 dist = (rba && rbb) ? rmj_v3_len(rmj_v3_sub(rbb->pos, rba->pos)) : 2.0f;

        rmj_joint j{};
        j.type = (rmj_joint_type)m_jointTypeCombo->currentData().toInt();
        j.body_a = ba;
        j.body_b = bb;
        j.local_axis_a = rmj_v3(0.0f, 1.0f, 0.0f);
        j.target_distance = RMJ_MAX(0.25f, dist);
        j.stiffness = (f32)m_jointStiffSpin->value();
        j.max_impulse = 120.0f;
        j.disable_self_collision = true;
        u32 jid = rmj_physics_add_joint(phys, &j);
        if (m_onRedraw) m_onRedraw();
        if (m_onLog) m_onLog(QString("Created Chaos Joint #%1 (%2) linking Body %3 <-> Body %4.")
                                 .arg(jid).arg(m_jointTypeCombo->currentText()).arg(ba).arg(bb));
    }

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
    QComboBox* m_jointTypeCombo = nullptr;
    QComboBox* m_jointEntA = nullptr;
    QComboBox* m_jointEntB = nullptr;
    QDoubleSpinBox* m_jointStiffSpin = nullptr;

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
