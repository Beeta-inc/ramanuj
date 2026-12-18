#pragma once

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPainter>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "StudioIcons.hpp"
#include "StudioWidgets.hpp"
#include "ramanuj/core/types.h"

namespace rmj_ui {

struct VfxParticle {
    rmj_vec3 pos{};
    rmj_vec3 vel{};
    float age = 0.0f;
    float maxAge = 1.0f;
    float size = 0.25f;
};

struct VfxEmitter {
    QString name;
    QString preset;
    rmj_vec3 pos{0.0f, 1.5f, 0.0f};
    bool active = true;
    float spawnRate = 28.0f; /* particles/sec */
    float lifetime = 1.8f;
    float speed = 2.4f;
    float gravity = -1.2f;   /* positive = buoyant rise */
    float spread = 0.65f;
    float baseSize = 0.36f;
    QColor startColor = QColor(255, 195, 72);
    QColor endColor   = QColor(220, 48, 24);
    float spawnAccum = 0.0f;
    std::vector<VfxParticle> particles;
};

/**
 * Self-contained Niagara-style 3D Particle Simulation System.
 * Ticked continuously when active and rendered with depth sorting & additive glow in ViewportWidget.
 */
class VfxSystemManager {
public:
    int addPresetEmitter(const QString& presetId, rmj_vec3 pos) {
        VfxEmitter em;
        em.pos = pos;
        em.preset = presetId;
        if (presetId == "sparks") {
            em.name = QString("NS_Sparks_%1").arg(m_nextId++);
            em.spawnRate = 48.0f; em.lifetime = 1.1f; em.speed = 4.8f; em.gravity = -9.8f;
            em.spread = 1.4f; em.baseSize = 0.16f;
            em.startColor = QColor(255, 240, 150); em.endColor = QColor(255, 105, 20);
        } else if (presetId == "smoke") {
            em.name = QString("NS_SmokePlume_%1").arg(m_nextId++);
            em.spawnRate = 16.0f; em.lifetime = 3.2f; em.speed = 1.4f; em.gravity = 0.55f;
            em.spread = 0.45f; em.baseSize = 0.62f;
            em.startColor = QColor(180, 190, 205); em.endColor = QColor(52, 58, 68);
        } else if (presetId == "portal") {
            em.name = QString("NS_PlasmaPortal_%1").arg(m_nextId++);
            em.spawnRate = 42.0f; em.lifetime = 1.6f; em.speed = 1.9f; em.gravity = 0.25f;
            em.spread = 1.8f; em.baseSize = 0.30f;
            em.startColor = QColor(80, 220, 255); em.endColor = QColor(168, 85, 247);
        } else if (presetId == "snow") {
            em.name = QString("NS_Snowfall_%1").arg(m_nextId++);
            em.spawnRate = 34.0f; em.lifetime = 4.0f; em.speed = 0.8f; em.gravity = -0.95f;
            em.spread = 2.8f; em.baseSize = 0.18f;
            em.startColor = QColor(240, 248, 255); em.endColor = QColor(185, 215, 245);
        } else { /* fire / torch */
            em.name = QString("NS_TorchFire_%1").arg(m_nextId++);
            em.spawnRate = 32.0f; em.lifetime = 1.4f; em.speed = 2.1f; em.gravity = 1.45f;
            em.spread = 0.48f; em.baseSize = 0.38f;
            em.startColor = QColor(255, 225, 95); em.endColor = QColor(235, 62, 24);
        }
        m_emitters.push_back(std::move(em));
        burstEmitter((int)m_emitters.size() - 1, 14);
        return (int)m_emitters.size() - 1;
    }

    void burstEmitter(int idx, int count) {
        if (idx < 0 || idx >= (int)m_emitters.size()) return;
        VfxEmitter& em = m_emitters[idx];
        for (int i = 0; i < count && em.particles.size() < 400; ++i) {
            VfxParticle pt;
            float r1 = nextRand01() * 2.0f - 1.0f;
            float r2 = nextRand01();
            float r3 = nextRand01() * 2.0f - 1.0f;
            pt.pos = rmj_v3(em.pos.x + r1 * 0.15f, em.pos.y + r2 * 0.12f, em.pos.z + r3 * 0.15f);
            float vy = (em.preset == "snow") ? (-0.5f - r2 * 0.4f) : (0.65f + r2 * 0.55f);
            pt.vel = rmj_v3(r1 * em.spread * em.speed * 0.45f, vy * em.speed, r3 * em.spread * em.speed * 0.45f);
            pt.maxAge = RMJ_MAX(0.15f, em.lifetime * (0.75f + nextRand01() * 0.5f));
            pt.age = 0.0f;
            pt.size = em.baseSize * (0.75f + nextRand01() * 0.55f);
            em.particles.push_back(pt);
        }
    }

    void step(float dt) {
        dt = RMJ_CLAMP(dt, 0.001f, 0.05f);
        for (int i = 0; i < (int)m_emitters.size(); ++i) {
            VfxEmitter& em = m_emitters[i];
            for (size_t k = 0; k < em.particles.size();) {
                VfxParticle& pt = em.particles[k];
                pt.age += dt;
                if (pt.age >= pt.maxAge) {
                    em.particles[k] = em.particles.back();
                    em.particles.pop_back();
                    continue;
                }
                pt.vel.y += em.gravity * dt;
                pt.pos = rmj_v3_add(pt.pos, rmj_v3_scale(pt.vel, dt));
                ++k;
            }
            if (em.active && em.spawnRate > 0.1f) {
                em.spawnAccum += em.spawnRate * dt;
                int n = (int)em.spawnAccum;
                if (n > 0) {
                    em.spawnAccum -= (float)n;
                    burstEmitter(i, std::min(n, 8));
                }
            }
        }
    }

    void removeEmitter(int idx) {
        if (idx < 0 || idx >= (int)m_emitters.size()) return;
        m_emitters.erase(m_emitters.begin() + idx);
    }

    void clear() { m_emitters.clear(); }

    const std::vector<VfxEmitter>& emitters() const { return m_emitters; }
    std::vector<VfxEmitter>& emitters() { return m_emitters; }

    bool hasActiveParticles() const {
        for (const auto& em : m_emitters) {
            if (em.active || !em.particles.empty()) return true;
        }
        return false;
    }

    int totalParticles() const {
        int tot = 0;
        for (const auto& em : m_emitters) tot += (int)em.particles.size();
        return tot;
    }

private:
    float nextRand01() {
        m_rng = m_rng * 1664525U + 1013904223U;
        return (float)(m_rng & 0xFFFFU) / 65535.0f;
    }

    std::vector<VfxEmitter> m_emitters;
    u32 m_nextId = 1;
    u32 m_rng = 0x9E3779B9U;
};

/**
 * Unreal Niagara-Style VFX Particle & Atmospheric Emitter Studio Panel.
 */
class VfxNiagaraPanel : public QWidget {
public:
    using ActionCallback = std::function<void()>;

    explicit VfxNiagaraPanel(VfxSystemManager* mgr, QWidget* parent = nullptr)
        : QWidget(parent), m_mgr(mgr) {
        auto* h = new QHBoxLayout(this);
        h->setContentsMargins(6, 6, 6, 6);
        h->setSpacing(10);

        /* Left: Emitter Stack */
        auto* leftCard = new QFrame(this);
        leftCard->setObjectName("ueSection");
        leftCard->setFixedWidth(290);
        auto* lv = new QVBoxLayout(leftCard);
        lv->setContentsMargins(8, 8, 8, 8);
        lv->setSpacing(6);

        auto* lh = new QLabel("NIAGARA EMITTER SYSTEMS", leftCard);
        lh->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        lv->addWidget(lh);

        auto* addRow = new QHBoxLayout();
        addRow->setSpacing(4);
        m_presetCombo = new QComboBox(leftCard);
        m_presetCombo->addItem("Torch Fire",    "fire");
        m_presetCombo->addItem("Sparks / Weld", "sparks");
        m_presetCombo->addItem("Smoke Plume",   "smoke");
        m_presetCombo->addItem("Plasma Portal", "portal");
        m_presetCombo->addItem("Snowfall",      "snow");
        auto* addBtn = new QPushButton("+ Spawn VFX", leftCard);
        addBtn->setObjectName("accentBtn");
        connect(addBtn, &QPushButton::clicked, this, [this]() {
            if (m_onSpawnAtCamera) m_onSpawnAtCamera(m_presetCombo->currentData().toString());
        });
        addRow->addWidget(m_presetCombo, 1);
        addRow->addWidget(addBtn);
        lv->addLayout(addRow);

        m_list = new QListWidget(leftCard);
        connect(m_list, &QListWidget::currentRowChanged, this, [this](int r) { populateInspector(r); });
        lv->addWidget(m_list, 1);

        auto* bRow = new QHBoxLayout();
        auto* burstBtn = new QPushButton("Burst x25", leftCard);
        auto* delBtn   = new QPushButton("Delete", leftCard);
        delBtn->setObjectName("dangerBtn");
        connect(burstBtn, &QPushButton::clicked, this, [this]() {
            int r = m_list->currentRow();
            if (m_mgr && r >= 0) m_mgr->burstEmitter(r, 25);
            if (m_onDirty) m_onDirty();
        });
        connect(delBtn, &QPushButton::clicked, this, [this]() {
            int r = m_list->currentRow();
            if (m_mgr && r >= 0) {
                m_mgr->removeEmitter(r);
                refreshList();
                if (m_onDirty) m_onDirty();
            }
        });
        bRow->addWidget(burstBtn, 1);
        bRow->addWidget(delBtn);
        lv->addLayout(bRow);
        h->addWidget(leftCard);

        /* Right: Niagara Module Parameters */
        auto* rightCard = new QFrame(this);
        rightCard->setObjectName("ueSection");
        auto* rv = new QVBoxLayout(rightCard);
        rv->setContentsMargins(10, 8, 10, 8);
        rv->setSpacing(6);

        auto* rh = new QLabel("Emitter Simulation & Render Modules", rightCard);
        rh->setStyleSheet("color: #e2e8f0; font-weight: 800; font-size: 11px;");
        rv->addWidget(rh);

        auto* fl = new QFormLayout();
        fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        fl->setSpacing(5);

        m_activeCheck = new QCheckBox("Emitter Active (Continuous Spawn)", rightCard);
        connect(m_activeCheck, &QCheckBox::toggled, this, [this](bool) { applyEdits(); });
        fl->addRow("State:", m_activeCheck);

        auto* posRow = new QHBoxLayout();
        posRow->setSpacing(4);
        m_posX = new ScrubDoubleSpinBox(rightCard); m_posX->setRange(-200, 200); m_posX->setObjectName("axisX");
        m_posY = new ScrubDoubleSpinBox(rightCard); m_posY->setRange(-50, 200);  m_posY->setObjectName("axisY");
        m_posZ = new ScrubDoubleSpinBox(rightCard); m_posZ->setRange(-200, 200); m_posZ->setObjectName("axisZ");
        for (auto* sp : {m_posX, m_posY, m_posZ}) {
            sp->setSingleStep(0.25);
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        }
        posRow->addWidget(m_posX, 1); posRow->addWidget(m_posY, 1); posRow->addWidget(m_posZ, 1);
        fl->addRow("Origin XYZ:", posRow);

        auto* simRow = new QHBoxLayout();
        simRow->setSpacing(4);
        m_rateSpin = new ScrubDoubleSpinBox(rightCard); m_rateSpin->setRange(1.0, 200.0);
        m_lifeSpin = new ScrubDoubleSpinBox(rightCard); m_lifeSpin->setRange(0.2, 10.0);
        m_speedSpin= new ScrubDoubleSpinBox(rightCard); m_speedSpin->setRange(0.1, 20.0);
        m_gravSpin = new ScrubDoubleSpinBox(rightCard); m_gravSpin->setRange(-20.0, 20.0);
        for (auto* sp : {m_rateSpin, m_lifeSpin, m_speedSpin, m_gravSpin}) {
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        }
        simRow->addWidget(new QLabel("Rate:", rightCard));  simRow->addWidget(m_rateSpin, 1);
        simRow->addWidget(new QLabel("Life:", rightCard));  simRow->addWidget(m_lifeSpin, 1);
        simRow->addWidget(new QLabel("Vel:", rightCard));   simRow->addWidget(m_speedSpin, 1);
        simRow->addWidget(new QLabel("Grav:", rightCard));  simRow->addWidget(m_gravSpin, 1);
        fl->addRow("Dynamics:", simRow);

        auto* rendRow = new QHBoxLayout();
        rendRow->setSpacing(6);
        m_sizeSpin   = new ScrubDoubleSpinBox(rightCard); m_sizeSpin->setRange(0.05, 3.0); m_sizeSpin->setSingleStep(0.05);
        m_spreadSpin = new ScrubDoubleSpinBox(rightCard); m_spreadSpin->setRange(0.0, 5.0); m_spreadSpin->setSingleStep(0.1);
        connect(m_sizeSpin,   QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        connect(m_spreadSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        m_colStartBtn = new QPushButton("Core Color", rightCard);
        m_colEndBtn   = new QPushButton("Fade Color", rightCard);
        connect(m_colStartBtn, &QPushButton::clicked, this, [this]() { pickColor(true); });
        connect(m_colEndBtn,   &QPushButton::clicked, this, [this]() { pickColor(false); });
        rendRow->addWidget(new QLabel("Size:", rightCard));   rendRow->addWidget(m_sizeSpin, 1);
        rendRow->addWidget(new QLabel("Cone:", rightCard));   rendRow->addWidget(m_spreadSpin, 1);
        rendRow->addWidget(m_colStartBtn);
        rendRow->addWidget(m_colEndBtn);
        fl->addRow("Render:", rendRow);

        rv->addLayout(fl);
        m_statusLbl = new QLabel("0 emitters · 0 active particles", rightCard);
        m_statusLbl->setStyleSheet("color: #9ca3af; font-size: 11px;");
        rv->addWidget(m_statusLbl);
        rv->addStretch(1);
        h->addWidget(rightCard, 1);

        refreshList();
    }

    VfxSystemManager* manager() const { return m_mgr; }

    void setCallbacks(std::function<void(const QString&)> onSpawnAtCamera, ActionCallback onDirty) {
        m_onSpawnAtCamera = std::move(onSpawnAtCamera);
        m_onDirty = std::move(onDirty);
    }

    void refreshList() {
        if (!m_mgr || !m_list) return;
        int prev = m_list->currentRow();
        m_list->clear();
        for (const auto& em : m_mgr->emitters()) {
            auto* it = new QListWidgetItem(
                makeStudioIcon(StudioIcon::Shaders, em.startColor),
                QString("%1  (%2 pts)").arg(em.name).arg(em.particles.size()));
            m_list->addItem(it);
        }
        if (m_list->count() > 0) {
            m_list->setCurrentRow(std::clamp(prev, 0, m_list->count() - 1));
        } else {
            populateInspector(-1);
        }
        m_statusLbl->setText(QString("%1 emitters · %2 live particles")
                                 .arg(m_mgr->emitters().size()).arg(m_mgr->totalParticles()));
    }

private:
    void populateInspector(int r) {
        m_locking = true;
        bool valid = (m_mgr && r >= 0 && r < (int)m_mgr->emitters().size());
        QWidget* const widgets[] = {m_activeCheck, m_posX, m_posY, m_posZ, m_rateSpin, m_lifeSpin,
                                    m_speedSpin, m_gravSpin, m_sizeSpin, m_spreadSpin, m_colStartBtn, m_colEndBtn};
        for (QWidget* w : widgets) {
            w->setEnabled(valid);
        }
        if (valid) {
            const VfxEmitter& em = m_mgr->emitters()[r];
            m_activeCheck->setChecked(em.active);
            m_posX->setValue(em.pos.x); m_posY->setValue(em.pos.y); m_posZ->setValue(em.pos.z);
            m_rateSpin->setValue(em.spawnRate); m_lifeSpin->setValue(em.lifetime);
            m_speedSpin->setValue(em.speed); m_gravSpin->setValue(em.gravity);
            m_sizeSpin->setValue(em.baseSize); m_spreadSpin->setValue(em.spread);
            m_colStartBtn->setStyleSheet(QString("background:%1; color:#111; font-weight:700;").arg(em.startColor.name()));
            m_colEndBtn->setStyleSheet(QString("background:%1; color:#fff; font-weight:700;").arg(em.endColor.name()));
        }
        m_locking = false;
    }

    void applyEdits() {
        if (m_locking || !m_mgr) return;
        int r = m_list->currentRow();
        if (r < 0 || r >= (int)m_mgr->emitters().size()) return;
        VfxEmitter& em = m_mgr->emitters()[r];
        em.active = m_activeCheck->isChecked();
        em.pos = rmj_v3((f32)m_posX->value(), (f32)m_posY->value(), (f32)m_posZ->value());
        em.spawnRate = (float)m_rateSpin->value();
        em.lifetime  = (float)m_lifeSpin->value();
        em.speed     = (float)m_speedSpin->value();
        em.gravity   = (float)m_gravSpin->value();
        em.baseSize  = (float)m_sizeSpin->value();
        em.spread    = (float)m_spreadSpin->value();
        if (m_onDirty) m_onDirty();
    }

    void pickColor(bool isStart) {
        if (!m_mgr) return;
        int r = m_list->currentRow();
        if (r < 0 || r >= (int)m_mgr->emitters().size()) return;
        VfxEmitter& em = m_mgr->emitters()[r];
        QColor c = QColorDialog::getColor(isStart ? em.startColor : em.endColor, this, "Pick Particle HDR Color");
        if (c.isValid()) {
            if (isStart) em.startColor = c;
            else em.endColor = c;
            populateInspector(r);
            if (m_onDirty) m_onDirty();
        }
    }

    VfxSystemManager* m_mgr;
    QComboBox* m_presetCombo = nullptr;
    QListWidget* m_list = nullptr;
    QCheckBox* m_activeCheck = nullptr;
    QDoubleSpinBox* m_posX = nullptr;
    QDoubleSpinBox* m_posY = nullptr;
    QDoubleSpinBox* m_posZ = nullptr;
    QDoubleSpinBox* m_rateSpin = nullptr;
    QDoubleSpinBox* m_lifeSpin = nullptr;
    QDoubleSpinBox* m_speedSpin = nullptr;
    QDoubleSpinBox* m_gravSpin = nullptr;
    QDoubleSpinBox* m_sizeSpin = nullptr;
    QDoubleSpinBox* m_spreadSpin = nullptr;
    QPushButton* m_colStartBtn = nullptr;
    QPushButton* m_colEndBtn = nullptr;
    QLabel* m_statusLbl = nullptr;
    bool m_locking = false;
    std::function<void(const QString&)> m_onSpawnAtCamera;
    ActionCallback m_onDirty;
};

} // namespace rmj_ui
