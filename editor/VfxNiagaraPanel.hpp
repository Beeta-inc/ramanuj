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
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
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
 * UE5 Niagara System Overview Node Diagram: renders System properties & Emitter
 * Simulation Stages (Emitter Update -> Particle Spawn -> Particle Update -> Sprite Renderer).
 */
class NiagaraOverviewCanvas : public QWidget {
public:
    explicit NiagaraOverviewCanvas(VfxSystemManager* mgr, QWidget* parent = nullptr)
        : QWidget(parent), m_mgr(mgr) {
        setMinimumSize(320, 220);
    }

    void setSelectedIndex(int idx) {
        m_selectedIdx = idx;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.fillRect(rect(), QColor(13, 16, 22));

        p.setPen(QPen(QColor(24, 29, 39), 1.0));
        for (int x = 0; x < width(); x += 26) p.drawLine(x, 0, x, height());
        for (int y = 0; y < height(); y += 26) p.drawLine(0, y, width(), y);

        QFont tf = font();
        tf.setPointSize(8);
        tf.setBold(true);
        QFont sf = font();
        sf.setPointSize(7);

        /* System Root Node */
        QRectF sysBox(20, 26, 170, 88);
        p.setPen(QPen(QColor(56, 189, 248), 1.5));
        p.setBrush(QColor(22, 27, 37, 235));
        p.drawRoundedRect(sysBox, 6, 6);
        p.fillRect(QRectF(sysBox.left(), sysBox.top(), sysBox.width(), 22), QColor(24, 96, 152));
        p.setFont(tf);
        p.setPen(Qt::white);
        p.drawText(sysBox.adjusted(8, 2, -6, -64), Qt::AlignVCenter, "NS_LevelVFXSystem");
        p.setFont(sf);
        p.setPen(QColor(185, 205, 228));
        p.drawText(sysBox.adjusted(8, 28, -8, -8), Qt::TextWordWrap,
                   QString("Sim Target: CPU Additive\nEmitters: %1\nLive Particles: %2")
                       .arg(m_mgr ? m_mgr->emitters().size() : 0)
                       .arg(m_mgr ? m_mgr->totalParticles() : 0));

        if (!m_mgr || m_mgr->emitters().empty()) {
            p.setPen(QColor(148, 163, 184));
            p.drawText(rect().adjusted(210, 0, -20, 0), Qt::AlignCenter,
                       "Click '+ Spawn VFX' on the left to add a Niagara Emitter Stack.\n"
                       "Active emitters render live in the 3D Level Viewport.");
            return;
        }

        const auto& ems = m_mgr->emitters();
        int maxShow = std::min((int)ems.size(), 4);
        for (int i = 0; i < maxShow; ++i) {
            const VfxEmitter& em = ems[i];
            double nx = 228.0 + (double)i * 212.0;
            QRectF eBox(nx, 20, 194, height() - 40);
            bool sel = (i == m_selectedIdx);

            /* Connecting Bezier wire from System Root */
            QPainterPath wire;
            QPointF a(sysBox.right(), sysBox.center().y());
            QPointF b(eBox.left(), eBox.top() + 14.0);
            wire.moveTo(a);
            wire.cubicTo(a + QPointF(40, 0), b - QPointF(40, 0), b);
            p.setPen(QPen(sel ? QColor(251, 191, 36) : QColor(72, 130, 180), sel ? 2.0 : 1.3));
            p.drawPath(wire);

            p.setPen(QPen(sel ? QColor(251, 191, 36) : QColor(48, 56, 72), sel ? 2.0 : 1.2));
            p.setBrush(QColor(21, 25, 34, 240));
            p.drawRoundedRect(eBox, 6, 6);
            p.fillRect(QRectF(eBox.left(), eBox.top(), eBox.width(), 24),
                       em.active ? QColor(180, 92, 24) : QColor(58, 65, 80));
            p.setFont(tf);
            p.setPen(Qt::white);
            p.drawText(QRectF(eBox.left() + 8, eBox.top(), eBox.width() - 14, 24),
                       Qt::AlignVCenter, em.name);

            struct StageRow { QString title; QString sub; QColor dot; };
            StageRow rows[4] = {
                {"Emitter Update", QString("Rate %1/s · %2").arg(em.spawnRate, 0, 'f', 0).arg(em.active ? "ON" : "PAUSED"), QColor(56, 189, 248)},
                {"Particle Spawn", QString("Vel %1 · Cone %2").arg(em.speed, 0, 'f', 1).arg(em.spread, 0, 'f', 2), QColor(74, 222, 128)},
                {"Particle Update", QString("Grav %1 · Life %2s").arg(em.gravity, 0, 'f', 1).arg(em.lifetime, 0, 'f', 1), QColor(192, 132, 252)},
                {"Sprite Renderer", QString("Size %1m · %2 pts").arg(em.baseSize, 0, 'f', 2).arg(em.particles.size()), em.startColor}
            };
            double ry = eBox.top() + 32.0;
            for (const auto& sr : rows) {
                QRectF sb(eBox.left() + 8, ry, eBox.width() - 16, 40);
                p.setPen(QPen(QColor(42, 49, 64), 1.0));
                p.setBrush(QColor(15, 19, 26));
                p.drawRoundedRect(sb, 4, 4);
                p.setPen(Qt::NoPen);
                p.setBrush(sr.dot);
                p.drawEllipse(QPointF(sb.left() + 10, sb.top() + 14), 4.0, 4.0);
                p.setFont(tf);
                p.setPen(QColor(226, 232, 240));
                p.drawText(QRectF(sb.left() + 20, sb.top() + 3, sb.width() - 24, 16), Qt::AlignVCenter, sr.title);
                p.setFont(sf);
                p.setPen(QColor(148, 163, 184));
                p.drawText(QRectF(sb.left() + 20, sb.top() + 20, sb.width() - 24, 16), Qt::AlignVCenter, sr.sub);
                ry += 46.0;
                if (ry + 42.0 > eBox.bottom()) break;
            }
        }
    }

private:
    VfxSystemManager* m_mgr = nullptr;
    int m_selectedIdx = -1;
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
        h->setContentsMargins(8, 8, 8, 8);
        h->setSpacing(10);

        /* Left: Emitter Stack */
        auto* leftCard = new QFrame(this);
        leftCard->setObjectName("ueSection");
        leftCard->setMinimumWidth(240);
        leftCard->setMaximumWidth(300);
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
            if (m_overview) m_overview->update();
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

        /* Center: Niagara System Overview Stage Diagram */
        auto* midCard = new QFrame(this);
        midCard->setObjectName("ueSection");
        auto* mv = new QVBoxLayout(midCard);
        mv->setContentsMargins(6, 6, 6, 6);
        mv->setSpacing(4);
        auto* mh = new QLabel("NIAGARA SYSTEM OVERVIEW & SIMULATION STAGES", midCard);
        mh->setStyleSheet("color: #cbd5e1; font-weight: 800; font-size: 10px;");
        mv->addWidget(mh);
        m_overview = new NiagaraOverviewCanvas(m_mgr, midCard);
        mv->addWidget(m_overview, 1);
        h->addWidget(midCard, 1);

        /* Right: Niagara Module Parameters */
        auto* rightScroll = new QScrollArea(this);
        rightScroll->setWidgetResizable(true);
        rightScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        rightScroll->setFrameShape(QFrame::NoFrame);
        rightScroll->setMinimumWidth(340);
        rightScroll->setMaximumWidth(450);
        auto* rightCard = new QFrame(rightScroll);
        rightCard->setObjectName("ueSection");
        auto* rv = new QVBoxLayout(rightCard);
        rv->setContentsMargins(10, 8, 10, 8);
        rv->setSpacing(6);

        auto* rh = new QLabel("Emitter Simulation & Render Modules", rightCard);
        rh->setStyleSheet("color: #e2e8f0; font-weight: 800; font-size: 11px;");
        rv->addWidget(rh);

        auto* fl = new QFormLayout();
        fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        fl->setSpacing(6);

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
            sp->setMinimumWidth(52);
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        }
        posRow->addWidget(m_posX, 1); posRow->addWidget(m_posY, 1); posRow->addWidget(m_posZ, 1);
        fl->addRow("Origin XYZ:", posRow);

        m_rateSpin = new ScrubDoubleSpinBox(rightCard); m_rateSpin->setRange(1.0, 200.0);
        m_lifeSpin = new ScrubDoubleSpinBox(rightCard); m_lifeSpin->setRange(0.2, 10.0);
        m_speedSpin= new ScrubDoubleSpinBox(rightCard); m_speedSpin->setRange(0.1, 20.0);
        m_gravSpin = new ScrubDoubleSpinBox(rightCard); m_gravSpin->setRange(-20.0, 20.0);
        for (auto* sp : {m_rateSpin, m_lifeSpin, m_speedSpin, m_gravSpin}) {
            sp->setMinimumWidth(62);
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        }
        auto* spawnRow = new QHBoxLayout();
        spawnRow->setSpacing(6);
        spawnRow->addWidget(new QLabel("Rate:", rightCard)); spawnRow->addWidget(m_rateSpin, 1);
        spawnRow->addWidget(new QLabel("Life:", rightCard)); spawnRow->addWidget(m_lifeSpin, 1);
        fl->addRow("Spawn:", spawnRow);

        auto* kinRow = new QHBoxLayout();
        kinRow->setSpacing(6);
        kinRow->addWidget(new QLabel("Vel:", rightCard));  kinRow->addWidget(m_speedSpin, 1);
        kinRow->addWidget(new QLabel("Grav:", rightCard)); kinRow->addWidget(m_gravSpin, 1);
        fl->addRow("Forces:", kinRow);

        m_sizeSpin   = new ScrubDoubleSpinBox(rightCard); m_sizeSpin->setRange(0.05, 3.0); m_sizeSpin->setSingleStep(0.05);
        m_spreadSpin = new ScrubDoubleSpinBox(rightCard); m_spreadSpin->setRange(0.0, 5.0); m_spreadSpin->setSingleStep(0.1);
        m_sizeSpin->setMinimumWidth(62);
        m_spreadSpin->setMinimumWidth(62);
        connect(m_sizeSpin,   QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        connect(m_spreadSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        auto* geomRow = new QHBoxLayout();
        geomRow->setSpacing(6);
        geomRow->addWidget(new QLabel("Size:", rightCard)); geomRow->addWidget(m_sizeSpin, 1);
        geomRow->addWidget(new QLabel("Cone:", rightCard)); geomRow->addWidget(m_spreadSpin, 1);
        fl->addRow("Sprite:", geomRow);

        m_colStartBtn = new QPushButton("Core Color", rightCard);
        m_colEndBtn   = new QPushButton("Fade Color", rightCard);
        connect(m_colStartBtn, &QPushButton::clicked, this, [this]() { pickColor(true); });
        connect(m_colEndBtn,   &QPushButton::clicked, this, [this]() { pickColor(false); });
        auto* colRow = new QHBoxLayout();
        colRow->setSpacing(6);
        colRow->addWidget(m_colStartBtn, 1);
        colRow->addWidget(m_colEndBtn, 1);
        fl->addRow("Color:", colRow);

        rv->addLayout(fl);
        m_statusLbl = new QLabel("0 emitters · 0 active particles", rightCard);
        m_statusLbl->setStyleSheet("color: #9ca3af; font-size: 11px;");
        rv->addWidget(m_statusLbl);
        rv->addStretch(1);
        rightScroll->setWidget(rightCard);
        h->addWidget(rightScroll);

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
        if (m_overview) m_overview->update();
    }

private:
    void populateInspector(int r) {
        m_locking = true;
        if (m_overview) m_overview->setSelectedIndex(r);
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
        if (m_overview) m_overview->update();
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
    NiagaraOverviewCanvas* m_overview = nullptr;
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
