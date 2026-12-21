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
#include "ramanuj/render/rhi.h"

namespace rmj_ui {

enum class VfxRenderStyle {
    AdditiveGlow = 0,
    MotionStreak = 1,
    LightningArc = 2,
    SoftCloud    = 3
};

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
    float turbulence = 0.45f;
    float vortexStrength = 0.0f;
    float drag = 0.25f;
    float groundBounce = 0.0f;
    VfxRenderStyle renderStyle = VfxRenderStyle::AdditiveGlow;
    QColor startColor = QColor(255, 195, 72);
    QColor endColor   = QColor(220, 48, 24);
    float spawnAccum = 0.0f;
    std::vector<VfxParticle> particles;
};

/**
 * Self-contained CPU 3D Particle Simulation System (additive viewport overlay).
 * Ticked continuously when active and rendered with curl turbulence, vortex fields,
 * streaks, volumetric puffs, and crackling electric arcs in ViewportWidget.
 */
class VfxSystemManager {
public:
    void setRhi(rmj_rhi* rhi) { m_rhi = rhi; }
    rmj_rhi* rhi() const { return m_rhi; }
    bool usingGpuCompute() const { return rmj_rhi_supports_gpu_compute(m_rhi); }

    int addPresetEmitter(const QString& presetId, rmj_vec3 pos) {
        VfxEmitter em;
        em.pos = pos;
        em.preset = presetId;
        if (presetId == "sparks") {
            em.name = QString("NS_Sparks_%1").arg(m_nextId++);
            em.spawnRate = 55.0f; em.lifetime = 1.25f; em.speed = 6.2f; em.gravity = -9.8f;
            em.spread = 1.45f; em.baseSize = 0.16f; em.turbulence = 0.6f; em.drag = 0.35f; em.groundBounce = 0.55f;
            em.renderStyle = VfxRenderStyle::MotionStreak;
            em.startColor = QColor(255, 245, 175); em.endColor = QColor(255, 95, 18);
        } else if (presetId == "smoke") {
            em.name = QString("NS_SmokePlume_%1").arg(m_nextId++);
            em.spawnRate = 18.0f; em.lifetime = 3.5f; em.speed = 1.5f; em.gravity = 0.65f;
            em.spread = 0.45f; em.baseSize = 0.78f; em.turbulence = 0.9f; em.drag = 0.65f;
            em.renderStyle = VfxRenderStyle::SoftCloud;
            em.startColor = QColor(175, 185, 200); em.endColor = QColor(42, 48, 58);
        } else if (presetId == "portal") {
            em.name = QString("NS_PlasmaPortal_%1").arg(m_nextId++);
            em.spawnRate = 52.0f; em.lifetime = 1.9f; em.speed = 2.0f; em.gravity = 0.1f;
            em.spread = 1.9f; em.baseSize = 0.30f; em.vortexStrength = 5.5f; em.turbulence = 0.8f;
            em.renderStyle = VfxRenderStyle::AdditiveGlow;
            em.startColor = QColor(80, 225, 255); em.endColor = QColor(168, 85, 247);
        } else if (presetId == "snow") {
            em.name = QString("NS_Snowfall_%1").arg(m_nextId++);
            em.spawnRate = 48.0f; em.lifetime = 4.2f; em.speed = 0.9f; em.gravity = -1.1f;
            em.spread = 4.5f; em.baseSize = 0.18f; em.turbulence = 1.2f; em.drag = 0.8f;
            em.startColor = QColor(240, 248, 255); em.endColor = QColor(185, 215, 245);
        } else if (presetId == "rain") {
            em.name = QString("NS_StormRain_%1").arg(m_nextId++);
            em.spawnRate = 95.0f; em.lifetime = 1.6f; em.speed = 11.5f; em.gravity = -12.0f;
            em.spread = 6.5f; em.baseSize = 0.22f; em.turbulence = 0.15f; em.drag = 0.05f;
            em.renderStyle = VfxRenderStyle::MotionStreak;
            em.startColor = QColor(165, 210, 255); em.endColor = QColor(110, 165, 230);
        } else if (presetId == "lightning") {
            em.name = QString("NS_LightningArc_%1").arg(m_nextId++);
            em.spawnRate = 24.0f; em.lifetime = 0.42f; em.speed = 4.8f; em.gravity = 0.0f;
            em.spread = 2.6f; em.baseSize = 0.34f; em.turbulence = 4.5f; em.vortexStrength = 2.5f;
            em.renderStyle = VfxRenderStyle::LightningArc;
            em.startColor = QColor(220, 245, 255); em.endColor = QColor(56, 189, 248);
        } else if (presetId == "explosion") {
            em.name = QString("NS_ExplosionBlast_%1").arg(m_nextId++);
            em.spawnRate = 45.0f; em.lifetime = 1.35f; em.speed = 8.4f; em.gravity = -3.8f;
            em.spread = 2.8f; em.baseSize = 0.72f; em.turbulence = 1.8f; em.drag = 1.6f; em.groundBounce = 0.4f;
            em.startColor = QColor(255, 245, 160); em.endColor = QColor(210, 48, 16);
        } else if (presetId == "nebula") {
            em.name = QString("NS_CosmicNebula_%1").arg(m_nextId++);
            em.spawnRate = 60.0f; em.lifetime = 3.2f; em.speed = 1.8f; em.gravity = 0.05f;
            em.spread = 2.4f; em.baseSize = 0.48f; em.vortexStrength = 4.8f; em.turbulence = 0.9f; em.drag = 0.5f;
            em.startColor = QColor(236, 72, 153); em.endColor = QColor(59, 130, 246);
        } else if (presetId == "waterfall") {
            em.name = QString("NS_WaterfallMist_%1").arg(m_nextId++);
            em.spawnRate = 75.0f; em.lifetime = 2.1f; em.speed = 3.4f; em.gravity = -8.5f;
            em.spread = 0.8f; em.baseSize = 0.44f; em.turbulence = 1.1f; em.groundBounce = 0.45f;
            em.renderStyle = VfxRenderStyle::SoftCloud;
            em.startColor = QColor(210, 245, 255); em.endColor = QColor(96, 165, 250);
        } else if (presetId == "nitro") {
            em.name = QString("NS_NitroFlame_%1").arg(m_nextId++);
            em.spawnRate = 85.0f; em.lifetime = 0.48f; em.speed = 9.5f; em.gravity = 0.8f;
            em.spread = 0.25f; em.baseSize = 0.34f; em.turbulence = 0.6f; em.drag = 0.9f;
            em.startColor = QColor(125, 249, 255); em.endColor = QColor(37, 99, 235);
        } else if (presetId == "fireflies") {
            em.name = QString("NS_Fireflies_%1").arg(m_nextId++);
            em.spawnRate = 22.0f; em.lifetime = 4.5f; em.speed = 1.1f; em.gravity = 0.15f;
            em.spread = 4.2f; em.baseSize = 0.22f; em.turbulence = 2.4f; em.drag = 0.9f;
            em.startColor = QColor(217, 249, 157); em.endColor = QColor(74, 222, 128);
        } else { /* fire / torch */
            em.name = QString("NS_TorchFire_%1").arg(m_nextId++);
            em.spawnRate = 36.0f; em.lifetime = 1.45f; em.speed = 2.4f; em.gravity = 1.55f;
            em.spread = 0.50f; em.baseSize = 0.42f; em.turbulence = 1.2f; em.drag = 0.35f;
            em.startColor = QColor(255, 225, 95); em.endColor = QColor(235, 62, 24);
        }
        m_emitters.push_back(std::move(em));
        burstEmitter((int)m_emitters.size() - 1, (presetId == "explosion") ? 72 : 18);
        return (int)m_emitters.size() - 1;
    }

    void burstEmitter(int idx, int count) {
        if (idx < 0 || idx >= (int)m_emitters.size()) return;
        VfxEmitter& em = m_emitters[idx];
        for (int i = 0; i < count && em.particles.size() < 480; ++i) {
            VfxParticle pt;
            float r1 = nextRand01() * 2.0f - 1.0f;
            float r2 = nextRand01();
            float r3 = nextRand01() * 2.0f - 1.0f;
            float spawnRad = (em.preset == "rain" || em.preset == "snow" || em.preset == "fireflies") ? 4.5f : 0.22f;
            pt.pos = rmj_v3(em.pos.x + r1 * spawnRad, em.pos.y + r2 * 0.18f, em.pos.z + r3 * spawnRad);
            float vy = (em.preset == "snow" || em.preset == "rain") ? (-0.75f - r2 * 0.45f)
                     : ((em.preset == "explosion" || em.preset == "nebula" || em.preset == "lightning")
                        ? (r2 * 2.0f - 0.65f) : (0.65f + r2 * 0.55f));
            pt.vel = rmj_v3(r1 * em.spread * em.speed * 0.45f, vy * em.speed, r3 * em.spread * em.speed * 0.45f);
            pt.maxAge = RMJ_MAX(0.15f, em.lifetime * (0.75f + nextRand01() * 0.5f));
            pt.age = 0.0f;
            pt.size = em.baseSize * (0.75f + nextRand01() * 0.55f);
            em.particles.push_back(pt);
        }
    }

    void step(float dt) {
        dt = RMJ_CLAMP(dt, 0.001f, 0.05f);
        m_simTime += dt;
        const bool useGpu = rmj_rhi_supports_gpu_compute(m_rhi);
        for (int i = 0; i < (int)m_emitters.size(); ++i) {
            VfxEmitter& em = m_emitters[i];
            if (useGpu && !em.particles.empty()) {
                size_t count = em.particles.size();
                m_gpuScratch.resize(count);
                const float r0 = (float)em.startColor.redF();
                const float g0 = (float)em.startColor.greenF();
                const float b0 = (float)em.startColor.blueF();
                for (size_t k = 0; k < count; ++k) {
                    const VfxParticle& pt = em.particles[k];
                    m_gpuScratch[k] = rmj_gpu_particle{
                        pt.pos.x, pt.pos.y, pt.pos.z, pt.age,
                        pt.vel.x, pt.vel.y, pt.vel.z, pt.maxAge,
                        r0, g0, b0, pt.size
                    };
                }
                rmj_gpu_particle_params gp{};
                gp.dt = dt;
                gp.sim_time = m_simTime;
                gp.gravity = em.gravity;
                gp.drag = em.drag;
                gp.vortex = em.vortexStrength;
                gp.bounce = em.groundBounce;
                gp.count_f = (float)count;
                gp.floor_y = 0.05f;
                gp.emitter_x = em.pos.x;
                gp.emitter_y = em.pos.y;
                gp.emitter_z = em.pos.z;
                gp.speed = em.speed;
                gp.spread = em.spread;
                gp.base_life = em.active ? em.lifetime : 0.0f;
                gp.base_size = em.baseSize;
                gp.turbulence = em.turbulence;
                if (rmj_rhi_dispatch_particles(m_rhi, m_gpuScratch.data(), (u32)count, &gp)) {
                    for (size_t k = 0; k < count;) {
                        const rmj_gpu_particle& out = m_gpuScratch[k];
                        if (out.age >= out.max_age) {
                            em.particles[k] = em.particles.back();
                            em.particles.pop_back();
                            m_gpuScratch[k] = m_gpuScratch[count - 1];
                            --count;
                            continue;
                        }
                        VfxParticle& dst = em.particles[k];
                        dst.pos = rmj_v3(out.px, out.py, out.pz);
                        dst.age = out.age;
                        dst.vel = rmj_v3(out.vx, out.vy, out.vz);
                        dst.maxAge = out.max_age;
                        dst.size = out.size;
                        ++k;
                    }
                    if (em.active && em.spawnRate > 0.1f && em.particles.size() < 480) {
                        em.spawnAccum += em.spawnRate * dt;
                        int n = (int)em.spawnAccum;
                        if (n > 0) {
                            em.spawnAccum -= (float)n;
                            burstEmitter(i, std::min(n, 12));
                        }
                    }
                    continue;
                }
            }
            for (size_t k = 0; k < em.particles.size();) {
                VfxParticle& pt = em.particles[k];
                pt.age += dt;
                if (pt.age >= pt.maxAge) {
                    em.particles[k] = em.particles.back();
                    em.particles.pop_back();
                    continue;
                }
                pt.vel.y += em.gravity * dt;

                /* Curl-style harmonic turbulence + magnetic vortex field */
                if (em.turbulence > 0.01f) {
                    float tx = std::sin(pt.pos.y * 2.3f + m_simTime * 3.7f + pt.pos.z);
                    float ty = std::cos(pt.pos.x * 2.1f - m_simTime * 2.9f + pt.pos.z * 1.4f);
                    float tz = std::cos(pt.pos.y * 2.5f + m_simTime * 3.3f - pt.pos.x);
                    pt.vel.x += tx * em.turbulence * dt * 2.4f;
                    pt.vel.y += ty * em.turbulence * dt * 1.4f;
                    pt.vel.z += tz * em.turbulence * dt * 2.4f;
                }
                if (std::fabs(em.vortexStrength) > 0.01f) {
                    float dx = pt.pos.x - em.pos.x;
                    float dz = pt.pos.z - em.pos.z;
                    float invR = 1.0f / std::max(0.45f, std::sqrt(dx * dx + dz * dz));
                    pt.vel.x += (-dz * invR) * em.vortexStrength * dt * 1.8f;
                    pt.vel.z += ( dx * invR) * em.vortexStrength * dt * 1.8f;
                }
                if (em.drag > 0.001f) {
                    float damp = RMJ_MAX(0.0f, 1.0f - em.drag * dt);
                    pt.vel = rmj_v3_scale(pt.vel, damp);
                }

                pt.pos = rmj_v3_add(pt.pos, rmj_v3_scale(pt.vel, dt));

                if (em.groundBounce > 0.01f && pt.pos.y < 0.05f && pt.vel.y < 0.0f) {
                    pt.pos.y = 0.05f;
                    pt.vel.y = -pt.vel.y * em.groundBounce;
                    pt.vel.x *= 0.85f;
                    pt.vel.z *= 0.85f;
                }
                ++k;
            }
            if (em.active && em.spawnRate > 0.1f) {
                em.spawnAccum += em.spawnRate * dt;
                int n = (int)em.spawnAccum;
                if (n > 0) {
                    em.spawnAccum -= (float)n;
                    burstEmitter(i, std::min(n, 12));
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
    std::vector<rmj_gpu_particle> m_gpuScratch;
    rmj_rhi* m_rhi = nullptr;
    u32 m_nextId = 1;
    u32 m_rng = 0x9E3779B9U;
    float m_simTime = 0.0f;
};

/**
 * Particle FX System Overview Diagram: renders active CPU emitter stages
 * Simulation Stages (Emitter Update -> Particle Spawn -> Particle Update -> Sprite Renderer).
 */
class ParticleOverviewCanvas : public QWidget {
public:
    explicit ParticleOverviewCanvas(VfxSystemManager* mgr, QWidget* parent = nullptr)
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
        p.drawText(sysBox.adjusted(8, 2, -6, -64), Qt::AlignVCenter, "Ramanuj Particle FX");
        p.setFont(sf);
        p.setPen(QColor(185, 205, 228));
        const bool gpuCompute = (m_mgr && m_mgr->usingGpuCompute());
        p.drawText(sysBox.adjusted(8, 28, -8, -8), Qt::TextWordWrap,
                   QString("Sim Target: %1\nEmitters: %2\nLive Particles: %3")
                       .arg(gpuCompute ? "GPU Compute" : "CPU Fallback")
                       .arg(m_mgr ? m_mgr->emitters().size() : 0)
                       .arg(m_mgr ? m_mgr->totalParticles() : 0));

        if (!m_mgr || m_mgr->emitters().empty()) {
            p.setPen(QColor(148, 163, 184));
            p.drawText(rect().adjusted(210, 0, -20, 0), Qt::AlignCenter,
                       "Click '+ Spawn VFX' on the left to add a Particle Emitter.\n"
                       "Active emitters simulate on GPU Compute and render in the Viewport.");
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
 * Ramanuj CPU Particle FX & Emitter Studio Panel.
 */
class ParticleFxPanel : public QWidget {
public:
    using ActionCallback = std::function<void()>;

    explicit ParticleFxPanel(VfxSystemManager* mgr, QWidget* parent = nullptr)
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
        m_presetCombo->addItem("Torch Fire",      "fire");
        m_presetCombo->addItem("Explosion Blast", "explosion");
        m_presetCombo->addItem("Lightning Arc",   "lightning");
        m_presetCombo->addItem("Storm Rain",      "rain");
        m_presetCombo->addItem("Cosmic Nebula",   "nebula");
        m_presetCombo->addItem("Waterfall Mist",  "waterfall");
        m_presetCombo->addItem("Nitro Exhaust",   "nitro");
        m_presetCombo->addItem("Fireflies",       "fireflies");
        m_presetCombo->addItem("Sparks / Weld",   "sparks");
        m_presetCombo->addItem("Smoke Plume",     "smoke");
        m_presetCombo->addItem("Plasma Portal",   "portal");
        m_presetCombo->addItem("Snowfall",        "snow");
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

        /* Center: Particle FX Emitter Overview Diagram */
        auto* midCard = new QFrame(this);
        midCard->setObjectName("ueSection");
        auto* mv = new QVBoxLayout(midCard);
        mv->setContentsMargins(6, 6, 6, 6);
        mv->setSpacing(4);
        auto* mh = new QLabel("NIAGARA SYSTEM OVERVIEW & SIMULATION STAGES", midCard);
        mh->setStyleSheet("color: #cbd5e1; font-weight: 800; font-size: 10px;");
        mv->addWidget(mh);
        m_overview = new ParticleOverviewCanvas(m_mgr, midCard);
        mv->addWidget(m_overview, 1);
        h->addWidget(midCard, 1);

        /* Right: Emitter Module Parameters */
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

        m_styleCombo = new QComboBox(rightCard);
        m_styleCombo->addItem("Additive Glow Sprite", (int)VfxRenderStyle::AdditiveGlow);
        m_styleCombo->addItem("Motion-Stretched Ribbon", (int)VfxRenderStyle::MotionStreak);
        m_styleCombo->addItem("Electric Lightning Arcs", (int)VfxRenderStyle::LightningArc);
        m_styleCombo->addItem("Volumetric Soft Cloud", (int)VfxRenderStyle::SoftCloud);
        connect(m_styleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { applyEdits(); });
        fl->addRow("Renderer:", m_styleCombo);

        auto* posRow = new QHBoxLayout();
        posRow->setSpacing(4);
        m_posX = new ScrubDoubleSpinBox(rightCard); m_posX->setRange(-500, 500); m_posX->setObjectName("axisX");
        m_posY = new ScrubDoubleSpinBox(rightCard); m_posY->setRange(-50, 200);  m_posY->setObjectName("axisY");
        m_posZ = new ScrubDoubleSpinBox(rightCard); m_posZ->setRange(-500, 500); m_posZ->setObjectName("axisZ");
        for (auto* sp : {m_posX, m_posY, m_posZ}) {
            sp->setSingleStep(0.25);
            sp->setMinimumWidth(52);
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        }
        posRow->addWidget(m_posX, 1); posRow->addWidget(m_posY, 1); posRow->addWidget(m_posZ, 1);
        fl->addRow("Origin XYZ:", posRow);

        m_rateSpin = new ScrubDoubleSpinBox(rightCard); m_rateSpin->setRange(1.0, 200.0);
        m_lifeSpin = new ScrubDoubleSpinBox(rightCard); m_lifeSpin->setRange(0.2, 10.0);
        m_speedSpin= new ScrubDoubleSpinBox(rightCard); m_speedSpin->setRange(0.1, 25.0);
        m_gravSpin = new ScrubDoubleSpinBox(rightCard); m_gravSpin->setRange(-25.0, 25.0);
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

        m_turbSpin   = new ScrubDoubleSpinBox(rightCard); m_turbSpin->setRange(0.0, 10.0); m_turbSpin->setSingleStep(0.1);
        m_vortexSpin = new ScrubDoubleSpinBox(rightCard); m_vortexSpin->setRange(-12.0, 12.0); m_vortexSpin->setSingleStep(0.25);
        m_dragSpin   = new ScrubDoubleSpinBox(rightCard); m_dragSpin->setRange(0.0, 5.0); m_dragSpin->setSingleStep(0.1);
        m_bounceSpin = new ScrubDoubleSpinBox(rightCard); m_bounceSpin->setRange(0.0, 1.0); m_bounceSpin->setSingleStep(0.05);
        for (auto* sp : {m_turbSpin, m_vortexSpin, m_dragSpin, m_bounceSpin}) {
            sp->setMinimumWidth(62);
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyEdits(); });
        }
        auto* fieldRow1 = new QHBoxLayout();
        fieldRow1->setSpacing(6);
        fieldRow1->addWidget(new QLabel("Curl:", rightCard));   fieldRow1->addWidget(m_turbSpin, 1);
        fieldRow1->addWidget(new QLabel("Vortex:", rightCard)); fieldRow1->addWidget(m_vortexSpin, 1);
        fl->addRow("Fields:", fieldRow1);

        auto* fieldRow2 = new QHBoxLayout();
        fieldRow2->setSpacing(6);
        fieldRow2->addWidget(new QLabel("Drag:", rightCard));   fieldRow2->addWidget(m_dragSpin, 1);
        fieldRow2->addWidget(new QLabel("Bounce:", rightCard)); fieldRow2->addWidget(m_bounceSpin, 1);
        fl->addRow("Collide:", fieldRow2);

        m_sizeSpin   = new ScrubDoubleSpinBox(rightCard); m_sizeSpin->setRange(0.05, 3.0); m_sizeSpin->setSingleStep(0.05);
        m_spreadSpin = new ScrubDoubleSpinBox(rightCard); m_spreadSpin->setRange(0.0, 8.0); m_spreadSpin->setSingleStep(0.1);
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
        QWidget* const widgets[] = {m_activeCheck, m_styleCombo, m_posX, m_posY, m_posZ,
                                    m_rateSpin, m_lifeSpin, m_speedSpin, m_gravSpin,
                                    m_turbSpin, m_vortexSpin, m_dragSpin, m_bounceSpin,
                                    m_sizeSpin, m_spreadSpin, m_colStartBtn, m_colEndBtn};
        for (QWidget* w : widgets) {
            if (w) w->setEnabled(valid);
        }
        if (valid) {
            const VfxEmitter& em = m_mgr->emitters()[r];
            m_activeCheck->setChecked(em.active);
            if (m_styleCombo) m_styleCombo->setCurrentIndex(std::clamp((int)em.renderStyle, 0, 3));
            m_posX->setValue(em.pos.x); m_posY->setValue(em.pos.y); m_posZ->setValue(em.pos.z);
            m_rateSpin->setValue(em.spawnRate); m_lifeSpin->setValue(em.lifetime);
            m_speedSpin->setValue(em.speed); m_gravSpin->setValue(em.gravity);
            m_turbSpin->setValue(em.turbulence); m_vortexSpin->setValue(em.vortexStrength);
            m_dragSpin->setValue(em.drag); m_bounceSpin->setValue(em.groundBounce);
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
        if (m_styleCombo) em.renderStyle = (VfxRenderStyle)m_styleCombo->currentData().toInt();
        em.pos = rmj_v3((f32)m_posX->value(), (f32)m_posY->value(), (f32)m_posZ->value());
        em.spawnRate = (float)m_rateSpin->value();
        em.lifetime  = (float)m_lifeSpin->value();
        em.speed     = (float)m_speedSpin->value();
        em.gravity   = (float)m_gravSpin->value();
        em.turbulence = (float)m_turbSpin->value();
        em.vortexStrength = (float)m_vortexSpin->value();
        em.drag      = (float)m_dragSpin->value();
        em.groundBounce = (float)m_bounceSpin->value();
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
    ParticleOverviewCanvas* m_overview = nullptr;
    QComboBox* m_presetCombo = nullptr;
    QListWidget* m_list = nullptr;
    QCheckBox* m_activeCheck = nullptr;
    QComboBox* m_styleCombo = nullptr;
    QDoubleSpinBox* m_posX = nullptr;
    QDoubleSpinBox* m_posY = nullptr;
    QDoubleSpinBox* m_posZ = nullptr;
    QDoubleSpinBox* m_rateSpin = nullptr;
    QDoubleSpinBox* m_lifeSpin = nullptr;
    QDoubleSpinBox* m_speedSpin = nullptr;
    QDoubleSpinBox* m_gravSpin = nullptr;
    QDoubleSpinBox* m_turbSpin = nullptr;
    QDoubleSpinBox* m_vortexSpin = nullptr;
    QDoubleSpinBox* m_dragSpin = nullptr;
    QDoubleSpinBox* m_bounceSpin = nullptr;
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
