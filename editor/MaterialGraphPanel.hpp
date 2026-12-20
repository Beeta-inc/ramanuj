#pragma once

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

#include "StudioIcons.hpp"
#include "StudioWidgets.hpp"
#include "ramanuj/engine.h"

namespace rmj_ui {

/**
 * Interactive PBR Material Parameter Layout Canvas (drives rmj_material fields):
 * Renders draggable expression nodes connected with cubic Bezier splines into
 * M_MasterOutput (BaseColor, Metallic, Roughness, Emissive, IOR, Transmission, UVScale).
 */
class MaterialNodeCanvas : public QWidget {
public:
    struct GraphNode {
        QString title;
        QString subtitle;
        QColor headerColor;
        QPointF pos;
        f32 width = 186.0f;
        f32 height = 66.0f;
        int pinIndex = -1; /* 0..4 input pin on master node, -1 = master node */
    };

    explicit MaterialNodeCanvas(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(460, 320);
        setMouseTracking(true);
        resetLayoutNodes();
    }

    void resetLayoutNodes() {
        m_nodes.clear();
        m_nodes.push_back({"VectorParam", "BaseColor RGB", QColor(34, 150, 92), QPointF(38, 28), 185, 66, 0});
        m_nodes.push_back({"ScalarParam", "Metallic / Roughness", QColor(42, 130, 185), QPointF(38, 114), 185, 66, 1});
        m_nodes.push_back({"EmissiveGlow", "Emissive HDR RGB", QColor(200, 118, 24), QPointF(38, 200), 185, 66, 2});
        m_nodes.push_back({"GlassFresnel", "IOR / Transmission", QColor(124, 92, 198), QPointF(38, 286), 185, 66, 3});
        m_nodes.push_back({"TexCoordUV", "UV Tiling / Texture", QColor(168, 72, 92), QPointF(38, 372), 185, 66, 4});
        m_nodes.push_back({"M_MasterOutput", "Surface PBR Shader", QColor(78, 92, 118), QPointF(375, 110), 215, 255, -1});
        update();
    }

    void setMaterialPreview(const rmj_material& m, const QString& texInfo) {
        m_mat = m;
        m_texInfo = texInfo;
        update();
    }

    void setNodeSelectedCallback(std::function<void(int)> cb) { m_onSelect = std::move(cb); }

protected:
    void mousePressEvent(QMouseEvent* ev) override {
        if (ev->button() == Qt::LeftButton) {
            QPointF p = ev->position();
            for (int i = (int)m_nodes.size() - 1; i >= 0; --i) {
                QRectF r(m_nodes[i].pos, QSizeF(m_nodes[i].width, m_nodes[i].height));
                if (r.contains(p)) {
                    m_dragNode = i;
                    m_dragOffset = p - m_nodes[i].pos;
                    m_selectedNode = i;
                    if (m_onSelect) m_onSelect(i);
                    update();
                    return;
                }
            }
        }
        QWidget::mousePressEvent(ev);
    }

    void mouseMoveEvent(QMouseEvent* ev) override {
        if (m_dragNode >= 0 && m_dragNode < (int)m_nodes.size()) {
            QPointF np = ev->position() - m_dragOffset;
            np.setX(std::clamp(np.x(), 12.0, std::max(40.0, (double)width() - m_nodes[m_dragNode].width - 12.0)));
            np.setY(std::clamp(np.y(), 12.0, std::max(40.0, (double)height() - m_nodes[m_dragNode].height - 12.0)));
            m_nodes[m_dragNode].pos = np;
            update();
        }
    }

    void mouseReleaseEvent(QMouseEvent* ev) override {
        m_dragNode = -1;
        QWidget::mouseReleaseEvent(ev);
    }

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.fillRect(rect(), QColor(14, 17, 23));

        /* Subtle parameter canvas dot + major grid */
        p.setPen(QPen(QColor(24, 29, 39), 1.0));
        for (int x = 0; x < width(); x += 28) p.drawLine(x, 0, x, height());
        for (int y = 0; y < height(); y += 28) p.drawLine(0, y, width(), y);
        p.setPen(QPen(QColor(34, 41, 56), 1.2));
        for (int x = 0; x < width(); x += 140) p.drawLine(x, 0, x, height());
        for (int y = 0; y < height(); y += 140) p.drawLine(0, y, width(), y);

        if (m_nodes.empty()) return;
        const GraphNode& master = m_nodes.back();

        /* Draw Bezier wires from input expression pins to M_MasterOutput input pins */
        static const QColor kWireColors[5] = {
            QColor(74, 222, 128), QColor(56, 189, 248), QColor(251, 146, 60),
            QColor(168, 85, 247), QColor(244, 114, 182)
        };
        for (size_t i = 0; i + 1 < m_nodes.size(); ++i) {
            const GraphNode& n = m_nodes[i];
            QPointF a(n.pos.x() + n.width - 6.0, n.pos.y() + 42.0);
            QPointF b(master.pos.x() + 8.0, master.pos.y() + 44.0 + (double)i * 38.0);
            double dx = std::max(55.0, std::abs(b.x() - a.x()) * 0.5);
            QPainterPath path;
            path.moveTo(a);
            path.cubicTo(a + QPointF(dx, 0), b - QPointF(dx, 0), b);
            QColor wc = kWireColors[i % 5];
            p.setPen(QPen(QColor(wc.red(), wc.green(), wc.blue(), 65), 4.8));
            p.drawPath(path);
            p.setPen(QPen(wc, 2.0));
            p.drawPath(path);
        }

        /* Draw Nodes */
        QFont tf = font();
        tf.setPointSize(9);
        tf.setBold(true);
        QFont sf = font();
        sf.setPointSize(8);

        for (int i = 0; i < (int)m_nodes.size(); ++i) {
            const GraphNode& n = m_nodes[i];
            QRectF r(n.pos, QSizeF(n.width, n.height));
            bool sel = (i == m_selectedNode);

            p.setPen(QPen(sel ? QColor(251, 191, 36) : QColor(48, 56, 72), sel ? 2.0 : 1.2));
            p.setBrush(QColor(22, 26, 35, 240));
            p.drawRoundedRect(r, 7.0, 7.0);

            QRectF hdr(r.left(), r.top(), r.width(), 24.0);
            QPainterPath hp;
            hp.addRoundedRect(hdr, 7.0, 7.0);
            p.fillPath(hp, n.headerColor);
            p.fillRect(QRectF(r.left(), r.top() + 14.0, r.width(), 10.0), n.headerColor);

            p.setFont(tf);
            p.setPen(Qt::white);
            p.drawText(hdr.adjusted(10, 0, -8, 0), Qt::AlignVCenter | Qt::AlignLeft, n.title);

            if (n.pinIndex >= 0) {
                QString valStr;
                if (n.pinIndex == 0) {
                    valStr = QString("(%1, %2, %3)")
                        .arg(m_mat.albedo.x, 0, 'f', 2).arg(m_mat.albedo.y, 0, 'f', 2).arg(m_mat.albedo.z, 0, 'f', 2);
                } else if (n.pinIndex == 1) {
                    valStr = QString("M:%1  R:%2").arg(m_mat.metallic, 0, 'f', 2).arg(m_mat.roughness, 0, 'f', 2);
                } else if (n.pinIndex == 2) {
                    valStr = QString("(%1, %2, %3)")
                        .arg(m_mat.emission.x, 0, 'f', 1).arg(m_mat.emission.y, 0, 'f', 1).arg(m_mat.emission.z, 0, 'f', 1);
                } else if (n.pinIndex == 3) {
                    valStr = QString("IOR %1 | Tr %2").arg(m_mat.ior, 0, 'f', 2).arg(m_mat.transmission, 0, 'f', 2);
                } else {
                    valStr = QString("%1 (%2x%3)").arg(m_texInfo).arg(m_mat.uv_scale.x, 0, 'f', 1).arg(m_mat.uv_scale.y, 0, 'f', 1);
                }
                p.setFont(sf);
                p.setPen(QColor(210, 220, 235));
                p.drawText(QRectF(r.left() + 10, r.top() + 28, r.width() - 26, 18), Qt::AlignVCenter, n.subtitle);
                p.setPen(QColor(147, 197, 253));
                p.drawText(QRectF(r.left() + 10, r.top() + 45, r.width() - 26, 16), Qt::AlignVCenter, valStr);

                /* Output Pin */
                p.setPen(QPen(kWireColors[i % 5], 1.6));
                p.setBrush(QColor(15, 19, 27));
                p.drawEllipse(QPointF(n.pos.x() + n.width - 8.0, n.pos.y() + 42.0), 5.0, 5.0);
            } else {
                static const char* kPins[5] = {
                    "Base Color", "Metallic / Roughness", "Emissive Color", "IOR / Transmission", "Normal & UV Maps"
                };
                p.setFont(sf);
                for (int pi = 0; pi < 5; ++pi) {
                    double py = r.top() + 44.0 + (double)pi * 38.0;
                    p.setPen(QPen(kWireColors[pi], 1.6));
                    p.setBrush(kWireColors[pi]);
                    p.drawEllipse(QPointF(r.left() + 10.0, py), 4.8, 4.8);
                    p.setPen(QColor(226, 232, 240));
                    p.drawText(QRectF(r.left() + 22, py - 10, r.width() - 32, 20), Qt::AlignVCenter, kPins[pi]);
                }
            }
        }
    }

private:
    std::vector<GraphNode> m_nodes;
    rmj_material m_mat{};
    QString m_texInfo = "None";
    int m_selectedNode = 0;
    int m_dragNode = -1;
    QPointF m_dragOffset{};
    std::function<void(int)> m_onSelect;
};

class MaterialOrbPreview : public QWidget {
public:
    explicit MaterialOrbPreview(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(180, 170);
    }

    void setMaterial(const rmj_material& m) {
        m_mat = m;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.fillRect(rect(), QColor(12, 15, 21));

        /* Studio backdrop checkerboard for glass/transmission readability */
        int cs = 18;
        for (int y = 0; y < height(); y += cs) {
            for (int x = 0; x < width(); x += cs) {
                bool alt = (((x / cs) + (y / cs)) & 1) != 0;
                p.fillRect(x, y, cs, cs, alt ? QColor(18, 22, 30) : QColor(24, 29, 39));
            }
        }

        double rad = std::min(width(), height()) * 0.36;
        QPointF center(width() * 0.5, height() * 0.48);

        /* Soft emissive halo if HDR emission active */
        float emSum = m_mat.emission.x + m_mat.emission.y + m_mat.emission.z;
        if (emSum > 0.05f) {
            QColor ec(
                RMJ_CLAMP((int)(m_mat.emission.x * 48.0f), 0, 255),
                RMJ_CLAMP((int)(m_mat.emission.y * 48.0f), 0, 255),
                RMJ_CLAMP((int)(m_mat.emission.z * 48.0f), 0, 255),
                130
            );
            QRadialGradient halo(center, rad * 1.48);
            halo.setColorAt(0.0, ec);
            halo.setColorAt(1.0, QColor(0, 0, 0, 0));
            p.setPen(Qt::NoPen);
            p.setBrush(halo);
            p.drawEllipse(center, rad * 1.48, rad * 1.48);
        }

        QColor base(
            RMJ_CLAMP((int)(m_mat.albedo.x * 255.0f), 0, 255),
            RMJ_CLAMP((int)(m_mat.albedo.y * 255.0f), 0, 255),
            RMJ_CLAMP((int)(m_mat.albedo.z * 255.0f), 0, 255)
        );
        int alpha = (int)((1.0f - RMJ_CLAMP(m_mat.transmission * 0.72f, 0.0f, 0.72f)) * 255.0f);
        QColor bCol(base.red(), base.green(), base.blue(), alpha);

        QPointF keyPos(center.x() - rad * 0.36, center.y() - rad * 0.38);
        QRadialGradient bodyGrad(keyPos, rad * 1.65);
        int gloss = (int)((1.0f - RMJ_CLAMP(m_mat.roughness, 0.05f, 1.0f)) * (110.0f + m_mat.metallic * 110.0f));
        bodyGrad.setColorAt(0.0, bCol.lighter(125 + gloss / 2));
        bodyGrad.setColorAt(0.45, bCol);
        bodyGrad.setColorAt(1.0, bCol.darker(240));
        p.setPen(QPen(QColor(255, 255, 255, 45), 1.4));
        p.setBrush(bodyGrad);
        p.drawEllipse(center, rad, rad);

        /* GGX Specular highlight */
        double specSize = rad * (0.14 + m_mat.roughness * 0.34);
        QRadialGradient specGrad(keyPos, specSize);
        int spAlpha = RMJ_CLAMP((int)((1.0f - m_mat.roughness * 0.85f) * 235.0f), 25, 245);
        specGrad.setColorAt(0.0, QColor(255, 255, 255, spAlpha));
        specGrad.setColorAt(1.0, QColor(255, 255, 255, 0));
        p.setPen(Qt::NoPen);
        p.setBrush(specGrad);
        p.drawEllipse(keyPos, specSize, specSize);
    }

private:
    rmj_material m_mat{};
};

/**
 * Ramanuj PBR Material Parameter Editor Tab (direct rmj_material bindings).
 */
class MaterialGraphPanel : public QWidget {
public:
    using ApplyMatCallback = std::function<void(u32 slotIdx, const rmj_material& mat, bool createNewSlot)>;

    explicit MaterialGraphPanel(rmj_engine* engine, QWidget* parent = nullptr)
        : QWidget(parent), m_engine(engine) {
        auto* rootH = new QHBoxLayout(this);
        rootH->setContentsMargins(8, 8, 8, 8);
        rootH->setSpacing(10);

        /* Left: Material Slot Browser & Live 3D Orb Preview */
        auto* leftCard = new QFrame(this);
        leftCard->setObjectName("ueSection");
        leftCard->setMinimumWidth(250);
        leftCard->setMaximumWidth(310);
        auto* lv = new QVBoxLayout(leftCard);
        lv->setContentsMargins(8, 8, 8, 8);
        lv->setSpacing(8);

        auto* lHdr = new QLabel("MATERIAL PREVIEW & SLOTS", leftCard);
        lHdr->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        lv->addWidget(lHdr);

        m_slotCombo = new QComboBox(leftCard);
        connect(m_slotCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
            if (!m_locking && idx >= 0) loadSlot(idx);
        });
        lv->addWidget(m_slotCombo);

        m_orb = new MaterialOrbPreview(leftCard);
        lv->addWidget(m_orb, 1);

        auto* btnRow = new QHBoxLayout();
        auto* newBtn = new QPushButton("+ New Slot", leftCard);
        auto* applyBtn = new QPushButton("Apply -> Scene", leftCard);
        applyBtn->setObjectName("accentBtn");
        applyBtn->setIcon(makeStudioIcon(StudioIcon::Shaders, Qt::white));
        connect(newBtn, &QPushButton::clicked, this, [this]() { commitMaterial(true); });
        connect(applyBtn, &QPushButton::clicked, this, [this]() { commitMaterial(false); });
        btnRow->addWidget(newBtn);
        btnRow->addWidget(applyBtn, 1);
        lv->addLayout(btnRow);
        rootH->addWidget(leftCard);

        /* Center: PBR Parameter Layout */
        auto* midCard = new QFrame(this);
        midCard->setObjectName("ueSection");
        auto* mv = new QVBoxLayout(midCard);
        mv->setContentsMargins(6, 6, 6, 6);
        mv->setSpacing(4);
        auto* mhRow = new QHBoxLayout();
        auto* mHdr = new QLabel("PBR MATERIAL PARAMETERS (DIRECT GGX BINDINGS)", midCard);
        mHdr->setStyleSheet("color: #cbd5e1; font-weight: 800; font-size: 10px;");
        auto* resetNodesBtn = new QPushButton("Reset Graph Layout", midCard);
        resetNodesBtn->setObjectName("filterPill");
        connect(resetNodesBtn, &QPushButton::clicked, this, [this]() { m_canvas->resetLayoutNodes(); });
        mhRow->addWidget(mHdr);
        mhRow->addStretch(1);
        mhRow->addWidget(resetNodesBtn);
        mv->addLayout(mhRow);

        m_canvas = new MaterialNodeCanvas(midCard);
        mv->addWidget(m_canvas, 1);
        rootH->addWidget(midCard, 1);

        /* Right: Scrollable Expression Node Properties */
        auto* rightScroll = new QScrollArea(this);
        rightScroll->setWidgetResizable(true);
        rightScroll->setFrameShape(QFrame::NoFrame);
        rightScroll->setMinimumWidth(280);
        rightScroll->setMaximumWidth(350);

        auto* rightCard = new QFrame(rightScroll);
        rightCard->setObjectName("ueSection");
        auto* rv = new QVBoxLayout(rightCard);
        rv->setContentsMargins(10, 8, 10, 8);
        rv->setSpacing(8);

        auto* rHdr = new QLabel("MATERIAL EXPRESSION INPUTS", rightCard);
        rHdr->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        rv->addWidget(rHdr);

        auto* fl = new QFormLayout();
        fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        fl->setSpacing(6);

        m_nameEdit = new QLineEdit(rightCard);
        fl->addRow("Name:", m_nameEdit);

        m_albedoBtn = new QPushButton("Pick BaseColor", rightCard);
        connect(m_albedoBtn, &QPushButton::clicked, this, [this]() {
            QColor init((int)(m_work.albedo.x * 255), (int)(m_work.albedo.y * 255), (int)(m_work.albedo.z * 255));
            QColor c = QColorDialog::getColor(init, this, "Material BaseColor");
            if (c.isValid()) {
                m_work.albedo = rmj_v3((f32)c.redF(), (f32)c.greenF(), (f32)c.blueF());
                syncUiToPreview();
            }
        });
        fl->addRow("BaseColor:", m_albedoBtn);

        m_roughSpin = new ScrubDoubleSpinBox(rightCard); m_roughSpin->setRange(0.04, 1.0); m_roughSpin->setSingleStep(0.05);
        m_metalSpin = new ScrubDoubleSpinBox(rightCard); m_metalSpin->setRange(0.0, 1.0); m_metalSpin->setSingleStep(0.05);
        m_iorSpin   = new ScrubDoubleSpinBox(rightCard); m_iorSpin->setRange(1.0, 3.0); m_iorSpin->setSingleStep(0.05);
        m_transSpin = new ScrubDoubleSpinBox(rightCard); m_transSpin->setRange(0.0, 1.0); m_transSpin->setSingleStep(0.05);
        m_uvXSpin   = new ScrubDoubleSpinBox(rightCard); m_uvXSpin->setRange(0.1, 24.0); m_uvXSpin->setSingleStep(0.25);
        m_uvYSpin   = new ScrubDoubleSpinBox(rightCard); m_uvYSpin->setRange(0.1, 24.0); m_uvYSpin->setSingleStep(0.25);
        m_emRSpin   = new ScrubDoubleSpinBox(rightCard); m_emRSpin->setRange(0.0, 40.0); m_emRSpin->setSingleStep(0.25);
        m_emGSpin   = new ScrubDoubleSpinBox(rightCard); m_emGSpin->setRange(0.0, 40.0); m_emGSpin->setSingleStep(0.25);
        m_emBSpin   = new ScrubDoubleSpinBox(rightCard); m_emBSpin->setRange(0.0, 40.0); m_emBSpin->setSingleStep(0.25);

        for (auto* sp : {m_roughSpin, m_metalSpin, m_iorSpin, m_transSpin, m_uvXSpin, m_uvYSpin, m_emRSpin, m_emGSpin, m_emBSpin}) {
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { readUiIntoWork(); });
        }

        fl->addRow("Roughness:", m_roughSpin);
        fl->addRow("Metallic:", m_metalSpin);
        fl->addRow("IOR:", m_iorSpin);
        fl->addRow("Transmission:", m_transSpin);

        auto* emRow = new QHBoxLayout();
        emRow->addWidget(m_emRSpin, 1); emRow->addWidget(m_emGSpin, 1); emRow->addWidget(m_emBSpin, 1);
        fl->addRow("Emissive HDR:", emRow);

        auto* uvRow = new QHBoxLayout();
        uvRow->addWidget(m_uvXSpin, 1); uvRow->addWidget(m_uvYSpin, 1);
        fl->addRow("UV Tiling:", uvRow);

        rv->addLayout(fl);
        rv->addStretch(1);
        rightScroll->setWidget(rightCard);
        rootH->addWidget(rightScroll);

        refreshSlots();
    }

    void setApplyCallback(ApplyMatCallback cb) { m_onApply = std::move(cb); }

    void refreshSlots() {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || !m_slotCombo) return;
        m_locking = true;
        int prev = std::max(0, m_slotCombo->currentIndex());
        m_slotCombo->clear();
        for (u32 i = 0; i < map->material_count; ++i) {
            const rmj_material& m = map->materials[i];
            QString nm = m.name[0] ? QString::fromUtf8(m.name) : QString("Mat_%1").arg(i);
            m_slotCombo->addItem(QString("[%1] %2").arg(i).arg(nm), i);
        }
        int sel = std::min(prev, std::max(0, m_slotCombo->count() - 1));
        m_slotCombo->setCurrentIndex(sel);
        m_locking = false;
        if (map->material_count > 0) loadSlot(sel);
    }

private:
    void loadSlot(int slotIdx) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || slotIdx < 0 || (u32)slotIdx >= map->material_count) return;
        m_locking = true;
        m_work = map->materials[slotIdx];
        m_nameEdit->setText(m_work.name[0] ? QString::fromUtf8(m_work.name) : QString("M_Slot_%1").arg(slotIdx));
        m_roughSpin->setValue(RMJ_CLAMP(m_work.roughness, 0.04f, 1.0f));
        m_metalSpin->setValue(RMJ_CLAMP(m_work.metallic, 0.0f, 1.0f));
        m_iorSpin->setValue(m_work.ior > 0.5f ? m_work.ior : 1.5f);
        m_transSpin->setValue(m_work.transmission);
        m_emRSpin->setValue(m_work.emission.x);
        m_emGSpin->setValue(m_work.emission.y);
        m_emBSpin->setValue(m_work.emission.z);
        m_uvXSpin->setValue(m_work.uv_scale.x > 0.05f ? m_work.uv_scale.x : 1.0f);
        m_uvYSpin->setValue(m_work.uv_scale.y > 0.05f ? m_work.uv_scale.y : 1.0f);
        m_locking = false;
        syncUiToPreview();
    }

    void readUiIntoWork() {
        if (m_locking) return;
        QByteArray nb = m_nameEdit->text().trimmed().toUtf8();
        if (!nb.isEmpty()) std::snprintf(m_work.name, sizeof(m_work.name), "%s", nb.constData());
        m_work.roughness = (f32)m_roughSpin->value();
        m_work.metallic = (f32)m_metalSpin->value();
        m_work.ior = (f32)m_iorSpin->value();
        m_work.transmission = (f32)m_transSpin->value();
        m_work.emission = rmj_v3((f32)m_emRSpin->value(), (f32)m_emGSpin->value(), (f32)m_emBSpin->value());
        m_work.uv_scale = rmj_vec2{(f32)m_uvXSpin->value(), (f32)m_uvYSpin->value()};
        syncUiToPreview();
    }

    void syncUiToPreview() {
        QColor bc(RMJ_CLAMP((int)(m_work.albedo.x * 255), 0, 255),
                  RMJ_CLAMP((int)(m_work.albedo.y * 255), 0, 255),
                  RMJ_CLAMP((int)(m_work.albedo.z * 255), 0, 255));
        QColor fg = (bc.lightness() > 135) ? QColor(18, 20, 24) : QColor(242, 246, 252);
        m_albedoBtn->setText(QString("RGB(%1, %2, %3)").arg(bc.red()).arg(bc.green()).arg(bc.blue()));
        m_albedoBtn->setStyleSheet(QString("background:%1; color:%2; font-weight:700;").arg(bc.name(), fg.name()));

        QString texInfo = m_work.albedo_tex_id > 0 ? QString("Tex #%1").arg(m_work.albedo_tex_id) : "Procedural";
        m_canvas->setMaterialPreview(m_work, texInfo);
        m_orb->setMaterial(m_work);
    }

    void commitMaterial(bool asNewSlot) {
        readUiIntoWork();
        if (!m_onApply) return;
        u32 slot = (u32)std::max(0, m_slotCombo->currentData().toInt());
        m_onApply(slot, m_work, asNewSlot);
        refreshSlots();
    }

    rmj_engine* m_engine = nullptr;
    rmj_material m_work{};
    bool m_locking = false;
    QComboBox* m_slotCombo = nullptr;
    MaterialOrbPreview* m_orb = nullptr;
    MaterialNodeCanvas* m_canvas = nullptr;
    QLineEdit* m_nameEdit = nullptr;
    QPushButton* m_albedoBtn = nullptr;
    QDoubleSpinBox* m_roughSpin = nullptr;
    QDoubleSpinBox* m_metalSpin = nullptr;
    QDoubleSpinBox* m_iorSpin = nullptr;
    QDoubleSpinBox* m_transSpin = nullptr;
    QDoubleSpinBox* m_uvXSpin = nullptr;
    QDoubleSpinBox* m_uvYSpin = nullptr;
    QDoubleSpinBox* m_emRSpin = nullptr;
    QDoubleSpinBox* m_emGSpin = nullptr;
    QDoubleSpinBox* m_emBSpin = nullptr;
    ApplyMatCallback m_onApply;
};

} // namespace rmj_ui
