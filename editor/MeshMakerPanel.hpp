#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QWidget>
#include <cstdio>
#include <cstring>
#include <functional>

#include "ImportAssetDialog.hpp"
#include "StudioIcons.hpp"
#include "StudioWidgets.hpp"
#include "ramanuj/render/mesh.h"

namespace rmj_ui {

struct ProceduralMeshRequest {
    QString assetName;
    rmj_mesh_asset mesh{};
    int lodChainMode = 1;
    int materialPresetIdx = 0;
    bool spawnIntoScene = true;
    bool staticMobility = true;
};

/**
 * Unreal Engine Modeling-Mode style Procedural Mesh Maker Panel.
 * Compiles real UV-mapped, normal-computed, FIFO-optimized C11 meshes
 * into the level's Custom Mesh Asset Bank & Scene Outliner.
 */
class MeshMakerPanel : public QWidget {
public:
    using CompileCallback = std::function<void(const ProceduralMeshRequest&)>;

    explicit MeshMakerPanel(QWidget* parent = nullptr) : QWidget(parent) {
        std::memset(&m_mesh, 0, sizeof(m_mesh));

        auto* mainH = new QHBoxLayout(this);
        mainH->setContentsMargins(6, 6, 6, 6);
        mainH->setSpacing(10);

        /* Left: Live Procedural Mesh Inspector */
        auto* leftCard = new QFrame(this);
        leftCard->setObjectName("ueSection");
        auto* lv = new QVBoxLayout(leftCard);
        lv->setContentsMargins(6, 6, 6, 6);
        lv->setSpacing(4);

        auto* bar = new QHBoxLayout();
        bar->setSpacing(4);
        auto* hdr = new QLabel("PROCEDURAL MESH PREVIEW", leftCard);
        hdr->setStyleSheet("color: #93c5fd; font-weight: 800; font-size: 10px;");
        bar->addWidget(hdr);
        bar->addStretch(1);

        auto* bShd = new QPushButton("Shaded", leftCard);
        auto* bSw  = new QPushButton("Wire+Shd", leftCard);
        auto* bWir = new QPushButton("Wire", leftCard);
        auto* bNrm = new QPushButton("Normals", leftCard);
        for (auto* b : {bShd, bSw, bWir, bNrm}) b->setCheckable(true);
        bShd->setChecked(true);
        auto setMode = [this, bShd, bSw, bWir, bNrm](MeshPreviewCanvas::PreviewMode m) {
            bShd->setChecked(m == MeshPreviewCanvas::PreviewMode::Shaded);
            bSw->setChecked(m == MeshPreviewCanvas::PreviewMode::ShadedWire);
            bWir->setChecked(m == MeshPreviewCanvas::PreviewMode::Wireframe);
            bNrm->setChecked(m == MeshPreviewCanvas::PreviewMode::Normals);
            m_canvas->setPreviewMode(m);
        };
        connect(bShd, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::Shaded); });
        connect(bSw,  &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::ShadedWire); });
        connect(bWir, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::Wireframe); });
        connect(bNrm, &QPushButton::clicked, this, [setMode]() { setMode(MeshPreviewCanvas::PreviewMode::Normals); });
        bar->addWidget(bShd); bar->addWidget(bSw); bar->addWidget(bWir); bar->addWidget(bNrm);
        lv->addLayout(bar);

        m_canvas = new MeshPreviewCanvas(leftCard);
        m_canvas->setMinimumSize(260, 140);
        lv->addWidget(m_canvas, 1);

        m_statsLbl = new QLabel("-", leftCard);
        m_statsLbl->setStyleSheet("color: #cbd5e1; background: #101319; border: 1px solid #262b38; border-radius: 3px; padding: 4px 6px; font-family: Monospace; font-size: 10px;");
        lv->addWidget(m_statsLbl);
        mainH->addWidget(leftCard, 1);

        /* Right: Scrollable Generator & Build Controls */
        auto* rightScroll = new QScrollArea(this);
        rightScroll->setWidgetResizable(true);
        rightScroll->setFrameShape(QFrame::NoFrame);
        rightScroll->setMinimumWidth(360);
        rightScroll->setMaximumWidth(500);
        auto* rightCard = new QFrame(rightScroll);
        rightCard->setObjectName("ueSection");
        auto* rv = new QVBoxLayout(rightCard);
        rv->setContentsMargins(12, 10, 12, 10);
        rv->setSpacing(8);

        auto* rHdr = new QLabel("Parametric Geometry Generator (C11 Indexed Mesh)", rightCard);
        rHdr->setStyleSheet("color: #e2e8f0; font-weight: 800; font-size: 11px;");
        rv->addWidget(rHdr);

        auto* fl = new QFormLayout();
        fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        fl->setSpacing(5);

        m_typeCombo = new QComboBox(rightCard);
        m_typeCombo->addItem("Architectural Archway", 0);
        m_typeCombo->addItem("Staircase Flight",      1);
        m_typeCombo->addItem("Pillar Cylinder",       2);
        m_typeCombo->addItem("Cone Spire",            3);
        m_typeCombo->addItem("Torus Ring",            4);
        fl->addRow("Mesh Class:", m_typeCombo);

        m_nameEdit = new QLineEdit("SM_Archway", rightCard);
        fl->addRow("Asset Name:", m_nameEdit);

        auto* dimRow = new QHBoxLayout();
        dimRow->setSpacing(4);
        m_paramA = new ScrubDoubleSpinBox(rightCard); m_paramA->setDecimals(1); m_paramA->setRange(0.2, 30.0); m_paramA->setSingleStep(0.1); m_paramA->setValue(3.2); m_paramA->setMinimumWidth(52);
        m_paramB = new ScrubDoubleSpinBox(rightCard); m_paramB->setDecimals(1); m_paramB->setRange(0.1, 30.0); m_paramB->setSingleStep(0.1); m_paramB->setValue(3.6); m_paramB->setMinimumWidth(52);
        m_paramC = new ScrubDoubleSpinBox(rightCard); m_paramC->setDecimals(1); m_paramC->setRange(0.1, 30.0); m_paramC->setSingleStep(0.1); m_paramC->setValue(0.8); m_paramC->setMinimumWidth(52);
        m_segSpin = new QSpinBox(rightCard); m_segSpin->setRange(3, 64); m_segSpin->setValue(16); m_segSpin->setMinimumWidth(46);
        m_lblA = new QLabel("W", rightCard);
        m_lblB = new QLabel("H", rightCard);
        m_lblC = new QLabel("D", rightCard);
        dimRow->addWidget(m_lblA); dimRow->addWidget(m_paramA, 1);
        dimRow->addWidget(m_lblB); dimRow->addWidget(m_paramB, 1);
        dimRow->addWidget(m_lblC); dimRow->addWidget(m_paramC, 1);
        dimRow->addWidget(new QLabel("Seg", rightCard)); dimRow->addWidget(m_segSpin);
        fl->addRow("Dimensions:", dimRow);

        auto* optRow = new QHBoxLayout();
        optRow->setSpacing(6);
        m_lodCombo = new QComboBox(rightCard);
        m_lodCombo->addItem("LOD0 Only", 0);
        m_lodCombo->addItem("LOD0 + 50% LOD1", 1);
        m_lodCombo->addItem("Full LOD0/1/2", 2);
        m_lodCombo->setCurrentIndex(1);

        m_matCombo = new QComboBox(rightCard);
        m_matCombo->addItem("Default Slot 0", 0);
        m_matCombo->addItem("M_ObsidianSlate", 1);
        m_matCombo->addItem("M_BrushedSteel", 2);
        m_matCombo->addItem("M_ChromeMirror", 3);
        m_matCombo->addItem("M_MatteCrimson", 4);
        m_matCombo->addItem("M_AnodizedTeal", 5);
        m_matCombo->addItem("M_BurnishedGold", 6);
        optRow->addWidget(m_lodCombo, 1);
        optRow->addWidget(m_matCombo, 1);
        fl->addRow("LOD & Mat:", optRow);

        m_staticCheck = new QCheckBox("Static Level Collider (uncheck for Dynamic Physics)", rightCard);
        m_staticCheck->setChecked(true);
        fl->addRow("Mobility:", m_staticCheck);
        rv->addLayout(fl);
        rv->addStretch(1);

        auto* btnRow = new QHBoxLayout();
        btnRow->setSpacing(6);
        auto* regBtn = new QPushButton("Compile -> Content Bank", rightCard);
        regBtn->setIcon(makeStudioIcon(StudioIcon::Content));
        connect(regBtn, &QPushButton::clicked, this, [this]() { emitMesh(false); });

        auto* spawnBtn = new QPushButton("Compile && Spawn Actor", rightCard);
        spawnBtn->setObjectName("accentBtn");
        spawnBtn->setIcon(makeStudioIcon(StudioIcon::Mesh3D, Qt::white));
        connect(spawnBtn, &QPushButton::clicked, this, [this]() { emitMesh(true); });
        btnRow->addWidget(regBtn);
        btnRow->addWidget(spawnBtn, 1);
        rv->addLayout(btnRow);
        rightScroll->setWidget(rightCard);
        mainH->addWidget(rightScroll);

        connect(m_typeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
            static const char* names[5] = {"SM_Archway", "SM_Staircase", "SM_Cylinder", "SM_Cone", "SM_Torus"};
            if (idx >= 0 && idx < 5) m_nameEdit->setText(names[idx]);
            if (idx == 0) { m_paramA->setValue(3.2); m_paramB->setValue(3.6); m_paramC->setValue(0.8); m_segSpin->setValue(14); }
            else if (idx == 1) { m_paramA->setValue(2.4); m_paramB->setValue(2.4); m_paramC->setValue(3.6); m_segSpin->setValue(8); }
            else if (idx == 2) { m_paramA->setValue(0.8); m_paramB->setValue(3.0); m_paramC->setValue(1.0); m_segSpin->setValue(24); }
            else if (idx == 3) { m_paramA->setValue(1.0); m_paramB->setValue(2.6); m_paramC->setValue(1.0); m_segSpin->setValue(24); }
            else if (idx == 4) { m_paramA->setValue(1.2); m_paramB->setValue(0.35); m_paramC->setValue(1.0); m_segSpin->setValue(28); }
            rebuildMesh();
        });
        for (auto* sp : {m_paramA, m_paramB, m_paramC}) {
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { rebuildMesh(); });
        }
        connect(m_segSpin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) { rebuildMesh(); });

        rebuildMesh();
    }

    ~MeshMakerPanel() override {
        rmj_mesh_asset_free(&m_mesh);
    }

    void setCompileCallback(CompileCallback cb) { m_onCompile = std::move(cb); }

    bool buildCurrentMesh(rmj_mesh_asset* out) const {
        if (!out) return false;
        int kind = m_typeCombo->currentData().toInt();
        f32 a = (f32)m_paramA->value();
        f32 b = (f32)m_paramB->value();
        f32 c = (f32)m_paramC->value();
        u32 seg = (u32)m_segSpin->value();
        bool ok = false;
        if (kind == 0)      ok = rmj_mesh_build_arch(a, b, c, seg, out);
        else if (kind == 1) ok = rmj_mesh_build_stairs(a, b, c, seg, out);
        else if (kind == 2) ok = rmj_mesh_build_cylinder(a, b, seg, out);
        else if (kind == 3) ok = rmj_mesh_build_cone(a, b, seg, out);
        else                ok = rmj_mesh_build_torus(a, b, seg, RMJ_MAX(8U, seg / 2U), out);
        if (ok) {
            QByteArray nm = m_nameEdit->text().trimmed().toUtf8();
            if (!nm.isEmpty()) std::snprintf(out->name, sizeof(out->name), "%s", nm.constData());
        }
        return ok;
    }

private:
    void rebuildMesh() {
        rmj_mesh_asset_free(&m_mesh);
        if (buildCurrentMesh(&m_mesh)) {
            m_canvas->setPreviewMesh(&m_mesh);
            rmj_vec3 ext = rmj_v3_sub(m_mesh.bounds.max, m_mesh.bounds.min);
            m_statsLbl->setText(
                QString("%1  |  Verts: %2  |  Tris: %3  |  Size: %4m x %5m x %6m")
                    .arg(QString::fromUtf8(m_mesh.name))
                    .arg(m_mesh.vertex_count).arg(m_mesh.index_count / 3U)
                    .arg(ext.x, 0, 'f', 2).arg(ext.y, 0, 'f', 2).arg(ext.z, 0, 'f', 2));
        }
    }

    void emitMesh(bool spawn) {
        if (!m_onCompile) return;
        ProceduralMeshRequest req{};
        req.assetName = m_nameEdit->text().trimmed();
        req.lodChainMode = m_lodCombo->currentData().toInt();
        req.materialPresetIdx = m_matCombo->currentData().toInt();
        req.spawnIntoScene = spawn;
        req.staticMobility = m_staticCheck->isChecked();
        if (buildCurrentMesh(&req.mesh)) {
            m_onCompile(req);
            rmj_mesh_asset_free(&req.mesh);
        }
    }

    rmj_mesh_asset m_mesh{};
    MeshPreviewCanvas* m_canvas = nullptr;
    QLabel* m_statsLbl = nullptr;
    QComboBox* m_typeCombo = nullptr;
    QLineEdit* m_nameEdit = nullptr;
    QDoubleSpinBox* m_paramA = nullptr;
    QDoubleSpinBox* m_paramB = nullptr;
    QDoubleSpinBox* m_paramC = nullptr;
    QSpinBox* m_segSpin = nullptr;
    QLabel* m_lblA = nullptr;
    QLabel* m_lblB = nullptr;
    QLabel* m_lblC = nullptr;
    QComboBox* m_lodCombo = nullptr;
    QComboBox* m_matCombo = nullptr;
    QCheckBox* m_staticCheck = nullptr;
    CompileCallback m_onCompile;
};

} // namespace rmj_ui
