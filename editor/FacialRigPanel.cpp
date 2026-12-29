#include "FacialRigPanel.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

FacialRigPanel::FacialRigPanel(std::function<void(const QString&)> logFn,
                               QWidget* parent)
    : QWidget(parent), m_log(std::move(logFn)) {
    m_auWeights.assign(8U, 0.0f);
    m_targetWeights.assign(8U, 0.0f);
    buildUi();
    rebuildRig();
    rebuildSliders();
    rebuildBindingLists();
    evaluateOutputs();
}

FacialRigPanel::~FacialRigPanel() {
    if (m_rig) {
        rmj_facs_rig_destroy(m_rig);
        m_rig = nullptr;
    }
}

float FacialRigPanel::auWeight(rmj_u32 auId) const {
    return (auId < m_auWeights.size()) ? m_auWeights[auId] : 0.0f;
}

void FacialRigPanel::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    /* Top bar: topology sizing, Sequencer sync, presets */
    auto* top = new QHBoxLayout();
    m_auCountSpin = new QSpinBox(this);
    m_auCountSpin->setRange(1, 128);
    m_auCountSpin->setValue(static_cast<int>(m_auWeights.size()));
    m_auCountSpin->setPrefix("AUs ");
    connect(m_auCountSpin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int n) {
        m_auWeights.resize(static_cast<size_t>(n), 0.0f);
        rebuildRig();
        rebuildSliders();
        evaluateOutputs();
    });

    m_targetCountSpin = new QSpinBox(this);
    m_targetCountSpin->setRange(1, 256);
    m_targetCountSpin->setValue(static_cast<int>(m_targetWeights.size()));
    m_targetCountSpin->setPrefix("Targets ");
    connect(m_targetCountSpin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int n) {
        m_targetWeights.resize(static_cast<size_t>(n), 0.0f);
        rebuildRig();
        evaluateOutputs();
    });

    m_syncSeqCheck = new QCheckBox("Sync from Sequencer", this);
    m_syncSeqCheck->setChecked(true);

    auto* keyBtn   = new QPushButton("Key AU to Seq", this);
    auto* resetBtn = new QPushButton("Zero AUs", this);
    auto* saveBtn  = new QPushButton("Save Preset", this);
    auto* loadBtn  = new QPushButton("Load Preset", this);
    connect(keyBtn,   &QPushButton::clicked, this, &FacialRigPanel::onKeySelectedAu);
    connect(resetBtn, &QPushButton::clicked, this, &FacialRigPanel::onResetWeights);
    connect(saveBtn,  &QPushButton::clicked, this, &FacialRigPanel::onSavePreset);
    connect(loadBtn,  &QPushButton::clicked, this, &FacialRigPanel::onLoadPreset);

    top->addWidget(m_auCountSpin);
    top->addWidget(m_targetCountSpin);
    top->addWidget(m_syncSeqCheck);
    top->addWidget(keyBtn);
    top->addWidget(resetBtn);
    top->addStretch(1);
    top->addWidget(saveBtn);
    top->addWidget(loadBtn);
    root->addLayout(top);

    /* Body split: AU sliders | Bindings & Correctives */
    auto* body = new QHBoxLayout();

    auto* sliderBox = new QGroupBox("Action Unit Weights", this);
    auto* sliderBoxL = new QVBoxLayout(sliderBox);
    auto* sliderScroll = new QScrollArea(sliderBox);
    sliderScroll->setWidgetResizable(true);
    m_slidersRoot = new QWidget(sliderScroll);
    m_slidersLayout = new QVBoxLayout(m_slidersRoot);
    m_slidersLayout->setAlignment(Qt::AlignTop);
    sliderScroll->setWidget(m_slidersRoot);
    sliderBoxL->addWidget(sliderScroll);
    body->addWidget(sliderBox, 2);

    auto* mapCol = new QVBoxLayout();

    auto* bindBox = new QGroupBox("AU -> Morph Target Bindings", this);
    auto* bindL = new QVBoxLayout(bindBox);
    auto* bindRow = new QHBoxLayout();
    m_bindAuSpin = new QSpinBox(bindBox); m_bindAuSpin->setRange(0, 127); m_bindAuSpin->setPrefix("AU");
    m_bindTargetSpin = new QSpinBox(bindBox); m_bindTargetSpin->setRange(0, 255); m_bindTargetSpin->setPrefix("T");
    m_bindScaleSpin = new QDoubleSpinBox(bindBox); m_bindScaleSpin->setRange(-4.0, 4.0); m_bindScaleSpin->setSingleStep(0.1); m_bindScaleSpin->setValue(1.0);
    auto* addBindBtn = new QPushButton("+", bindBox); addBindBtn->setMaximumWidth(28);
    auto* rmBindBtn  = new QPushButton("-", bindBox); rmBindBtn->setMaximumWidth(28);
    connect(addBindBtn, &QPushButton::clicked, this, &FacialRigPanel::onAddBinding);
    connect(rmBindBtn,  &QPushButton::clicked, this, &FacialRigPanel::onRemoveBinding);
    bindRow->addWidget(m_bindAuSpin);
    bindRow->addWidget(m_bindTargetSpin);
    bindRow->addWidget(m_bindScaleSpin);
    bindRow->addWidget(addBindBtn);
    bindRow->addWidget(rmBindBtn);
    m_bindList = new QListWidget(bindBox);
    bindL->addLayout(bindRow);
    bindL->addWidget(m_bindList);
    mapCol->addWidget(bindBox);

    auto* corrBox = new QGroupBox("Corrective Combos (AU_A * AU_B -> Target)", this);
    auto* corrL = new QVBoxLayout(corrBox);
    auto* corrRow = new QHBoxLayout();
    m_corrAuASpin = new QSpinBox(corrBox); m_corrAuASpin->setRange(0, 127); m_corrAuASpin->setPrefix("A");
    m_corrAuBSpin = new QSpinBox(corrBox); m_corrAuBSpin->setRange(0, 127); m_corrAuBSpin->setPrefix("B");
    m_corrTargetSpin = new QSpinBox(corrBox); m_corrTargetSpin->setRange(0, 255); m_corrTargetSpin->setPrefix("T");
    m_corrScaleSpin = new QDoubleSpinBox(corrBox); m_corrScaleSpin->setRange(-4.0, 4.0); m_corrScaleSpin->setSingleStep(0.1); m_corrScaleSpin->setValue(1.0);
    auto* addCorrBtn = new QPushButton("+", corrBox); addCorrBtn->setMaximumWidth(28);
    auto* rmCorrBtn  = new QPushButton("-", corrBox); rmCorrBtn->setMaximumWidth(28);
    connect(addCorrBtn, &QPushButton::clicked, this, &FacialRigPanel::onAddCorrective);
    connect(rmCorrBtn,  &QPushButton::clicked, this, &FacialRigPanel::onRemoveCorrective);
    corrRow->addWidget(m_corrAuASpin);
    corrRow->addWidget(m_corrAuBSpin);
    corrRow->addWidget(m_corrTargetSpin);
    corrRow->addWidget(m_corrScaleSpin);
    corrRow->addWidget(addCorrBtn);
    corrRow->addWidget(rmCorrBtn);
    m_corrList = new QListWidget(corrBox);
    corrL->addLayout(corrRow);
    corrL->addWidget(m_corrList);
    mapCol->addWidget(corrBox);

    body->addLayout(mapCol, 3);
    root->addLayout(body, 1);

    m_outputLabel = new QLabel("Active morph outputs: (none)", this);
    m_outputLabel->setWordWrap(true);
    m_outputLabel->setStyleSheet("color: #9ecbff; font-family: monospace;");
    root->addWidget(m_outputLabel);
}

void FacialRigPanel::rebuildRig() {
    if (m_rig) {
        rmj_facs_rig_destroy(m_rig);
        m_rig = nullptr;
    }
    const rmj_u32 auCnt = static_cast<rmj_u32>(m_auWeights.size());
    const rmj_u32 tCnt = static_cast<rmj_u32>(m_targetWeights.size());

    std::vector<rmj_facs_binding> bs;
    for (const auto& b : m_bindings) {
        if (b.auId < auCnt && b.targetIdx < tCnt && std::isfinite(b.scale)) {
            bs.push_back({ b.auId, b.targetIdx, b.scale });
        }
    }
    std::vector<rmj_facs_corrective> cs;
    for (const auto& c : m_correctives) {
        if (c.auA < auCnt && c.auB < auCnt && c.targetIdx < tCnt && std::isfinite(c.scale)) {
            cs.push_back({ c.auA, c.auB, c.targetIdx, c.scale });
        }
    }

    rmj_facs_rig_desc d{};
    d.struct_size = static_cast<rmj_u32>(sizeof(d));
    d.alloc = rmj_memory_default_allocator();
    d.au_count = auCnt;
    d.target_count = tCnt;
    d.min_weight = 0.0f;
    d.max_weight = 1.0f;
    d.bindings = bs.empty() ? nullptr : bs.data();
    d.binding_count = static_cast<rmj_u32>(bs.size());
    d.correctives = cs.empty() ? nullptr : cs.data();
    d.corrective_count = static_cast<rmj_u32>(cs.size());
    const rmj_result r = rmj_facs_rig_create(&d, &m_rig);
    if (!rmj_result_is_ok(r) && m_log) {
        m_log(QString("FacialRig: rebuild failed (%1)").arg(rmj_result_str(r)));
    }
}

void FacialRigPanel::rebuildSliders() {
    while (QLayoutItem* it = m_slidersLayout->takeAt(0)) {
        if (QWidget* w = it->widget()) w->deleteLater();
        delete it;
    }
    m_auSpins.clear();
    m_auSpins.reserve(m_auWeights.size());

    for (size_t i = 0; i < m_auWeights.size(); ++i) {
        auto* rowW = new QWidget(m_slidersRoot);
        auto* row = new QHBoxLayout(rowW);
        row->setContentsMargins(0, 1, 0, 1);
        auto* lbl = new QLabel(QString("AU%1").arg(i, 2, 10, QChar('0')), rowW);
        lbl->setMinimumWidth(38);
        auto* slider = new QSlider(Qt::Horizontal, rowW);
        slider->setRange(0, 100);
        slider->setValue(static_cast<int>(std::lround(m_auWeights[i] * 100.0f)));
        auto* spin = new QDoubleSpinBox(rowW);
        spin->setRange(0.0, 1.0);
        spin->setSingleStep(0.05);
        spin->setDecimals(2);
        spin->setValue(static_cast<double>(m_auWeights[i]));
        spin->setMaximumWidth(64);

        const size_t idx = i;
        connect(slider, &QSlider::valueChanged, this, [this, idx, spin](int v) {
            if (m_updatingUi) return;
            const float f = static_cast<float>(v) * 0.01f;
            m_auWeights[idx] = f;
            m_updatingUi = true;
            spin->setValue(static_cast<double>(f));
            m_updatingUi = false;
            evaluateOutputs();
        });
        connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, idx, slider](double v) {
            if (m_updatingUi) return;
            const float f = static_cast<float>(std::clamp(v, 0.0, 1.0));
            m_auWeights[idx] = f;
            m_updatingUi = true;
            slider->setValue(static_cast<int>(std::lround(f * 100.0f)));
            m_updatingUi = false;
            evaluateOutputs();
        });

        row->addWidget(lbl);
        row->addWidget(slider, 1);
        row->addWidget(spin);
        m_slidersLayout->addWidget(rowW);
        m_auSpins.push_back(spin);
    }
}

void FacialRigPanel::rebuildBindingLists() {
    m_bindList->clear();
    for (const auto& b : m_bindings) {
        m_bindList->addItem(QString("AU%1 -> Target %2 (x%3)")
                                .arg(b.auId, 2, 10, QChar('0'))
                                .arg(b.targetIdx)
                                .arg(static_cast<double>(b.scale), 0, 'f', 2));
    }
    m_corrList->clear();
    for (const auto& c : m_correctives) {
        m_corrList->addItem(QString("AU%1 * AU%2 -> Target %3 (x%4)")
                                .arg(c.auA, 2, 10, QChar('0'))
                                .arg(c.auB, 2, 10, QChar('0'))
                                .arg(c.targetIdx)
                                .arg(static_cast<double>(c.scale), 0, 'f', 2));
    }
}

void FacialRigPanel::evaluateOutputs() {
    if (!m_rig || m_targetWeights.empty()) return;
    std::fill(m_targetWeights.begin(), m_targetWeights.end(), 0.0f);
    const rmj_result r = rmj_facs_rig_evaluate(
        m_rig, m_auWeights.data(), static_cast<rmj_u32>(m_auWeights.size()),
        m_targetWeights.data(), static_cast<rmj_u32>(m_targetWeights.size()));
    if (!rmj_result_is_ok(r)) {
        m_outputLabel->setText(QString("Evaluation error: %1").arg(rmj_result_str(r)));
        return;
    }
    QStringList active;
    for (size_t i = 0; i < m_targetWeights.size(); ++i) {
        if (std::fabs(m_targetWeights[i]) > 1e-4f) {
            active << QString("T%1=%2").arg(i).arg(static_cast<double>(m_targetWeights[i]), 0, 'f', 2);
        }
    }
    m_outputLabel->setText(active.isEmpty()
        ? QStringLiteral("Active morph outputs: (all zero)")
        : QString("Active morph outputs: %1").arg(active.join(", ")));
}

void FacialRigPanel::onSequencerFacial(rmj_u32 channelId, float weight) {
    if (!m_syncSeqCheck || !m_syncSeqCheck->isChecked()) return;
    if (channelId >= m_auWeights.size()) return;
    const float w = std::clamp(weight, 0.0f, 1.0f);
    m_auWeights[channelId] = w;
    if (channelId < m_auSpins.size() && m_auSpins[channelId]) {
        m_updatingUi = true;
        m_auSpins[channelId]->setValue(static_cast<double>(w));
        if (QWidget* row = m_auSpins[channelId]->parentWidget()) {
            if (auto* sl = row->findChild<QSlider*>()) {
                sl->setValue(static_cast<int>(std::lround(w * 100.0f)));
            }
        }
        m_updatingUi = false;
    }
    evaluateOutputs();
}

void FacialRigPanel::onAddBinding() {
    m_bindings.push_back({
        static_cast<rmj_u32>(m_bindAuSpin->value()),
        static_cast<rmj_u32>(m_bindTargetSpin->value()),
        static_cast<float>(m_bindScaleSpin->value())
    });
    rebuildRig();
    rebuildBindingLists();
    evaluateOutputs();
}

void FacialRigPanel::onRemoveBinding() {
    const int row = m_bindList->currentRow();
    if (row < 0 || static_cast<size_t>(row) >= m_bindings.size()) return;
    m_bindings.erase(m_bindings.begin() + row);
    rebuildRig();
    rebuildBindingLists();
    evaluateOutputs();
}

void FacialRigPanel::onAddCorrective() {
    m_correctives.push_back({
        static_cast<rmj_u32>(m_corrAuASpin->value()),
        static_cast<rmj_u32>(m_corrAuBSpin->value()),
        static_cast<rmj_u32>(m_corrTargetSpin->value()),
        static_cast<float>(m_corrScaleSpin->value())
    });
    rebuildRig();
    rebuildBindingLists();
    evaluateOutputs();
}

void FacialRigPanel::onRemoveCorrective() {
    const int row = m_corrList->currentRow();
    if (row < 0 || static_cast<size_t>(row) >= m_correctives.size()) return;
    m_correctives.erase(m_correctives.begin() + row);
    rebuildRig();
    rebuildBindingLists();
    evaluateOutputs();
}

void FacialRigPanel::onResetWeights() {
    std::fill(m_auWeights.begin(), m_auWeights.end(), 0.0f);
    rebuildSliders();
    evaluateOutputs();
}

void FacialRigPanel::onKeySelectedAu() {
    const rmj_u32 auId = static_cast<rmj_u32>(m_bindAuSpin->value());
    emit keyAuRequested(auId, auWeight(auId));
}

void FacialRigPanel::onSavePreset() {
    const QString path = QFileDialog::getSaveFileName(this, "Save FACS Preset", {}, "FACS Preset (*.json)");
    if (path.isEmpty()) return;
    QJsonObject obj;
    obj["au_count"] = static_cast<int>(m_auWeights.size());
    obj["target_count"] = static_cast<int>(m_targetWeights.size());
    QJsonArray ws;
    for (float w : m_auWeights) ws.append(static_cast<double>(w));
    obj["au_weights"] = ws;
    QJsonArray bs;
    for (const auto& b : m_bindings) {
        QJsonObject bo;
        bo["au"] = static_cast<int>(b.auId);
        bo["target"] = static_cast<int>(b.targetIdx);
        bo["scale"] = static_cast<double>(b.scale);
        bs.append(bo);
    }
    obj["bindings"] = bs;
    QJsonArray cs;
    for (const auto& c : m_correctives) {
        QJsonObject co;
        co["au_a"] = static_cast<int>(c.auA);
        co["au_b"] = static_cast<int>(c.auB);
        co["target"] = static_cast<int>(c.targetIdx);
        co["scale"] = static_cast<double>(c.scale);
        cs.append(co);
    }
    obj["correctives"] = cs;

    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        QMessageBox::warning(this, "Save Failed", "Cannot open file for writing.");
        return;
    }
    f.write(QJsonDocument(obj).toJson(QJsonDocument::Indented));
    if (m_log) m_log(QString("FacialRig: saved preset %1").arg(path));
}

void FacialRigPanel::onLoadPreset() {
    const QString path = QFileDialog::getOpenFileName(this, "Load FACS Preset", {}, "FACS Preset (*.json)");
    if (path.isEmpty()) return;
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        QMessageBox::warning(this, "Load Failed", "Cannot open file for reading.");
        return;
    }
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll());
    if (!doc.isObject()) {
        QMessageBox::warning(this, "Load Failed", "Invalid JSON preset.");
        return;
    }
    const QJsonObject obj = doc.object();
    const int auCnt = std::clamp(obj["au_count"].toInt(8), 1, 128);
    const int tCnt = std::clamp(obj["target_count"].toInt(8), 1, 256);
    m_auCountSpin->blockSignals(true);
    m_targetCountSpin->blockSignals(true);
    m_auCountSpin->setValue(auCnt);
    m_targetCountSpin->setValue(tCnt);
    m_auCountSpin->blockSignals(false);
    m_targetCountSpin->blockSignals(false);

    m_auWeights.assign(static_cast<size_t>(auCnt), 0.0f);
    m_targetWeights.assign(static_cast<size_t>(tCnt), 0.0f);
    const QJsonArray ws = obj["au_weights"].toArray();
    for (int i = 0; i < ws.size() && i < auCnt; ++i) {
        m_auWeights[static_cast<size_t>(i)] = static_cast<float>(std::clamp(ws[i].toDouble(0.0), 0.0, 1.0));
    }
    m_bindings.clear();
    for (const QJsonValue& v : obj["bindings"].toArray()) {
        const QJsonObject bo = v.toObject();
        m_bindings.push_back({
            static_cast<rmj_u32>(std::max(0, bo["au"].toInt(0))),
            static_cast<rmj_u32>(std::max(0, bo["target"].toInt(0))),
            static_cast<float>(bo["scale"].toDouble(1.0))
        });
    }
    m_correctives.clear();
    for (const QJsonValue& v : obj["correctives"].toArray()) {
        const QJsonObject co = v.toObject();
        m_correctives.push_back({
            static_cast<rmj_u32>(std::max(0, co["au_a"].toInt(0))),
            static_cast<rmj_u32>(std::max(0, co["au_b"].toInt(1))),
            static_cast<rmj_u32>(std::max(0, co["target"].toInt(0))),
            static_cast<float>(co["scale"].toDouble(1.0))
        });
    }
    rebuildRig();
    rebuildSliders();
    rebuildBindingLists();
    evaluateOutputs();
    if (m_log) m_log(QString("FacialRig: loaded preset %1").arg(path));
}
