#pragma once

#include <QWidget>

#include <functional>
#include <vector>

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QSpinBox;
class QVBoxLayout;

extern "C" {
#include "ramanuj/human/digital_human.h"
}

class FacialRigPanel : public QWidget {
    Q_OBJECT
public:
    explicit FacialRigPanel(std::function<void(const QString&)> logFn,
                            QWidget* parent = nullptr);
    ~FacialRigPanel() override;

    rmj_facs_rig* rig() const { return m_rig; }
    float auWeight(rmj_u32 auId) const;

signals:
    void keyAuRequested(rmj_u32 auId, float weight);

public slots:
    void onSequencerFacial(rmj_u32 channelId, float weight);

private slots:
    void onAddBinding();
    void onRemoveBinding();
    void onAddCorrective();
    void onRemoveCorrective();
    void onResetWeights();
    void onKeySelectedAu();
    void onSavePreset();
    void onLoadPreset();

private:
    struct BindingEntry {
        rmj_u32 auId = 0U;
        rmj_u32 targetIdx = 0U;
        float   scale = 1.0f;
    };
    struct CorrectiveEntry {
        rmj_u32 auA = 0U;
        rmj_u32 auB = 1U;
        rmj_u32 targetIdx = 0U;
        float   scale = 1.0f;
    };

    void buildUi();
    void rebuildRig();
    void rebuildSliders();
    void rebuildBindingLists();
    void evaluateOutputs();

    std::function<void(const QString&)> m_log;
    rmj_facs_rig* m_rig = nullptr;

    std::vector<BindingEntry>    m_bindings;
    std::vector<CorrectiveEntry> m_correctives;
    std::vector<float>           m_auWeights;
    std::vector<float>           m_targetWeights;
    std::vector<QDoubleSpinBox*> m_auSpins;
    bool                         m_updatingUi = false;

    QCheckBox*      m_syncSeqCheck = nullptr;
    QSpinBox*       m_auCountSpin = nullptr;
    QSpinBox*       m_targetCountSpin = nullptr;
    QSpinBox*       m_bindAuSpin = nullptr;
    QSpinBox*       m_bindTargetSpin = nullptr;
    QDoubleSpinBox* m_bindScaleSpin = nullptr;
    QListWidget*    m_bindList = nullptr;

    QSpinBox*       m_corrAuASpin = nullptr;
    QSpinBox*       m_corrAuBSpin = nullptr;
    QSpinBox*       m_corrTargetSpin = nullptr;
    QDoubleSpinBox* m_corrScaleSpin = nullptr;
    QListWidget*    m_corrList = nullptr;

    QWidget*        m_slidersRoot = nullptr;
    QVBoxLayout*    m_slidersLayout = nullptr;
    QLabel*         m_outputLabel = nullptr;
};
