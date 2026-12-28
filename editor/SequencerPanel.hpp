#pragma once

#include <QWidget>

#include <functional>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QTimer;
class TimelineCanvas;

extern "C" {
#include "ramanuj/editor/editor.h"
#include "ramanuj/sequencer/seq_binder.h"
}

class SequencerPanel : public QWidget {
    Q_OBJECT
public:
    explicit SequencerPanel(rmj_editor* ed,
                            std::function<rmj_entity_uuid()> selectedEntityFn,
                            std::function<void(const QString&)> logFn,
                            QWidget* parent = nullptr);
    ~SequencerPanel() override;

    rmj_seq_authoring* authoring() const { return m_doc; }
    float currentTime() const { return m_time; }
    void setCurrentTime(float t, bool evaluate = true);

    int selectedTrack() const { return m_selTrack; }
    int selectedKey() const { return m_selKey; }
    void selectTrackAndKey(int trackIdx, int keyIdx);
    void moveSelectedKey(int trackIdx, int keyIdx, float newTime);
    void commitKeyDrag(float newTime);

signals:
    void poseApplied();

private slots:
    void onPlay();
    void onPause();
    void onStop();
    void onLoopToggled(bool checked);
    void onRateChanged(double val);
    void onDurationChanged(double val);
    void onZoomChanged(double val);
    void onPlayTick();

    void onAddTrack();
    void onRemoveTrack();
    void onAddKeyAtPlayhead();
    void onDeleteKey();
    void onBindSelectedEntity();
    void onSampleSelectedEntity();
    void onApplyPoseToSelected();

    void onSaveRseq();
    void onLoadRseq();
    void onKeyInspectorEdited();

private:
    void buildUi();
    void rebuildAsset();
    void refreshCanvas();
    void refreshKeyInspector();
    void updateTimeLabel();
    void evaluateScrub();
    void clearBaked();

    static void cbCamera(void* ud, rmj_u64 camId, const rmj_seq_camera_state* cam);
    static void cbAnim(void* ud, const rmj_seq_anim_eval* anim);
    static void cbFacial(void* ud, const rmj_seq_facial_eval* facial);
    static void cbAudio(void* ud, const rmj_seq_trigger* trig);
    static void cbVfx(void* ud, const rmj_seq_trigger* trig);

    rmj_editor*                         m_ed = nullptr;
    std::function<rmj_entity_uuid()>    m_getSelected;
    std::function<void(const QString&)> m_log;

    rmj_seq_authoring* m_doc = nullptr;
    rmj_seq_asset*     m_asset = nullptr;
    rmj_seq_player*    m_player = nullptr;
    rmj_seq_binder*    m_binder = nullptr;

    float m_time = 0.0f;
    float m_rate = 1.0f;
    bool  m_looping = false;
    bool  m_playing = false;
    bool  m_updatingInspector = false;
    int   m_selTrack = -1;
    int   m_selKey = -1;

    rmj_u64 m_lastCamId = 0ULL;
    rmj_seq_camera_state m_lastCam{};
    bool    m_hasLastCam = false;
    rmj_f32 m_lastFacialW = 0.0f;
    rmj_u32 m_lastFacialCh = 0U;

    QTimer*         m_playTimer = nullptr;
    QLabel*         m_timeLabel = nullptr;
    QLabel*         m_evalLabel = nullptr;
    QCheckBox*      m_loopCheck = nullptr;
    QDoubleSpinBox* m_rateSpin = nullptr;
    QDoubleSpinBox* m_durSpin = nullptr;
    QDoubleSpinBox* m_zoomSpin = nullptr;

    QComboBox*      m_addTypeCombo = nullptr;
    QLineEdit*      m_addNameEdit = nullptr;
    QLineEdit*      m_addTargetEdit = nullptr;
    QSpinBox*       m_addChannelSpin = nullptr;

    QScrollArea*    m_scroll = nullptr;
    TimelineCanvas* m_canvas = nullptr;

    /* Selected key inspector controls */
    QWidget*        m_keyBar = nullptr;
    QLabel*         m_keyInfoLabel = nullptr;
    QDoubleSpinBox* m_keyTimeSpin = nullptr;
    QComboBox*      m_keyInterpCombo = nullptr;
    QDoubleSpinBox* m_valA = nullptr;
    QDoubleSpinBox* m_valB = nullptr;
    QDoubleSpinBox* m_valC = nullptr;
    QDoubleSpinBox* m_valD = nullptr;
    QLineEdit*      m_valIdEdit = nullptr;
    QLabel*         m_valALabel = nullptr;
    QLabel*         m_valBLabel = nullptr;
    QLabel*         m_valCLabel = nullptr;
    QLabel*         m_valDLabel = nullptr;
    QLabel*         m_valIdLabel = nullptr;
};
