#pragma once

#include <QElapsedTimer>
#include <QWidget>

#include <functional>
#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QTimer;
class CurveEditorWidget;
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
    rmj_seq_binder*    binder() const { return m_binder; }
    float currentTime() const { return m_time; }
    void setCurrentTime(float t, bool evaluate = true);

    int selectedTrack() const { return m_selTrack; }
    int selectedKey() const { return m_selKey; }
    void selectTrackAndKey(int trackIdx, int keyIdx);
    void moveSelectedKey(int trackIdx, int keyIdx, float newTime);
    void commitKeyDrag(float newTime);
    void pushUndoSnapshot();
    void updateKeyTangentLive(int trackIdx, int keyIdx, float inTan, float outTan);
    void commitCurveTangentEdit();

signals:
    void poseApplied();
    void cameraPreviewUpdated(bool active, rmj_vec3 pos, rmj_quat rot, float fovYRad);
    void facialEvaluated(rmj_u32 channelId, float weight);

public slots:
    void addFacialKey(rmj_u32 channelId, float weight);

private slots:
    void onPlay();
    void onPause();
    void onStop();
    void onLoopToggled(bool checked);
    void onPreviewCamToggled(bool checked);
    void onRateChanged(double val);
    void onDurationChanged(double val);
    void onZoomChanged(double val);
    void onPlayTick();

    void onUndo();
    void onRedo();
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
    void refreshCurveEditor();
    void updateUndoButtons();
    void updateTimeLabel();
    void evaluateScrub();
    void clearBaked();
    void restoreSnapshot(const std::vector<rmj_u8>& bytes);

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

    std::vector<std::vector<rmj_u8>> m_undoStack;
    std::vector<std::vector<rmj_u8>> m_redoStack;
    static constexpr size_t kMaxUndoSnapshots = 64U;

    QElapsedTimer m_elapsed;
    bool          m_elapsedStarted = false;

    float m_time = 0.0f;
    float m_rate = 1.0f;
    bool  m_looping = false;
    bool  m_playing = false;
    bool  m_updatingInspector = false;
    bool  m_dragSnapshotSaved = false;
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
    QCheckBox*      m_previewCamCheck = nullptr;
    QPushButton*    m_undoBtn = nullptr;
    QPushButton*    m_redoBtn = nullptr;
    QDoubleSpinBox* m_rateSpin = nullptr;
    QDoubleSpinBox* m_durSpin = nullptr;
    QDoubleSpinBox* m_zoomSpin = nullptr;

    QComboBox*      m_addTypeCombo = nullptr;
    QLineEdit*      m_addNameEdit = nullptr;
    QLineEdit*      m_addTargetEdit = nullptr;
    QSpinBox*       m_addChannelSpin = nullptr;

    QScrollArea*       m_scroll = nullptr;
    TimelineCanvas*    m_canvas = nullptr;
    CurveEditorWidget* m_curve = nullptr;

    /* Selected key inspector controls (full 8-track property coverage) */
    QWidget*        m_keyBar = nullptr;
    QLabel*         m_keyInfoLabel = nullptr;
    QDoubleSpinBox* m_keyTimeSpin = nullptr;
    QComboBox*      m_keyInterpCombo = nullptr;

    QLabel*         m_valALabel = nullptr; QDoubleSpinBox* m_valA = nullptr;
    QLabel*         m_valBLabel = nullptr; QDoubleSpinBox* m_valB = nullptr;
    QLabel*         m_valCLabel = nullptr; QDoubleSpinBox* m_valC = nullptr;
    QLabel*         m_valDLabel = nullptr; QDoubleSpinBox* m_valD = nullptr;
    QLabel*         m_valELabel = nullptr; QDoubleSpinBox* m_valE = nullptr;
    QLabel*         m_valFLabel = nullptr; QDoubleSpinBox* m_valF = nullptr;
    QLabel*         m_valGLabel = nullptr; QDoubleSpinBox* m_valG = nullptr;
    QLabel*         m_valHLabel = nullptr; QDoubleSpinBox* m_valH = nullptr;
    QLabel*         m_valILabel = nullptr; QDoubleSpinBox* m_valI = nullptr;
    QLabel*         m_valIdLabel = nullptr; QLineEdit*     m_valIdEdit = nullptr;
    QCheckBox*      m_valBoolCheck = nullptr;
};
