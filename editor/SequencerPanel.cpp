#include "SequencerPanel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

constexpr int kHeaderWidth = 200;
constexpr int kRulerHeight = 28;
constexpr int kLaneHeight  = 28;
constexpr int kMinTimelineW = 600;

QString trackTypeLabel(rmj_seq_track_type t) {
    switch (t) {
        case RMJ_SEQ_TRACK_CAMERA_RIG: return QStringLiteral("Camera Rig");
        case RMJ_SEQ_TRACK_CAMERA_CUT: return QStringLiteral("Camera Cut");
        case RMJ_SEQ_TRACK_TRANSFORM:  return QStringLiteral("Transform");
        case RMJ_SEQ_TRACK_ANIMATION:  return QStringLiteral("Animation");
        case RMJ_SEQ_TRACK_FACIAL:     return QStringLiteral("Facial");
        case RMJ_SEQ_TRACK_AUDIO:      return QStringLiteral("Audio");
        case RMJ_SEQ_TRACK_VFX:        return QStringLiteral("VFX");
        case RMJ_SEQ_TRACK_EVENT:      return QStringLiteral("Event");
    }
    return QStringLiteral("Unknown");
}

QColor trackTypeColor(rmj_seq_track_type t) {
    switch (t) {
        case RMJ_SEQ_TRACK_CAMERA_RIG: return QColor(0x4d, 0xa3, 0xff);
        case RMJ_SEQ_TRACK_CAMERA_CUT: return QColor(0x7f, 0x6b, 0xff);
        case RMJ_SEQ_TRACK_TRANSFORM:  return QColor(0x3a, 0xd2, 0x9f);
        case RMJ_SEQ_TRACK_ANIMATION:  return QColor(0xf5, 0xa6, 0x23);
        case RMJ_SEQ_TRACK_FACIAL:     return QColor(0xe8, 0x6a, 0xd0);
        case RMJ_SEQ_TRACK_AUDIO:      return QColor(0x48, 0xd1, 0xcc);
        case RMJ_SEQ_TRACK_VFX:        return QColor(0xff, 0x6b, 0x6b);
        case RMJ_SEQ_TRACK_EVENT:      return QColor(0xff, 0xd9, 0x3d);
    }
    return QColor(0x9a, 0xa0, 0xb0);
}

rmj_u64 parseU64Text(const QString& s, bool* outOk = nullptr) {
    const QString trimmed = s.trimmed();
    if (trimmed.isEmpty()) {
        if (outOk) *outOk = true;
        return 0ULL;
    }
    bool ok = false;
    qulonglong v = trimmed.startsWith("0x", Qt::CaseInsensitive)
        ? trimmed.mid(2).toULongLong(&ok, 16)
        : trimmed.toULongLong(&ok, 10);
    if (outOk) *outOk = ok;
    return static_cast<rmj_u64>(v);
}

rmj_seq_key defaultKeyForType(rmj_seq_track_type t, float timeSec) {
    rmj_seq_key k;
    std::memset(&k, 0, sizeof(k));
    k.time = timeSec;
    switch (t) {
        case RMJ_SEQ_TRACK_CAMERA_RIG:
            k.interp = RMJ_SEQ_INTERP_CUBIC;
            k.data.camera.pos = rmj_v3(0.0f, 2.0f, 6.0f);
            k.data.camera.rot = rmj_quat_id();
            k.data.camera.fov_y_rad = 1.0472f; /* 60 deg */
            k.data.camera.focus_dist = 5.0f;
            k.data.camera.aperture = 2.8f;
            break;
        case RMJ_SEQ_TRACK_CAMERA_CUT:
            k.interp = RMJ_SEQ_INTERP_STEP;
            k.data.camera_cut_id = 1ULL;
            break;
        case RMJ_SEQ_TRACK_TRANSFORM:
            k.interp = RMJ_SEQ_INTERP_LINEAR;
            k.data.transform = rmj_transform_id();
            break;
        case RMJ_SEQ_TRACK_ANIMATION:
            k.interp = RMJ_SEQ_INTERP_STEP;
            k.data.anim.clip_asset_id = 0ULL;
            k.data.anim.clip_offset = 0.0f;
            k.data.anim.play_rate = 1.0f;
            k.data.anim.weight = 1.0f;
            k.data.anim.looping = true;
            break;
        case RMJ_SEQ_TRACK_FACIAL:
            k.interp = RMJ_SEQ_INTERP_LINEAR;
            k.data.facial_weight = 0.0f;
            break;
        case RMJ_SEQ_TRACK_AUDIO:
            k.interp = RMJ_SEQ_INTERP_STEP;
            k.data.audio.gain = 1.0f;
            break;
        case RMJ_SEQ_TRACK_VFX:
            k.interp = RMJ_SEQ_INTERP_STEP;
            k.data.vfx.burst_count = 16U;
            break;
        case RMJ_SEQ_TRACK_EVENT:
            k.interp = RMJ_SEQ_INTERP_STEP;
            break;
    }
    return k;
}

} /* namespace */

class TimelineCanvas : public QWidget {
public:
    explicit TimelineCanvas(SequencerPanel* panel, QWidget* parent = nullptr)
        : QWidget(parent), m_panel(panel) {
        setMouseTracking(true);
        setSizePolicy(QSizePolicy::MinimumExpanding, QSizePolicy::MinimumExpanding);
    }

    void setPixelsPerSec(double pps) {
        m_pps = std::clamp(pps, 20.0, 600.0);
        updateGeometry();
        update();
    }
    double pixelsPerSec() const { return m_pps; }

    QSize sizeHint() const override {
        const rmj_seq_authoring* doc = m_panel ? m_panel->authoring() : nullptr;
        const float dur = doc ? std::max(0.5f, rmj_seq_author_duration(doc)) : 5.0f;
        const int tracks = doc ? static_cast<int>(rmj_seq_author_track_count(doc)) : 0;
        const int w = std::max(kMinTimelineW + kHeaderWidth,
                               kHeaderWidth + static_cast<int>(std::ceil(dur * m_pps)) + 48);
        const int h = kRulerHeight + std::max(4, tracks) * kLaneHeight + 12;
        return QSize(w, h);
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        p.fillRect(rect(), QColor(0x18, 0x1a, 0x20));

        const rmj_seq_authoring* doc = m_panel ? m_panel->authoring() : nullptr;
        const float dur = doc ? rmj_seq_author_duration(doc) : 5.0f;
        const rmj_u32 tc = doc ? rmj_seq_author_track_count(doc) : 0U;

        /* Ruler background */
        p.fillRect(0, 0, width(), kRulerHeight, QColor(0x26, 0x2a, 0x34));
        p.fillRect(0, 0, kHeaderWidth, kRulerHeight, QColor(0x2c, 0x31, 0x3e));
        p.setPen(QColor(0x9a, 0xa4, 0xb8));
        p.drawText(QRect(8, 0, kHeaderWidth - 16, kRulerHeight),
                   Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("Tracks"));

        /* Adaptive tick spacing */
        double majorStep = 1.0;
        if (m_pps < 40.0) majorStep = 2.0;
        else if (m_pps > 220.0) majorStep = 0.25;
        else if (m_pps > 120.0) majorStep = 0.5;
        const double minorStep = majorStep * 0.25;

        const int endX = timeToX(dur);
        p.fillRect(kHeaderWidth, kRulerHeight, std::max(0, endX - kHeaderWidth),
                   height() - kRulerHeight, QColor(0x1d, 0x20, 0x28));

        p.setPen(QColor(0x3a, 0x40, 0x50));
        for (double t = 0.0; t <= static_cast<double>(dur) + 1e-4; t += minorStep) {
            const int x = timeToX(static_cast<float>(t));
            p.drawLine(x, kRulerHeight - 6, x, kRulerHeight);
        }
        for (double t = 0.0; t <= static_cast<double>(dur) + 1e-4; t += majorStep) {
            const int x = timeToX(static_cast<float>(t));
            p.setPen(QColor(0x55, 0x5e, 0x72));
            p.drawLine(x, 6, x, kRulerHeight);
            p.setPen(QColor(0xc2, 0xcb, 0xd9));
            p.drawText(x + 3, kRulerHeight - 10, QString::number(t, 'f', majorStep < 1.0 ? 2 : 1) + "s");
            p.setPen(QColor(0x28, 0x2c, 0x36));
            p.drawLine(x, kRulerHeight, x, height());
        }

        /* Duration end marker */
        p.setPen(QPen(QColor(0x66, 0x72, 0x8a), 1.5, Qt::DashLine));
        p.drawLine(endX, 0, endX, height());

        /* Lanes & headers */
        const int selT = m_panel ? m_panel->selectedTrack() : -1;
        const int selK = m_panel ? m_panel->selectedKey() : -1;

        if (tc == 0U) {
            p.setPen(QColor(0x78, 0x82, 0x96));
            p.drawText(QRect(kHeaderWidth + 16, kRulerHeight + 16, 420, 40),
                       Qt::AlignVCenter | Qt::AlignLeft,
                       QStringLiteral("No tracks yet. Add a track above or load an .rseq sequence."));
        }

        for (rmj_u32 ti = 0U; ti < tc; ++ti) {
            rmj_seq_track_type type = RMJ_SEQ_TRACK_EVENT;
            rmj_u64 tid = 0ULL;
            rmj_u32 ch = 0U, kc = 0U;
            char name[RMJ_SEQ_NAME_CAP] = {};
            if (!rmj_result_is_ok(rmj_seq_author_get_track_info(doc, ti, &type, &tid, &ch, name, &kc))) {
                continue;
            }
            const int y = kRulerHeight + static_cast<int>(ti) * kLaneHeight;
            const bool isSelTrack = (static_cast<int>(ti) == selT);
            const QColor col = trackTypeColor(type);

            p.fillRect(0, y, kHeaderWidth, kLaneHeight,
                       isSelTrack ? QColor(0x31, 0x38, 0x48) : QColor(0x22, 0x26, 0x30));
            if (isSelTrack) {
                p.fillRect(kHeaderWidth, y, width() - kHeaderWidth, kLaneHeight,
                           QColor(0x24, 0x29, 0x35));
            }

            /* Color bar badge */
            p.fillRect(0, y + 1, 5, kLaneHeight - 2, col);
            p.setPen(QColor(0xdc, 0xe3, 0xee));
            const QString displayName = name[0] ? QString::fromUtf8(name) : trackTypeLabel(type);
            p.drawText(QRect(10, y, kHeaderWidth - 78, kLaneHeight),
                       Qt::AlignVCenter | Qt::AlignLeft, displayName);
            p.setPen(col.lighter(115));
            p.drawText(QRect(kHeaderWidth - 70, y, 64, kLaneHeight),
                       Qt::AlignVCenter | Qt::AlignRight, trackTypeLabel(type).left(7));

            /* Horizontal lane divider */
            p.setPen(QColor(0x2f, 0x34, 0x42));
            p.drawLine(0, y + kLaneHeight, width(), y + kLaneHeight);

            /* Keyframes */
            const int cy = y + kLaneHeight / 2;
            for (rmj_u32 ki = 0U; ki < kc; ++ki) {
                rmj_seq_key k;
                if (!rmj_result_is_ok(rmj_seq_author_get_key(doc, ti, ki, &k))) continue;
                const int kx = timeToX(k.time);
                const bool isSelKey = isSelTrack && (static_cast<int>(ki) == selK);
                const double r = isSelKey ? 7.0 : 5.5;
                QPolygonF diamond;
                diamond << QPointF(kx, cy - r) << QPointF(kx + r, cy)
                        << QPointF(kx, cy + r) << QPointF(kx - r, cy);
                p.setBrush(isSelKey ? QColor(0xff, 0xf2, 0xaa) : col);
                p.setPen(QPen(isSelKey ? QColor(0xff, 0xd0, 0x2a) : QColor(0x10, 0x12, 0x18),
                              isSelKey ? 2.0 : 1.2));
                p.drawPolygon(diamond);
            }
        }

        /* Header separator */
        p.setPen(QColor(0x3f, 0x46, 0x58));
        p.drawLine(kHeaderWidth, 0, kHeaderWidth, height());
        p.drawLine(0, kRulerHeight, width(), kRulerHeight);

        /* Playhead line */
        const float pt = m_panel ? m_panel->currentTime() : 0.0f;
        const int px = timeToX(pt);
        p.setPen(QPen(QColor(0xff, 0x4f, 0x5e), 2.0));
        p.drawLine(px, 0, px, height());
        QPolygonF cap;
        cap << QPointF(px - 6, 0) << QPointF(px + 6, 0)
            << QPointF(px + 6, 7) << QPointF(px, 14) << QPointF(px - 6, 7);
        p.setBrush(QColor(0xff, 0x4f, 0x5e));
        p.setPen(Qt::NoPen);
        p.drawPolygon(cap);
    }

    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() != Qt::LeftButton || !m_panel) return;
        const QPoint pos = e->pos();
        const rmj_seq_authoring* doc = m_panel->authoring();
        if (!doc) return;

        if (pos.y() < kRulerHeight && pos.x() >= kHeaderWidth) {
            m_dragMode = DragScrub;
            m_panel->setCurrentTime(xToTime(pos.x()), true);
            return;
        }

        if (pos.y() >= kRulerHeight) {
            const int ti = (pos.y() - kRulerHeight) / kLaneHeight;
            const rmj_u32 tc = rmj_seq_author_track_count(doc);
            if (ti >= 0 && static_cast<rmj_u32>(ti) < tc) {
                if (pos.x() < kHeaderWidth) {
                    m_panel->selectTrackAndKey(ti, -1);
                    return;
                }
                /* Hit-test keyframes on lane */
                rmj_seq_track_type type = RMJ_SEQ_TRACK_EVENT;
                rmj_u32 kc = 0U;
                if (rmj_result_is_ok(rmj_seq_author_get_track_info(
                        doc, static_cast<rmj_u32>(ti), &type, nullptr, nullptr, nullptr, &kc))) {
                    const int cy = kRulerHeight + ti * kLaneHeight + kLaneHeight / 2;
                    for (rmj_u32 ki = 0U; ki < kc; ++ki) {
                        rmj_seq_key k;
                        if (!rmj_result_is_ok(rmj_seq_author_get_key(
                                doc, static_cast<rmj_u32>(ti), ki, &k))) continue;
                        const int kx = timeToX(k.time);
                        if (std::abs(pos.x() - kx) <= 8 && std::abs(pos.y() - cy) <= 9) {
                            m_panel->selectTrackAndKey(ti, static_cast<int>(ki));
                            m_dragMode = DragKey;
                            m_dragTrack = ti;
                            m_dragKey = static_cast<int>(ki);
                            return;
                        }
                    }
                }
                m_panel->selectTrackAndKey(ti, -1);
                m_dragMode = DragScrub;
                m_panel->setCurrentTime(xToTime(pos.x()), true);
            }
        }
    }

    void mouseMoveEvent(QMouseEvent* e) override {
        if (!m_panel || m_dragMode == DragNone) return;
        const float t = xToTime(e->pos().x());
        if (m_dragMode == DragScrub) {
            m_panel->setCurrentTime(t, true);
        } else if (m_dragMode == DragKey) {
            m_panel->moveSelectedKey(m_dragTrack, m_dragKey, t);
            m_dragKey = m_panel->selectedKey();
        }
    }

    void mouseReleaseEvent(QMouseEvent* e) override {
        if (m_dragMode == DragKey && m_panel) {
            m_panel->commitKeyDrag(xToTime(e->pos().x()));
        }
        m_dragMode = DragNone;
    }

    void wheelEvent(QWheelEvent* e) override {
        if (e->modifiers() & Qt::ControlModifier) {
            const double delta = e->angleDelta().y() > 0 ? 1.15 : (1.0 / 1.15);
            setPixelsPerSec(m_pps * delta);
            e->accept();
            return;
        }
        QWidget::wheelEvent(e);
    }

private:
    enum DragMode { DragNone, DragScrub, DragKey };

    int timeToX(float t) const {
        return kHeaderWidth + 8 + static_cast<int>(std::lround(static_cast<double>(t) * m_pps));
    }
    float xToTime(int x) const {
        const rmj_seq_authoring* doc = m_panel ? m_panel->authoring() : nullptr;
        const float dur = doc ? rmj_seq_author_duration(doc) : 5.0f;
        const double raw = static_cast<double>(x - (kHeaderWidth + 8)) / m_pps;
        return static_cast<float>(std::clamp(raw, 0.0, static_cast<double>(dur)));
    }

    SequencerPanel* m_panel = nullptr;
    double   m_pps = 100.0;
    DragMode m_dragMode = DragNone;
    int      m_dragTrack = -1;
    int      m_dragKey = -1;
};

SequencerPanel::SequencerPanel(rmj_editor* ed,
                               std::function<rmj_entity_uuid()> selectedEntityFn,
                               std::function<void(const QString&)> logFn,
                               QWidget* parent)
    : QWidget(parent),
      m_ed(ed),
      m_getSelected(std::move(selectedEntityFn)),
      m_log(std::move(logFn)) {
    const rmj_allocator* a = rmj_memory_default_allocator();
    (void)rmj_seq_author_create(a, 5.0f, &m_doc);

    rmj_seq_binder_desc bd{};
    bd.struct_size = static_cast<rmj_u32>(sizeof(bd));
    bd.alloc = a;
    bd.camera_cb = &SequencerPanel::cbCamera;
    bd.anim_cb   = &SequencerPanel::cbAnim;
    bd.facial_cb = &SequencerPanel::cbFacial;
    bd.audio_cb  = &SequencerPanel::cbAudio;
    bd.vfx_cb    = &SequencerPanel::cbVfx;
    bd.user_data = this;
    (void)rmj_seq_binder_create(&bd, &m_binder);

    buildUi();

    m_playTimer = new QTimer(this);
    m_playTimer->setInterval(16);
    connect(m_playTimer, &QTimer::timeout, this, &SequencerPanel::onPlayTick);

    rebuildAsset();
    refreshCanvas();
    refreshKeyInspector();
    updateTimeLabel();
}

SequencerPanel::~SequencerPanel() {
    if (m_playTimer) m_playTimer->stop();
    clearBaked();
    if (m_binder) rmj_seq_binder_destroy(m_binder);
    if (m_doc) rmj_seq_author_destroy(m_doc);
}

void SequencerPanel::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(4, 4, 4, 4);
    root->setSpacing(4);

    /* Transport Bar */
    auto* transport = new QHBoxLayout();
    transport->setSpacing(4);
    auto* playBtn  = new QPushButton("Play", this);
    auto* pauseBtn = new QPushButton("Pause", this);
    auto* stopBtn  = new QPushButton("Stop", this);
    connect(playBtn,  &QPushButton::clicked, this, &SequencerPanel::onPlay);
    connect(pauseBtn, &QPushButton::clicked, this, &SequencerPanel::onPause);
    connect(stopBtn,  &QPushButton::clicked, this, &SequencerPanel::onStop);

    m_loopCheck = new QCheckBox("Loop", this);
    connect(m_loopCheck, &QCheckBox::toggled, this, &SequencerPanel::onLoopToggled);

    m_rateSpin = new QDoubleSpinBox(this);
    m_rateSpin->setRange(-4.0, 4.0);
    m_rateSpin->setSingleStep(0.25);
    m_rateSpin->setValue(1.0);
    m_rateSpin->setPrefix("Rate ");
    m_rateSpin->setMaximumWidth(95);
    connect(m_rateSpin, &QDoubleSpinBox::valueChanged, this, &SequencerPanel::onRateChanged);

    m_durSpin = new QDoubleSpinBox(this);
    m_durSpin->setRange(0.1, 600.0);
    m_durSpin->setSingleStep(0.5);
    m_durSpin->setValue(5.0);
    m_durSpin->setPrefix("Dur ");
    m_durSpin->setSuffix("s");
    m_durSpin->setMaximumWidth(105);
    connect(m_durSpin, &QDoubleSpinBox::valueChanged, this, &SequencerPanel::onDurationChanged);

    m_zoomSpin = new QDoubleSpinBox(this);
    m_zoomSpin->setRange(20.0, 600.0);
    m_zoomSpin->setSingleStep(20.0);
    m_zoomSpin->setValue(100.0);
    m_zoomSpin->setPrefix("Zoom ");
    m_zoomSpin->setMaximumWidth(100);
    connect(m_zoomSpin, &QDoubleSpinBox::valueChanged, this, &SequencerPanel::onZoomChanged);

    m_timeLabel = new QLabel("0.00 / 5.00 s", this);
    m_timeLabel->setMinimumWidth(95);

    auto* saveBtn = new QPushButton("Save .rseq", this);
    auto* loadBtn = new QPushButton("Load .rseq", this);
    connect(saveBtn, &QPushButton::clicked, this, &SequencerPanel::onSaveRseq);
    connect(loadBtn, &QPushButton::clicked, this, &SequencerPanel::onLoadRseq);

    transport->addWidget(playBtn);
    transport->addWidget(pauseBtn);
    transport->addWidget(stopBtn);
    transport->addWidget(m_loopCheck);
    transport->addWidget(m_rateSpin);
    transport->addWidget(m_durSpin);
    transport->addWidget(m_zoomSpin);
    transport->addWidget(m_timeLabel);
    transport->addStretch(1);
    transport->addWidget(saveBtn);
    transport->addWidget(loadBtn);
    root->addLayout(transport);

    /* Authoring Bar */
    auto* author = new QHBoxLayout();
    author->setSpacing(4);
    m_addTypeCombo = new QComboBox(this);
    for (int i = 0; i <= static_cast<int>(RMJ_SEQ_TRACK_EVENT); ++i) {
        m_addTypeCombo->addItem(trackTypeLabel(static_cast<rmj_seq_track_type>(i)), i);
    }
    m_addNameEdit = new QLineEdit(this);
    m_addNameEdit->setPlaceholderText("Track Name");
    m_addNameEdit->setMaximumWidth(130);
    m_addTargetEdit = new QLineEdit(this);
    m_addTargetEdit->setPlaceholderText("Target ID");
    m_addTargetEdit->setMaximumWidth(110);
    m_addChannelSpin = new QSpinBox(this);
    m_addChannelSpin->setRange(0, 1024);
    m_addChannelSpin->setPrefix("Ch ");
    m_addChannelSpin->setMaximumWidth(75);

    auto* addTrackBtn = new QPushButton("+ Track", this);
    auto* rmTrackBtn  = new QPushButton("- Track", this);
    auto* addKeyBtn   = new QPushButton("+ Key", this);
    auto* delKeyBtn   = new QPushButton("- Key", this);
    auto* bindBtn     = new QPushButton("Bind Sel", this);
    auto* sampleBtn   = new QPushButton("Sample Sel", this);
    auto* applyBtn    = new QPushButton("Apply Pose", this);

    connect(addTrackBtn, &QPushButton::clicked, this, &SequencerPanel::onAddTrack);
    connect(rmTrackBtn,  &QPushButton::clicked, this, &SequencerPanel::onRemoveTrack);
    connect(addKeyBtn,   &QPushButton::clicked, this, &SequencerPanel::onAddKeyAtPlayhead);
    connect(delKeyBtn,   &QPushButton::clicked, this, &SequencerPanel::onDeleteKey);
    connect(bindBtn,     &QPushButton::clicked, this, &SequencerPanel::onBindSelectedEntity);
    connect(sampleBtn,   &QPushButton::clicked, this, &SequencerPanel::onSampleSelectedEntity);
    connect(applyBtn,    &QPushButton::clicked, this, &SequencerPanel::onApplyPoseToSelected);

    author->addWidget(m_addTypeCombo);
    author->addWidget(m_addNameEdit);
    author->addWidget(m_addTargetEdit);
    author->addWidget(m_addChannelSpin);
    author->addWidget(addTrackBtn);
    author->addWidget(rmTrackBtn);
    author->addWidget(addKeyBtn);
    author->addWidget(delKeyBtn);
    author->addWidget(bindBtn);
    author->addWidget(sampleBtn);
    author->addWidget(applyBtn);
    author->addStretch(1);
    root->addLayout(author);

    /* Scrollable Timeline Canvas */
    m_scroll = new QScrollArea(this);
    m_scroll->setWidgetResizable(true);
    m_scroll->setMinimumHeight(140);
    m_canvas = new TimelineCanvas(this, m_scroll);
    m_scroll->setWidget(m_canvas);
    root->addWidget(m_scroll, 1);

    /* Selected Keyframe Inspector Bar */
    m_keyBar = new QWidget(this);
    auto* keyL = new QHBoxLayout(m_keyBar);
    keyL->setContentsMargins(0, 0, 0, 0);
    keyL->setSpacing(6);

    m_keyInfoLabel = new QLabel("No key selected", m_keyBar);
    m_keyTimeSpin = new QDoubleSpinBox(m_keyBar);
    m_keyTimeSpin->setRange(0.0, 600.0);
    m_keyTimeSpin->setDecimals(3);
    m_keyTimeSpin->setSingleStep(0.05);
    m_keyTimeSpin->setPrefix("t=");

    m_keyInterpCombo = new QComboBox(m_keyBar);
    m_keyInterpCombo->addItem("STEP",   static_cast<int>(RMJ_SEQ_INTERP_STEP));
    m_keyInterpCombo->addItem("LINEAR", static_cast<int>(RMJ_SEQ_INTERP_LINEAR));
    m_keyInterpCombo->addItem("CUBIC",  static_cast<int>(RMJ_SEQ_INTERP_CUBIC));

    auto makeValSpin = [&](QLabel** outLbl, const char* txt) {
        *outLbl = new QLabel(txt, m_keyBar);
        auto* sp = new QDoubleSpinBox(m_keyBar);
        sp->setRange(-1e5, 1e5);
        sp->setDecimals(3);
        sp->setSingleStep(0.1);
        sp->setMaximumWidth(86);
        connect(sp, &QDoubleSpinBox::editingFinished, this, &SequencerPanel::onKeyInspectorEdited);
        return sp;
    };
    m_valA = makeValSpin(&m_valALabel, "X");
    m_valB = makeValSpin(&m_valBLabel, "Y");
    m_valC = makeValSpin(&m_valCLabel, "Z");
    m_valD = makeValSpin(&m_valDLabel, "W");
    m_valIdLabel = new QLabel("ID", m_keyBar);
    m_valIdEdit = new QLineEdit(m_keyBar);
    m_valIdEdit->setMaximumWidth(120);

    connect(m_keyTimeSpin, &QDoubleSpinBox::editingFinished, this, &SequencerPanel::onKeyInspectorEdited);
    connect(m_keyInterpCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &SequencerPanel::onKeyInspectorEdited);
    connect(m_valIdEdit, &QLineEdit::editingFinished, this, &SequencerPanel::onKeyInspectorEdited);

    m_evalLabel = new QLabel("", m_keyBar);
    m_evalLabel->setStyleSheet("color: #8fa3c0;");

    keyL->addWidget(m_keyInfoLabel);
    keyL->addWidget(m_keyTimeSpin);
    keyL->addWidget(m_keyInterpCombo);
    keyL->addWidget(m_valALabel);
    keyL->addWidget(m_valA);
    keyL->addWidget(m_valBLabel);
    keyL->addWidget(m_valB);
    keyL->addWidget(m_valCLabel);
    keyL->addWidget(m_valC);
    keyL->addWidget(m_valDLabel);
    keyL->addWidget(m_valD);
    keyL->addWidget(m_valIdLabel);
    keyL->addWidget(m_valIdEdit);
    keyL->addStretch(1);
    keyL->addWidget(m_evalLabel);
    root->addWidget(m_keyBar);
}

void SequencerPanel::clearBaked() {
    if (m_player) {
        rmj_seq_player_destroy(m_player);
        m_player = nullptr;
    }
    if (m_asset) {
        rmj_seq_asset_destroy(m_asset);
        m_asset = nullptr;
    }
}

void SequencerPanel::rebuildAsset() {
    clearBaked();
    if (!m_doc) return;
    if (!rmj_result_is_ok(rmj_seq_author_bake(m_doc, &m_asset))) {
        m_asset = nullptr;
        return;
    }
    const rmj_allocator* a = rmj_memory_default_allocator();
    if (rmj_result_is_ok(rmj_seq_player_create(a, m_asset, &m_player))) {
        (void)rmj_seq_player_set_rate(m_player, m_rate);
        rmj_seq_player_set_looping(m_player, m_looping);
        (void)rmj_seq_player_seek(m_player, m_time);
        if (m_playing) rmj_seq_player_play(m_player);
    }
}

void SequencerPanel::refreshCanvas() {
    if (m_canvas) {
        m_canvas->updateGeometry();
        m_canvas->update();
    }
}

void SequencerPanel::updateTimeLabel() {
    const float dur = m_doc ? rmj_seq_author_duration(m_doc) : 0.0f;
    if (m_timeLabel) {
        m_timeLabel->setText(QString("%1 / %2 s")
                                 .arg(static_cast<double>(m_time), 0, 'f', 2)
                                 .arg(static_cast<double>(dur), 0, 'f', 2));
    }
    if (m_evalLabel) {
        QString s;
        if (m_hasLastCam) {
            s += QString("Cam[%1] (%2,%3,%4) ")
                     .arg(m_lastCamId)
                     .arg(static_cast<double>(m_lastCam.pos.x), 0, 'f', 1)
                     .arg(static_cast<double>(m_lastCam.pos.y), 0, 'f', 1)
                     .arg(static_cast<double>(m_lastCam.pos.z), 0, 'f', 1);
        }
        if (m_lastFacialW > 0.0f) {
            s += QString("FACS[ch%1]=%2").arg(m_lastFacialCh)
                     .arg(static_cast<double>(m_lastFacialW), 0, 'f', 2);
        }
        m_evalLabel->setText(s);
    }
}

void SequencerPanel::setCurrentTime(float t, bool evaluate) {
    const float dur = m_doc ? rmj_seq_author_duration(m_doc) : 5.0f;
    m_time = std::clamp(t, 0.0f, dur);
    if (m_player) (void)rmj_seq_player_seek(m_player, m_time);
    if (evaluate) evaluateScrub();
    updateTimeLabel();
    if (m_canvas) m_canvas->update();
}

void SequencerPanel::evaluateScrub() {
    if (!m_binder || !m_asset) return;
    m_hasLastCam = false;
    m_lastFacialW = 0.0f;
    (void)rmj_seq_binder_apply_at(m_binder, m_asset, m_time);
}

void SequencerPanel::selectTrackAndKey(int trackIdx, int keyIdx) {
    m_selTrack = trackIdx;
    m_selKey = keyIdx;
    refreshKeyInspector();
    if (m_canvas) m_canvas->update();
}

void SequencerPanel::moveSelectedKey(int trackIdx, int keyIdx, float newTime) {
    if (!m_doc || trackIdx < 0 || keyIdx < 0) return;
    rmj_u32 newIdx = static_cast<rmj_u32>(keyIdx);
    if (rmj_result_is_ok(rmj_seq_author_move_key(
            m_doc, static_cast<rmj_u32>(trackIdx), static_cast<rmj_u32>(keyIdx), newTime, &newIdx))) {
        m_selTrack = trackIdx;
        m_selKey = static_cast<int>(newIdx);
        refreshKeyInspector();
        if (m_canvas) m_canvas->update();
    }
}

void SequencerPanel::commitKeyDrag(float newTime) {
    if (m_selTrack >= 0 && m_selKey >= 0) {
        moveSelectedKey(m_selTrack, m_selKey, newTime);
    }
    rebuildAsset();
    evaluateScrub();
    updateTimeLabel();
}

void SequencerPanel::refreshKeyInspector() {
    m_updatingInspector = true;
    const bool valid = (m_doc && m_selTrack >= 0 && m_selKey >= 0);
    rmj_seq_track_type type = RMJ_SEQ_TRACK_EVENT;
    rmj_seq_key k{};
    bool got = false;
    if (valid &&
        rmj_result_is_ok(rmj_seq_author_get_track_info(
            m_doc, static_cast<rmj_u32>(m_selTrack), &type, nullptr, nullptr, nullptr, nullptr)) &&
        rmj_result_is_ok(rmj_seq_author_get_key(
            m_doc, static_cast<rmj_u32>(m_selTrack), static_cast<rmj_u32>(m_selKey), &k))) {
        got = true;
    }

    auto setVis = [](QWidget* a, QWidget* b, bool v) { a->setVisible(v); b->setVisible(v); };
    m_keyTimeSpin->setEnabled(got);
    m_keyInterpCombo->setEnabled(got);
    if (!got) {
        m_keyInfoLabel->setText("No key selected");
        setVis(m_valALabel, m_valA, false);
        setVis(m_valBLabel, m_valB, false);
        setVis(m_valCLabel, m_valC, false);
        setVis(m_valDLabel, m_valD, false);
        setVis(m_valIdLabel, m_valIdEdit, false);
        m_updatingInspector = false;
        return;
    }

    m_keyInfoLabel->setText(QString("%1 [k%2]").arg(trackTypeLabel(type)).arg(m_selKey));
    m_keyTimeSpin->setRange(0.0, static_cast<double>(rmj_seq_author_duration(m_doc)));
    m_keyTimeSpin->setValue(static_cast<double>(k.time));
    m_keyInterpCombo->setCurrentIndex(std::clamp(static_cast<int>(k.interp), 0, 2));

    setVis(m_valALabel, m_valA, false);
    setVis(m_valBLabel, m_valB, false);
    setVis(m_valCLabel, m_valC, false);
    setVis(m_valDLabel, m_valD, false);
    setVis(m_valIdLabel, m_valIdEdit, false);

    switch (type) {
        case RMJ_SEQ_TRACK_CAMERA_RIG:
            m_valALabel->setText("X"); m_valA->setValue(k.data.camera.pos.x);
            m_valBLabel->setText("Y"); m_valB->setValue(k.data.camera.pos.y);
            m_valCLabel->setText("Z"); m_valC->setValue(k.data.camera.pos.z);
            m_valDLabel->setText("FOV"); m_valD->setValue(k.data.camera.fov_y_rad * 57.2957795);
            setVis(m_valALabel, m_valA, true); setVis(m_valBLabel, m_valB, true);
            setVis(m_valCLabel, m_valC, true); setVis(m_valDLabel, m_valD, true);
            break;
        case RMJ_SEQ_TRACK_CAMERA_CUT:
            m_valIdLabel->setText("CamID"); m_valIdEdit->setText(QString::number(k.data.camera_cut_id));
            setVis(m_valIdLabel, m_valIdEdit, true);
            break;
        case RMJ_SEQ_TRACK_TRANSFORM:
            m_valALabel->setText("X"); m_valA->setValue(k.data.transform.pos.x);
            m_valBLabel->setText("Y"); m_valB->setValue(k.data.transform.pos.y);
            m_valCLabel->setText("Z"); m_valC->setValue(k.data.transform.pos.z);
            setVis(m_valALabel, m_valA, true); setVis(m_valBLabel, m_valB, true);
            setVis(m_valCLabel, m_valC, true);
            break;
        case RMJ_SEQ_TRACK_ANIMATION:
            m_valIdLabel->setText("ClipID"); m_valIdEdit->setText(QString::number(k.data.anim.clip_asset_id));
            m_valALabel->setText("Rate"); m_valA->setValue(k.data.anim.play_rate);
            m_valBLabel->setText("Weight"); m_valB->setValue(k.data.anim.weight);
            setVis(m_valIdLabel, m_valIdEdit, true);
            setVis(m_valALabel, m_valA, true); setVis(m_valBLabel, m_valB, true);
            break;
        case RMJ_SEQ_TRACK_FACIAL:
            m_valALabel->setText("Weight"); m_valA->setValue(k.data.facial_weight);
            setVis(m_valALabel, m_valA, true);
            break;
        case RMJ_SEQ_TRACK_AUDIO:
            m_valIdLabel->setText("ClipID"); m_valIdEdit->setText(QString::number(k.data.audio.clip_asset_id));
            m_valALabel->setText("Gain"); m_valA->setValue(k.data.audio.gain);
            setVis(m_valIdLabel, m_valIdEdit, true); setVis(m_valALabel, m_valA, true);
            break;
        case RMJ_SEQ_TRACK_VFX:
            m_valIdLabel->setText("SysID"); m_valIdEdit->setText(QString::number(k.data.vfx.system_asset_id));
            m_valALabel->setText("Burst"); m_valA->setValue(static_cast<double>(k.data.vfx.burst_count));
            setVis(m_valIdLabel, m_valIdEdit, true); setVis(m_valALabel, m_valA, true);
            break;
        case RMJ_SEQ_TRACK_EVENT:
            m_valIdLabel->setText("EventID"); m_valIdEdit->setText(QString::number(k.data.event.event_id));
            m_valALabel->setText("Payload"); m_valA->setValue(static_cast<double>(k.data.event.payload));
            setVis(m_valIdLabel, m_valIdEdit, true); setVis(m_valALabel, m_valA, true);
            break;
    }
    m_updatingInspector = false;
}

void SequencerPanel::onKeyInspectorEdited() {
    if (m_updatingInspector || !m_doc || m_selTrack < 0 || m_selKey < 0) return;
    rmj_seq_track_type type = RMJ_SEQ_TRACK_EVENT;
    rmj_seq_key k{};
    if (!rmj_result_is_ok(rmj_seq_author_get_track_info(
            m_doc, static_cast<rmj_u32>(m_selTrack), &type, nullptr, nullptr, nullptr, nullptr)) ||
        !rmj_result_is_ok(rmj_seq_author_get_key(
            m_doc, static_cast<rmj_u32>(m_selTrack), static_cast<rmj_u32>(m_selKey), &k))) {
        return;
    }

    k.time = static_cast<float>(m_keyTimeSpin->value());
    k.interp = static_cast<rmj_seq_interp>(m_keyInterpCombo->currentData().toInt());
    switch (type) {
        case RMJ_SEQ_TRACK_CAMERA_RIG:
            k.data.camera.pos = rmj_v3(static_cast<float>(m_valA->value()),
                                       static_cast<float>(m_valB->value()),
                                       static_cast<float>(m_valC->value()));
            k.data.camera.fov_y_rad = static_cast<float>(std::clamp(m_valD->value(), 5.0, 150.0) * 0.0174532925);
            break;
        case RMJ_SEQ_TRACK_CAMERA_CUT:
            k.data.camera_cut_id = parseU64Text(m_valIdEdit->text());
            break;
        case RMJ_SEQ_TRACK_TRANSFORM:
            k.data.transform.pos = rmj_v3(static_cast<float>(m_valA->value()),
                                          static_cast<float>(m_valB->value()),
                                          static_cast<float>(m_valC->value()));
            break;
        case RMJ_SEQ_TRACK_ANIMATION:
            k.data.anim.clip_asset_id = parseU64Text(m_valIdEdit->text());
            k.data.anim.play_rate = static_cast<float>(m_valA->value());
            k.data.anim.weight = static_cast<float>(std::clamp(m_valB->value(), 0.0, 1.0));
            break;
        case RMJ_SEQ_TRACK_FACIAL:
            k.data.facial_weight = static_cast<float>(std::clamp(m_valA->value(), 0.0, 1.0));
            break;
        case RMJ_SEQ_TRACK_AUDIO:
            k.data.audio.clip_asset_id = parseU64Text(m_valIdEdit->text());
            k.data.audio.gain = static_cast<float>(std::max(0.0, m_valA->value()));
            break;
        case RMJ_SEQ_TRACK_VFX:
            k.data.vfx.system_asset_id = parseU64Text(m_valIdEdit->text());
            k.data.vfx.burst_count = static_cast<rmj_u32>(std::max(0.0, m_valA->value()));
            break;
        case RMJ_SEQ_TRACK_EVENT:
            k.data.event.event_id = parseU64Text(m_valIdEdit->text());
            k.data.event.payload = static_cast<rmj_u64>(std::max(0.0, m_valA->value()));
            break;
    }

    (void)rmj_seq_author_remove_key(m_doc, static_cast<rmj_u32>(m_selTrack), static_cast<rmj_u32>(m_selKey));
    rmj_u32 newIdx = 0U;
    if (rmj_result_is_ok(rmj_seq_author_insert_key(
            m_doc, static_cast<rmj_u32>(m_selTrack), &k, &newIdx))) {
        m_selKey = static_cast<int>(newIdx);
    }
    rebuildAsset();
    evaluateScrub();
    refreshKeyInspector();
    refreshCanvas();
    updateTimeLabel();
}

void SequencerPanel::onPlay() {
    if (!m_asset) rebuildAsset();
    if (!m_player) return;
    m_playing = true;
    rmj_seq_player_play(m_player);
    m_playTimer->start();
}

void SequencerPanel::onPause() {
    m_playing = false;
    if (m_player) rmj_seq_player_pause(m_player);
    m_playTimer->stop();
}

void SequencerPanel::onStop() {
    m_playing = false;
    m_playTimer->stop();
    if (m_player) rmj_seq_player_stop(m_player);
    m_time = 0.0f;
    evaluateScrub();
    updateTimeLabel();
    if (m_canvas) m_canvas->update();
}

void SequencerPanel::onLoopToggled(bool checked) {
    m_looping = checked;
    if (m_player) rmj_seq_player_set_looping(m_player, checked);
}

void SequencerPanel::onRateChanged(double val) {
    m_rate = static_cast<float>(val);
    if (m_player) (void)rmj_seq_player_set_rate(m_player, m_rate);
}

void SequencerPanel::onDurationChanged(double val) {
    if (!m_doc) return;
    if (rmj_result_is_ok(rmj_seq_author_set_duration(m_doc, static_cast<float>(val)))) {
        m_time = std::min(m_time, static_cast<float>(val));
        rebuildAsset();
        refreshCanvas();
        updateTimeLabel();
    }
}

void SequencerPanel::onZoomChanged(double val) {
    if (m_canvas) m_canvas->setPixelsPerSec(val);
}

void SequencerPanel::onPlayTick() {
    if (!m_playing || !m_player || !m_binder) {
        m_playTimer->stop();
        return;
    }
    m_hasLastCam = false;
    m_lastFacialW = 0.0f;
    if (rmj_result_is_ok(rmj_seq_binder_apply_step(m_binder, m_player, 1.0f / 60.0f))) {
        m_time = rmj_seq_player_time(m_player);
        updateTimeLabel();
        if (m_canvas) m_canvas->update();
    }
}

void SequencerPanel::onAddTrack() {
    if (!m_doc) return;
    const auto type = static_cast<rmj_seq_track_type>(m_addTypeCombo->currentData().toInt());
    const rmj_u64 tid = parseU64Text(m_addTargetEdit->text());
    const rmj_u32 ch = static_cast<rmj_u32>(m_addChannelSpin->value());
    const QByteArray nameUtf8 = m_addNameEdit->text().trimmed().toUtf8();
    rmj_u32 idx = 0U;
    const rmj_result r = rmj_seq_author_add_track(
        m_doc, type, tid, ch, nameUtf8.isEmpty() ? nullptr : nameUtf8.constData(), &idx);
    if (!rmj_result_is_ok(r)) {
        if (m_log) m_log(QString("Sequencer add track failed: %1").arg(rmj_result_str(r)));
        return;
    }
    m_selTrack = static_cast<int>(idx);
    m_selKey = -1;
    rebuildAsset();
    refreshKeyInspector();
    refreshCanvas();
}

void SequencerPanel::onRemoveTrack() {
    if (!m_doc || m_selTrack < 0) return;
    (void)rmj_seq_author_remove_track(m_doc, static_cast<rmj_u32>(m_selTrack));
    const int tc = static_cast<int>(rmj_seq_author_track_count(m_doc));
    m_selTrack = (tc > 0) ? std::min(m_selTrack, tc - 1) : -1;
    m_selKey = -1;
    rebuildAsset();
    refreshKeyInspector();
    refreshCanvas();
}

void SequencerPanel::onAddKeyAtPlayhead() {
    if (!m_doc || m_selTrack < 0) return;
    rmj_seq_track_type type = RMJ_SEQ_TRACK_EVENT;
    if (!rmj_result_is_ok(rmj_seq_author_get_track_info(
            m_doc, static_cast<rmj_u32>(m_selTrack), &type, nullptr, nullptr, nullptr, nullptr))) {
        return;
    }
    rmj_seq_key k = defaultKeyForType(type, m_time);
    rmj_u32 outKi = 0U;
    const rmj_result r = rmj_seq_author_insert_key(
        m_doc, static_cast<rmj_u32>(m_selTrack), &k, &outKi);
    if (rmj_result_is_ok(r)) {
        m_selKey = static_cast<int>(outKi);
        rebuildAsset();
        evaluateScrub();
        refreshKeyInspector();
        refreshCanvas();
    } else if (m_log) {
        m_log(QString("Sequencer insert key failed: %1").arg(rmj_result_str(r)));
    }
}

void SequencerPanel::onDeleteKey() {
    if (!m_doc || m_selTrack < 0 || m_selKey < 0) return;
    (void)rmj_seq_author_remove_key(
        m_doc, static_cast<rmj_u32>(m_selTrack), static_cast<rmj_u32>(m_selKey));
    m_selKey = -1;
    rebuildAsset();
    evaluateScrub();
    refreshKeyInspector();
    refreshCanvas();
}

void SequencerPanel::onBindSelectedEntity() {
    if (!m_getSelected) return;
    const rmj_entity_uuid uuid = m_getSelected();
    if (uuid == RMJ_ENTITY_UUID_INVALID) {
        if (m_log) m_log(QStringLiteral("Sequencer: select an entity in the Outliner first."));
        return;
    }
    m_addTargetEdit->setText(QString::number(uuid));
    if (m_log) m_log(QString("Sequencer: target ID set to entity UUID %1").arg(uuid));
}

void SequencerPanel::onSampleSelectedEntity() {
    if (!m_doc || !m_ed || !m_getSelected || m_selTrack < 0) return;
    rmj_seq_track_type type = RMJ_SEQ_TRACK_EVENT;
    if (!rmj_result_is_ok(rmj_seq_author_get_track_info(
            m_doc, static_cast<rmj_u32>(m_selTrack), &type, nullptr, nullptr, nullptr, nullptr)) ||
        type != RMJ_SEQ_TRACK_TRANSFORM) {
        if (m_log) m_log(QStringLiteral("Sequencer: select a Transform track to sample entity pose."));
        return;
    }
    const rmj_entity_uuid uuid = m_getSelected();
    if (uuid == RMJ_ENTITY_UUID_INVALID) return;
    rmj_variant vp = {}, vr = {}, vs = {};
    if (!rmj_result_is_ok(rmj_editor_entity_get_property(
            m_ed, uuid, RMJ_EDITOR_COMP_TRANSFORM, "local.pos", &vp)) ||
        !rmj_result_is_ok(rmj_editor_entity_get_property(
            m_ed, uuid, RMJ_EDITOR_COMP_TRANSFORM, "local.rot", &vr)) ||
        !rmj_result_is_ok(rmj_editor_entity_get_property(
            m_ed, uuid, RMJ_EDITOR_COMP_TRANSFORM, "local.scale", &vs))) {
        return;
    }
    rmj_seq_key k = defaultKeyForType(RMJ_SEQ_TRACK_TRANSFORM, m_time);
    k.data.transform.pos = vp.val.v3;
    k.data.transform.rot = rmj_quat_norm(vr.val.quat);
    k.data.transform.scale = vs.val.v3;
    rmj_u32 outKi = 0U;
    if (rmj_result_is_ok(rmj_seq_author_insert_key(
            m_doc, static_cast<rmj_u32>(m_selTrack), &k, &outKi))) {
        m_selKey = static_cast<int>(outKi);
        rebuildAsset();
        refreshKeyInspector();
        refreshCanvas();
    }
}

void SequencerPanel::onApplyPoseToSelected() {
    if (!m_asset || !m_ed || !m_getSelected || rmj_editor_is_pie_active(m_ed)) return;
    const rmj_entity_uuid uuid = m_getSelected();
    if (uuid == RMJ_ENTITY_UUID_INVALID) return;
    rmj_seq_transform_eval tfs[16];
    rmj_seq_eval_out out = {};
    out.transforms = tfs;
    out.transform_cap = 16U;
    if (!rmj_result_is_ok(rmj_seq_evaluate_at(m_asset, m_time, &out))) return;
    for (rmj_u32 i = 0U; i < out.transform_count; ++i) {
        if (tfs[i].target_id == uuid) {
            rmj_variant vp = {}, vr = {}, vs = {};
            vp.type = RMJ_FIELD_VEC3; vp.val.v3 = tfs[i].transform.pos;
            vr.type = RMJ_FIELD_QUAT; vr.val.quat = tfs[i].transform.rot;
            vs.type = RMJ_FIELD_VEC3; vs.val.v3 = tfs[i].transform.scale;
            (void)rmj_editor_cmd_set_property(m_ed, uuid, RMJ_EDITOR_COMP_TRANSFORM, "local.pos", &vp);
            (void)rmj_editor_cmd_set_property(m_ed, uuid, RMJ_EDITOR_COMP_TRANSFORM, "local.rot", &vr);
            (void)rmj_editor_cmd_set_property(m_ed, uuid, RMJ_EDITOR_COMP_TRANSFORM, "local.scale", &vs);
            emit poseApplied();
            if (m_log) m_log(QString("Sequencer: applied pose at t=%1s to entity %2").arg(m_time).arg(uuid));
            return;
        }
    }
    if (m_log) m_log(QStringLiteral("Sequencer: no Transform track targets the selected entity UUID."));
}

void SequencerPanel::onSaveRseq() {
    if (!m_doc) return;
    const QString path = QFileDialog::getSaveFileName(this, "Save Sequence", {}, "Ramanuj Sequence (*.rseq)");
    if (path.isEmpty()) return;
    const rmj_result r = rmj_seq_author_save_file(m_doc, path.toUtf8().constData());
    if (!rmj_result_is_ok(r)) QMessageBox::warning(this, "Save Failed", rmj_result_str(r));
    else if (m_log) m_log(QString("Sequencer: saved %1").arg(path));
}

void SequencerPanel::onLoadRseq() {
    const QString path = QFileDialog::getOpenFileName(this, "Load Sequence", {}, "Ramanuj Sequence (*.rseq)");
    if (path.isEmpty()) return;
    rmj_seq_authoring* loaded = nullptr;
    const rmj_result r = rmj_seq_author_load_file(
        rmj_memory_default_allocator(), path.toUtf8().constData(), &loaded);
    if (!rmj_result_is_ok(r)) {
        QMessageBox::warning(this, "Load Failed", rmj_result_str(r));
        return;
    }
    onStop();
    if (m_doc) rmj_seq_author_destroy(m_doc);
    m_doc = loaded;
    m_selTrack = rmj_seq_author_track_count(m_doc) > 0U ? 0 : -1;
    m_selKey = -1;
    m_durSpin->blockSignals(true);
    m_durSpin->setValue(static_cast<double>(rmj_seq_author_duration(m_doc)));
    m_durSpin->blockSignals(false);
    rebuildAsset();
    evaluateScrub();
    refreshKeyInspector();
    refreshCanvas();
    updateTimeLabel();
    if (m_log) m_log(QString("Sequencer: loaded %1").arg(path));
}

void SequencerPanel::cbCamera(void* ud, rmj_u64 camId, const rmj_seq_camera_state* cam) {
    auto* self = static_cast<SequencerPanel*>(ud);
    self->m_lastCamId = camId;
    if (cam) {
        self->m_lastCam = *cam;
        self->m_hasLastCam = true;
    }
}

void SequencerPanel::cbAnim(void* ud, const rmj_seq_anim_eval* anim) {
    (void)ud;
    (void)anim;
}

void SequencerPanel::cbFacial(void* ud, const rmj_seq_facial_eval* facial) {
    auto* self = static_cast<SequencerPanel*>(ud);
    if (facial) {
        self->m_lastFacialCh = facial->channel_id;
        self->m_lastFacialW = facial->weight;
    }
}

void SequencerPanel::cbAudio(void* ud, const rmj_seq_trigger* trig) {
    auto* self = static_cast<SequencerPanel*>(ud);
    if (self->m_log && trig) {
        self->m_log(QString("[SEQ AUDIO] t=%1s clip=%2 gain=%3")
                        .arg(static_cast<double>(trig->time), 0, 'f', 2)
                        .arg(trig->asset_or_event_id)
                        .arg(static_cast<double>(trig->gain), 0, 'f', 2));
    }
}

void SequencerPanel::cbVfx(void* ud, const rmj_seq_trigger* trig) {
    auto* self = static_cast<SequencerPanel*>(ud);
    if (self->m_log && trig) {
        self->m_log(QString("[SEQ VFX] t=%1s sys=%2 burst=%3")
                        .arg(static_cast<double>(trig->time), 0, 'f', 2)
                        .arg(trig->asset_or_event_id)
                        .arg(trig->bus_or_burst));
    }
}
