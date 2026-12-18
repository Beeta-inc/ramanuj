#pragma once

#include <QApplication>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QLineEdit>
#include <QMouseEvent>
#include <cmath>

namespace rmj_ui {

/**
 * Blender / UE5 style drag-scrubbable numeric field:
 * - Click without moving (<4 px) to type an exact number cleanly.
 * - Click & drag horizontally to scrub values continuously
 *   (hold Shift for 0.1x micro-precision, Ctrl for 10x coarse scrub).
 */
class ScrubDoubleSpinBox : public QDoubleSpinBox {
public:
    explicit ScrubDoubleSpinBox(QWidget* parent = nullptr) : QDoubleSpinBox(parent) {
        setCursor(Qt::SizeHorCursor);
        if (lineEdit()) {
            lineEdit()->installEventFilter(this);
            lineEdit()->setCursor(Qt::SizeHorCursor);
        }
    }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (watched == lineEdit()) {
            if (event->type() == QEvent::MouseButtonPress) {
                auto* me = static_cast<QMouseEvent*>(event);
                if (me->button() == Qt::LeftButton) {
                    beginPotentialScrub(me->globalPosition().toPoint());
                }
            } else if (event->type() == QEvent::MouseMove && m_pressed) {
                auto* me = static_cast<QMouseEvent*>(event);
                if (handleScrubMove(me->globalPosition().toPoint())) {
                    return true;
                }
            } else if (event->type() == QEvent::MouseButtonRelease && m_pressed) {
                if (finishPotentialScrub()) {
                    return true;
                }
            }
        }
        return QDoubleSpinBox::eventFilter(watched, event);
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            beginPotentialScrub(event->globalPosition().toPoint());
        }
        QDoubleSpinBox::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (m_pressed && handleScrubMove(event->globalPosition().toPoint())) {
            event->accept();
            return;
        }
        QDoubleSpinBox::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (m_pressed && event->button() == Qt::LeftButton) {
            if (finishPotentialScrub()) {
                event->accept();
                return;
            }
        }
        QDoubleSpinBox::mouseReleaseEvent(event);
    }

private:
    void beginPotentialScrub(const QPoint& globalPt) {
        m_pressed = true;
        m_scrubbing = false;
        m_pressGlobal = globalPt;
        m_startValue = value();
    }

    bool handleScrubMove(const QPoint& globalPt) {
        int dx = globalPt.x() - m_pressGlobal.x();
        if (!m_scrubbing && std::abs(dx) < 4) {
            return false;
        }
        if (!m_scrubbing) {
            m_scrubbing = true;
            setCursor(Qt::SizeHorCursor);
            if (lineEdit()) lineEdit()->deselect();
        }
        double mult = std::max(0.005, singleStep() * 0.25);
        Qt::KeyboardModifiers mods = QApplication::keyboardModifiers();
        if (mods & Qt::ShiftModifier) mult *= 0.1;
        if (mods & Qt::ControlModifier) mult *= 10.0;
        double nextVal = std::clamp(m_startValue + (double)dx * mult, minimum(), maximum());
        setValue(nextVal);
        return true;
    }

    bool finishPotentialScrub() {
        bool wasScrub = m_scrubbing;
        m_pressed = false;
        m_scrubbing = false;
        if (wasScrub) {
            emit editingFinished();
        }
        return wasScrub;
    }

    bool m_pressed = false;
    bool m_scrubbing = false;
    QPoint m_pressGlobal{};
    double m_startValue = 0.0;
};

} // namespace rmj_ui
