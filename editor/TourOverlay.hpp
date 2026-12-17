#pragma once

#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>
#include <functional>
#include <vector>

#include "StudioIcons.hpp"

namespace rmj_ui {

struct TourStepSpec {
    QString title;
    QString body;
    QString shortcutHint;
    std::function<QWidget*()> targetFn;
    std::function<void()> onEnter;
};

class TourOverlayWidget : public QWidget {
public:
    explicit TourOverlayWidget(QWidget* parent) : QWidget(parent) {
        setAttribute(Qt::WA_StyledBackground, false);
        setFocusPolicy(Qt::StrongFocus);
        hide();

        m_card = new QFrame(this);
        m_card->setFixedWidth(360);
        m_card->setStyleSheet(
            "QFrame { background-color: #161922; border: 1px solid #2b6cb0; border-radius: 8px; }"
            "QLabel { background: transparent; border: none; }"
        );

        auto* cv = new QVBoxLayout(m_card);
        cv->setContentsMargins(16, 14, 16, 14);
        cv->setSpacing(8);

        auto* topRow = new QHBoxLayout();
        m_badgeLbl = new QLabel("STEP 1 / 7", m_card);
        m_badgeLbl->setStyleSheet(
            "background-color: #122947; color: #93c5fd; border: 1px solid #265999; "
            "border-radius: 4px; padding: 2px 8px; font-weight: 800; font-size: 10px;"
        );
        topRow->addWidget(m_badgeLbl);
        topRow->addStretch(1);

        auto* closeBtn = new QPushButton("Skip Tour", m_card);
        closeBtn->setStyleSheet("padding: 2px 8px; font-size: 11px;");
        connect(closeBtn, &QPushButton::clicked, this, &TourOverlayWidget::finishTour);
        topRow->addWidget(closeBtn);
        cv->addLayout(topRow);

        m_titleLbl = new QLabel(m_card);
        m_titleLbl->setWordWrap(true);
        m_titleLbl->setStyleSheet("color: #f4f4f5; font-size: 14px; font-weight: 800;");
        cv->addWidget(m_titleLbl);

        m_bodyLbl = new QLabel(m_card);
        m_bodyLbl->setWordWrap(true);
        m_bodyLbl->setStyleSheet("color: #cbd5e1; font-size: 12px; line-height: 1.35;");
        cv->addWidget(m_bodyLbl);

        m_keyLbl = new QLabel(m_card);
        m_keyLbl->setWordWrap(true);
        m_keyLbl->setStyleSheet(
            "background-color: #111318; color: #93c5fd; border: 1px solid #252b38; "
            "border-radius: 4px; padding: 5px 8px; font-family: Monospace; font-size: 11px;"
        );
        cv->addWidget(m_keyLbl);

        auto* navRow = new QHBoxLayout();
        m_backBtn = new QPushButton("Back", m_card);
        m_nextBtn = new QPushButton("Next Step", m_card);
        m_nextBtn->setObjectName("accentBtn");
        connect(m_backBtn, &QPushButton::clicked, this, [this]() { goToStep(m_index - 1); });
        connect(m_nextBtn, &QPushButton::clicked, this, [this]() {
            if (m_index + 1 >= (int)m_steps.size()) finishTour();
            else goToStep(m_index + 1);
        });
        navRow->addWidget(m_backBtn);
        navRow->addStretch(1);
        navRow->addWidget(m_nextBtn);
        cv->addLayout(navRow);
    }

    void setSteps(std::vector<TourStepSpec> steps) {
        m_steps = std::move(steps);
    }

    void startTour() {
        if (m_steps.empty() || !parentWidget()) return;
        setGeometry(parentWidget()->rect());
        show();
        raise();
        setFocus();
        goToStep(0);
    }

    void syncLayout() {
        if (!isVisible() || !parentWidget()) return;
        setGeometry(parentWidget()->rect());
        positionCard();
        update();
    }

protected:
    void paintEvent(QPaintEvent* e) override {
        Q_UNUSED(e);
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        QPainterPath scrim;
        scrim.setFillRule(Qt::OddEvenFill);
        scrim.addRect(rect());

        QRect targetRect = currentTargetRect();
        if (targetRect.isValid()) {
            QRect padded = targetRect.adjusted(-4, -4, 4, 4);
            scrim.addRoundedRect(padded, 7.0, 7.0);
            p.fillPath(scrim, QColor(6, 8, 12, 178));

            p.setPen(QPen(QColor(59, 130, 246, 235), 2.2));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(padded, 7.0, 7.0);
        } else {
            p.fillPath(scrim, QColor(6, 8, 12, 178));
        }
    }

    void keyPressEvent(QKeyEvent* e) override {
        if (e->key() == Qt::Key_Escape) { finishTour(); return; }
        if (e->key() == Qt::Key_Right || e->key() == Qt::Key_Return) {
            if (m_index + 1 >= (int)m_steps.size()) finishTour();
            else goToStep(m_index + 1);
            return;
        }
        if (e->key() == Qt::Key_Left && m_index > 0) {
            goToStep(m_index - 1);
            return;
        }
        QWidget::keyPressEvent(e);
    }

private:
    void finishTour() {
        hide();
    }

    void goToStep(int idx) {
        if (idx < 0 || idx >= (int)m_steps.size()) return;
        m_index = idx;
        const TourStepSpec& st = m_steps[idx];
        if (st.onEnter) st.onEnter();

        m_badgeLbl->setText(QString("STEP %1 OF %2").arg(idx + 1).arg(m_steps.size()));
        m_titleLbl->setText(st.title);
        m_bodyLbl->setText(st.body);
        if (st.shortcutHint.isEmpty()) {
            m_keyLbl->hide();
        } else {
            m_keyLbl->show();
            m_keyLbl->setText(st.shortcutHint);
        }
        m_backBtn->setEnabled(idx > 0);
        m_nextBtn->setText(idx + 1 >= (int)m_steps.size() ? "Finish Tour" : "Next Step");
        m_card->adjustSize();
        positionCard();
        update();
    }

    QRect currentTargetRect() const {
        if (m_index < 0 || m_index >= (int)m_steps.size()) return QRect();
        QWidget* w = m_steps[m_index].targetFn ? m_steps[m_index].targetFn() : nullptr;
        if (!w || !w->isVisible() || !parentWidget()) return QRect();
        QPoint tl = w->mapTo(parentWidget(), QPoint(0, 0));
        return QRect(tl, w->size()).intersected(rect());
    }

    void positionCard() {
        m_card->adjustSize();
        const int cw = m_card->width();
        const int ch = m_card->height();
        const int pad = 16;
        QRect tr = currentTargetRect();

        QPoint pos((width() - cw) / 2, (height() - ch) / 2);
        if (tr.isValid()) {
            /* Try right, left, below, above — fallback to clean inset */
            if (tr.right() + pad + cw <= width() - 12) {
                pos = QPoint(tr.right() + pad, std::clamp(tr.top(), 46, height() - ch - 28));
            } else if (tr.left() - pad - cw >= 12) {
                pos = QPoint(tr.left() - pad - cw, std::clamp(tr.top(), 46, height() - ch - 28));
            } else if (tr.bottom() + pad + ch <= height() - 16) {
                pos = QPoint(std::clamp(tr.left(), 16, width() - cw - 16), tr.bottom() + pad);
            } else if (tr.top() - pad - ch >= 46) {
                pos = QPoint(std::clamp(tr.left(), 16, width() - cw - 16), tr.top() - pad - ch);
            } else {
                pos = QPoint(tr.center().x() - cw / 2, tr.bottom() - ch - 20);
            }
        }
        pos.setX(std::clamp(pos.x(), 12, std::max(12, width() - cw - 12)));
        pos.setY(std::clamp(pos.y(), 42, std::max(42, height() - ch - 12)));
        m_card->move(pos);
    }

    std::vector<TourStepSpec> m_steps;
    int m_index = 0;
    QFrame* m_card = nullptr;
    QLabel* m_badgeLbl = nullptr;
    QLabel* m_titleLbl = nullptr;
    QLabel* m_bodyLbl = nullptr;
    QLabel* m_keyLbl = nullptr;
    QPushButton* m_backBtn = nullptr;
    QPushButton* m_nextBtn = nullptr;
};

} // namespace rmj_ui
