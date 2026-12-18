#pragma once

#include <QDialog>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <functional>
#include <vector>

#include "StudioIcons.hpp"

namespace rmj_ui {

struct StudioCommandEntry {
    QString category;
    QString title;
    QString subtitle;
    QString shortcut;
    QIcon icon;
    std::function<void()> action;
};

/**
 * UE5 / Blender / VS Code style fuzzy Command Palette (Ctrl+K / Ctrl+P).
 * No Q_OBJECT macro needed so compilation remains dependency-light.
 */
class CommandPaletteDialog : public QDialog {
public:
    explicit CommandPaletteDialog(QWidget* parent = nullptr)
        : QDialog(parent, Qt::Dialog | Qt::FramelessWindowHint) {
        setModal(true);
        setAttribute(Qt::WA_StyledBackground, true);
        resize(620, 420);
        installEventFilter(this);

        setStyleSheet(
            "QDialog { background-color: #151922; border: 1px solid #3b475e; border-radius: 8px; }"
            "QLineEdit { background-color: #0d1016; color: #f1f5f9; border: 1px solid #2c3547; "
            "border-radius: 6px; padding: 9px 12px; font-size: 13px; }"
            "QLineEdit:focus { border-color: #3b82f6; }"
            "QListWidget { background: transparent; border: none; outline: none; }"
            "QListWidget::item { padding: 7px 10px; border-radius: 5px; margin: 1px 0px; color: #e2e8f0; }"
            "QListWidget::item:selected { background-color: #1f3b64; color: #ffffff; border: 1px solid #3b82f6; }"
            "QListWidget::item:hover:!selected { background-color: #1d222c; }"
        );

        auto* v = new QVBoxLayout(this);
        v->setContentsMargins(10, 10, 10, 10);
        v->setSpacing(8);

        auto* hdrRow = new QHBoxLayout();
        hdrRow->setSpacing(8);
        auto* ico = new QLabel(this);
        ico->setPixmap(makeStudioIcon(StudioIcon::Command, QColor(96, 165, 250), 18).pixmap(18, 18));
        hdrRow->addWidget(ico);
        auto* hdrTxt = new QLabel("Studio Command & Actor Palette", this);
        hdrTxt->setStyleSheet("color: #93c5fd; font-size: 11px; font-weight: 700; letter-spacing: 0.4px;");
        hdrRow->addWidget(hdrTxt, 1);
        auto* hintLbl = new QLabel("Enter: Run  ·  Up/Down: Navigate  ·  Esc: Close", this);
        hintLbl->setStyleSheet("color: #64748b; font-size: 10px;");
        hdrRow->addWidget(hintLbl);
        v->addLayout(hdrRow);

        m_queryEdit = new QLineEdit(this);
        m_queryEdit->setPlaceholderText("Search Studio commands, actors, lights, materials, or presets...");
        m_queryEdit->setClearButtonEnabled(true);
        v->addWidget(m_queryEdit);

        m_list = new QListWidget(this);
        m_list->setIconSize(QSize(18, 18));
        v->addWidget(m_list, 1);

        connect(m_queryEdit, &QLineEdit::textChanged, this, [this](const QString& q) { rebuildList(q); });
        connect(m_list, &QListWidget::itemActivated, this, [this](QListWidgetItem*) { executeCurrent(); });

        if (parent) {
            QRect pg = parent->frameGeometry();
            move(pg.center().x() - width() / 2, pg.top() + std::max(72, pg.height() / 6));
        }
    }

    void setCommands(std::vector<StudioCommandEntry> cmds) {
        m_commands = std::move(cmds);
        rebuildList(m_queryEdit->text());
        m_queryEdit->setFocus();
    }

    void addCommand(StudioCommandEntry cmd) {
        m_commands.push_back(std::move(cmd));
    }

    void openPalette() {
        rebuildList(QString());
        m_queryEdit->clear();
        m_queryEdit->setFocus();
        exec();
    }

    int visibleCommandCount() const { return m_list ? m_list->count() : 0; }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (watched == this && event->type() == QEvent::WindowDeactivate && isVisible()) {
            reject();
            return true;
        }
        return QDialog::eventFilter(watched, event);
    }

    void keyPressEvent(QKeyEvent* event) override {
        if (event->key() == Qt::Key_Down && m_list->count() > 0) {
            m_list->setCurrentRow((m_list->currentRow() + 1) % m_list->count());
            event->accept();
            return;
        }
        if (event->key() == Qt::Key_Up && m_list->count() > 0) {
            m_list->setCurrentRow((m_list->currentRow() - 1 + m_list->count()) % m_list->count());
            event->accept();
            return;
        }
        if (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
            executeCurrent();
            event->accept();
            return;
        }
        if (event->key() == Qt::Key_Escape) {
            reject();
            event->accept();
            return;
        }
        QDialog::keyPressEvent(event);
    }

private:
    static int fuzzyScore(const QString& needle, const QString& hay) {
        if (needle.isEmpty()) return 1;
        QString n = needle.toLower();
        QString h = hay.toLower();
        int idx = h.indexOf(n);
        if (idx >= 0) {
            return 200 - std::min(idx, 100);
        }
        int ni = 0;
        int score = 0;
        int streak = 0;
        for (int hi = 0; hi < h.size() && ni < n.size(); ++hi) {
            if (h[hi] == n[ni]) {
                score += 10 + streak * 5;
                ++streak;
                ++ni;
            } else {
                streak = 0;
            }
        }
        return (ni == n.size()) ? std::max(1, score) : 0;
    }

    void rebuildList(const QString& query) {
        m_list->clear();
        m_filteredIndices.clear();

        struct ScoredIdx { int idx; int score; };
        std::vector<ScoredIdx> matches;
        for (int i = 0; i < (int)m_commands.size(); ++i) {
            const auto& c = m_commands[i];
            QString combined = c.category + " " + c.title + " " + c.subtitle;
            int sc = fuzzyScore(query.trimmed(), combined);
            if (sc > 0) {
                matches.push_back({i, sc});
            }
        }
        if (!query.trimmed().isEmpty()) {
            std::stable_sort(matches.begin(), matches.end(), [](const ScoredIdx& a, const ScoredIdx& b) {
                return a.score > b.score;
            });
        }

        for (const auto& m : matches) {
            const auto& c = m_commands[m.idx];
            m_filteredIndices.push_back(m.idx);
            QString text = QString("[%1]  %2").arg(c.category, c.title);
            if (!c.subtitle.isEmpty()) {
                text += QString("  —  %1").arg(c.subtitle);
            }
            if (!c.shortcut.isEmpty()) {
                text += QString("   [%1]").arg(c.shortcut);
            }
            auto* it = new QListWidgetItem(c.icon, text, m_list);
            it->setData(Qt::UserRole, (int)(m_filteredIndices.size() - 1));
        }
        if (m_list->count() > 0) {
            m_list->setCurrentRow(0);
        }
    }

    void executeCurrent() {
        int row = m_list->currentRow();
        if (row < 0 || row >= (int)m_filteredIndices.size()) return;
        int cmdIdx = m_filteredIndices[row];
        auto fn = m_commands[cmdIdx].action;
        accept();
        if (fn) fn();
    }

    QLineEdit* m_queryEdit = nullptr;
    QListWidget* m_list = nullptr;
    std::vector<StudioCommandEntry> m_commands;
    std::vector<int> m_filteredIndices;
};

} // namespace rmj_ui
