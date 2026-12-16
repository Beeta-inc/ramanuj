#pragma once

#include <QApplication>
#include <QFont>
#include <QPalette>
#include <QStyleFactory>

namespace rmj_ui {

inline void applyProStudioTheme(QApplication& app) {
    app.setStyle(QStyleFactory::create("Fusion"));

    QFont uiFont("Inter", 9);
    uiFont.setStyleHint(QFont::SansSerif);
    app.setFont(uiFont);

    QPalette pal;
    pal.setColor(QPalette::Window,          QColor(22, 25, 32));
    pal.setColor(QPalette::WindowText,      QColor(229, 234, 242));
    pal.setColor(QPalette::Base,            QColor(15, 18, 24));
    pal.setColor(QPalette::AlternateBase,   QColor(28, 32, 41));
    pal.setColor(QPalette::ToolTipBase,     QColor(18, 22, 29));
    pal.setColor(QPalette::ToolTipText,     QColor(229, 234, 242));
    pal.setColor(QPalette::Text,            QColor(229, 234, 242));
    pal.setColor(QPalette::Button,          QColor(38, 44, 56));
    pal.setColor(QPalette::ButtonText,      QColor(229, 234, 242));
    pal.setColor(QPalette::BrightText,      QColor(255, 255, 255));
    pal.setColor(QPalette::Highlight,       QColor(46, 139, 255));
    pal.setColor(QPalette::HighlightedText, QColor(255, 255, 255));
    pal.setColor(QPalette::Disabled, QPalette::Text, QColor(115, 125, 142));
    pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(115, 125, 142));
    app.setPalette(pal);

    app.setStyleSheet(R"(
        QMainWindow {
            background-color: #161920;
        }
        QMenuBar {
            background-color: #11141a;
            color: #d6deeb;
            border-bottom: 1px solid #262c38;
            padding: 2px 6px;
        }
        QMenuBar::item {
            background: transparent;
            padding: 5px 10px;
            border-radius: 4px;
        }
        QMenuBar::item:selected {
            background-color: #262e3d;
        }
        QMenu {
            background-color: #1a1e26;
            color: #e2e8f0;
            border: 1px solid #2d3544;
            padding: 4px;
        }
        QMenu::item {
            padding: 6px 24px 6px 12px;
            border-radius: 4px;
        }
        QMenu::item:selected {
            background-color: #2e8bff;
            color: #ffffff;
        }
        QToolBar {
            background-color: #1a1e26;
            border-bottom: 1px solid #28303e;
            spacing: 6px;
            padding: 5px 8px;
        }
        QToolBar::separator {
            background-color: #2e3646;
            width: 1px;
            margin: 3px 4px;
        }
        QDockWidget {
            color: #dbe3ef;
            font-weight: 600;
            titlebar-close-icon: none;
        }
        QDockWidget::title {
            background-color: #1d222c;
            border: 1px solid #2a3140;
            border-bottom: 2px solid #2e8bff;
            padding: 6px 10px;
            text-align: left;
            font-size: 11px;
            letter-spacing: 0.4px;
        }
        QTabWidget::pane {
            border: 1px solid #2a3140;
            background-color: #181c23;
            border-radius: 4px;
        }
        QTabBar::tab {
            background-color: #1e232d;
            color: #9ba8bd;
            padding: 6px 12px;
            margin-right: 2px;
            border-top-left-radius: 4px;
            border-top-right-radius: 4px;
            border: 1px solid #29303e;
            border-bottom: none;
            font-weight: 500;
        }
        QTabBar::tab:selected {
            background-color: #262d3a;
            color: #ffffff;
            border-top: 2px solid #2e8bff;
        }
        QTabBar::tab:hover:!selected {
            background-color: #232934;
            color: #d6dfed;
        }
        QGroupBox {
            border: 1px solid #2a3140;
            border-radius: 6px;
            margin-top: 10px;
            padding-top: 10px;
            background-color: #191d25;
            font-weight: 600;
            color: #c5d1e2;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding: 0 5px;
            color: #8ab4f8;
        }
        QPushButton {
            background-color: #272e3b;
            color: #e4eaf3;
            border: 1px solid #353f52;
            border-radius: 5px;
            padding: 5px 11px;
            font-weight: 500;
        }
        QPushButton:hover {
            background-color: #313a4b;
            border-color: #495770;
        }
        QPushButton:pressed {
            background-color: #1f2530;
        }
        QPushButton:checked {
            background-color: #1f5ec4;
            border-color: #4a9eff;
            color: #ffffff;
        }
        QPushButton#piePlayBtn {
            background-color: #157347;
            border-color: #1ea868;
            color: #ffffff;
            font-weight: 700;
        }
        QPushButton#piePlayBtn:hover {
            background-color: #198754;
        }
        QPushButton#piePlayBtn:checked {
            background-color: #b42318;
            border-color: #ef4444;
        }
        QPushButton#dangerBtn {
            background-color: #4a2024;
            border-color: #7f2d34;
            color: #fecaca;
        }
        QPushButton#dangerBtn:hover {
            background-color: #6b2930;
        }
        QPushButton#accentBtn {
            background-color: #1d57b8;
            border-color: #3b82f6;
            color: #ffffff;
            font-weight: 600;
        }
        QPushButton#accentBtn:hover {
            background-color: #2563eb;
        }
        QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QListWidget, QTableWidget, QPlainTextEdit {
            background-color: #11141a;
            color: #e4eaf3;
            border: 1px solid #2b3343;
            border-radius: 4px;
            padding: 3px 6px;
            selection-background-color: #2e8bff;
        }
        QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus {
            border-color: #2e8bff;
        }
        QHeaderView::section {
            background-color: #1f2530;
            color: #aebcd1;
            border: none;
            border-right: 1px solid #2b3343;
            border-bottom: 1px solid #2b3343;
            padding: 4px 6px;
            font-weight: 600;
        }
        QSlider::groove:horizontal {
            height: 6px;
            background: #101319;
            border: 1px solid #2b3343;
            border-radius: 3px;
        }
        QSlider::sub-page:horizontal {
            background: #2e8bff;
            border-radius: 3px;
        }
        QSlider::handle:horizontal {
            background: #dbe6f7;
            border: 1px solid #2e8bff;
            width: 14px;
            height: 14px;
            margin: -5px 0;
            border-radius: 7px;
        }
        QProgressBar {
            background-color: #11141a;
            border: 1px solid #2b3343;
            border-radius: 4px;
            text-align: center;
            color: #e4eaf3;
            font-size: 10px;
        }
        QProgressBar::chunk {
            background-color: #2e8bff;
            border-radius: 3px;
        }
        QStatusBar {
            background-color: #11141a;
            color: #9ba8bd;
            border-top: 1px solid #262c38;
        }
        QScrollBar:vertical {
            background: #14171e;
            width: 10px;
        }
        QScrollBar::handle:vertical {
            background: #2d3544;
            border-radius: 4px;
            min-height: 24px;
        }
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
            height: 0px;
        }
    )");
}

} // namespace rmj_ui
