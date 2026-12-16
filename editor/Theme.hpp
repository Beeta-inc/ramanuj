#pragma once

#include <QApplication>
#include <QFont>
#include <QPalette>
#include <QStyleFactory>

namespace rmj_ui {

/** Apply Unreal Engine 5-inspired Dark Charcoal & Cobalt studio palette and stylesheet. */
inline void applyProStudioTheme(QApplication& app) {
    app.setStyle(QStyleFactory::create("Fusion"));

    QFont uiFont("Inter", 9);
    uiFont.setStyleHint(QFont::SansSerif);
    app.setFont(uiFont);

    QPalette pal;
    pal.setColor(QPalette::Window,          QColor(24, 24, 24));
    pal.setColor(QPalette::WindowText,      QColor(224, 224, 224));
    pal.setColor(QPalette::Base,            QColor(16, 16, 16));
    pal.setColor(QPalette::AlternateBase,   QColor(30, 30, 30));
    pal.setColor(QPalette::ToolTipBase,     QColor(18, 18, 20));
    pal.setColor(QPalette::ToolTipText,     QColor(235, 238, 244));
    pal.setColor(QPalette::Text,            QColor(224, 224, 224));
    pal.setColor(QPalette::Button,          QColor(42, 42, 42));
    pal.setColor(QPalette::ButtonText,      QColor(226, 226, 226));
    pal.setColor(QPalette::BrightText,      QColor(255, 255, 255));
    pal.setColor(QPalette::Highlight,       QColor(0, 112, 224));
    pal.setColor(QPalette::HighlightedText, QColor(255, 255, 255));
    pal.setColor(QPalette::Disabled, QPalette::Text, QColor(110, 110, 116));
    pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(110, 110, 116));
    app.setPalette(pal);

    app.setStyleSheet(R"(
        QMainWindow {
            background-color: #151515;
        }
        QMenuBar {
            background-color: #141414;
            color: #d4d4d8;
            border-bottom: 1px solid #262626;
            padding: 2px 6px;
        }
        QMenuBar::item {
            background: transparent;
            padding: 4px 10px;
            border-radius: 3px;
        }
        QMenuBar::item:selected {
            background-color: #2b2b2b;
        }
        QMenu {
            background-color: #1f1f1f;
            color: #e4e4e7;
            border: 1px solid #353535;
            padding: 4px;
        }
        QMenu::item {
            padding: 6px 26px 6px 12px;
            border-radius: 3px;
        }
        QMenu::item:selected {
            background-color: #0070e0;
            color: #ffffff;
        }
        QToolBar {
            background-color: #1c1c1c;
            border-bottom: 1px solid #2c2c2c;
            spacing: 5px;
            padding: 4px 8px;
        }
        QToolBar::separator {
            background: #333333;
            width: 1px;
            margin: 3px 6px;
        }
        QDockWidget {
            color: #d4d4d8;
            font-weight: 700;
            font-size: 11px;
            titlebar-close-icon: none;
        }
        QDockWidget::title {
            background-color: #232323;
            border-top: 1px solid #323232;
            border-bottom: 1px solid #121212;
            padding: 6px 10px;
            text-align: left;
            letter-spacing: 0.4px;
        }
        QWidget#dockBody {
            background-color: #1a1a1a;
        }
        QTabWidget::pane {
            border: 1px solid #2c2c2c;
            background-color: #1b1b1b;
            border-radius: 2px;
        }
        QTabBar::tab {
            background-color: #161616;
            color: #9ca3af;
            padding: 6px 13px;
            border-top-left-radius: 3px;
            border-top-right-radius: 3px;
            border: 1px solid #262626;
            border-bottom: none;
            margin-right: 2px;
            font-weight: 600;
        }
        QTabBar::tab:selected {
            background-color: #242424;
            color: #f4f4f5;
            border-top: 2px solid #0070e0;
        }
        QTabBar::tab:hover:!selected {
            background-color: #202020;
            color: #d4d4d8;
        }
        QFrame#ueSection {
            background-color: #1f1f1f;
            border: 1px solid #2d2d2d;
            border-radius: 4px;
        }
        QToolButton#sectionToggle {
            background-color: #272727;
            color: #e4e4e7;
            border: none;
            border-bottom: 1px solid #181818;
            padding: 5px 8px;
            font-weight: 700;
            font-size: 11px;
            text-align: left;
        }
        QToolButton#sectionToggle:hover {
            background-color: #303030;
        }
        QFrame#vpToolbar {
            background-color: rgba(20, 22, 26, 220);
            border: 1px solid #32363e;
            border-radius: 5px;
        }
        QGroupBox {
            border: 1px solid #2d2d2d;
            border-radius: 4px;
            margin-top: 10px;
            padding-top: 12px;
            font-weight: 700;
            color: #a1a1aa;
            background-color: #1d1d1d;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding: 0 6px;
        }
        QPushButton, QToolButton {
            background-color: #2a2a2a;
            color: #e4e4e7;
            border: 1px solid #3a3a3a;
            border-radius: 3px;
            padding: 4px 9px;
            font-weight: 600;
        }
        QPushButton:hover, QToolButton:hover {
            background-color: #363636;
            border-color: #4f4f56;
        }
        QPushButton:pressed, QToolButton:pressed {
            background-color: #222222;
        }
        QPushButton:checked, QToolButton:checked {
            background-color: #0070e0;
            color: #ffffff;
            border-color: #3b9eff;
        }
        QPushButton#accentBtn {
            background-color: #0066cc;
            border-color: #2684ff;
            color: #ffffff;
        }
        QPushButton#accentBtn:hover {
            background-color: #0077ed;
        }
        QPushButton#piePlayBtn {
            background-color: #1f7a4c;
            border-color: #2fb370;
            color: #ffffff;
            padding: 4px 12px;
        }
        QPushButton#piePlayBtn:hover {
            background-color: #25915b;
        }
        QPushButton#piePlayBtn:checked {
            background-color: #c93b3b;
            border-color: #ef6363;
            color: #ffffff;
        }
        QPushButton#dangerBtn {
            background-color: #522424;
            border-color: #7d3636;
            color: #fecaca;
        }
        QPushButton#dangerBtn:hover {
            background-color: #732d2d;
        }
        QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox {
            background-color: #121212;
            color: #e4e4e7;
            border: 1px solid #303030;
            border-radius: 3px;
            padding: 3px 6px;
            min-height: 20px;
        }
        QDoubleSpinBox#axisX { border-left: 3px solid #e04848; }
        QDoubleSpinBox#axisY { border-left: 3px solid #38b262; }
        QDoubleSpinBox#axisZ { border-left: 3px solid #3b82f6; }
        QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus {
            border-color: #0070e0;
        }
        QComboBox::drop-down {
            border: none;
            width: 18px;
        }
        QListWidget, QTreeWidget, QTableWidget, QPlainTextEdit {
            background-color: #141414;
            color: #e4e4e7;
            border: 1px solid #2b2b2b;
            border-radius: 3px;
            alternate-background-color: #191919;
            selection-background-color: #0070e0;
            selection-color: #ffffff;
        }
        QHeaderView::section {
            background-color: #222222;
            color: #a1a1aa;
            border: none;
            border-right: 1px solid #2e2e2e;
            border-bottom: 1px solid #2e2e2e;
            padding: 4px 6px;
            font-weight: 700;
            font-size: 11px;
        }
        QSlider::groove:horizontal {
            height: 4px;
            background: #2e2e2e;
            border-radius: 2px;
        }
        QSlider::sub-page:horizontal {
            background: #0070e0;
            border-radius: 2px;
        }
        QSlider::handle:horizontal {
            background: #e4e4e7;
            border: 1px solid #111111;
            width: 12px;
            margin: -4px 0;
            border-radius: 6px;
        }
        QProgressBar {
            background-color: #121212;
            border: 1px solid #2f2f2f;
            border-radius: 3px;
            text-align: center;
            color: #f4f4f5;
            font-weight: 700;
        }
        QProgressBar::chunk {
            background-color: #2bb673;
            border-radius: 2px;
        }
        QStatusBar {
            background-color: #121212;
            color: #a1a1aa;
            border-top: 1px solid #262626;
        }
        QScrollBar:vertical {
            background: #141414;
            width: 8px;
        }
        QScrollBar::handle:vertical {
            background: #353535;
            border-radius: 4px;
            min-height: 24px;
        }
        QScrollBar::handle:vertical:hover {
            background: #4b4b52;
        }
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
            height: 0px;
        }
    )");
}

} // namespace rmj_ui
