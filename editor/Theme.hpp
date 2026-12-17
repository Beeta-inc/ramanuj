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
            background-color: #181a20;
            border-bottom: 1px solid #262932;
            spacing: 4px;
            padding: 3px 8px;
        }
        QToolBar::separator {
            background: #2b2f3a;
            width: 1px;
            margin: 4px 6px;
        }
        QMainWindow::separator {
            background: #101216;
            width: 3px;
            height: 3px;
        }
        QMainWindow::separator:hover {
            background: #0070e0;
        }
        QDockWidget {
            color: #d4d7de;
            font-weight: 700;
            font-size: 11px;
            titlebar-close-icon: none;
        }
        QDockWidget::title {
            background-color: #1f2229;
            border-top: 1px solid #2a2e38;
            border-bottom: 1px solid #101216;
            padding: 5px 10px;
            text-align: left;
            letter-spacing: 0.3px;
        }
        QWidget#dockBody {
            background-color: #16181d;
        }
        QTabWidget::pane {
            border: 1px solid #262932;
            background-color: #181a20;
            border-radius: 3px;
        }
        QTabBar::tab {
            background-color: #13151a;
            color: #9ca3af;
            padding: 5px 12px;
            border-top-left-radius: 3px;
            border-top-right-radius: 3px;
            border: 1px solid #23262f;
            border-bottom: none;
            margin-right: 2px;
            font-weight: 600;
        }
        QTabBar::tab:selected {
            background-color: #20232b;
            color: #f4f4f5;
            border-top: 2px solid #0070e0;
        }
        QTabBar::tab:hover:!selected {
            background-color: #1b1e25;
            color: #d4d4d8;
        }
        QFrame#ueSection {
            background-color: #1c1e24;
            border: 1px solid #282c36;
            border-radius: 4px;
        }
        QToolButton#sectionToggle {
            background-color: #22252d;
            color: #e4e6eb;
            border: none;
            border-bottom: 1px solid #14161a;
            padding: 5px 9px;
            font-weight: 700;
            font-size: 11px;
            text-align: left;
        }
        QToolButton#sectionToggle:hover {
            background-color: #2a2e38;
        }
        QFrame#vpToolbar {
            background-color: rgba(16, 18, 24, 224);
            border: 1px solid #2d323e;
            border-radius: 5px;
        }
        QGroupBox {
            border: 1px solid #282c36;
            border-radius: 4px;
            margin-top: 10px;
            padding-top: 12px;
            font-weight: 700;
            color: #9ca3af;
            background-color: #1b1d23;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding: 0 6px;
        }
        QLabel#tagX, QLabel#tagY, QLabel#tagZ {
            color: #ffffff;
            font-weight: 800;
            font-size: 10px;
            border-radius: 2px;
            padding: 1px 4px;
            min-width: 14px;
            max-width: 16px;
        }
        QLabel#tagX { background-color: #b93838; }
        QLabel#tagY { background-color: #2e8b57; }
        QLabel#tagZ { background-color: #2b6cb0; }
        QDialog {
            background-color: #14171d;
            color: #e4e6eb;
        }
        QPushButton, QToolButton {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #2c303b, stop:1 #222630);
            color: #e4e6eb;
            border: 1px solid #363c4a;
            border-radius: 4px;
            padding: 3px 9px;
            font-weight: 600;
        }
        QPushButton:hover, QToolButton:hover {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #353b49, stop:1 #2b303c);
            border-color: #4c5569;
        }
        QPushButton:pressed, QToolButton:pressed {
            background-color: #1b1e25;
        }
        QPushButton:checked, QToolButton:checked {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #0b7ae8, stop:1 #0062c4);
            color: #ffffff;
            border-color: #40a0ff;
        }
        QPushButton#segBtn {
            padding: 2px 4px;
            border-radius: 4px;
        }
        QPushButton#accentBtn {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #0d74db, stop:1 #005bb8);
            border-color: #2c8aff;
            color: #ffffff;
        }
        QPushButton#accentBtn:hover {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #1883ed, stop:1 #0069d4);
        }
        QPushButton#piePlayBtn {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #258d58, stop:1 #1b6b42);
            border-color: #34c279;
            color: #ffffff;
            padding: 3px 11px;
        }
        QPushButton#piePlayBtn:hover {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #2ba366, stop:1 #217d4e);
        }
        QPushButton#piePlayBtn:checked {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #d94343, stop:1 #b53030);
            border-color: #f87171;
            color: #ffffff;
        }
        QPushButton#dangerBtn {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #5c282c, stop:1 #451d20);
            border-color: #82383e;
            color: #fecaca;
        }
        QPushButton#dangerBtn:hover {
            background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #733136, stop:1 #592428);
        }
        QToolButton#tinyIconBtn {
            padding: 0px;
            font-size: 11px;
            font-weight: 700;
        }
        QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox {
            background-color: #111317;
            color: #e4e6eb;
            border: 1px solid #2b2f3a;
            border-radius: 3px;
            padding: 2px 5px;
            min-height: 20px;
        }
        QDoubleSpinBox#axisX { border-left: 2px solid #e04848; }
        QDoubleSpinBox#axisY { border-left: 2px solid #38b262; }
        QDoubleSpinBox#axisZ { border-left: 2px solid #3b82f6; }
        QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus {
            border-color: #0070e0;
        }
        QComboBox::drop-down {
            border: none;
            width: 16px;
        }
        QListWidget, QTreeWidget, QTableWidget, QPlainTextEdit {
            background-color: #121418;
            color: #e4e6eb;
            border: 1px solid #262932;
            border-radius: 3px;
            alternate-background-color: #16181e;
            selection-background-color: #0066cc;
            selection-color: #ffffff;
        }
        QTreeWidget::item, QListWidget::item {
            padding: 3px 4px;
            border-radius: 3px;
        }
        QListWidget#cardGrid::item {
            background-color: #1b1e25;
            border: 1px solid #292d38;
            border-radius: 4px;
            margin: 2px;
            padding: 3px;
        }
        QListWidget#cardGrid::item:hover {
            background-color: #242833;
            border-color: #3f4759;
        }
        QListWidget#cardGrid::item:selected {
            background-color: #193a5e;
            border-color: #2d8cff;
        }
        QHeaderView::section {
            background-color: #1d2027;
            color: #9ca3af;
            border: none;
            border-right: 1px solid #292d36;
            border-bottom: 1px solid #292d36;
            padding: 4px 6px;
            font-weight: 700;
            font-size: 11px;
        }
        QSlider::groove:horizontal {
            height: 4px;
            background: #2b2f3a;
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
            background-color: #111317;
            border: 1px solid #2b2f3a;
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
            background-color: #111317;
            color: #9ca3af;
            border-top: 1px solid #242730;
        }
        QScrollBar:vertical {
            background: #121418;
            width: 6px;
        }
        QScrollBar::handle:vertical {
            background: #333744;
            border-radius: 3px;
            min-height: 24px;
        }
        QScrollBar::handle:vertical:hover {
            background: #4b5263;
        }
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
            height: 0px;
        }
    )");
}

} // namespace rmj_ui
