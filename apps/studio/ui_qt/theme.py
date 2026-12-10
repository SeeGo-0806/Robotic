"""
theme.py — Alicia-M V4 实验室工程上位机暗色高对比主题样式表
"""

DARK_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #0d1117;
    color: #e6edf3;
    font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
    font-size: 12px;
}
QGroupBox {
    border: 1px solid #30363d;
    border-radius: 6px;
    margin-top: 10px;
    padding: 8px 6px 6px 6px;
    font-weight: bold;
    color: #79c0ff;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
}
QTabWidget::pane {
    border: 1px solid #30363d;
    border-radius: 5px;
    background-color: #161b22;
}
QTabBar::tab {
    background-color: #0d1117;
    color: #8b949e;
    border: 1px solid #30363d;
    border-bottom: none;
    padding: 6px 12px;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
    margin-right: 2px;
    font-weight: bold;
}
QTabBar::tab:selected {
    background-color: #161b22;
    color: #58a6ff;
    border-bottom: 2px solid #58a6ff;
}
QPushButton {
    background-color: #21262d;
    color: #e6edf3;
    border: 1px solid #30363d;
    border-radius: 5px;
    padding: 5px 10px;
    font-weight: 500;
}
QPushButton:hover {
    background-color: #30363d;
    border-color: #58a6ff;
}
QPushButton:pressed {
    background-color: #1f6feb;
}
QPushButton:disabled {
    color: #484f58;
    background-color: #161b22;
}
QPushButton#primaryBtn {
    background-color: #1f6feb;
    border-color: #388bfd;
    color: #ffffff;
    font-weight: bold;
}
QPushButton#primaryBtn:hover {
    background-color: #388bfd;
}
QPushButton#successBtn {
    background-color: #238636;
    border-color: #2ea043;
    color: #ffffff;
    font-weight: bold;
}
QPushButton#successBtn:hover {
    background-color: #2ea043;
}
QPushButton#dangerBtn {
    background-color: #b60205;
    border-color: #f85149;
    color: #ffffff;
    font-weight: bold;
}
QPushButton#dangerBtn:hover {
    background-color: #da3633;
}
QPushButton#warnBtn {
    background-color: #9e6a03;
    border-color: #d29922;
    color: #ffffff;
    font-weight: bold;
}
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {
    background-color: #0d1117;
    color: #e6edf3;
    border: 1px solid #30363d;
    border-radius: 4px;
    padding: 3px 6px;
}
QComboBox:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {
    border-color: #58a6ff;
}
QSlider::groove:horizontal {
    height: 6px;
    background: #21262d;
    border-radius: 3px;
}
QSlider::handle:horizontal {
    background: #58a6ff;
    width: 14px;
    height: 14px;
    margin: -4px 0;
    border-radius: 7px;
}
QTableWidget, QTreeWidget, QListWidget, QPlainTextEdit {
    background-color: #0d1117;
    color: #e6edf3;
    border: 1px solid #30363d;
    border-radius: 4px;
    gridline-color: #21262d;
    selection-background-color: #1f6feb;
}
QHeaderView::section {
    background-color: #161b22;
    color: #8b949e;
    border: 1px solid #21262d;
    padding: 4px;
    font-weight: bold;
}
QScrollBar:vertical {
    background: #0d1117;
    width: 10px;
}
QScrollBar::handle:vertical {
    background: #30363d;
    border-radius: 5px;
    min-height: 20px;
}
QCheckBox {
    spacing: 6px;
}
QStatusBar {
    background-color: #161b22;
    color: #8b949e;
    border-top: 1px solid #30363d;
}
QWidget#leftNavRail {
    background-color: #161b22;
    border-right: 1px solid #30363d;
}
QPushButton#navBtn {
    background-color: transparent;
    color: #8b949e;
    border: none;
    border-left: 3px solid transparent;
    border-radius: 0px;
    padding: 11px 10px;
    text-align: left;
    font-size: 13px;
    font-weight: 600;
}
QPushButton#navBtn:hover {
    background-color: #21262d;
    color: #e6edf3;
}
QPushButton#navBtn:checked {
    background-color: #1c2433;
    color: #58a6ff;
    border-left: 3px solid #58a6ff;
}
QFrame#homeCard {
    background-color: #161b22;
    border: 1px solid #30363d;
    border-radius: 10px;
}
QFrame#homeCard:hover {
    border-color: #58a6ff;
}
"""
