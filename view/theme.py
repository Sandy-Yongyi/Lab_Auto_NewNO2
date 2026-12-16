"""Dark industrial color system shared by Qt views."""

import re

UI_SCALE = 1.25


def ui_px(value: int) -> int:
    """Scale interface dimensions, independent of the OpenGL scene."""
    return int(value * UI_SCALE + 0.5)


BACKGROUND = "#14263b"
PANEL = "#1b314a"
PANEL_ALT = "#253f5d"
FIELD = "#172c43"
LINE = "#5a80a4"
TEXT = "#dcecff"
MUTED = "#a7c0d9"
CYAN = "#24d5e6"
ORANGE = "#ffb351"
GREEN = "#2bd49d"
RED = "#f56b70"
DANGER_BACKGROUND = "#512c3b"
DANGER_LINE = "#b96878"


def build_industrial_stylesheet() -> str:
    stylesheet = f"""
        QMainWindow, QWidget {{ background: {BACKGROUND}; color: {TEXT}; font-family: 'Microsoft YaHei'; font-size: 13px; }}
        QLabel, QCheckBox {{ background: transparent; }}
        QFrame#panel {{ background: {PANEL}; border: 1px solid {LINE}; border-radius: 8px; }}
        QPushButton {{ background: #214564; border: 1px solid {LINE}; border-radius: 6px; color: {TEXT}; padding: 9px 12px; }}
        QPushButton:hover {{ border-color: {CYAN}; background: #2b5775; }}
        QPushButton:disabled {{ color: #93acc5; background: #20354b; border-color: #4b6884; }}
        QPushButton#primary {{ background: #0d6174; border-color: {CYAN}; }}
        QPushButton#danger {{ background: {DANGER_BACKGROUND}; border-color: {DANGER_LINE}; color: #ffd8da; }}
        QPushButton#primary:disabled, QPushButton#danger:disabled {{ color: #93acc5; background: #20354b; border-color: #4b6884; }}
        QLineEdit, QSpinBox, QDoubleSpinBox, QPlainTextEdit, QTableView {{ background: {FIELD}; border: 1px solid {LINE}; border-radius: 5px; color: {TEXT}; padding: 6px; }}
        QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{ border-color: {CYAN}; }}
        QTableView {{ gridline-color: {LINE}; }}
        QComboBox {{ background: {PANEL}; border: 1px solid {LINE}; border-radius: 5px; padding: 7px 12px; }}
        QComboBox QAbstractItemView {{ background: {PANEL}; color: {TEXT}; selection-background-color: #123c55; }}
        QTabWidget::pane {{ border: 1px solid {LINE}; border-radius: 5px; }}
        QTabBar::tab {{ background: {PANEL}; color: {MUTED}; padding: 10px 18px; margin-right: 3px; }}
        QTabBar::tab:selected {{ background: {PANEL_ALT}; color: {CYAN}; border-bottom: 2px solid {CYAN}; }}
        QHeaderView::section {{ background: {PANEL_ALT}; color: {TEXT}; padding: 8px; border: none; border-bottom: 1px solid {LINE}; }}
        QListWidget {{ background: {FIELD}; border: 1px solid {LINE}; border-radius: 5px; outline: none; color: {MUTED}; }}
        QListWidget::item {{ padding: 10px 12px; margin: 2px 4px; border-radius: 6px; }}
        QListWidget::item:selected {{ background: #123c55; border-left: 3px solid {CYAN}; color: #e9fbff; }}
        QProgressBar {{ background: {PANEL_ALT}; border: 1px solid {LINE}; border-radius: 3px; height: 7px; text-align: center; }}
        QProgressBar::chunk {{ background: {CYAN}; border-radius: 3px; }}
    """
    return re.sub(r"\b(\d+)px\b", lambda match: f"{ui_px(int(match.group(1)))}px", stylesheet)
