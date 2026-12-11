"""iOS-style light / dark palettes and the application stylesheet."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

from PyQt6.QtCore import QObject, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QGuiApplication, QPalette
from PyQt6.QtWidgets import QApplication

# Latin glyphs come from the first family; CJK falls through to the first family that has them
UI_FONTS = ["Inter", "SF Pro Text", "Segoe UI", "PingFang SC", "Microsoft YaHei UI", "Noto Sans CJK SC"]
MONO_FONTS = ["JetBrains Mono", "Cascadia Mono", "SF Mono", "Consolas", "Noto Sans Mono CJK SC"]
UI_POINT_SIZE = 10


@dataclass(frozen=True)
class Palette:
    """Colors follow Apple's iOS system colors for the given appearance."""

    name: str
    background: str        # systemGroupedBackground
    card: str              # secondarySystemGroupedBackground
    fill: str              # tertiarySystemFill: inputs, segmented track
    fill_strong: str       # secondarySystemFill: pressed states
    segment: str           # selected segment
    label: str
    label2: str            # secondaryLabel
    label3: str            # tertiaryLabel
    separator: str
    blue: str
    green: str
    red: str
    orange: str
    switch_off: str
    plot_grid: int         # grid alpha 0..255
    series: Tuple[str, ...]


LIGHT = Palette(
    name="light",
    background="#F2F2F7",
    card="#FFFFFF",
    fill="rgba(118,118,128,0.12)",
    fill_strong="rgba(118,118,128,0.20)",
    segment="#FFFFFF",
    label="#000000",
    label2="rgba(60,60,67,0.60)",
    label3="rgba(60,60,67,0.30)",
    separator="rgba(60,60,67,0.29)",
    blue="#007AFF",
    green="#34C759",
    red="#FF3B30",
    orange="#FF9500",
    switch_off="#E9E9EA",
    plot_grid=40,
    series=("#007AFF", "#FF9500", "#34C759", "#FF2D55", "#AF52DE", "#30B0C7", "#5856D6", "#FFCC00"),
)

DARK = Palette(
    name="dark",
    background="#000000",
    card="#1C1C1E",
    fill="rgba(118,118,128,0.24)",
    fill_strong="rgba(118,118,128,0.32)",
    segment="#636366",
    label="#FFFFFF",
    label2="rgba(235,235,245,0.60)",
    label3="rgba(235,235,245,0.30)",
    separator="rgba(84,84,88,0.65)",
    blue="#0A84FF",
    green="#30D158",
    red="#FF453A",
    orange="#FF9F0A",
    switch_off="#39393D",
    plot_grid=55,
    series=("#0A84FF", "#FF9F0A", "#30D158", "#FF375F", "#BF5AF2", "#40C8E0", "#5E5CE6", "#FFD60A"),
)


def qcolor(spec: str) -> QColor:
    """QColor from '#RRGGBB' or 'rgba(r,g,b,a)' with a 0..1 alpha."""
    if spec.startswith("rgba"):
        r, g, b, a = (x.strip() for x in spec[5:-1].split(","))
        c = QColor(int(r), int(g), int(b))
        c.setAlphaF(float(a))
        return c
    return QColor(spec)


def ui_font(point_size: float = UI_POINT_SIZE, weight: QFont.Weight = QFont.Weight.Normal) -> QFont:
    f = QFont()
    f.setFamilies(UI_FONTS)
    f.setPointSizeF(point_size)
    f.setWeight(weight)
    return f


def mono_font(point_size: float = UI_POINT_SIZE - 0.5) -> QFont:
    f = QFont()
    f.setFamilies(MONO_FONTS)
    f.setPointSizeF(point_size)
    f.setStyleHint(QFont.StyleHint.Monospace)
    return f


def stylesheet(p: Palette) -> str:
    return f"""
QWidget {{ color: {p.label}; }}
QMainWindow, #Root, #Sidebar, #SidebarBody {{ background: {p.background}; }}
QScrollArea {{ background: transparent; border: none; }}
#Card {{ background: {p.card}; border-radius: 14px; }}
#Separator {{ background: {p.separator}; max-height: 1px; min-height: 1px; border: none; }}
QLabel {{ background: transparent; }}
QLabel#LargeTitle {{ font-size: 26px; font-weight: 700; }}
QLabel#Title {{ font-size: 17px; font-weight: 600; }}
QLabel#SectionHeader {{ color: {p.label2}; font-size: 12px; padding: 0 16px; }}
QLabel#Secondary {{ color: {p.label2}; }}
QLabel#Tertiary {{ color: {p.label3}; }}
QLabel#Value {{ color: {p.label2}; }}
QLineEdit {{
    background: {p.fill}; border: 2px solid transparent; border-radius: 10px;
    padding: 5px 9px; selection-background-color: {p.blue}; selection-color: #FFFFFF;
}}
QLineEdit:focus {{ border-color: {p.blue}; }}
QLineEdit:disabled {{ color: {p.label3}; }}
QPushButton {{
    background: {p.fill}; color: {p.blue}; border: none; border-radius: 10px;
    padding: 7px 14px; font-weight: 600;
}}
QPushButton:hover {{ background: {p.fill_strong}; }}
QPushButton:disabled {{ color: {p.label3}; }}
QPushButton#Primary {{ background: {p.blue}; color: #FFFFFF; }}
QPushButton#Primary:hover {{ background: {p.blue}; }}
QPushButton#Primary:pressed {{ background: {p.fill_strong}; }}
QPushButton#Destructive {{ background: {p.red}; color: #FFFFFF; }}
QPushButton#Destructive:pressed {{ background: {p.fill_strong}; }}
QPushButton:checked {{ background: {p.blue}; color: #FFFFFF; }}
QPushButton#Record {{ color: {p.red}; }}
QPushButton#Plain {{ background: transparent; padding: 4px 6px; font-weight: 500; }}
QPushButton#Plain:hover {{ background: {p.fill}; }}
QPlainTextEdit {{
    background: transparent; border: none; selection-background-color: {p.blue};
    selection-color: #FFFFFF;
}}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 4px 2px; }}
QScrollBar::handle:vertical {{ background: {p.label3}; border-radius: 3px; min-height: 30px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px 4px; }}
QScrollBar::handle:horizontal {{ background: {p.label3}; border-radius: 3px; min-width: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line, QScrollBar::add-page, QScrollBar::sub-page {{
    background: none; border: none; width: 0; height: 0;
}}
QSplitter::handle {{ background: transparent; }}
QToolTip {{
    background: {p.card}; color: {p.label}; border: 1px solid {p.separator};
    border-radius: 6px; padding: 4px 8px;
}}
QMenu {{ background: {p.card}; border: 1px solid {p.separator}; border-radius: 10px; padding: 6px; }}
QMenu::item {{ padding: 6px 16px; border-radius: 6px; }}
QMenu::item:selected {{ background: {p.blue}; color: #FFFFFF; }}
"""


class ThemeManager(QObject):
    """Owns the current palette; widgets repaint on `changed`."""

    changed = pyqtSignal(object)

    def __init__(self) -> None:
        super().__init__()
        self.palette: Palette = LIGHT

    @staticmethod
    def system_is_dark() -> bool:
        hints = QGuiApplication.styleHints()
        return hints is not None and hints.colorScheme() == Qt.ColorScheme.Dark

    def apply(self, name: str) -> None:
        self.palette = DARK if name == "dark" else LIGHT
        p = self.palette
        app = QApplication.instance()
        qp = QPalette()
        for role, spec in (
            (QPalette.ColorRole.Window, p.background),
            (QPalette.ColorRole.Base, p.card),
            (QPalette.ColorRole.AlternateBase, p.background),
            (QPalette.ColorRole.Text, p.label),
            (QPalette.ColorRole.WindowText, p.label),
            (QPalette.ColorRole.ButtonText, p.label),
            (QPalette.ColorRole.Button, p.card),
            (QPalette.ColorRole.Highlight, p.blue),
            (QPalette.ColorRole.HighlightedText, "#FFFFFF"),
            (QPalette.ColorRole.PlaceholderText, p.label3),
            (QPalette.ColorRole.ToolTipBase, p.card),
            (QPalette.ColorRole.ToolTipText, p.label),
        ):
            qp.setColor(role, qcolor(spec))
        app.setPalette(qp)
        app.setStyleSheet(stylesheet(p))
        self.changed.emit(p)


THEME = ThemeManager()
