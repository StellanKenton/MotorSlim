"""Entry point: python -m msupper"""

from __future__ import annotations

import sys

import pyqtgraph as pg
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QGuiApplication
from PyQt6.QtWidgets import QApplication

from .theme import ui_font


def main() -> int:
    # Fractional scale factors (125 %, 150 %) render crisply instead of rounding
    QGuiApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    pg.setConfigOptions(antialias=True, useNumba=False)
    app = QApplication(sys.argv)
    app.setApplicationName("MotorSlim Upper")
    app.setOrganizationName("MotorSlim")
    app.setStyle("Fusion")
    app.setFont(ui_font())

    from .mainwindow import MainWindow

    win = MainWindow()
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
