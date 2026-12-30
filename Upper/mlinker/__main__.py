"""Entry point: python -m mlinker"""

from __future__ import annotations

import signal
import sys
import traceback

import pyqtgraph as pg
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QGuiApplication
from PyQt6.QtWidgets import QApplication

from msupper.theme import ui_font


def _report(kind, value, trace) -> None:
    # Without a hook PyQt aborts on an exception in a slot and the motor would keep turning
    traceback.print_exception(kind, value, trace)


def main() -> int:
    sys.excepthook = _report
    QGuiApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    pg.setConfigOptions(antialias=True, useNumba=False)
    app = QApplication(sys.argv)
    app.setApplicationName("Mlinker")
    app.setOrganizationName("MotorSlim")
    app.setStyle("Fusion")
    app.setFont(ui_font())

    from .window import MainWindow

    win = MainWindow()
    for name in ("SIGINT", "SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            # Python runs the handler between two timer slots of the window
            signal.signal(getattr(signal, name), lambda _s, _f: win.request_quit())
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
