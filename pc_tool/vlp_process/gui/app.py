"""Main window: Convert tab (scans in, clouds out) and Firmware tab."""

from __future__ import annotations

import os
import sys

from PySide6.QtCore import QProcess
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QApplication, QMainWindow, QTabWidget

from .. import __version__
from .convert_tab import ConvertTab
from .firmware_tab import FirmwareTab
from .settings import Settings


class MainWindow(QMainWindow):
    def __init__(self, settings: Settings | None = None):
        super().__init__()
        self.settings = settings or Settings()
        self.setWindowTitle(f"VLP_LIDAR processor {__version__}")
        self.resize(1500, 900)
        tabs = QTabWidget()
        self.convert = ConvertTab(self.settings)
        self.firmware = FirmwareTab(self.settings)
        self.firmware.restart_requested.connect(self.restart)
        tabs.addTab(self.convert, "Convert")
        tabs.addTab(self.firmware, "Firmware")
        self.setCentralWidget(tabs)

    def restart(self):
        QProcess.startDetached(sys.executable, ["-m", "vlp_process.gui"], os.getcwd())
        self.close()

    def closeEvent(self, e):
        self.convert.shutdown()
        self.firmware.shutdown()
        super().closeEvent(e)


ICON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vlp_icon.png")


def main(argv=None) -> int:
    if sys.platform == "win32":
        # own taskbar identity, so Windows shows our icon instead of Python's
        try:
            import ctypes
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("VLP_LIDAR.processor")
        except Exception:
            pass
    app = QApplication.instance() or QApplication(argv if argv is not None else sys.argv)
    app.setWindowIcon(QIcon(ICON))
    w = MainWindow()
    w.show()
    paths = [a for a in (argv if argv is not None else sys.argv)[1:] if os.path.exists(a)]
    if paths:   # e.g. folders dropped onto the desktop shortcut
        w.convert.add_paths(paths)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
