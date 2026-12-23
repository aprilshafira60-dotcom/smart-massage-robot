"""Operator GUI.

PyQt5 and PyQt6 are both installed on the lab PC. pyqtgraph picks PyQt6 when it
is imported before PyQt5, and its widgets then abort the PyQt5 application
("QWidget: Must construct a QApplication before a QWidget"). Pin it to PyQt5
before any gui module imports pyqtgraph.
"""

import os

os.environ.setdefault("PYQTGRAPH_QT_LIB", "PyQt5")

import PyQt5.QtWidgets  # noqa: E402,F401  (load PyQt5 first)
