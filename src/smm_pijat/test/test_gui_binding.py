"""The GUI must use PyQt5 for pyqtgraph too (PyQt6 is also installed on the lab PC)."""

import subprocess
import sys


def test_pyqtgraph_uses_pyqt5():
    code = ("import smm_pijat.gui.main_window, pyqtgraph.Qt as q, sys; "
            "print(q.QT_LIB); print('PyQt6.QtWidgets' in sys.modules)")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    lib, pyqt6_loaded = out.stdout.split()
    assert lib == "PyQt5"
    assert pyqt6_loaded == "False"
