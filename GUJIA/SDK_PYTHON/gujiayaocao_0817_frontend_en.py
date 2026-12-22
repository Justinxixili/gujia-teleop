# -*- coding: utf-8 -*-
"""English entry point for the skeleton teleop frontend.

Run this file to open the UI in English without touching any config:

    python gujiayaocao_0817_frontend_en.py

It simply sets GUJIAYAOCAO_LANG=en and reuses the shared frontend implementation,
so there is no duplicated UI code. The packaged exe supports the same switch via
`GujiaTeleop.exe --lang en` or `[ui] language = en` in teleop_config.ini.
"""
import os
import sys

os.environ.setdefault("GUJIAYAOCAO_LANG", "en")

try:
    from gujiayaocao_0817_frontend import TeleopFrontend
except ImportError:
    from SDK_PYTHON.gujiayaocao_0817_frontend import TeleopFrontend


if __name__ == "__main__":
    TeleopFrontend().mainloop()
