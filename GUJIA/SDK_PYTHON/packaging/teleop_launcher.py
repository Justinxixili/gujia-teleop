# -*- coding: utf-8 -*-
"""GujiaTeleop.exe 打包入口。

同一个 exe 两种模式：
- 无参数：启动骨架摇操前端界面
- --run-control：运行控制脚本（由前端以子进程方式调用）
"""
import os
import sys


def _ensure_std_streams():
    """把 stdout/stderr 统一成 UTF-8。

    windowed 模式下流可能为 None，也可能按系统代码页（中文 Windows 是 GBK）创建。
    前端按 UTF-8 读取子进程输出，编码不一致会导致中文乱码；
    打印 emoji（如 ✅）还会抛 UnicodeEncodeError 把控制进程打挂。
    """
    for name, fd in (("stdout", 1), ("stderr", 2)):
        stream = getattr(sys, name)
        if stream is None:
            try:
                stream = open(fd, "w", encoding="utf-8", errors="replace",
                              buffering=1, closefd=False)
                setattr(sys, name, stream)
            except Exception:
                continue
        try:
            stream.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
        except Exception:
            pass


def _setup_source_path():
    """源码运行时把 SDK_PYTHON 和其父目录加入 sys.path。"""
    here = os.path.dirname(os.path.abspath(__file__))
    sdk_dir = os.path.dirname(here)
    project_root = os.path.dirname(sdk_dir)
    for path in (sdk_dir, project_root):
        if path not in sys.path:
            sys.path.insert(0, path)


def _apply_language_arg():
    """支持 --lang en / --lang=zh，覆盖前端界面语言。"""
    for index, arg in enumerate(sys.argv):
        if arg == "--lang" and index + 1 < len(sys.argv):
            os.environ["GUJIAYAOCAO_LANG"] = sys.argv[index + 1]
        elif arg.startswith("--lang="):
            os.environ["GUJIAYAOCAO_LANG"] = arg.split("=", 1)[1]


def main():
    _apply_language_arg()
    if "--pack-probe" in sys.argv:
        _ensure_std_streams()
        print("PROBE-OK", flush=True)
        return 0

    if "--run-control" in sys.argv:
        _ensure_std_streams()
        if not getattr(sys, "frozen", False):
            _setup_source_path()
        import gujiayaocao_0817 as control
        control.main()
        return 0

    if not getattr(sys, "frozen", False):
        _setup_source_path()
    import gujiayaocao_0817_frontend as frontend
    app = frontend.TeleopFrontend()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
