# -*- coding: utf-8 -*-
"""构建两个便携版程序到 SDK_PYTHON/release。

Windows 产物是 .exe，Ubuntu 产物是无扩展名的可执行文件（共用同一套命令）。
用法（在 SDK_PYTHON 下）：
    python packaging/build_exe.py
"""
import os
import shutil
import subprocess
import sys

IS_WINDOWS = os.name == "nt"
LIB_EXT = ".dll" if IS_WINDOWS else ".so"
BINARY_SEP = ";" if IS_WINDOWS else ":"     # PyInstaller --add-binary 的 src;dest 分隔符

PACKAGING_DIR = os.path.dirname(os.path.abspath(__file__))
SDK_DIR = os.path.dirname(PACKAGING_DIR)
PROJECT_ROOT = os.path.dirname(SDK_DIR)          # SDK_PYTHON 的父目录
RELEASE_DIR = os.path.join(SDK_DIR, "release")
BUILD_DIR = os.path.join(PACKAGING_DIR, "_build")
LAUNCHER = os.path.join(PACKAGING_DIR, "teleop_launcher.py")
CALIBRATION = os.path.join(SDK_DIR, "CalibrationOfTheOrigin.py")


def _add_binary(src, dest="."):
    """--add-binary 参数：Windows 用 ';'，Linux/macOS 用 ':' 分隔。"""
    return f"{src}{BINARY_SEP}{dest}"


def _run(cmd):
    print("> " + " ".join(f'"{c}"' if " " in c else c for c in cmd), flush=True)
    subprocess.check_call(cmd, cwd=PROJECT_ROOT)


def _pyinstaller(args):
    _run([sys.executable, "-m", "PyInstaller"] + args)


def build_teleop():
    args = ["--noconfirm", "--clean", "--onefile"]
    if IS_WINDOWS:
        # --windowed 只对 Windows/macOS 有意义，Linux 上会被忽略
        args.append("--windowed")
    _pyinstaller(args + [
        "--name", "GujiaTeleop",
        "--distpath", RELEASE_DIR,
        "--workpath", os.path.join(BUILD_DIR, "teleop"),
        "--specpath", BUILD_DIR,
        "--paths", SDK_DIR,
        "--paths", PROJECT_ROOT,
        "--hidden-import", "gujiayaocao_0817",
        "--hidden-import", "gujiayaocao_0817_frontend",
        "--hidden-import", "KM_CAN",
        "--hidden-import", "SDK_PYTHON.fx_robot",
        "--hidden-import", "serial.tools.list_ports",
        "--hidden-import", "PIL.ImageTk",
        "--hidden-import", "PIL._tkinter_finder",
        "--collect-all", "pynput",
        "--collect-all", "pyrealsense2",
        "--add-binary", _add_binary(os.path.join(SDK_DIR, f"libMarvinSDK{LIB_EXT}")),
        "--add-binary", _add_binary(os.path.join(SDK_DIR, f"libKine{LIB_EXT}")),
        LAUNCHER,
    ])


def build_calibration():
    args = ["--noconfirm", "--clean", "--onefile"]
    if IS_WINDOWS:
        args.append("--windowed")
    _pyinstaller(args + [
        "--name", "OriginCalibration",
        "--distpath", RELEASE_DIR,
        "--workpath", os.path.join(BUILD_DIR, "calibration"),
        "--specpath", BUILD_DIR,
        "--hidden-import", "serial.tools.list_ports",
        CALIBRATION,
    ])


def copy_assets():
    for name in ("servo_config.ini", "gripper_config.ini", "teleop_config.ini"):
        shutil.copy2(os.path.join(SDK_DIR, name), os.path.join(RELEASE_DIR, name))
    for name in (f"libMarvinSDK{LIB_EXT}", f"libKine{LIB_EXT}"):
        src = os.path.join(SDK_DIR, name)
        if os.path.isfile(src):
            shutil.copy2(src, os.path.join(RELEASE_DIR, name))
        else:
            print(f"[警告] 未找到 {name}，发布目录将缺少该动态库")
    note = os.path.join(PACKAGING_DIR, "使用说明.txt")
    if os.path.isfile(note):
        shutil.copy2(note, os.path.join(RELEASE_DIR, "使用说明.txt"))


def make_zip():
    # 先删除 release 里旧的 zip，避免新 zip 把旧 zip 一起打进去
    for name in os.listdir(RELEASE_DIR):
        if name.lower().endswith(".zip"):
            os.remove(os.path.join(RELEASE_DIR, name))
    # 先在 SDK_PYTHON 下生成，再移入 release
    temp_base = os.path.join(SDK_DIR, "_release_tmp")
    temp_zip = temp_base + ".zip"
    if os.path.exists(temp_zip):
        os.remove(temp_zip)
    shutil.make_archive(temp_base, "zip", RELEASE_DIR)
    target = os.path.join(RELEASE_DIR, "GujiaTeleop_release.zip")
    shutil.move(temp_zip, target)
    print("zip: " + target)


def main():
    print(f"平台: {'Windows' if IS_WINDOWS else sys.platform} | 动态库后缀: {LIB_EXT}")
    os.makedirs(RELEASE_DIR, exist_ok=True)
    os.makedirs(BUILD_DIR, exist_ok=True)
    build_teleop()
    build_calibration()
    copy_assets()
    make_zip()
    print("完成：", RELEASE_DIR)


if __name__ == "__main__":
    main()
