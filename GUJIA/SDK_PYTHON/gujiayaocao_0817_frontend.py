# -*- coding: utf-8 -*-
"""
骨架摇操图形控制台

这个界面作为 gujiayaocao_0817.py 的启动和控制面板：
- 启动/停止原控制脚本
- 配置机器人 IP、编码器串口和波特率
- 通过按钮触发原脚本已经支持的 s/d/ESC 控制
- 实时显示关节对齐状态和相机拼接画面
"""
import configparser
import json
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    from pynput.keyboard import Controller, Key
except Exception:
    Controller = None
    Key = None


FROZEN = bool(getattr(sys, "frozen", False))
if FROZEN:
    # 打包成 exe 后，配置和输出都放在 exe 所在目录
    SCRIPT_DIR = os.path.dirname(os.path.abspath(sys.executable))
else:
    SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CONTROL_SCRIPT = os.path.join(SCRIPT_DIR, "gujiayaocao_0817.py")
TELEOP_CONFIG_FILE = os.path.join(SCRIPT_DIR, "teleop_config.ini")
SERVO_CONFIG_FILE = os.path.join(SCRIPT_DIR, "servo_config.ini")
ENCODER_RESOLUTION = 4096

_STRINGS = {
    "zh": {
        "app.title": "骨架摇操控制台",
        "status.not_started": "未启动",
        "status.running": "运行中",
        "status.starting": "启动中",
        "status.stopping": "停止中",
        "sidebar.brand": "骨架摇操",
        "sidebar.settings": "设置",
        "sidebar.dark": "深色模式",
        "sidebar.light": "浅色模式",
        "sidebar.settings_short": "S",
        "sidebar.dark_short": "D",
        "sidebar.light_short": "L",
        "topbar.title": "骨架摇操控制台",
        "topbar.subtitle": "机器人启动、对齐、遥操与相机监控",
        "topbar.refresh": "刷新",
        "topbar.directory": "目录",
        "topbar.import_origin": "导入骨架原点",
        "welcome.title": "准备开始",
        "welcome.text": "配置连接参数后启动程序。对齐完成后可发送 Home 或开启遥操。",
        "button.start": "启动程序",
        "button.home": "回 Home",
        "button.teleop": "开启遥操",
        "button.stop": "退出程序",
        "config.ip": "机器人 IP",
        "config.port": "编码器串口",
        "config.baud": "波特率",
        "alignment.title": "对齐状态",
        "alignment.no_data": "未收到对齐数据",
        "alignment.cell": "{arm}{joint}\n起 {start}\n骨 {skeleton}",
        "alignment.step1_done": "第一步完成：机械臂已对齐，请继续对齐骨架",
        "alignment.step1_progress": "第一步：机械臂已对齐 {ok}/{total} 个关节",
        "alignment.step2_progress": "第二步：骨架已对齐 {ok}/{total} 个关节",
        "alignment.all_done": "全部关节已对齐，可以启动摇操",
        "alignment.progress": "已对齐 {ok}/{total} 个关节；红色关节需要继续调整",
        "camera.title": "相机采集",
        "camera.start": "启动相机",
        "camera.stop": "停止",
        "camera.capture": "采集一帧",
        "camera.swap": "交换左右腕",
        "camera.dir": "保存目录",
        "camera.placeholder": "Head D435 | Left D405 | Right D405",
        "camera.role.head": "头部 D435",
        "camera.role.left": "左腕 D405",
        "camera.role.right": "右腕 D405",
        "camera.status.not_started": "相机未启动",
        "camera.status.waiting": "等待启动相机",
        "camera.status.starting": "正在启动相机...",
        "camera.status.running": "相机运行中",
        "camera.status.stopped": "相机已停止",
        "camera.status.failed": "相机启动失败",
        "camera.status.captured": "已采集 {count} 帧",
        "camera.info.not_connected": "{label}: 未连接",
        "camera.missing_pillow": "缺少 Pillow，无法显示/保存相机画面: {error}",
        "camera.failed_view": "相机启动失败\n{error}",
        "camera.thread_stopped": "相机线程已停止，请检查 RealSense 连接",
        "camera.no_frames": "还没有收到相机画面",
        "camera.capture_failed": "采集保存失败: {error}",
        "camera.swap_unavailable": "当前没有左右腕两路相机可交换",
        "camera.no_device": "未发现 RealSense 相机",
        "camera.assign_failed": "未能分配 RealSense 相机",
        "camera.open_failed": "相机 {serial} 启动失败: {error}",
        "camera.no_first_frame": "相机 {serial} 已打开，但 {timeout} ms 内没有收到彩色帧{details}",
        "log.title": "运行日志",
        "log.hint": "控制脚本输出与界面操作记录",
        "log.ready": "[界面] 等待启动。可点击“启动程序”。\n",
        "log.already_running": "[界面] 程序已在运行。\n",
        "log.not_running": "[界面] 程序未运行。\n",
        "log.key_not_running": "[界面] 程序未运行，按键未发送。\n",
        "log.started": "[界面] 已启动: PID={pid}\n",
        "log.exited": "[界面] 程序已退出，退出码: {code}\n",
        "log.esc_sent": "[界面] 发送 ESC 退出指令。\n",
        "log.terminate": "[界面] ESC 后仍在运行，执行进程终止。\n",
        "log.terminate_failed": "[界面] 终止失败: {error}\n",
        "log.key_sent": "[界面] 已发送按键: {key}\n",
        "log.send_key_failed": "[界面] 发送按键失败: {error}\n",
        "log.open_dir_failed": "[界面] 打开目录失败: {error}\n",
        "log.ports_failed": "[界面] 串口列表读取失败: {error}\n",
        "log.camera_pillow_missing": "[相机] 缺少 Pillow: {error}\n",
        "log.camera_start_failed": "[相机] 启动失败: {error}\n",
        "log.camera_started": "[相机] 已启动: {info}\n",
        "log.camera_stopped": "[相机] 已停止\n",
        "log.camera_read_failed": "[相机] 读取失败: {error}\n",
        "log.camera_capture_saved": "[相机] 已保存采集帧: {path}\n",
        "log.camera_capture_failed": "[相机] 采集保存失败: {error}\n",
        "log.camera_dir_selected": "[相机] 保存目录: {path}\n",
        "log.camera_swapped": "[相机] 已交换左右腕相机\n",
        "msg.already_running": "程序已在运行。",
        "msg.script_missing": "找不到控制脚本:\n{path}",
        "msg.script_missing_notice": "启动失败：找不到控制脚本。",
        "msg.baud_invalid": "波特率必须是数字",
        "msg.baud_invalid_notice": "参数错误：波特率必须是数字。",
        "msg.start_failed_notice": "启动失败: {error}",
        "msg.key_pynput": "未能加载 pynput，无法发送控制按键",
        "msg.key_pynput_notice": "未能加载 pynput，无法发送控制按键。",
        "msg.not_running_notice": "程序未运行，按键未发送。",
        "msg.terminate_failed": "终止失败: {error}",
        "msg.send_key_failed": "发送按键失败: {error}",
        "msg.open_dir_failed": "打开目录失败: {error}",
        "msg.ports_failed": "串口列表读取失败: {error}",
        "dialog.start_failed": "启动失败",
        "dialog.param_error": "参数错误",
        "dialog.key_failed": "按键失败",
        "dialog.exit": "退出界面",
        "dialog.exit_running": "控制程序仍在运行，是否先发送退出指令？",
        "import.title": "导入骨架原点",
        "import.running": "控制程序正在运行，请先停止后再导入。\n运行中的程序在内存里保存了零点，写入后可能被它覆盖。",
        "import.file_title": "选择骨架原点标定文件",
        "import.filetype_calibration": "标定结果 INI",
        "import.filetype_all": "所有文件",
        "import.is_servo": "选择的文件就是 servo_config.ini 本身。\n请选择标定程序“导出结果”生成的原点文件。",
        "import.read_failed": "读取文件失败：{error}",
        "import.no_data": "文件里没有找到可用的原点数据。\n需要标定程序“导出结果”生成的文件（形如 [4] 下有一行 zero_offset_raw = 1234）。",
        "import.config_missing": "找不到配置文件：\n{path}",
        "import.confirm": "将把 {count} 个编码器的 zero_offset_raw 写入：\n{path}\n（ID：{ids}）\n\n只改 zero_offset_raw，direction 和 [encoder_map] 不动；原文件会先备份。\n导入后需要重新启动控制程序才生效。是否继续？",
        "import.write_failed": "写入失败：{error}",
        "import.detail": "已导入 {total} 个原点，{changed} 个数值有变化",
        "import.detail_appended": "，新增 {count} 个 [ID] 段落",
        "import.notice": "{detail}，请重新启动控制程序生效。",
        "import.done_title": "导入完成",
        "import.done": "{detail}。\n\nservo_config.ini 已更新，原文件备份为：\n{backup}\n重新启动控制程序后生效。",
        "import.id_separator": "、",
        "log.import_read_failed": "[导入原点] 读取失败: {error}\n",
        "log.import_write_failed": "[导入原点] 写入失败: {error}\n",
        "log.import_detail": "[导入原点] {detail} | 来源: {source} | 备份: {backup}\n",
    },
    "en": {
        "app.title": "Skeleton Teleop Console",
        "status.not_started": "Not started",
        "status.running": "Running",
        "status.starting": "Starting",
        "status.stopping": "Stopping",
        "sidebar.brand": "Skeleton Teleop",
        "sidebar.settings": "Settings",
        "sidebar.dark": "Dark mode",
        "sidebar.light": "Light mode",
        "sidebar.settings_short": "S",
        "sidebar.dark_short": "D",
        "sidebar.light_short": "L",
        "topbar.title": "Skeleton Teleop Console",
        "topbar.subtitle": "Robot startup, alignment, teleoperation and camera monitoring",
        "topbar.refresh": "Refresh",
        "topbar.directory": "Folder",
        "topbar.import_origin": "Import Origins",
        "welcome.title": "Getting started",
        "welcome.text": "Set the connection parameters and start the program. Once aligned, you can send Home or start teleoperation.",
        "button.start": "Start Program",
        "button.home": "Go Home",
        "button.teleop": "Start Teleop",
        "button.stop": "Exit Program",
        "config.ip": "Robot IP",
        "config.port": "Encoder Port",
        "config.baud": "Baud Rate",
        "alignment.title": "Alignment",
        "alignment.no_data": "No alignment data yet",
        "alignment.cell": "{arm}{joint}\nArm {start}\nSkel {skeleton}",
        "alignment.step1_done": "Step 1 complete: arm aligned — continue with the skeleton",
        "alignment.step1_progress": "Step 1: arm aligned {ok}/{total}",
        "alignment.step2_progress": "Step 2: skeleton aligned {ok}/{total}",
        "alignment.all_done": "All joints aligned — ready for teleoperation",
        "alignment.progress": "{ok}/{total} aligned; adjust the red joints",
        "camera.title": "Camera Capture",
        "camera.start": "Start Cameras",
        "camera.stop": "Stop",
        "camera.capture": "Capture Frame",
        "camera.swap": "Swap Wrists",
        "camera.dir": "Save Folder",
        "camera.placeholder": "Head D435 | Left D405 | Right D405",
        "camera.role.head": "Head D435",
        "camera.role.left": "Left Wrist D405",
        "camera.role.right": "Right Wrist D405",
        "camera.status.not_started": "Camera not started",
        "camera.status.waiting": "Waiting to start cameras",
        "camera.status.starting": "Starting cameras...",
        "camera.status.running": "Cameras running",
        "camera.status.stopped": "Cameras stopped",
        "camera.status.failed": "Camera failed to start",
        "camera.status.captured": "Captured {count} frames",
        "camera.info.not_connected": "{label}: not connected",
        "camera.missing_pillow": "Pillow is missing; cannot display/save camera frames: {error}",
        "camera.failed_view": "Camera failed to start\n{error}",
        "camera.thread_stopped": "Camera thread stopped; check the RealSense connection",
        "camera.no_frames": "No camera frames received yet",
        "camera.capture_failed": "Failed to save capture: {error}",
        "camera.swap_unavailable": "Left and right wrist cameras are not both available to swap",
        "camera.no_device": "No RealSense camera found",
        "camera.assign_failed": "Failed to assign RealSense cameras",
        "camera.open_failed": "Camera {serial} failed to start: {error}",
        "camera.no_first_frame": "Camera {serial} opened but no color frame within {timeout} ms{details}",
        "log.title": "Run Log",
        "log.hint": "Control output and UI events",
        "log.ready": "[UI] Ready. Click “Start Program”.\n",
        "log.already_running": "[UI] Program is already running.\n",
        "log.not_running": "[UI] Program is not running.\n",
        "log.key_not_running": "[UI] Program is not running; key not sent.\n",
        "log.started": "[UI] Started: PID={pid}\n",
        "log.exited": "[UI] Program exited with code: {code}\n",
        "log.esc_sent": "[UI] Sending ESC exit command.\n",
        "log.terminate": "[UI] Still running after ESC; terminating process.\n",
        "log.terminate_failed": "[UI] Termination failed: {error}\n",
        "log.key_sent": "[UI] Key sent: {key}\n",
        "log.send_key_failed": "[UI] Failed to send key: {error}\n",
        "log.open_dir_failed": "[UI] Failed to open folder: {error}\n",
        "log.ports_failed": "[UI] Failed to read serial ports: {error}\n",
        "log.camera_pillow_missing": "[Camera] Pillow missing: {error}\n",
        "log.camera_start_failed": "[Camera] Start failed: {error}\n",
        "log.camera_started": "[Camera] Started: {info}\n",
        "log.camera_stopped": "[Camera] Stopped\n",
        "log.camera_read_failed": "[Camera] Read failed: {error}\n",
        "log.camera_capture_saved": "[Camera] Capture saved: {path}\n",
        "log.camera_capture_failed": "[Camera] Failed to save capture: {error}\n",
        "log.camera_dir_selected": "[Camera] Save folder: {path}\n",
        "log.camera_swapped": "[Camera] Left/right wrist cameras swapped\n",
        "msg.already_running": "Program is already running.",
        "msg.script_missing": "Control script not found:\n{path}",
        "msg.script_missing_notice": "Start failed: control script not found.",
        "msg.baud_invalid": "Baud rate must be a number",
        "msg.baud_invalid_notice": "Invalid parameter: baud rate must be a number.",
        "msg.start_failed_notice": "Start failed: {error}",
        "msg.key_pynput": "pynput could not be loaded; cannot send control keys",
        "msg.key_pynput_notice": "pynput could not be loaded; cannot send control keys.",
        "msg.not_running_notice": "Program is not running; key not sent.",
        "msg.terminate_failed": "Termination failed: {error}",
        "msg.send_key_failed": "Failed to send key: {error}",
        "msg.open_dir_failed": "Failed to open folder: {error}",
        "msg.ports_failed": "Failed to read serial ports: {error}",
        "dialog.start_failed": "Start Failed",
        "dialog.param_error": "Invalid Parameter",
        "dialog.key_failed": "Key Error",
        "dialog.exit": "Exit",
        "dialog.exit_running": "The control program is still running. Send the exit command first?",
        "import.title": "Import Skeleton Origins",
        "import.running": "The control program is running. Stop it before importing.\nThe running program keeps origins in memory and may overwrite the file.",
        "import.file_title": "Select skeleton origin calibration file",
        "import.filetype_calibration": "Calibration INI",
        "import.filetype_all": "All files",
        "import.is_servo": "The selected file is servo_config.ini itself.\nChoose the origin file exported by the calibration tool.",
        "import.read_failed": "Failed to read file: {error}",
        "import.no_data": "No usable origin data was found in the file.\nUse the file exported by the calibration tool (sections like [4] with a zero_offset_raw line).",
        "import.config_missing": "Config file not found:\n{path}",
        "import.confirm": "Write zero_offset_raw for {count} encoders to:\n{path}\n(IDs: {ids})\n\nOnly zero_offset_raw is changed; direction and [encoder_map] are preserved. The original file will be backed up first.\nRestart the control program afterwards to apply. Continue?",
        "import.write_failed": "Write failed: {error}",
        "import.detail": "Imported {total} origins, {changed} values changed",
        "import.detail_appended": ", added {count} [ID] sections",
        "import.notice": "{detail}. Restart the control program to apply.",
        "import.done_title": "Import Complete",
        "import.done": "{detail}.\n\nservo_config.ini updated. Original file backed up as:\n{backup}\nRestart the control program to apply.",
        "import.id_separator": ", ",
        "log.import_read_failed": "[Import] Read failed: {error}\n",
        "log.import_write_failed": "[Import] Write failed: {error}\n",
        "log.import_detail": "[Import] {detail} | source: {source} | backup: {backup}\n",
    },
}


def _detect_language():
    """语言优先级：环境变量 GUJIAYAOCAO_LANG > teleop_config.ini [ui] language > zh。"""
    value = os.environ.get("GUJIAYAOCAO_LANG", "").strip().lower()
    if not value:
        try:
            config = configparser.ConfigParser()
            if os.path.isfile(TELEOP_CONFIG_FILE):
                config.read(TELEOP_CONFIG_FILE, encoding="utf-8")
                value = str(config.get("ui", "language", fallback="")).strip().lower()
        except Exception:
            value = ""
    if value == "auto":
        name = ""
        try:
            import locale
            name = " ".join(str(part) for part in locale.getlocale() if part)
            if not name:
                name = str(locale.getdefaultlocale()[0] or "")
        except Exception:
            name = ""
        if os.name == "nt" and (not name or name.lower().startswith("unknown")):
            try:
                import ctypes
                lang_id = ctypes.windll.kernel32.GetUserDefaultUILanguage()
                name = "zh" if (lang_id & 0x3FF) == 0x04 else "en"
            except Exception:
                pass
        if not name:
            name = os.environ.get("LANG", "")
        return "zh" if str(name).lower().startswith("zh") else "en"
    if value in ("en", "en-us", "en_us", "english"):
        return "en"
    return "zh"


LANGUAGE = _detect_language()


def tr(key, **kwargs):
    text = _STRINGS.get(LANGUAGE, {}).get(key) or _STRINGS["zh"].get(key, key)
    if kwargs:
        try:
            return text.format(**kwargs)
        except Exception:
            return text
    return text


CAMERA_ROLES = (
    ("head", tr("camera.role.head")),
    ("left_wrist", tr("camera.role.left")),
    ("right_wrist", tr("camera.role.right")),
)
CAMERA_DEFAULT_DIR = os.path.join(SCRIPT_DIR, "camera_dataset")
CAMERA_FIRST_FRAME_TIMEOUT_MS = 1500
CAMERA_PREVIEW_MIN_HEIGHT = 620


def read_origin_file(path):
    """读取标定工具导出的原点文件，返回 {编码器ID: zero_offset_raw}。"""
    config = configparser.ConfigParser()
    config.optionxform = str
    with open(path, "r", encoding="utf-8-sig") as handle:
        config.read_file(handle)
    updates = {}
    for section in config.sections():
        try:
            sid = int(section.strip())
        except ValueError:
            continue
        try:
            value = int(str(config[section].get("zero_offset_raw", "")).strip())
        except ValueError:
            continue
        if 0 <= value < ENCODER_RESOLUTION:
            updates[sid] = value
    return updates


def merge_origin_into_servo(path, updates):
    """把 {ID: zero_offset_raw} 合并进 servo_config.ini。

    只替换/新增 zero_offset_raw，保留 direction、[encoder_map]、注释和原有排版。
    返回 (备份路径, 导入个数, 数值变化个数, 新增段落个数)。
    """
    with open(path, "r", encoding="utf-8", newline="") as handle:
        text = handle.read()
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.split(newline)

    # 段落索引：[(编码器ID 或 None, 段首行号, 段尾行号)]
    sections = []
    for index, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            if sections:
                sid, start, _ = sections[-1]
                sections[-1] = (sid, start, index)
            try:
                sid = int(stripped[1:-1].strip())
            except ValueError:
                sid = None
            sections.append((sid, index, len(lines)))
    if sections:
        sid, start, _ = sections[-1]
        sections[-1] = (sid, start, len(lines))

    replacements = {}
    insertions = {}
    appended = []
    changed = 0
    for sid in sorted(updates):
        value = updates[sid]
        matches = [entry for entry in sections if entry[0] == sid]
        if not matches:
            appended.extend(["", f"[{sid}]", f"zero_offset_raw = {value}"])
            changed += 1
            continue
        _, start, end = matches[0]
        target = None
        old_value = None
        for index in range(start + 1, end):
            stripped = lines[index].strip()
            if not stripped or stripped.startswith(("#", ";")):
                continue
            if "=" not in stripped:
                continue
            if stripped.split("=", 1)[0].strip() != "zero_offset_raw":
                continue
            target = index
            try:
                old_value = int(stripped.split("=", 1)[1].strip())
            except ValueError:
                old_value = None
            break
        if target is None:
            insertions.setdefault(start, []).append(f"zero_offset_raw = {value}")
            changed += 1
        elif old_value != value:
            indent = lines[target][:len(lines[target]) - len(lines[target].lstrip())]
            replacements[target] = f"{indent}zero_offset_raw = {value}"
            changed += 1

    result = []
    for index, line in enumerate(lines):
        result.append(replacements.get(index, line))
        result.extend(insertions.get(index, []))
    result.extend(appended)

    backup = f"{path}.bak_{time.strftime('%Y%m%d_%H%M%S')}"
    shutil.copy2(path, backup)
    with open(path, "w", encoding="utf-8", newline="") as handle:
        handle.write(newline.join(result))
    return backup, len(updates), changed, len(appended) // 3


class RealSenseCameraHub:
    def __init__(self, width=640, height=480, fps=30):
        self.width = width
        self.height = height
        self.fps = fps
        self.rs = None
        self.np = None
        self.ctx = None
        self.pipelines = {}
        self.latest_frames = {}
        self.assignments = {}

    def start(self):
        import pyrealsense2 as rs
        import numpy as np

        self.rs = rs
        self.np = np
        self.ctx = rs.context()
        try:
            devices = [self._device_info(device) for device in self.ctx.query_devices()]
        except Exception as exc:
            raise RuntimeError(f"RealSense device access failed: {exc}") from exc
        if not devices:
            raise RuntimeError(tr("camera.no_device"))

        self.assignments = self._assign_roles(devices)
        if not self.assignments:
            raise RuntimeError(tr("camera.assign_failed"))

        started = {}
        try:
            for role, device in self.assignments.items():
                pipeline, size, color_format, first_frame = self._start_pipeline(device)
                started[role] = {
                    "pipeline": pipeline,
                    "serial": device["serial"],
                    "name": device["name"],
                    "size": size,
                    "format": color_format,
                }
                self.latest_frames[role] = first_frame
            self.pipelines = started
            return dict(started)
        except Exception:
            for item in started.values():
                try:
                    item["pipeline"].stop()
                except Exception:
                    pass
            self.pipelines = {}
            raise

    def stop(self):
        for item in list(self.pipelines.values()):
            try:
                item["pipeline"].stop()
            except Exception:
                pass
        self.pipelines = {}
        self.latest_frames = {}

    def read_frames(self):
        for role, item in self.pipelines.items():
            frameset = item["pipeline"].poll_for_frames()
            if not frameset:
                continue
            color_frame = frameset.get_color_frame()
            if not color_frame:
                continue
            self.latest_frames[role] = self._frame_to_rgb(color_frame, item.get("format"))
        return dict(self.latest_frames)

    def swap_wrist_roles(self):
        left = self.pipelines.get("left_wrist")
        right = self.pipelines.get("right_wrist")
        if left is None or right is None:
            return False
        self.pipelines["left_wrist"], self.pipelines["right_wrist"] = right, left
        self.assignments["left_wrist"], self.assignments["right_wrist"] = (
            self.assignments["right_wrist"],
            self.assignments["left_wrist"],
        )
        left_frame = self.latest_frames.get("left_wrist")
        right_frame = self.latest_frames.get("right_wrist")
        if left_frame is not None or right_frame is not None:
            self.latest_frames["left_wrist"] = right_frame
            self.latest_frames["right_wrist"] = left_frame
        return True

    def _device_info(self, device):
        def get_info(kind, default=""):
            try:
                return device.get_info(kind)
            except Exception:
                return default

        return {
            "serial": get_info(self.rs.camera_info.serial_number),
            "name": get_info(self.rs.camera_info.name, "RealSense"),
            "product_line": get_info(self.rs.camera_info.product_line),
        }

    def _assign_roles(self, devices):
        unused = list(devices)
        assignments = {}

        head = self._take_first(unused, "D455") or self._take_first(unused, "D435") or self._take_first(unused, "")
        if head:
            assignments["head"] = head

        left = self._take_first(unused, "D405") or self._take_first(unused, "")
        right = self._take_first(unused, "D405") or self._take_first(unused, "")
        if left:
            assignments["left_wrist"] = left
        if right:
            assignments["right_wrist"] = right
        return assignments

    def _take_first(self, devices, name_part):
        name_part = name_part.upper()
        for index, device in enumerate(devices):
            name = f"{device.get('name', '')} {device.get('product_line', '')}".upper()
            if not name_part or name_part in name:
                return devices.pop(index)
        return None

    def _start_pipeline(self, device):
        serial = device["serial"]
        last_error = None
        profiles = self._candidate_color_profiles(serial)
        seen = set()
        for width, height, fps, color_format in profiles:
            key = (width, height, fps, self._format_label(color_format))
            if key in seen:
                continue
            seen.add(key)
            pipeline = self.rs.pipeline()
            config = self.rs.config()
            config.enable_device(serial)
            config.enable_stream(self.rs.stream.color, width, height, color_format, fps)
            try:
                pipeline.start(config)
                first_frame = self._wait_first_color_frame(
                    pipeline,
                    serial,
                    CAMERA_FIRST_FRAME_TIMEOUT_MS,
                    color_format,
                )
                return pipeline, (width, height, fps), self._format_label(color_format), first_frame
            except Exception as exc:
                last_error = exc
                try:
                    pipeline.stop()
                except Exception:
                    pass
        raise RuntimeError(tr("camera.open_failed", serial=serial, error=last_error))

    def _candidate_color_profiles(self, serial):
        preferred = [
            (self.width, self.height, self.fps),
            (640, 480, 30),
            (848, 480, 30),
            (424, 240, 30),
            (320, 240, 30),
        ]
        format_order = {
            self._format_label(self.rs.format.rgb8): 0,
            self._format_label(self.rs.format.bgr8): 1,
            self._format_label(self.rs.format.rgba8): 2,
            self._format_label(self.rs.format.bgra8): 3,
            self._format_label(self.rs.format.y8): 4,
        }
        profiles = [
            profile
            for profile in self._iter_color_profiles(serial)
            if self._format_label(profile[3]) in format_order
        ]
        if not profiles:
            return [
                (width, height, fps, self.rs.format.rgb8)
                for width, height, fps in preferred
            ]

        def score(profile):
            width, height, fps, color_format = profile
            try:
                preferred_index = preferred.index((width, height, fps))
            except ValueError:
                preferred_index = len(preferred)
            distance = abs(width - self.width) + abs(height - self.height) + abs(fps - self.fps) * 10
            return (
                preferred_index,
                format_order.get(self._format_label(color_format), 99),
                distance,
                abs(fps - self.fps),
                width * height,
            )

        return sorted(profiles, key=score)[:4]

    def _iter_color_profiles(self, serial):
        try:
            devices = list(self.ctx.query_devices())
        except Exception:
            return
        for device in devices:
            try:
                if device.get_info(self.rs.camera_info.serial_number) != serial:
                    continue
            except Exception:
                continue
            try:
                sensors = list(device.query_sensors())
            except Exception:
                return
            for sensor in sensors:
                try:
                    stream_profiles = list(sensor.get_stream_profiles())
                except Exception:
                    continue
                for profile in stream_profiles:
                    try:
                        if profile.stream_type() != self.rs.stream.color:
                            continue
                        video_profile = profile.as_video_stream_profile()
                        yield (
                            video_profile.width(),
                            video_profile.height(),
                            profile.fps(),
                            profile.format(),
                        )
                    except Exception:
                        continue
            return

    def _format_label(self, color_format):
        return str(color_format).split(".")[-1].lower()

    def _frame_to_rgb(self, color_frame, color_format=None):
        frame = self.np.asanyarray(color_frame.get_data()).copy()
        format_name = self._format_label(color_format or color_frame.profile.format())
        if format_name == "bgr8":
            return frame[:, :, ::-1].copy()
        if format_name == "rgba8":
            return frame[:, :, :3].copy()
        if format_name == "bgra8":
            return frame[:, :, 2::-1].copy()
        if format_name == "y8" and frame.ndim == 2:
            return self.np.repeat(frame[:, :, None], 3, axis=2)
        return frame

    def _wait_first_color_frame(self, pipeline, serial, timeout_ms, color_format):
        deadline = time.time() + timeout_ms / 1000.0
        last_error = None
        while time.time() < deadline:
            try:
                frameset = pipeline.wait_for_frames(500)
            except Exception as exc:
                last_error = exc
                continue
            color_frame = frameset.get_color_frame()
            if color_frame:
                return self._frame_to_rgb(color_frame, color_format)
        details = f": {last_error}" if last_error else ""
        raise RuntimeError(
            tr("camera.no_first_frame", serial=serial, timeout=timeout_ms, details=details)
        )


class TeleopFrontend(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(tr("app.title"))
        self.geometry("1120x760")
        self.minsize(760, 620)

        self.process = None
        self.reader_thread = None
        self.log_queue = queue.Queue()
        self.keyboard = Controller() if Controller is not None else None

        self.robot_ip_var = tk.StringVar(value="6.6.7.190")
        self.port_var = tk.StringVar(value="/dev/ttyACM0")
        self.baud_var = tk.StringVar(value="1000000")
        self.status_var = tk.StringVar(value=tr("status.not_started"))
        self.pid_var = tk.StringVar(value="-")
        self.alignment_summary_var = tk.StringVar(value=tr("alignment.no_data"))
        self.theme_var = tk.StringVar(value="light")
        self.camera_status_var = tk.StringVar(value=tr("camera.status.not_started"))
        self.camera_dir_var = tk.StringVar(value=CAMERA_DEFAULT_DIR)
        self.camera_info_var = tk.StringVar(value=tr("camera.status.waiting"))


        self.sidebar_collapsed = False
        self.busy = False
        self.alignment_cells = {}
        self.camera_hub = None
        self.camera_thread = None
        self.camera_stop_event = threading.Event()
        self.camera_frames_lock = threading.Lock()
        self.camera_latest_frames = {}
        self.camera_latest_meta = {}
        self.camera_photo = None
        self.camera_running = False
        self.camera_capture_count = 0
        self.pil_image = None
        self.pil_image_tk = None

        self._configure_style()
        self._build_ui()
        self._apply_theme()
        self._refresh_ports()
        self._append_log(tr("log.ready"))
        self._poll_log_queue()
        self._refresh_state()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _palette(self):
        if self.theme_var.get() == "dark":
            return {
                "bg": "#111315",
                "surface": "#181b1f",
                "surface_alt": "#20242a",
                "border": "#323840",
                "text": "#edf1f5",
                "muted": "#9aa3ad",
                "accent": "#8aa4b8",
                "accent_bg": "#24313a",
                "danger": "#d27b75",
                "success": "#75a885",
                "input": "#15181c",
            }
        return {
            "bg": "#f4f5f7",
            "surface": "#ffffff",
            "surface_alt": "#f8fafc",
            "border": "#d9dee5",
            "text": "#20252d",
            "muted": "#68717d",
            "accent": "#5f7f8f",
            "accent_bg": "#eef4f6",
            "danger": "#a85852",
            "success": "#4f8061",
            "input": "#ffffff",
        }

    def _configure_style(self):
        self.style = ttk.Style(self)
        try:
            self.style.theme_use("clam")
        except tk.TclError:
            pass

    def _build_ui(self):
        self.shell = tk.Frame(self, bd=0, highlightthickness=0)
        self.shell.pack(fill=tk.BOTH, expand=True)
        self.shell.columnconfigure(1, weight=1)
        self.shell.rowconfigure(0, weight=1)

        self.sidebar = tk.Frame(self.shell, width=248, bd=0, highlightthickness=1)
        self.sidebar.grid(row=0, column=0, sticky="ns")
        self.sidebar.grid_propagate(False)
        self.sidebar.rowconfigure(1, weight=1)

        self.main = tk.Frame(self.shell, bd=0, highlightthickness=0)
        self.main.grid(row=0, column=1, sticky="nsew")
        self.main.columnconfigure(0, weight=1)
        self.main.columnconfigure(1, weight=0)
        self.main.rowconfigure(1, weight=1)

        self._build_sidebar()
        self._build_topbar()
        self._build_content()
        self.bind("<Configure>", self._layout_center)

    def _build_sidebar(self):
        self.sidebar_head = tk.Frame(self.sidebar, bd=0, highlightthickness=0)
        self.sidebar_head.grid(row=0, column=0, sticky="ew", padx=14, pady=(16, 10))
        self.sidebar_head.columnconfigure(1, weight=1)

        self.logo_mark = tk.Label(self.sidebar_head, text="M", width=3, height=2)
        self.logo_mark.grid(row=0, column=0, sticky="w")
        self.logo_title = tk.Label(self.sidebar_head, text=tr("sidebar.brand"), anchor="w")
        self.logo_title.grid(row=0, column=1, sticky="ew", padx=(10, 6))
        self.sidebar_toggle = ttk.Button(self.sidebar_head, text="<", width=3, command=self._toggle_sidebar)
        self.sidebar_toggle.grid(row=0, column=2, sticky="e")

        self.sidebar_bottom = tk.Frame(self.sidebar, bd=0, highlightthickness=0)
        self.sidebar_bottom.grid(row=1, column=0, sticky="sew", padx=14, pady=(0, 16))
        self.sidebar_bottom.columnconfigure(0, weight=1)
        self.settings_button = ttk.Button(self.sidebar_bottom, text=tr("sidebar.settings"), command=self._focus_settings)
        self.settings_button.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self.theme_button = ttk.Button(self.sidebar_bottom, text=tr("sidebar.dark"), command=self._toggle_theme)
        self.theme_button.grid(row=1, column=0, sticky="ew")

    def _build_topbar(self):
        self.topbar = tk.Frame(self.main, bd=0, highlightthickness=0)
        self.topbar.grid(row=0, column=0, sticky="ew")
        self.topbar.columnconfigure(0, weight=1)

        title_box = tk.Frame(self.topbar, bd=0, highlightthickness=0)
        title_box.grid(row=0, column=0, sticky="w", padx=28, pady=(18, 12))
        self.page_title = tk.Label(title_box, text=tr("topbar.title"), anchor="w")
        self.page_title.grid(row=0, column=0, sticky="w")
        self.page_subtitle = tk.Label(title_box, text=tr("topbar.subtitle"), anchor="w")
        self.page_subtitle.grid(row=1, column=0, sticky="w", pady=(3, 0))

        self.status_pill = tk.Label(self.topbar, textvariable=self.status_var, padx=12, pady=5)
        self.status_pill.grid(row=0, column=1, sticky="e", padx=(0, 10))
        self.pid_label = tk.Label(self.topbar, textvariable=self.pid_var, padx=10, pady=5)
        self.pid_label.grid(row=0, column=2, sticky="e", padx=(0, 8))
        ttk.Button(self.topbar, text=tr("topbar.refresh"), command=self._refresh_ports).grid(row=0, column=3, sticky="e", padx=(0, 8))
        ttk.Button(self.topbar, text=tr("topbar.directory"), command=self._open_script_dir).grid(row=0, column=4, sticky="e", padx=(0, 8))
        ttk.Button(self.topbar, text=tr("topbar.import_origin"), command=self._import_origin).grid(row=0, column=5, sticky="e", padx=(0, 28))

    def _build_content(self):
        self.content_canvas = tk.Canvas(self.main, bd=0, highlightthickness=0)
        self.content_canvas.grid(row=1, column=0, sticky="nsew")
        self.content_scrollbar = ttk.Scrollbar(self.main, orient=tk.VERTICAL, command=self.content_canvas.yview)
        self.content_scrollbar.grid(row=1, column=1, sticky="ns")
        self.content_canvas.configure(yscrollcommand=self.content_scrollbar.set)

        self.center = tk.Frame(self.content_canvas, bd=0, highlightthickness=0)
        self.center_window = self.content_canvas.create_window((0, 0), window=self.center, anchor="nw")
        self.center.columnconfigure(0, weight=1)
        self.center.bind("<Configure>", self._update_scroll_region)
        self.content_canvas.bind("<Configure>", self._resize_scroll_window)
        self.content_canvas.bind_all("<MouseWheel>", self._on_mousewheel)
        self.content_canvas.bind_all("<Button-4>", self._on_mousewheel)
        self.content_canvas.bind_all("<Button-5>", self._on_mousewheel)

        self.notice = tk.Label(self.center, text="", anchor="w", padx=12, pady=8)

        self.teleop_panel = tk.Frame(self.center, bd=0, highlightthickness=1)
        self.teleop_panel.grid(row=1, column=0, sticky="ew", pady=(4, 14))
        self.teleop_panel.columnconfigure(0, weight=1)

        self.welcome = tk.Frame(self.teleop_panel, bd=0, highlightthickness=0)
        self.welcome.grid(row=0, column=0, sticky="ew", padx=14, pady=(12, 14))
        self.welcome.columnconfigure(0, weight=1)
        self.welcome_title = tk.Label(self.welcome, text=tr("welcome.title"), anchor="w")
        self.welcome_title.grid(row=0, column=0, sticky="w")
        self.welcome_text = tk.Label(
            self.welcome,
            text=tr("welcome.text"),
            anchor="w",
            justify=tk.LEFT,
        )
        self.welcome_text.grid(row=1, column=0, sticky="ew", pady=(6, 12))

        self.quick_actions = tk.Frame(self.welcome, bd=0, highlightthickness=0)
        self.quick_actions.grid(row=2, column=0, sticky="w")
        self.start_button = ttk.Button(self.quick_actions, text=tr("button.start"), command=self._start_process)
        self.start_button.grid(row=0, column=0, padx=(0, 8))
        self.home_button = ttk.Button(self.quick_actions, text=tr("button.home"), command=lambda: self._tap_key("s"))
        self.home_button.grid(row=0, column=1, padx=(0, 8))
        self.teleop_button = ttk.Button(self.quick_actions, text=tr("button.teleop"), command=lambda: self._tap_key("d"))
        self.teleop_button.grid(row=0, column=2, padx=(0, 8))
        self.stop_button = ttk.Button(self.quick_actions, text=tr("button.stop"), command=self._stop_process)
        self.stop_button.grid(row=0, column=3, padx=(0, 8))

        self.config_panel = tk.Frame(self.teleop_panel, bd=0, highlightthickness=1)
        self.config_panel.grid(row=1, column=0, sticky="ew", padx=14, pady=(0, 14))
        for col in range(2):
            self.config_panel.columnconfigure(col, weight=1 if col == 1 else 0)

        self.ip_label = tk.Label(self.config_panel, text=tr("config.ip"), anchor="w")
        self.ip_label.grid(row=0, column=0, sticky="w", padx=(16, 8), pady=(14, 6))
        self.robot_ip_entry = ttk.Entry(self.config_panel, textvariable=self.robot_ip_var, width=18)
        self.robot_ip_entry.grid(row=0, column=1, sticky="ew", pady=(14, 6), padx=(0, 16))
        self.port_label = tk.Label(self.config_panel, text=tr("config.port"), anchor="w")
        self.port_label.grid(row=1, column=0, sticky="w", padx=(16, 8), pady=6)
        self.port_combo = ttk.Combobox(self.config_panel, textvariable=self.port_var, width=14)
        self.port_combo.grid(row=1, column=1, sticky="ew", pady=6, padx=(0, 16))
        self.baud_label = tk.Label(self.config_panel, text=tr("config.baud"), anchor="w")
        self.baud_label.grid(row=2, column=0, sticky="w", padx=(16, 8), pady=(6, 14))
        self.baud_entry = ttk.Entry(self.config_panel, textvariable=self.baud_var, width=12)
        self.baud_entry.grid(row=2, column=1, sticky="ew", pady=(6, 14), padx=(0, 16))

        self.alignment_panel = tk.Frame(self.teleop_panel, bd=0, highlightthickness=1)
        self.alignment_panel.grid(row=2, column=0, sticky="ew", padx=14, pady=(0, 14))
        self._build_alignment_panel(self.alignment_panel)

        self.camera_panel = tk.Frame(self.center, bd=0, highlightthickness=1)
        self.camera_panel.grid(row=2, column=0, sticky="ew", pady=(0, 18))
        self._build_camera_panel(self.camera_panel)

        self.log_panel = tk.Frame(self.center, bd=0, highlightthickness=1)
        self.log_panel.grid(row=3, column=0, sticky="ew", pady=(0, 18))
        self._build_log_panel(self.log_panel)

    def _build_alignment_panel(self, parent):
        parent.columnconfigure(0, weight=1)
        head = tk.Frame(parent, bd=0, highlightthickness=0)
        head.grid(row=0, column=0, sticky="ew", padx=14, pady=(12, 8))
        head.columnconfigure(1, weight=1)
        self.alignment_title = tk.Label(head, text=tr("alignment.title"), anchor="w")
        self.alignment_title.grid(row=0, column=0, sticky="w", padx=(0, 12))
        self.alignment_summary = tk.Label(head, textvariable=self.alignment_summary_var, anchor="w")
        self.alignment_summary.grid(row=0, column=1, sticky="ew")

        grid = tk.Frame(parent, bd=0, highlightthickness=0)
        grid.grid(row=1, column=0, sticky="ew", padx=14, pady=(0, 14))
        for col in range(8):
            grid.columnconfigure(col, weight=1 if col > 0 else 0, uniform="joint")

        self.arm_a_label = tk.Label(grid, text="L/A", anchor="w")
        self.arm_a_label.grid(row=0, column=0, sticky="w", padx=(0, 8), pady=3)
        self.arm_b_label = tk.Label(grid, text="R/B", anchor="w")
        self.arm_b_label.grid(row=1, column=0, sticky="w", padx=(0, 8), pady=3)

        for arm, row in (("A", 0), ("B", 1)):
            for joint in range(7):
                cell = tk.Label(
                    grid,
                    text=f"{arm}{joint + 1}\n--",
                    font=("Microsoft YaHei UI", 9),
                    padx=7,
                    pady=6,
                    width=10,
                    borderwidth=0,
                    anchor="center",
                    justify=tk.CENTER,
                )
                cell.grid(row=row, column=joint + 1, sticky="ew", padx=3, pady=3)
                self.alignment_cells[(arm, joint)] = cell

    def _build_camera_panel(self, parent):
        parent.columnconfigure(0, weight=1)
        parent.rowconfigure(3, weight=1, minsize=CAMERA_PREVIEW_MIN_HEIGHT)

        head = tk.Frame(parent, bd=0, highlightthickness=0)
        head.grid(row=0, column=0, sticky="ew", padx=14, pady=(12, 8))
        head.columnconfigure(1, weight=1)
        self.camera_title = tk.Label(head, text=tr("camera.title"), anchor="w")
        self.camera_title.grid(row=0, column=0, sticky="w", padx=(0, 12))
        self.camera_status = tk.Label(head, textvariable=self.camera_status_var, anchor="w")
        self.camera_status.grid(row=0, column=1, sticky="ew")

        controls = tk.Frame(parent, bd=0, highlightthickness=0)
        controls.grid(row=1, column=0, sticky="ew", padx=14, pady=(0, 8))
        controls.columnconfigure(5, weight=1)
        self.camera_start_button = ttk.Button(controls, text=tr("camera.start"), command=self._start_cameras)
        self.camera_start_button.grid(row=0, column=0, padx=(0, 8))
        self.camera_stop_button = ttk.Button(controls, text=tr("camera.stop"), command=self._stop_cameras, state=tk.DISABLED)
        self.camera_stop_button.grid(row=0, column=1, padx=(0, 8))
        self.camera_capture_button = ttk.Button(controls, text=tr("camera.capture"), command=self._capture_camera_frame, state=tk.DISABLED)
        self.camera_capture_button.grid(row=0, column=2, padx=(0, 8))
        self.camera_swap_button = ttk.Button(controls, text=tr("camera.swap"), command=self._swap_wrist_cameras, state=tk.DISABLED)
        self.camera_swap_button.grid(row=0, column=3, padx=(0, 8))
        self.camera_dir_button = ttk.Button(controls, text=tr("camera.dir"), command=self._select_camera_dir)
        self.camera_dir_button.grid(row=0, column=4, padx=(0, 8))
        self.camera_dir_entry = ttk.Entry(controls, textvariable=self.camera_dir_var)
        self.camera_dir_entry.grid(row=0, column=5, sticky="ew")

        self.camera_info = tk.Label(parent, textvariable=self.camera_info_var, anchor="w")
        self.camera_info.grid(row=2, column=0, sticky="ew", padx=14, pady=(0, 8))

        self.camera_view_frame = tk.Frame(parent, height=CAMERA_PREVIEW_MIN_HEIGHT, bd=0, highlightthickness=0)
        self.camera_view_frame.grid(row=3, column=0, sticky="ew", padx=14, pady=(0, 14))
        self.camera_view_frame.grid_propagate(False)
        self.camera_view_frame.columnconfigure(0, weight=1)
        self.camera_view_frame.rowconfigure(0, weight=1)

        self.camera_view = tk.Label(
            self.camera_view_frame,
            text=tr("camera.placeholder"),
            anchor="center",
            justify=tk.CENTER,
            borderwidth=0,
        )
        self.camera_view.grid(row=0, column=0, sticky="nsew")

    def _build_log_panel(self, parent):
        parent.columnconfigure(0, weight=1)
        head = tk.Frame(parent, bd=0, highlightthickness=0)
        head.grid(row=0, column=0, sticky="ew", padx=14, pady=(12, 8))
        head.columnconfigure(1, weight=1)
        self.log_title = tk.Label(head, text=tr("log.title"), anchor="w")
        self.log_title.grid(row=0, column=0, sticky="w", padx=(0, 12))
        self.log_hint = tk.Label(head, text=tr("log.hint"), anchor="w")
        self.log_hint.grid(row=0, column=1, sticky="ew")

        body = tk.Frame(parent, bd=0, highlightthickness=0)
        body.grid(row=1, column=0, sticky="ew", padx=14, pady=(0, 14))
        body.columnconfigure(0, weight=1)

        self.log_text = tk.Text(body, height=9, wrap="word", bd=0, highlightthickness=0, state=tk.DISABLED)
        self.log_text.grid(row=0, column=0, sticky="ew")
        log_scroll = ttk.Scrollbar(body, orient=tk.VERTICAL, command=self.log_text.yview)
        log_scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=log_scroll.set)

    def _apply_theme(self):
        palette = self._palette()
        self.configure(bg=palette["bg"])
        self.content_canvas.configure(bg=palette["bg"])
        self.style.configure("TButton", font=("Microsoft YaHei UI", 10), padding=(12, 7))
        self.style.map(
            "TButton",
            background=[("active", palette["surface_alt"]), ("disabled", palette["surface_alt"])],
            foreground=[("disabled", palette["muted"])],
        )
        self.style.configure(
            "TEntry",
            fieldbackground=palette["input"],
            foreground=palette["text"],
            bordercolor=palette["border"],
            lightcolor=palette["border"],
            darkcolor=palette["border"],
            padding=(8, 6),
        )
        self.style.configure(
            "TCombobox",
            fieldbackground=palette["input"],
            foreground=palette["text"],
            bordercolor=palette["border"],
            lightcolor=palette["border"],
            darkcolor=palette["border"],
            padding=(8, 6),
        )

        for widget in (self.shell, self.main, self.topbar, self.center):
            widget.configure(bg=palette["bg"])
        for widget in (self.sidebar, self.sidebar_head, self.sidebar_bottom):
            widget.configure(bg=palette["surface"], highlightbackground=palette["border"])
        for widget in (self.teleop_panel, self.config_panel, self.alignment_panel, self.camera_panel, self.log_panel, self.welcome, self.quick_actions):
            widget.configure(bg=palette["surface"], highlightbackground=palette["border"], highlightcolor=palette["accent"])

        self.logo_mark.configure(bg=palette["accent_bg"], fg=palette["accent"], font=("Microsoft YaHei UI", 14, "bold"))
        self.logo_title.configure(bg=palette["surface"], fg=palette["text"], font=("Microsoft YaHei UI", 11, "bold"))
        self.page_title.configure(bg=palette["bg"], fg=palette["text"], font=("Microsoft YaHei UI", 16, "bold"))
        self.page_subtitle.configure(bg=palette["bg"], fg=palette["muted"], font=("Microsoft YaHei UI", 9))
        self.status_pill.configure(bg=palette["accent_bg"], fg=palette["accent"], font=("Microsoft YaHei UI", 9))
        self.pid_label.configure(bg=palette["bg"], fg=palette["muted"], font=("Microsoft YaHei UI", 9))
        self.notice.configure(bg=palette["surface_alt"], fg=palette["danger"], font=("Microsoft YaHei UI", 9))
        self.welcome_title.configure(bg=palette["surface"], fg=palette["text"], font=("Microsoft YaHei UI", 18, "bold"))
        self.welcome_text.configure(bg=palette["surface"], fg=palette["muted"], font=("Microsoft YaHei UI", 10))

        for label in (self.ip_label, self.port_label, self.baud_label):
            label.configure(bg=palette["surface"], fg=palette["muted"], font=("Microsoft YaHei UI", 9))

        self._style_panel_labels(palette)
        self._reset_unset_alignment_cells()
        self.theme_button.configure(text=tr("sidebar.light") if self.theme_var.get() == "dark" else tr("sidebar.dark"))
        self._update_sidebar()

    def _style_panel_labels(self, palette):
        panel_labels = (
            self.alignment_title,
            self.alignment_summary,
            self.arm_a_label,
            self.arm_b_label,
            self.camera_title,
            self.camera_status,
            self.camera_info,
            self.camera_view,
            self.log_title,
            self.log_hint,
        )
        for label in panel_labels:
            label.configure(bg=palette["surface"], fg=palette["text"])
        self.alignment_title.configure(font=("Microsoft YaHei UI", 11, "bold"))
        self.camera_title.configure(font=("Microsoft YaHei UI", 11, "bold"))
        self.log_title.configure(font=("Microsoft YaHei UI", 11, "bold"))
        self.log_hint.configure(fg=palette["muted"], font=("Microsoft YaHei UI", 9))
        self.camera_view_frame.configure(bg=palette["surface_alt"])
        self.camera_view.configure(bg=palette["surface_alt"], fg=palette["muted"], font=("Microsoft YaHei UI", 10))
        for label in (self.alignment_summary, self.arm_a_label, self.arm_b_label, self.camera_status, self.camera_info):
            label.configure(fg=palette["muted"], font=("Microsoft YaHei UI", 9))
        for panel in (self.alignment_panel, self.camera_panel, self.log_panel):
            for child in panel.winfo_children():
                if isinstance(child, tk.Frame):
                    child.configure(bg=palette["surface"])
        self.log_text.configure(
            bg=palette["surface_alt"],
            fg=palette["text"],
            insertbackground=palette["text"],
            selectbackground=palette["accent_bg"],
            selectforeground=palette["text"],
            font=("Consolas", 9),
        )
        self.camera_view_frame.configure(bg=palette["surface_alt"])

    def _layout_center(self, _event=None):
        width = self.content_canvas.winfo_width()
        if width <= 1:
            return
        padding = max(14, int((width - 1240) / 2))
        available_width = max(1, width - padding * 2)
        self.content_canvas.coords(self.center_window, padding, 0)
        self.content_canvas.itemconfigure(self.center_window, width=available_width)
        self._update_scroll_region()

    def _resize_scroll_window(self, _event=None):
        self._layout_center()

    def _update_scroll_region(self, _event=None):
        if hasattr(self, "content_canvas"):
            self.content_canvas.configure(scrollregion=self.content_canvas.bbox("all"))

    def _on_mousewheel(self, event):
        if not hasattr(self, "content_canvas"):
            return None
        if getattr(event, "num", None) == 4:
            self.content_canvas.yview_scroll(-3, "units")
        elif getattr(event, "num", None) == 5:
            self.content_canvas.yview_scroll(3, "units")
        else:
            steps = int(-1 * (event.delta / 120))
            if steps:
                self.content_canvas.yview_scroll(steps, "units")
        return "break"

    def _toggle_sidebar(self):
        self.sidebar_collapsed = not self.sidebar_collapsed
        self.sidebar.configure(width=72 if self.sidebar_collapsed else 248)
        self._update_sidebar()

    def _update_sidebar(self):
        if self.sidebar_collapsed:
            self.logo_title.grid_remove()
            self.settings_button.configure(text=tr("sidebar.settings_short"))
            self.theme_button.configure(
                text=tr("sidebar.light_short") if self.theme_var.get() == "dark" else tr("sidebar.dark_short")
            )
            self.sidebar_toggle.configure(text=">")
        else:
            self.logo_title.grid()
            self.settings_button.configure(text=tr("sidebar.settings"))
            self.theme_button.configure(text=tr("sidebar.light") if self.theme_var.get() == "dark" else tr("sidebar.dark"))
            self.sidebar_toggle.configure(text="<")

    def _focus_settings(self):
        self.robot_ip_entry.focus_set()
        self._hide_notice()

    def _toggle_theme(self):
        self.theme_var.set("dark" if self.theme_var.get() == "light" else "light")
        self._apply_theme()

    def _show_notice(self, text, is_error=True):
        palette = self._palette()
        self.notice.configure(text=text, fg=palette["danger"] if is_error else palette["muted"])
        self.notice.grid(row=0, column=0, sticky="ew", pady=(0, 12))

    def _hide_notice(self):
        self.notice.grid_remove()

    def _set_busy(self, busy):
        self.busy = busy
        self._refresh_button_states()

    def _start_cameras(self):
        if self.camera_running:
            return
        try:
            from PIL import Image, ImageTk
        except Exception as exc:
            self._show_notice(tr("camera.missing_pillow", error=exc))
            self._append_log(tr("log.camera_pillow_missing", error=exc))
            return

        self.pil_image = Image
        self.pil_image_tk = ImageTk
        self.camera_status_var.set(tr("camera.status.starting"))
        self.camera_start_button.configure(state=tk.DISABLED)
        self.camera_stop_button.configure(state=tk.DISABLED)
        self.camera_capture_button.configure(state=tk.DISABLED)
        self.camera_swap_button.configure(state=tk.DISABLED)
        self.update_idletasks()

        hub = RealSenseCameraHub(width=640, height=480, fps=30)
        starter = threading.Thread(target=self._camera_start_worker, args=(hub,), daemon=True)
        starter.start()

    def _camera_start_worker(self, hub):
        try:
            meta = hub.start()
        except Exception as exc:
            try:
                hub.stop()
            except Exception:
                pass
            self.after(0, self._camera_start_failed, str(exc))
            return
        self.after(0, self._camera_start_succeeded, hub, meta)

    def _camera_start_failed(self, error):
        self.camera_status_var.set(tr("camera.status.failed"))
        self.camera_start_button.configure(state=tk.NORMAL)
        self.camera_stop_button.configure(state=tk.DISABLED)
        self.camera_capture_button.configure(state=tk.DISABLED)
        self.camera_swap_button.configure(state=tk.DISABLED)
        self.camera_view.configure(image="", text=tr("camera.failed_view", error=error))
        self._show_notice(tr("camera.failed_view", error=error))
        self._append_log(tr("log.camera_start_failed", error=error))

    def _camera_start_succeeded(self, hub, meta):
        self.camera_hub = hub
        self.camera_latest_meta = meta
        with self.camera_frames_lock:
            self.camera_latest_frames = {
                role: frame.copy()
                for role, frame in hub.latest_frames.items()
                if frame is not None
            }
        self.camera_stop_event = threading.Event()
        self.camera_running = True
        self.camera_thread = threading.Thread(target=self._camera_read_loop, daemon=True)
        self.camera_thread.start()
        self.camera_status_var.set(tr("camera.status.running"))
        self.camera_info_var.set(self._format_camera_info(meta))
        self.camera_stop_button.configure(state=tk.NORMAL)
        self.camera_capture_button.configure(state=tk.NORMAL)
        self.camera_swap_button.configure(state=tk.NORMAL if "left_wrist" in meta and "right_wrist" in meta else tk.DISABLED)
        self._append_log(tr("log.camera_started", info=self.camera_info_var.get()))
        self._update_camera_preview()

    def _stop_cameras(self, quiet=False):
        if not self.camera_running and self.camera_hub is None:
            return
        self.camera_running = False
        self.camera_stop_event.set()
        if self.camera_thread and self.camera_thread.is_alive() and threading.current_thread() is not self.camera_thread:
            self.camera_thread.join(timeout=1.5)
        if self.camera_hub is not None:
            self.camera_hub.stop()
        self.camera_hub = None
        self.camera_thread = None
        with self.camera_frames_lock:
            self.camera_latest_frames = {}
        self.camera_photo = None
        self.camera_status_var.set(tr("camera.status.stopped"))
        self.camera_info_var.set(tr("camera.status.waiting"))
        self.camera_view.configure(image="", text=tr("camera.placeholder"))
        self.camera_start_button.configure(state=tk.NORMAL)
        self.camera_stop_button.configure(state=tk.DISABLED)
        self.camera_capture_button.configure(state=tk.DISABLED)
        self.camera_swap_button.configure(state=tk.DISABLED)
        if not quiet:
            self._append_log(tr("log.camera_stopped"))

    def _camera_read_loop(self):
        while not self.camera_stop_event.is_set():
            try:
                frames = self.camera_hub.read_frames() if self.camera_hub else {}
            except Exception as exc:
                self.log_queue.put(tr("log.camera_read_failed", error=exc))
                break
            if frames:
                with self.camera_frames_lock:
                    self.camera_latest_frames = frames
            time.sleep(0.01)

    def _update_camera_preview(self):
        if not self.camera_running:
            return
        if self.camera_thread and not self.camera_thread.is_alive():
            self._stop_cameras(quiet=True)
            self._show_notice(tr("camera.thread_stopped"))
            return
        with self.camera_frames_lock:
            frames = {role: frame.copy() for role, frame in self.camera_latest_frames.items()}
        if frames:
            photo = self._frames_to_photo(frames)
            self.camera_photo = photo
            self.camera_view.configure(image=photo, text="")
        self.after(33, self._update_camera_preview)

    def _frames_to_photo(self, frames):
        mosaic = self._build_camera_mosaic(frames, include_labels=True)
        view_width = self.camera_view_frame.winfo_width()
        view_height = self.camera_view_frame.winfo_height()
        if view_width <= 20:
            view_width = 900
        if view_height <= 20:
            view_height = CAMERA_PREVIEW_MIN_HEIGHT
        max_width = max(320, view_width - 8)
        max_height = max(260, view_height - 8)
        scale = min(max_width / mosaic.width, max_height / mosaic.height)
        target_size = (max(1, int(mosaic.width * scale)), max(1, int(mosaic.height * scale)))
        resample = getattr(getattr(self.pil_image, "Resampling", self.pil_image), "BILINEAR")
        resized = mosaic.resize(target_size, resample)
        return self.pil_image_tk.PhotoImage(resized)

    def _build_camera_mosaic(self, frames, include_labels=True):
        from PIL import ImageDraw

        available = [frame for frame in frames.values() if frame is not None]
        if available:
            tile_h, tile_w = available[0].shape[:2]
        else:
            tile_w, tile_h = 640, 480
        label_h = 28 if include_labels else 0
        row_h = tile_h + label_h
        mosaic_w = tile_w * 2
        mosaic_h = row_h * 2
        mosaic = self.pil_image.new("RGB", (mosaic_w, mosaic_h), (18, 20, 22))
        draw = ImageDraw.Draw(mosaic)

        def make_tile(role):
            frame = frames.get(role)
            if frame is None:
                return self.pil_image.new("RGB", (tile_w, tile_h), (36, 40, 44))
            tile = self.pil_image.fromarray(frame)
            if tile.size != (tile_w, tile_h):
                resample = getattr(getattr(self.pil_image, "Resampling", self.pil_image), "BILINEAR")
                tile = tile.resize((tile_w, tile_h), resample)
            return tile

        def paste_camera(role, label, x, y, cell_w):
            if include_labels:
                draw.rectangle((x, y, x + cell_w, y + label_h), fill=(24, 28, 32))
                draw.text((x + 10, y + 7), label, fill=(240, 244, 248))
            tile = make_tile(role)
            tile_x = x + max(0, (cell_w - tile_w) // 2)
            mosaic.paste(tile, (tile_x, y + label_h))

        labels = dict(CAMERA_ROLES)
        paste_camera("head", labels["head"], 0, 0, mosaic_w)
        paste_camera("left_wrist", labels["left_wrist"], 0, row_h, tile_w)
        paste_camera("right_wrist", labels["right_wrist"], tile_w, row_h, tile_w)
        return mosaic

    def _capture_camera_frame(self):
        with self.camera_frames_lock:
            frames = {role: frame.copy() for role, frame in self.camera_latest_frames.items()}
        if not frames:
            self._show_notice(tr("camera.no_frames"), is_error=False)
            return

        self.camera_capture_count += 1
        stamp = time.strftime("%Y%m%d_%H%M%S")
        sample_dir = os.path.join(self.camera_dir_var.get().strip() or CAMERA_DEFAULT_DIR, f"{stamp}_{self.camera_capture_count:04d}")
        try:
            os.makedirs(sample_dir, exist_ok=True)
            for role, frame in frames.items():
                self.pil_image.fromarray(frame).save(os.path.join(sample_dir, f"{role}.jpg"), quality=95)
            self._build_camera_mosaic(frames, include_labels=True).save(os.path.join(sample_dir, "mosaic.jpg"), quality=95)
            metadata = {
                "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "roles": {
                    role: {
                        "label": label,
                        "serial": self.camera_latest_meta.get(role, {}).get("serial"),
                        "name": self.camera_latest_meta.get(role, {}).get("name"),
                        "size": self.camera_latest_meta.get(role, {}).get("size"),
                        "file": f"{role}.jpg" if role in frames else None,
                    }
                    for role, label in CAMERA_ROLES
                },
                "mosaic": "mosaic.jpg",
            }
            with open(os.path.join(sample_dir, "metadata.json"), "w", encoding="utf-8") as fp:
                json.dump(metadata, fp, ensure_ascii=False, indent=2)
        except Exception as exc:
            self._show_notice(tr("camera.capture_failed", error=exc))
            self._append_log(tr("log.camera_capture_failed", error=exc))
            return

        self.camera_status_var.set(tr("camera.status.captured", count=self.camera_capture_count))
        self._append_log(tr("log.camera_capture_saved", path=sample_dir))

    def _select_camera_dir(self):
        selected = filedialog.askdirectory(initialdir=self.camera_dir_var.get() or SCRIPT_DIR)
        if selected:
            self.camera_dir_var.set(selected)
            self._append_log(tr("log.camera_dir_selected", path=selected))

    def _swap_wrist_cameras(self):
        if self.camera_hub is None or not self.camera_hub.swap_wrist_roles():
            self._show_notice(tr("camera.swap_unavailable"), is_error=False)
            return
        with self.camera_frames_lock:
            left = self.camera_latest_frames.get("left_wrist")
            right = self.camera_latest_frames.get("right_wrist")
            if right is not None:
                self.camera_latest_frames["left_wrist"] = right
            else:
                self.camera_latest_frames.pop("left_wrist", None)
            if left is not None:
                self.camera_latest_frames["right_wrist"] = left
            else:
                self.camera_latest_frames.pop("right_wrist", None)
        self.camera_latest_meta = dict(self.camera_hub.pipelines)
        self.camera_info_var.set(self._format_camera_info(self.camera_latest_meta))
        self._append_log(tr("log.camera_swapped"))

    def _format_camera_info(self, meta):
        parts = []
        for role, label in CAMERA_ROLES:
            item = meta.get(role)
            if item:
                width, height, fps = item.get("size", ("?", "?", "?"))
                color_format = item.get("format")
                format_suffix = f" {color_format}" if color_format else ""
                parts.append(f"{label}: {item.get('name', 'RealSense')} #{item.get('serial', '-')} {width}x{height}@{fps}{format_suffix}")
            else:
                parts.append(tr("camera.info.not_connected", label=label))
        return " | ".join(parts)

    def _refresh_ports(self):
        try:
            import serial.tools.list_ports
            ports = [port.device for port in serial.tools.list_ports.comports()]
            self._hide_notice()
        except Exception as exc:
            ports = []
            if hasattr(self, "notice"):
                self._show_notice(tr("msg.ports_failed", error=exc))
            self._append_log(tr("log.ports_failed", error=exc))

        if self.port_var.get() and self.port_var.get() not in ports:
            ports.insert(0, self.port_var.get())
        self.port_combo["values"] = ports

    def _start_process(self):
        if self._is_running():
            self._append_log(tr("log.already_running"))
            return

        if not FROZEN and not os.path.isfile(CONTROL_SCRIPT):
            messagebox.showerror(tr("dialog.start_failed"), tr("msg.script_missing", path=CONTROL_SCRIPT))
            self._show_notice(tr("msg.script_missing_notice"))
            return

        baud = self.baud_var.get().strip()
        if not baud.isdigit():
            messagebox.showerror(tr("dialog.param_error"), tr("msg.baud_invalid"))
            self._show_notice(tr("msg.baud_invalid_notice"))
            return

        env = os.environ.copy()
        env["PYTHONIOENCODING"] = "utf-8"
        env["PYTHONUNBUFFERED"] = "1"
        env["GUJIAYAOCAO_ROBOT_IP"] = self.robot_ip_var.get().strip()
        env["GUJIAYAOCAO_ENCODER_PORT"] = self.port_var.get().strip()
        env["GUJIAYAOCAO_ENCODER_BAUDRATE"] = baud

        creationflags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0

        # 打包后由同一个 exe 以 --run-control 模式运行控制脚本
        command = [sys.executable, "--run-control"] if FROZEN else [sys.executable, "-u", CONTROL_SCRIPT]

        self.status_var.set(tr("status.starting"))
        self._set_busy(True)
        self._reset_alignment_panel()
        try:
            self.process = subprocess.Popen(
                command,
                cwd=SCRIPT_DIR,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                text=True,
                encoding="utf-8",
                errors="replace",
                env=env,
                creationflags=creationflags,
            )
        except Exception as exc:
            self.process = None
            self._set_busy(False)
            messagebox.showerror(tr("dialog.start_failed"), str(exc))
            self._show_notice(tr("msg.start_failed_notice", error=exc))
            return

        self.reader_thread = threading.Thread(target=self._read_process_output, daemon=True)
        self.reader_thread.start()
        self._append_log(tr("log.started", pid=self.process.pid))
        self._set_busy(False)
        self._refresh_state()

    def _read_process_output(self):
        if not self.process or not self.process.stdout:
            return
        for line in self.process.stdout:
            self.log_queue.put(line)
        code = self.process.wait()
        self.log_queue.put(tr("log.exited", code=code))

    def _stop_process(self):
        if not self._is_running():
            self._append_log(tr("log.not_running"))
            return

        self.status_var.set(tr("status.stopping"))
        self._set_busy(True)
        self._append_log(tr("log.esc_sent"))
        self._tap_key("esc", quiet=True)
        self.after(1800, self._terminate_if_needed)

    def _terminate_if_needed(self):
        if not self._is_running():
            self._set_busy(False)
            self._refresh_state()
            return
        self._append_log(tr("log.terminate"))
        try:
            if os.name == "nt":
                # 打包后的 onefile exe 是“引导进程 + 子进程”，需要杀掉整个进程树
                subprocess.run(
                    ["taskkill", "/F", "/T", "/PID", str(self.process.pid)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
            else:
                self.process.terminate()
        except Exception as exc:
            self._append_log(tr("log.terminate_failed", error=exc))
            self._show_notice(tr("msg.terminate_failed", error=exc))
        self._set_busy(False)
        self._refresh_state()

    def _tap_key(self, key_name, quiet=False):
        if key_name != "esc" and not self._is_running():
            self._append_log(tr("log.key_not_running"))
            self._show_notice(tr("msg.not_running_notice"), is_error=False)
            return
        if self.keyboard is None:
            messagebox.showerror(tr("dialog.key_failed"), tr("msg.key_pynput"))
            self._show_notice(tr("msg.key_pynput_notice"))
            return

        try:
            if key_name == "esc":
                self.keyboard.press(Key.esc)
                time.sleep(0.05)
                self.keyboard.release(Key.esc)
            else:
                self.keyboard.press(key_name)
                time.sleep(0.05)
                self.keyboard.release(key_name)
            if not quiet:
                self._append_log(tr("log.key_sent", key=key_name))
            self._hide_notice()
        except Exception as exc:
            self._append_log(tr("log.send_key_failed", error=exc))
            self._show_notice(tr("msg.send_key_failed", error=exc))

    def _open_script_dir(self):
        try:
            if os.name == "nt":
                os.startfile(SCRIPT_DIR)
            else:
                subprocess.Popen(["xdg-open", SCRIPT_DIR])
        except Exception as exc:
            self._append_log(tr("log.open_dir_failed", error=exc))
            self._show_notice(tr("msg.open_dir_failed", error=exc))

    def _import_origin(self):
        """选择标定工具导出的原点文件，把 zero_offset_raw 写入 servo_config.ini。"""
        if self._is_running():
            messagebox.showwarning(
                tr("import.title"),
                tr("import.running"),
                parent=self,
            )
            return

        path = filedialog.askopenfilename(
            parent=self,
            title=tr("import.file_title"),
            initialdir=SCRIPT_DIR,
            filetypes=[
                (tr("import.filetype_calibration"), "*.ini"),
                (tr("import.filetype_all"), "*.*"),
            ],
        )
        if not path:
            return
        try:
            if os.path.samefile(path, SERVO_CONFIG_FILE):
                messagebox.showerror(tr("import.title"), tr("import.is_servo"), parent=self)
                return
        except OSError:
            pass

        try:
            updates = read_origin_file(path)
        except Exception as exc:
            self._append_log(tr("log.import_read_failed", error=exc))
            messagebox.showerror(tr("import.title"), tr("import.read_failed", error=exc), parent=self)
            return
        if not updates:
            messagebox.showerror(tr("import.title"), tr("import.no_data"), parent=self)
            return
        if not os.path.isfile(SERVO_CONFIG_FILE):
            messagebox.showerror(
                tr("import.title"),
                tr("import.config_missing", path=SERVO_CONFIG_FILE),
                parent=self,
            )
            return

        id_text = tr("import.id_separator").join(str(sid) for sid in sorted(updates))
        if not messagebox.askyesno(
            tr("import.title"),
            tr("import.confirm", count=len(updates), path=SERVO_CONFIG_FILE, ids=id_text),
            parent=self,
        ):
            return

        try:
            backup, total, changed, appended = merge_origin_into_servo(SERVO_CONFIG_FILE, updates)
        except Exception as exc:
            self._append_log(tr("log.import_write_failed", error=exc))
            messagebox.showerror(tr("import.title"), tr("import.write_failed", error=exc), parent=self)
            return

        detail = tr("import.detail", total=total, changed=changed)
        if appended:
            detail += tr("import.detail_appended", count=appended)
        self._append_log(
            tr("log.import_detail", detail=detail, source=os.path.basename(path), backup=os.path.basename(backup))
        )
        self._show_notice(tr("import.notice", detail=detail), is_error=False)
        messagebox.showinfo(
            tr("import.done_title"),
            tr("import.done", detail=detail, backup=os.path.basename(backup)),
            parent=self,
        )

    def _is_running(self):
        return self.process is not None and self.process.poll() is None

    def _refresh_state(self):
        if self._is_running():
            self.status_var.set(tr("status.running"))
            self.pid_var.set(f"PID {self.process.pid}")
        elif not self.busy:
            self.status_var.set(tr("status.not_started"))
            self.pid_var.set("PID -")
        self._refresh_button_states()
        self.after(1000, self._refresh_state)

    def _refresh_button_states(self):
        running = self._is_running()
        self.start_button.configure(state=tk.DISABLED if self.busy or running else tk.NORMAL)
        self.home_button.configure(state=tk.NORMAL if running and not self.busy else tk.DISABLED)
        self.teleop_button.configure(state=tk.NORMAL if running and not self.busy else tk.DISABLED)
        self.stop_button.configure(state=tk.NORMAL if running and not self.busy else tk.DISABLED)

    def _poll_log_queue(self):
        while True:
            try:
                line = self.log_queue.get_nowait()
            except queue.Empty:
                break
            if line.startswith("__ALIGN_STATUS__"):
                self._handle_alignment_status(line[len("__ALIGN_STATUS__"):])
                continue
            self._append_log(line)
        self.after(50, self._poll_log_queue)

    def _handle_alignment_status(self, payload_text):
        try:
            payload = json.loads(payload_text)
        except json.JSONDecodeError:
            return

        palette = self._palette()
        start_tol = float(payload.get("start_tol", 5.0))
        skeleton_tol = float(payload.get("skeleton_tol", 10.0))
        stage = payload.get("stage", "ready")
        ok_count = 0
        total_count = 14

        for arm in ("A", "B"):
            arm_data = payload.get(arm, {})
            start_err = arm_data.get("start_err") or [None] * 7
            skeleton_err = arm_data.get("skeleton_err") or [None] * 7

            for joint in range(7):
                start_value = start_err[joint] if joint < len(start_err) else None
                skeleton_value = skeleton_err[joint] if joint < len(skeleton_err) else None
                start_ok = start_value is not None and start_value <= start_tol
                # 颜色按“当前误差”实时判断，不用控制端的锁存标志：
                # 骨架关节进入容差后会锁存为已对齐，若用锁存标志，关节移开后颜色也不会变。
                skeleton_ok = skeleton_value is not None and skeleton_value <= skeleton_tol
                if stage == "arm":
                    aligned = start_ok
                else:
                    aligned = skeleton_ok
                if aligned:
                    ok_count += 1

                start_text = "--" if start_value is None else f"{start_value:.1f}°"
                skeleton_text = "--" if skeleton_value is None else f"{skeleton_value:.1f}°"
                cell = self.alignment_cells.get((arm, joint))
                if cell is not None:
                    cell.configure(
                        text=tr(
                            "alignment.cell",
                            arm=arm,
                            joint=joint + 1,
                            start=start_text,
                            skeleton=skeleton_text,
                        ),
                        bg=palette["success"] if aligned else palette["danger"],
                        fg="#ffffff",
                    )

        if stage == "arm":
            if ok_count == total_count:
                self.alignment_summary_var.set(tr("alignment.step1_done"))
            else:
                self.alignment_summary_var.set(
                    tr("alignment.step1_progress", ok=ok_count, total=total_count)
                )
        elif stage == "skeleton":
            self.alignment_summary_var.set(
                tr("alignment.step2_progress", ok=ok_count, total=total_count)
            )
        elif ok_count == total_count:
            self.alignment_summary_var.set(tr("alignment.all_done"))
        else:
            self.alignment_summary_var.set(
                tr("alignment.progress", ok=ok_count, total=total_count)
            )

    def _reset_unset_alignment_cells(self):
        palette = self._palette()
        for cell in self.alignment_cells.values():
            if "--" in cell.cget("text"):
                cell.configure(bg=palette["surface_alt"], fg=palette["muted"])

    def _reset_alignment_panel(self):
        palette = self._palette()
        self.alignment_summary_var.set(tr("alignment.no_data"))
        for (arm, joint), cell in self.alignment_cells.items():
            cell.configure(text=f"{arm}{joint + 1}\n--", bg=palette["surface_alt"], fg=palette["muted"])

    def _append_log(self, text):
        if not hasattr(self, "log_text"):
            return
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, text)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _on_close(self):
        if self._is_running():
            if not messagebox.askyesno(tr("dialog.exit"), tr("dialog.exit_running")):
                return
            self._stop_cameras(quiet=True)
            self._stop_process()
            self.after(2200, self.destroy)
            return
        self._stop_cameras(quiet=True)
        self.destroy()


if __name__ == "__main__":
    app = TeleopFrontend()
    app.mainloop()