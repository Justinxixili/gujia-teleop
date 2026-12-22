# 打包教程：Windows 与 Ubuntu

本文说明如何把 `SDK_PYTHON` 下的两个程序打包成免安装的便携版：

- **GujiaTeleop**：骨架摇操控制台（前端 + 控制脚本合在同一个程序里）
- **OriginCalibration**：舵机原点标定工具

打包工具是 **PyInstaller（onefile 模式）**：每个程序一个可执行文件，运行时自解压到临时目录。
配置文件不编进程序，**始终放在可执行文件同目录**。

> 注意：Windows 和 Linux 的产物互不通用，必须在各自的系统上打包。
> 也不能在 Windows 上交叉编译 Linux 包，反之亦然。

---

## 0. 快速命令

### Windows（在 `SDK_PYTHON` 下，cmd）

```bat
python -m pip install -r requirements.txt
python -m pip install pyinstaller
python packaging\build_exe.py
```

产物在 `release\`：`GujiaTeleop.exe`、`OriginCalibration.exe`、三个 ini、两个 dll、`使用说明.txt`、`GujiaTeleop_release.zip`。

### Ubuntu（在 `SDK_PYTHON` 下）

```bash
sudo apt install -y python3-venv python3-tk python3-dev build-essential libgl1 libglib2.0-0 libusb-1.0-0
python3 -m venv .venv && source .venv/bin/activate
python -m pip install -U pip
python -m pip install -r requirements.txt pyinstaller
python packaging/build_exe.py
```

产物在 `release/`：`GujiaTeleop`、`OriginCalibration`（无扩展名）、三个 ini、两个 `.so`、`使用说明.txt`、`GujiaTeleop_release.zip`。

---

## 1. 参与打包的文件

```text
SDK_PYTHON/
├─ CalibrationOfTheOrigin.py          标定工具入口
├─ gujiayaocao_0817.py                控制脚本（模块入口在 __main__ 前会初始化硬件）
├─ gujiayaocao_0817_frontend.py       前端界面
├─ KM_CAN.py                          夹爪电机
├─ fx_robot.py                        机械臂 SDK 封装（按平台加载 dll/so）
├─ fx_kine.py                         运动学封装
├─ libMarvinSDK.dll / libMarvinSDK.so 机械臂 SDK
├─ libKine.dll / libKine.so           运动学库
├─ servo_config.ini                   编码器零点 / 方向 / ID 映射
├─ gripper_config.ini                 夹爪端点映射
├─ teleop_config.ini                  IP、Home 点、限位等
├─ requirements.txt
└─ packaging/
   ├─ build_exe.py                    打包脚本（自动识别平台）
   ├─ teleop_launcher.py              GujiaTeleop 的入口（无参数=界面，--run-control=控制）
   └─ 使用说明.txt                    随发布包分发
```

`packaging/build_exe.py` 会按平台自动选择：

| 项目 | Windows | Ubuntu |
|---|---|---|
| 动态库后缀 | `.dll` | `.so` |
| `--add-binary` 分隔符 | `;` | `:` |
| `--windowed` | 使用（无控制台窗口） | 不使用（Linux 不支持） |

---

## 2. 通用准备

- **Python 3.10+ 64 位**（当前 Windows 环境用 3.13，Ubuntu 22.04 自带 3.10）；
- **PyInstaller 6.x**；
- 构建机和目标机必须是**同一平台、同一 CPU 架构**；
- 动态库 `libMarvinSDK.so` / `libKine.so` 是 **x86-64**（ELF 64-bit LSB），
  所以 Ubuntu 目标机需要 x86_64；ARM（Jetson 等）需要厂商提供对应架构的 `.so`；
- `release/`、`packaging/_build/`、`.venv/`、`__pycache__/` 都是中间产物，**不要发布**。

运行依赖（`requirements.txt`）：

```text
pynput           键盘/脚踏监听与按键发送
numpy            夹爪电机通信
pyserial         编码器串口
Pillow           相机画面显示与保存
pyrealsense2     RealSense 相机（可选）
```

`libInterfCheck.*` / `fx_interference.py` 目前没有接入主程序，不需要打包。

---

## 3. Windows 打包

### 3.1 环境

- Windows 10 / 11，64 位；
- Python 3.10+ 64 位，安装时勾选 **Add python.exe to PATH**；
- 建议使用 `cmd` 或 PowerShell。

### 3.2 安装依赖

```bat
cd D:\摇操\骨架摇操\GUJIA\GUJIA\SDK_PYTHON
python -m pip install -U pip
python -m pip install -r requirements.txt
python -m pip install pyinstaller
```

验证：

```bat
python -c "import tkinter, serial, pynput, PIL, numpy; print('deps ok')"
python -m PyInstaller --version
```

### 3.3 一键打包

打包前先关闭正在运行的 `GujiaTeleop.exe` / `OriginCalibration.exe`，
否则 PyInstaller 覆盖文件会失败（文件被占用）。

```bat
python packaging\build_exe.py
```

脚本依次执行：打包 `GujiaTeleop.exe` → 打包 `OriginCalibration.exe` → 复制 ini/dll/使用说明 → 在 `release\` 内生成 `GujiaTeleop_release.zip`（会先删除 `release\` 里的旧 zip，避免包中套包）。

产物：

```text
release\
├─ GujiaTeleop.exe
├─ OriginCalibration.exe
├─ servo_config.ini
├─ gripper_config.ini
├─ teleop_config.ini
├─ libMarvinSDK.dll
├─ libKine.dll
├─ 使用说明.txt
└─ GujiaTeleop_release.zip
```

### 3.4 手动命令（等价，便于排查）

在 `SDK_PYTHON` 目录下执行（`^` 是 cmd 的续行符；PowerShell 请写成一行或改用反引号）：

```bat
python -m PyInstaller --noconfirm --clean --onefile --windowed ^
  --name GujiaTeleop --distpath release --workpath packaging\_build\teleop --specpath packaging\_build ^
  --paths . --paths .. ^
  --hidden-import gujiayaocao_0817 --hidden-import gujiayaocao_0817_frontend ^
  --hidden-import KM_CAN --hidden-import SDK_PYTHON.fx_robot ^
  --hidden-import serial.tools.list_ports ^
  --hidden-import PIL.ImageTk --hidden-import PIL._tkinter_finder ^
  --collect-all pynput --collect-all pyrealsense2 ^
  --add-binary "libMarvinSDK.dll;." --add-binary "libKine.dll;." ^
  packaging\teleop_launcher.py

python -m PyInstaller --noconfirm --clean --onefile --windowed ^
  --name OriginCalibration --distpath release --workpath packaging\_build\calibration --specpath packaging\_build ^
  --hidden-import serial.tools.list_ports ^
  CalibrationOfTheOrigin.py

copy servo_config.ini gripper_config.ini teleop_config.ini release\
copy libMarvinSDK.dll libKine.dll release\
copy packaging\使用说明.txt release\
```

### 3.5 验证

```bat
release\GujiaTeleop.exe --pack-probe
```

应输出 `PROBE-OK`（只验证程序能启动，不加载硬件）。

再分别双击运行：

- `release\GujiaTeleop.exe` —— 应出现前端界面；
- `release\OriginCalibration.exe` —— 应出现标定界面。

确认三个 ini 和两个 dll 与 exe 在同一目录，否则程序会退回内置默认值。

### 3.6 发布

- 直接把 `release\` 改名/复制成 `骨架标定摇操软件\`；
- **重新压缩时不要把 zip 本身打进去**（脚本已处理；手工打包时先删掉旧 zip）；
- 目标机不需要安装 Python；
- 首次运行可能被 SmartScreen 拦截：更多信息 → 仍要运行；
- 若提示缺少 VC++ 运行库，安装 Microsoft Visual C++ 2015-2022 Redistributable (x64)；
- onefile 程序首次启动会先解压运行库，慢几秒属于正常。

---

## 4. Ubuntu 打包

### 4.1 环境

- 推荐 **Ubuntu 22.04 LTS（Python 3.10）**，24.04 也可；
- x86_64；
- 需要能登录图形桌面来运行程序（打包本身可以无头进行）；
- **在较旧的发行版上打包**（如 22.04），产物才能在新系统（24.04）上运行；
  反过来在 24.04 打包拿到 22.04 上跑，可能因 glibc 版本过高失败。

### 4.2 安装系统依赖

```bash
sudo apt update
sudo apt install -y \
  python3 python3-venv python3-pip python3-tk python3-dev \
  build-essential libgl1 libglib2.0-0 libusb-1.0-0 \
  libx11-6 libxcb1 zip unzip
```

说明：

- **`python3-tk` 必须安装**：PyInstaller 打包 tkinter 界面需要本机的 Tcl/Tk；
- `libgl1` / `libusb-1.0-0`：RealSense 相机运行库依赖；
- `pynput` 在 Linux 上依赖 X11。**Wayland 会话下键盘监听可能失效**，
  建议登录时选择 “Ubuntu on Xorg”。

检查 tkinter：

```bash
python3 -c "import tkinter; print('Tk', tkinter.TkVersion)"
```

### 4.3 创建虚拟环境并安装依赖

```bash
cd ~/摇操/骨架摇操/GUJIA/GUJIA/SDK_PYTHON       # 换成你的实际路径
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install -r requirements.txt
python -m pip install pyinstaller
```

验证：

```bash
python -c "import tkinter, serial, pynput, PIL, numpy; print('deps ok')"
python -m PyInstaller --version
```

**关于 `pyrealsense2`：**

```bash
python -m pip install pyrealsense2
```

- 如果当前 Python 版本没有对应 wheel（`pip` 报 “No matching distribution”），
  换用 Ubuntu 22.04 自带的 Python 3.10 建虚拟环境，或参考 Intel 官方安装方式；
- 装不上时先装其余依赖，避免 `pip install -r requirements.txt` 整体失败：

  ```bash
  python -m pip install pynput numpy pyserial Pillow
  ```
- 相机不是必需功能。若确实装不上，可以放弃相机：
  打开 `packaging/build_exe.py`，注释掉 `--collect-all pyrealsense2` 这一行，
  然后正常打包。程序其余功能可用，只是相机页面会提示启动失败。

### 4.4 一键打包

```bash
source .venv/bin/activate
cd SDK_PYTHON
python packaging/build_exe.py
```

产物（注意 Linux 没有 `.exe` 后缀）：

```text
release/
├─ GujiaTeleop
├─ OriginCalibration
├─ servo_config.ini
├─ gripper_config.ini
├─ teleop_config.ini
├─ libMarvinSDK.so
├─ libKine.so
├─ 使用说明.txt
└─ GujiaTeleop_release.zip
```

### 4.5 手动命令（等价）

在 `SDK_PYTHON` 目录下（Linux 的 `--add-binary` 用**冒号**分隔源和目标，且不需要 `--windowed`）：

```bash
python -m PyInstaller --noconfirm --clean --onefile \
  --name GujiaTeleop --distpath release --workpath packaging/_build/teleop --specpath packaging/_build \
  --paths . --paths .. \
  --hidden-import gujiayaocao_0817 --hidden-import gujiayaocao_0817_frontend \
  --hidden-import KM_CAN --hidden-import SDK_PYTHON.fx_robot \
  --hidden-import serial.tools.list_ports \
  --hidden-import PIL.ImageTk --hidden-import PIL._tkinter_finder \
  --collect-all pynput --collect-all pyrealsense2 \
  --add-binary "libMarvinSDK.so:." --add-binary "libKine.so:." \
  packaging/teleop_launcher.py

python -m PyInstaller --noconfirm --clean --onefile \
  --name OriginCalibration --distpath release --workpath packaging/_build/calibration --specpath packaging/_build \
  --hidden-import serial.tools.list_ports \
  CalibrationOfTheOrigin.py

cp servo_config.ini gripper_config.ini teleop_config.ini release/
cp libMarvinSDK.so libKine.so release/
cp packaging/使用说明.txt release/
```

手工打 zip（先确认 `release/` 里没有旧 zip）：

```bash
cd release
zip -r GujiaTeleop_release.zip . -x "*.zip"
```

### 4.6 运行与设备权限

```bash
chmod +x release/GujiaTeleop release/OriginCalibration
cd release
./GujiaTeleop
```

启动自检：

```bash
./GujiaTeleop --pack-probe       # 输出 PROBE-OK
```

设备相关：

- **编码器串口权限**：当前用户加入 `dialout` 组，重新登录后生效：

  ```bash
  sudo usermod -aG dialout "$USER"
  ls -l /dev/ttyUSB0 /dev/ttyACM0
  ```

- **RealSense 相机权限**（只有用相机时才需要）：安装 udev 规则后重新插拔相机：

  ```bash
  git clone https://github.com/IntelRealSense/librealsense.git
  sudo cp librealsense/config/99-realsense-libusb.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules
  sudo udevadm trigger
  ```

- **动态库依赖自检**：

  ```bash
  ldd release/libMarvinSDK.so | grep "not found"
  ldd release/libKine.so | grep "not found"
  ```

  两条命令都应没有输出。

- 程序需要访问图形界面（`DISPLAY`）。通过 SSH 运行界面会失败；纯打包不需要图形界面。

### 4.7 关于 `--run-control`

`GujiaTeleop` 有两种模式：

- 无参数：启动前端界面；
- `--run-control`：由前端以子进程方式调用，运行控制脚本，**不要手工常驻运行**。

---

## 5. 打包后的配置文件

打包不会把配置编进去，程序启动时读**可执行文件同目录**的 ini：

| 文件 | 内容 | 改完何时生效 |
|---|---|---|
| `servo_config.ini` | 编码器零点、方向、ID 映射 | 重启控制程序 |
| `teleop_config.ini` | 机器人 IP、Home 点、限位、阻抗等 | 重启控制程序 |
| `gripper_config.ini` | 夹爪闭合/张开端点 | 重启控制程序 |

界面语言也在 `teleop_config.ini` 的 `[ui] language`（`zh` / `en` / `auto`），
也可用 `--lang en` 启动参数临时切换。

常见更改：

- **改 Home 点**：`teleop_config.ini` 的 `[robot] start_pose_a / start_pose_b`，
  正好 7 个数、英文逗号、UTF-8 保存；改完点「停止」再「启动程序」；
- **导入骨架原点**：前端右上角「导入骨架原点」，选择标定程序导出的 ini，
  会把 `zero_offset_raw` 写回 `servo_config.ini`（自动备份，需停止控制程序后操作）。

---

## 6. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| 打包后中文乱码、启动后马上退出 | 子进程 stdout 编码不是 UTF-8。`packaging/teleop_launcher.py` 的 `_ensure_std_streams()` 已强制 UTF-8；不要删掉这段 |
| `Failed to load dynlib/dll 'libMarvinSDK...'` | 动态库没打进去或名字不对：确认 `--add-binary` 用的是本平台的 dll/so，且打包机目录里确实存在 |
| Linux 上 `ldd` 报 `not found` | 缺少系统库，按提示 `apt install` 对应库；注意打包机与目标机的 glibc 版本 |
| 启动程序后立即退出 | 同目录缺 `servo_config.ini`；机器人 IP 不可达；SDK 与控制器版本不一致（日志有 `Version mismatch`） |
| 改了 `teleop_config.ini` 不生效 | 改的不是运行目录那份；没重启控制程序；格式不对（不是 7 个数、中文逗号）会被静默忽略并回退默认值 |
| 相机打不开 | `pyrealsense2` 未安装 / udev 规则未装 / 权限不足；先运行 `--pack-probe` 验证程序本体 |
| 打包很慢、体积大 | `pyrealsense2` 和 `pynput` 占大头；不用相机可去掉 `--collect-all pyrealsense2` |
| Linux 键盘/脚踏无反应 | Wayland 会话限制，改用 Xorg 会话 |
| Windows Defender 报毒 | onefile 自解压容易被误判，加白名单或做代码签名 |
| 包里有嵌套 zip / 体积翻倍 | 打包前 `release/` 里残留旧 zip，`build_exe.py` 的 `make_zip()` 会自动删除旧 zip |

---

## 7. 发布检查清单

- [ ] `GujiaTeleop --pack-probe` 输出 `PROBE-OK`；
- [ ] 前端能打开，串口列表能刷新；
- [ ] 标定程序能打开、能选串口；
- [ ] 三个 ini + 两个动态库与可执行文件同目录；
- [ ] `teleop_config.ini` 的 IP、Home 点、四轴 `[joint_range]` 是本次发布要用的值；
- [ ] `servo_config.ini` 的零点是本次标定结果（或确认沿用旧值）；
- [ ] zip 里没有嵌套 zip、没有 `_build` / `.venv` / `__pycache__`；
- [ ] 在目标机（干净环境）解压试运行一次。
