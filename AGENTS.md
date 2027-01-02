# Git 工作约定

- 修改代码前，先检查当前分支、`git status` 和相关差异，保留已有的本地修改。
- 按任务组织提交。只暂存本次修改，提交前查看暂存差异，运行与改动相关的测试或构建。
- 完成并验证后，用简明的中文提交说明创建 Git 提交，每次均推送到远程。默认推送到 `origin` 的同名分支，用户指定其他目标时按其要求执行。
- 推送前检查远端进度，避免覆盖他人的提交。回复中给出提交短哈希、推送与验证结果，以及未完成项。
- 构建缓存、凭据、本地工具、独立 STEP 和编译产物留在本地。保留两块板的固定 HEX 输出文件名。

# 联机调试环境

## 本机连接

本机（Windows，Git Bash）连接 ST-Link 和鲁班猫4，可以在同一环境里调上下位机：

- **ST-Link**：`D:\ST\STM32CubeCLT_1.19.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI`
- **鲁班猫4**：`ssh cat@192.168.137.70`（用户 `cat`），上位机工程在 `/home/cat/robocup2027_noros`
- **串口**：鲁班猫4 的 `/dev/ttyUSB0` 接 STM32 USART2（CH340），115200 8N1；上位机通过它和本仓库固件收发 JSON 行协议
- **固件**：F103 输出 `HEX/F103ZET6.hex`，F407 输出 `HEX/F407ZGT6.hex`

ST-Link 常用操作：

```sh
# F103 烧录并复位（F407 换固定 HEX 文件名）
"D:/ST/STM32CubeCLT_1.19.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI" \
  -c port=SWD mode=NORMAL -w HEX/F103ZET6.hex -v -rst

# 只复位 MCU
"D:/ST/STM32CubeCLT_1.19.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI" \
  -c port=SWD mode=NORMAL -rst

# 热插拔读取 RAM
"D:/ST/STM32CubeCLT_1.19.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI" \
  -c port=SWD mode=HOTPLUG -u 0x20000010 40 build/ram.bin
```

注意：

- 烧录时保留 F103 Flash 标定区（`0x0807C000`，16 KB），不要全片擦除；用 HEX 写入即可，勿用整片擦除命令。
- 烧录/复位后要用 `mode=NORMAL -rst`，只用 `mode=UR -rst` 后串口可能无响应。
- 上电/复位后，若 Flash 已有 X 轴限位标定，固件会自动先抬 Z 再回 X 内端，约十几秒；期间 `calx` 返回 `busy`。自动准备完成后 `ping` 应显示 `arm_calibrated=true`。
- 复位会清空 MCU RAM 内的装车计数 `count`。正式跑取放测试前保持 `count=0`，否则槽位会顺延甚至 `deck_full`。
- `calx disable` 后 Z 轴无抱闸，会掉到机械底限位；松开机械臂前必须先托住或放到低处。

## 鲁班猫4（LubanCat-4，RK3588S2）

野火 LubanCat-4 已刷 **Ubuntu 22.04.5 LTS**（内核 `6.1.172`，主机名 `lubancat4`，16GB 内存 / 128GB eMMC），用户名 `cat`。本机已配置 SSH 免密（Windows 公钥在板子 `/home/cat/.ssh/authorized_keys`），直接 `ssh cat@IP` 即可；密码与 sudo 密码见用户设置，不写入本文件。

- **网线直连电脑**（Windows WLAN 属性 → 共享给「以太网」）：`eth0` 静态 `192.168.137.70/24`，网关/DNS `192.168.137.1` → `ssh cat@192.168.137.70`
- **WiFi**：`wlan0` 连 `BAIMIWIFI`（密码见用户），DHCP `10.197.107.69/24`，网关 `10.197.107.173`；电脑也要连同一 WiFi 才能访问，IP 可能变化
- 无线网卡：Mini-PCIe（Mini-PCIe，`wlan0` + 蓝牙 `hci0`）
- 主机名 `lubancat4` 暂无 mDNS 解析（avahi 未装），用 IP 连接
- 刷机工具与镜像在 `E:\LubanCat4`：`tools\RKDevTool_v3.37_for_window`（含 `rk3588_spl_loader_v1.17.113.bin`）、`images\2026-10-17-ubuntu-22.04-server-arm64-lubancat-generic-rk3588.img`、`docs\刷机说明.md`
- 注意：
  - 网线直连时需 Windows 开启 ICS 共享（WLAN → 以太网）；已改静态 IP，不再依赖 DHCP。
  - 刷机须用 MASKROM 模式 + 解压后的 `.img`，不能直接选 `.xz`。
  - `usb0`（OTG 口连电脑时出现）会尝试 DHCP，不影响使用。

## 上下位机串口通信

- 上位机默认使用 `/dev/ttyUSB0` 和 115200 波特率；同一时刻只能有一个进程占用串口。跑上位机脚本前先停掉 `robocmd`，用 `robocmd` 前先停掉上位机脚本和 locator。
- 协议是 JSON 行；固件回复 `{"t":"event","kind":"...","id":...,"ok":...,"data":{...}}`。
- 常用请求：`{"t":"ping"}`、`{"t":"stop","id":N}`、`{"t":"actuate","mech":5,"code":51..58,"params":{...}}`、`{"t":"motor","mech":1..6,"x":脉冲,"y":方向,"speed":rpm}`。
- 51/53 装车（外部点→料盘），52/54 卸车（料盘→外部点），51～55 的 x/y/z 单位为米；55 用 `{"x":0,"y":0,"z":0.25}` 回固定 look 位。
- 上位机会持续发心跳；`ping` 超过约 0.5 s 无 pong 会被视为失联。手动调试时注意保持心跳或及时发命令。

本仓库自带的串口工具：

- 本机副本 `build/robocmd.py`，鲁班猫4 副本 `/home/cat/robocmd.py`（两边内容一致）。板上系统 python3 没有 pyserial，用上位机 `.venv` 的 python 运行。
- 常用：
  ```sh
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py ping"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py calx status"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py calx pose"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py calx disable"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py calx home_in"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py move 0.064778 0.137185 0.13577 40"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py move 0 0 0.25 40"
  ssh cat@192.168.137.70 "/home/cat/robocup2027_noros/.venv/bin/python /home/cat/robocmd.py raw '{\"t\":\"actuate\",\"mech\":5,\"code\":51,\"params\":{\"x\":0.19,\"y\":0.01,\"z\":0.115}}' 60"
  ```
- `calx disable`：X/Z/达妙失能，供手动示教。
- `calx pose`：读取当前示教姿态，返回 `r/h/bz/x/y/fb/bd/xc/zc/xp/zp/xf/zf`；失能清基准后仍会按最近有效标定或 CAD 基准换算。
- `calx home_in`：X 内端硬限位回零；`calx set_in/set_out` 用于 X 限位标定。
- `calx status`：查看 X 限位标定、`aligned`、`auto_home` 等。
- `robocmd.py` 的 `move` 是 55 号 `operator.move`，参数单位米；`stop 5` 分支没有带 id，等待回包会超时但命令已发出。

## 鲁班猫4 上位机

- 工程路径：`/home/cat/robocup2027_noros`；本地副本 `E:\robocup2027_noros`；GitHub 远端 `baimixiaofan/robocup2027_noros` 的 `main`（2027-01-02 当前提交 `1ea7e15`，三环 YOLO 改用 RKNN NPU）。
- Python：`/home/cat/robocup2027_noros/.venv/bin/python`（系统 Python 3.10.12 建的 venv，含 pyyaml / pyserial / numpy 2.2.6 / opencv-python-headless 4.10.0.84）；`./run.sh` 会自动使用 `.venv`。
- 编译环境：系统 `g++ 11.4`、`libopencv-dev` / `libopencv-contrib-dev` 4.5.4（含 WeChatQRCode）；ONNX Runtime 1.16.3 aarch64 的 `libonnxruntime.so*` 在 `vision/third_party/onnxruntime/lib`（NuGet 包，gitignore）；RKNN 运行时 `librknnrt.so` 2.3.2（aarch64，来自 rknn-toolkit2 v2.3.2 的 `rknpu2/runtime/Linux/librknn_api`）在 `vision/third_party/rknpu2/lib`（gitignore，可用 `bash vision/scripts/fetch_rknpu2.sh` 补），头文件 `vision/third_party/rknpu2/include/rknn_api.h` 入库；板内核 NPU 驱动为 `rknpu 0.9.8`（DRM，`/dev/dri/card2`）。
- 三环模型走 **RKNN NPU**：`config/robot.yaml` 的 `ring_yolo_model` 指向 `vision/models/yolov8n_merged.rknn`（FP16、mean=0/std=255，由 `vision/scripts/convert_rknn.py` 用 rknn-toolkit2 2.3.2 从 `.onnx` 转换，不入库；WSL 里转换环境在 `/home/baimixiaofan/rknn_site`，脚本 `/home/baimixiaofan/rknn_convert/convert.py`）。实测同一帧 RKNN 与 ONNX 圆心完全一致、置信度差 <0.02；实时 640×360 时 `ms_yolo` 约 44 ms/帧（15 fps），CPU 约 1 核；ONNX 4 线程对照约 116 ms/帧、3.3 核。`detector` 命令行不传 `--yolo-model` 时默认仍是 `.onnx`，`run.py` 会按 config 传 `.rknn`；`test/run_ring_test.sh` 未显式指定模型时自动优先 `.rknn`。
- 注意：2027-01-02 调试时 ONNX 4 线程满负荷（流式或纯单图循环）曾让板子多次无日志突然重启（温度仅 37°C、watchdog 未启用，疑似供电带载不足）；切 RKNN NPU 后 CPU 负载明显下降，10 秒实时流 + 30 秒 X11 GUI 稳定。异常重启会把刚写入的文件截成 0 字节（曾出现 `vision/src/ring_yolo.cpp`、`test/build/test_ring_detect` 变 0 字节，用板上 `git checkout -- .` 恢复），若再发生先检查 5V/4A 独立供电。
- C++ 产物：`vision/build/detector`、`qr/build/scanner`、`locator/build/locator`，由 `bash vision/build.sh`、`bash qr/build.sh`、`bash locator/build_locator.sh` 生成。
- 默认串口配置 `/dev/ttyUSB0`，默认标定 `locator/out/locator_calib.yaml`；`cat` 已加入 `dialout`、`video` 组（重新 SSH 登录后生效）。
- 相机：2027-01-02 已接 `Integrated_Webcam_HD`（`/dev/video0` 采集，`/dev/video1` 是同一相机的 metadata 节点），`/dev/ttyUSB0` 为 CH340 串口。配置默认 vision 0 / qr 1，但第二路扫码相机尚未接入，`qr.source: "1"` 目前不可用；用 `v4l2-ctl --list-devices` 查看实际枚举。
- 已完成离线验证：`locator --self-test`、`locator/test_locator.py`、`test/qr/test_scan.py`（189 项）、`test/qr/test_client.py`（26 项）、Python 全模块导入/编译；RKNN 单图与 ONNX 对照、10 秒实时流、30 秒 X11 GUI 三环测试均通过。
- 板上是干净的 git 工作区；修改前先 `cd /home/cat/robocup2027_noros && git status`，不要覆盖用户本地改动。
- 本机访问 GitHub：`~/.gitconfig` 里 `http.proxy=http://127.0.0.1:7890` 未运行时需直连。VPN 开启时用 `git -c http.sslBackend=schannel -c http.proxy= -c https.proxy= <cmd>` 即可；直连不通时可加 `-c http.curloptResolve=github.com:443:140.82.114.3`。Windows 检出的脚本是 CRLF，同步到板子后用板上 `git reset --hard` 恢复 LF（或用 `git archive`）。

常用测试脚本（在 `/home/cat/robocup2027_noros` 下运行）：

```sh
# 三环取回装车，再从车上取回放到三环（完整往返）
.venv/bin/python test/test_ring_retrieve_place.py
# 可选参数：--colors 红,黄,蓝 --rings 1,2,3 --place-rings 3,2,1
# --zone rough|staging --start-zone 1|2 --calib ... --auto-calib --source auto

# 单次/三环定点抓取，默认 dry-run；加 --execute 才实际动作
.venv/bin/python test/test_ring_grab.py --execute --rings 1,2,3

# 料盘→环位放置 / 三环坐标核对 / 暂存区码垛（默认 dry-run）
.venv/bin/python test/test_place_rings.py
.venv/bin/python test/test_ring_coords.py
.venv/bin/python test/test_stack.py

# 其他：look 位、底盘移动、X 限位标定、三环重定位
.venv/bin/python test/test_look_pose.py
.venv/bin/python test/test_chassis_move.py
.venv/bin/python test/test_x_limit_calibrate.py
.venv/bin/python test/test_relocalize.py
```

注意：

- `test_ring_retrieve_place.py` 的当前工作区可能把第 4 步“放回环位”注释掉了；需要完整往返时可用 `git show HEAD:test/test_ring_retrieve_place.py` 取 HEAD 版本到临时副本运行，跑完删除临时文件，不要改用户脚本。
- 脚本里的 `align_zone` 会先动底盘对位。若 `chassis.move` 报 `motor_timeout`，先逐个用 MCU `motor` 命令测 1～4 号轮驱（`mech=1..4`，`x=1` 脉冲即可）；曾出现 1 号轮驱无响应导致对位卡住。若车已人工停在目标前，可临时用 `action.slots_from_rings(loc, zone, start_zone)` 跳过底盘对位，直接用当前三环坐标完成取放。
- 运行日志可 `tee` 到 `/tmp/xxx.log`；三环检测/定位相关日志较长，先看 `首次解算`、`取回完成`、`放置完成`、`PASS/FAIL`。
- 测试结束后脚本通常会发全局 `stop` 回 look 位/张爪；确认机械臂和料盘状态再离开。

## 当前实车参数（2026-12-31）

- 料盘放料交接点 `trayPoint` 写入 `Core/Inc/arm_config.h`：原手动示教 `X=60.816 mm`、`Y=138.280 mm`、物料底面高 `108.783 mm`（夹持中心 `138.783 mm`），达妙反馈 `241.36°`、零角 +1.5° 后 `242.86°`；2027-01-02 放置位整体 +2° 后改为 `X=55.953 mm`、`Y=140.318 mm`（半径和高度不变），达妙目标反馈约 `244.86°`（曾再 +1° 到 245.86°，实测偏 1° 后回退）。
- 达妙零角 `ARM_YAW_ZERO_DEG=180.6°`（原标定 `179.1°`，2026-12-31 按实车放料整体 +1.5°）。
- 料盘槽位角度使用预设：第一槽 `270°`、第二槽 `154°`、第三槽 `37°`。
- X 轴 Flash 限位标定：`min_mm=120.5`、`max_mm=280.0`、`mm_per_rev=-124.4625`。
- 夹爪：张开 `1155 µs`、半开 `1644 µs`、夹紧 `15°`（`2051 µs`）；`0°`/`2133 µs` 会顶住止挡。
- 常用外部测试点：`(0.19, 0.01, 0.115) m`；look 位：`(0, 0, 0.25) m`。
