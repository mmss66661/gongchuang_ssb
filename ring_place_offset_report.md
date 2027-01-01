# 三环放置固定偏置问题记录

- 记录时间：2027-01-01
- 目的：把物料放到三个地面环位后，肉眼观察物料中心相对环心像有一个固定方向的偏置；本文汇总当前 look 位照片、视觉坐标、实际 `place` 目标坐标、固件解算参数和已知标定历史，交给上位 AI 分析偏置来源。
- 固件仓库：`E:\gongchuang_ssb-main`，分支 `main`，当前提交 `dd26147`（新增 `deck` 命令后未改固件）
- 上位机仓库：Jetson `/home/baimi/robocup2027_noros`，分支 `main`，最近提交 `c4eaf17`（`test_place_rings.py`）
- 机械臂当前状态：已发送 `operator.move (0, 0, 0.25)` 回到固定 look 位并保持在那里；拍照后未再发送全局 stop（`holding=true`）

## 1. 现场照片

### 1.1 look 位原图（1280x720）

![look位三环与放置后的物料](ring_place_offset_look.jpg)

### 1.2 标出视觉环心的图

洋红十字为视觉 `rings_px` 检测出的环心（640x360 坐标放大 2 倍），紫色文字是放置前解算出的 1/2/3 号环机器人系坐标 `(x, y)`（单位 m）。

![标注环心](ring_place_offset_look_annotated.jpg)

### 1.3 三个环位局部放大

1 号环（黄色块）：

![1号环](ring_place_offset_crop_1.jpg)

2 号环（红色块）：

![2号环](ring_place_offset_crop_2.jpg)

3 号环（蓝色块）：

![3号环](ring_place_offset_crop_3.jpg)

## 2. 当前机械臂与下位机状态（拍照时）

### `ping`

```json
{
  "count": 0,
  "head": 0,
  "last_id": 39,
  "last_slot": 2,
  "arm_calibrated": true,
  "look_confirmed": true,
  "holding": true,
  "plane": {"x": 24531, "z": 34027, "yaw_mdeg": 89974},
  "plane_error": "",
  "reconcile": false,
  "dm_online": true,
  "dm_state": 1,
  "dm_bus_fault": false
}
```

### `calx status`

```json
{
  "has_saved": true,
  "aligned": true,
  "auto_home": "done",
  "inner_ready": true,
  "outer_ready": false,
  "min_mm": 120.5,
  "max_mm": 280.0,
  "mm_per_rev": -124.4625,
  "zero_mm": 188.0325
}
```

### `calx pose`（固定 look 位）

```json
{
  "r": 127.369,
  "h": 110.804,
  "bz": 80.804,
  "fb": 89.974,
  "bd": -90.626,
  "x": 9.163,
  "y": -127.039,
  "xc": 32173,
  "zc": 66213,
  "xp": 24533,
  "zp": 34031,
  "xf": 3,
  "zf": 3
}
```

说明：

- `r/h/bz/fb/bd/x/y` 是固件按 `calx pose` 公式回算的半径、Z 高度、底面高、达妙反馈角、机体角和云台系坐标，单位 mm / 度。
- 固定 look 位固件逻辑目标：`ARM_LOOK_X_POS = 110162`（`65536 + 44626`），`ARM_LOOK_Z_POS = 99435`（`65536 + 33899`），达妙反馈目标 `90°`。
- 注意 X 轴 `zero_mm` 是每次上电内端回零后按当前内端计数值重新计算的；本次是 `188.0325`，不是早期日志里的 `120.2633` / `120.2367`。

## 3. 本次放置执行过程

使用脚本：`/home/baimi/robocup2027_noros/test/test_place_rings.py`

流程：

1. `ctx.locate_rings()`：`look()` 回固定拍照位 → 视觉检测三环 → `LocatorClient.solve_rings(z=0)` 得到机器人系环心坐标；
2. `action.slots_from_rings(loc, "staging", 1)` 映射 1/2/3 号环；
3. 人工装料，用 `deck` 命令登记料盘队首槽位和数量；
4. 按离料盘交接点回转角由远到近放置（3→2→1 号环），每块前 `deck head=slot count=1`，再调用 `ctx.act.place(x, y)`，即 52 号 `place` 动作；
5. 固件 `place` 时序：到料盘取料点 → 58/夹紧 → 抬升 → 转到目标环位 → 下降到物料底面高度 → 张开夹爪 → 收臂；取料前会闭合夹爪，放置时 `z` 为物料底面高度 `0.0`；
6. 上位机 `_operator()` 对 51~54 自动把 `z` 加 `GRIP_Z_CORRECTION_M = 0.00574 m`，固件内部再加 `ARM_GRIP_OFFSET_MM = 30 mm`，所以 `place` 目标 TCP 高度约为 `35.74 mm`。

### 本次实际下发的目标坐标

放置前空三环（无物料遮挡）的解算坐标：

| 环位 | 下发目标 x (m) | 下发目标 y (m) | r (mm) | θ (deg) | 料盘槽位 | 结果 |
|---|---:|---:|---:|---:|---:|---|
| 3号环 | -0.1544 | -0.1694 | 229.2 | -132.36 | 槽1 | `placed`, count 1→0 |
| 2号环 | -0.0039 | -0.1608 | 160.9 | -91.39 | 槽0 | `placed`, count 1→0 |
| 1号环 | 0.1415 | -0.1533 | 208.7 | -47.29 | 槽2 | `placed`, count 1→0 |

> 注：上一次同流程放置时解算值相近：3号环 `(-0.1554,-0.1694)`、2号环 `(-0.0039,-0.1608)`、1号环 `(0.1415,-0.1533)`。
> 本次第一段执行到 2 号环后因串口偶发坏帧导致 `ping` 超时中断，1 号环是随后补跑 `--rings 1 --deck-head 2` 完成的；最终三块都在环位上，`count=0`。

### 放置后（拍照时）当前帧重新解算的三环

当前画面里已经有物料，蓝色块遮挡了 3 号环，重新检测得到：

```text
rings_px (640x360): ((115, 185), (336, 171), (552, 165))
rings_robot (m):
  R1: ( 0.14234, -0.15332, 0)
  R2: (-0.00389, -0.16083, 0)
  R3: (-0.16006, -0.16820, 0)
```

注意 R3 与放置前的 `(-0.1544, -0.1694)` 差约 5.7 mm（x 方向），这个差异来自物料遮挡导致环心检测偏移，不代表放置目标变化。

### 视觉检测器对“物块”的输出

用 `VisionClient.materials_frame()` 检测当前 look 画面：

```text
red:       px=(336, 171), area=26162.8, score=0.969
yellow:    px=(115, 185), area=17622.0, score=0.974
lightblue: px=(554, 164), area=17121.5, score=0.881
```

检测器输出的物块像素中心（336/171 等）几乎等于环心像素，因此 **不能直接用这个字段判断物块实际偏置**；需要看照片或单独提取物块几何中心。

对原始 1280x720 图片按颜色阈值提取可见色块轮廓，再缩到 640x360 的统计（仅作参考，包含物块顶面/侧面的透视影响）：

| 环位 | 环心 px (640x360) | 颜色轮廓质心 px (640x360) | Δpx (质心-环心) |
|---|---:|---:|---:|
| 1号环 黄 | (115, 185) | (104.9, 198.9) | (-10.1, +13.9) |
| 2号环 红 | (336, 171) | (345.3, 181.8) | (+9.3, +10.8) |
| 3号环 蓝 | (552, 165) | (572.7, 174.8) | (+20.7, +9.8) |

按 `M` 映射粗略换算（u 增大 ≈ 机器人 -X，v 增大 ≈ 机器人 +Y，z=0 平面 1 px ≈ 0.608 mm）：

- 1号环：Δ ≈ (+6.1 mm, +8.5 mm)
- 2号环：Δ ≈ (-5.7 mm, +6.6 mm)
- 3号环：Δ ≈ (-12.6 mm, +6.0 mm)

但如上所述，这个质心不是物块底面中心，不能直接当作最终物理偏置；它主要受 60 mm 高度顶面透视和圆柱侧面投影影响。

## 4. 视觉/定位标定参数

### `locator/out/locator_calib.yaml`（最近修改仍是 2026-12-26）

```text
Zc_m         = 0.2865
Zc_implied_m = 0.2865
ring_spacing_m = 0.14998
yaw_rad      = 3.1413948866
M = [[-0.9999999804,  0.0001977670],
     [ 0.0001977670,  0.9999999804]]
C2 (cam_center_robot_m x,y) = (0.01211, -0.14161) m
camera_z = 0.2865 m
intrinsics (640x360):
  fx=470.87575, fy=471.31133, cx=309.80671, cy=202.50511
  dist=[-0.4968839, 0.3503861, -6.081e-5, 4.391e-5, -0.1669798]
ring_robot_m (标定文件记录):
  R1=( 0.1587, -0.1788)
  R2=( 0.0103, -0.1815)
  R3=(-0.1412, -0.1848)
```

像素反投影公式（`locator/locator.cpp`）：

```text
Zc = Zc_calib - z
[x_n, y_n] = undistort(K, dist, [u, v])
q = [x_n * Zc, y_n * Zc]
P_xy = C2 + M * q
```

三环固定 z=0 时二维近似：`P_xy = C2 + (Zc_calib/Zc_calib) * M * [x_n Zc_calib, y_n Zc_calib]`，即像素线性映射。

## 5. 固件机械臂解算公式与当前参数

来自 `Core/Inc/arm_config.h`、`Core/Inc/mechanism_geometry.h`、`Core/Src/kinematics.c`、`Core/Src/robot_devices.c`：

```text
side = GEO_TIP_SIDE_MM = 10.55 mm
grip = ARM_GRIP_OFFSET_MM = 30 mm

r = hypot(x, y)
s = sqrt(r² - side²)
θ_body = atan2(y, x) - atan2(side, s)
h = z + grip

达妙目标反馈角 = ARM_YAW_ZERO_DEG + θ_body * ARM_YAW_RATIO
ARM_YAW_ZERO_DEG = 180.6°   (2026-12-31 从 179.1° 改为 180.6°，+1.5°)
ARM_YAW_RATIO = 1.0
```

X/Z 轴：

```text
mm_motor = zeroMm + counts × mmPerRev / 65536
X: s = sqrt(r² - side²) → 0x36 counts
Z: h 直接映射
pulses = round(counts × 3200 / 65536)
```

当前 X 标定（`calx status`）：

```text
min_mm = 120.5, max_mm = 280.0
mm_per_rev = -124.4625
zero_mm = 188.0325
```

Z 轴几何默认：

```text
GEO_Z_MM_PER_REV = 80.0 mm/rev
ARM_CLEAR_Z_MM = 156.0 mm
ARM_Z_MAX_POS = 137819 ≈ 157.5 mm
```

料盘交接点 `trayPoint`：

```text
(60.816, 138.280, 108.783) mm
```

look 位：

```text
ARM_LOOK_X_POS = 110162
ARM_LOOK_Z_POS = 99435
ARM_LOOK_YAW_DEG = 90.0° (达妙原始反馈角，直接使用，不经过 ARM_YAW_ZERO_DEG)
```

## 6. 已知可能相关的历史/线索

1. **旧相机→夹持中心固定偏置曾被标定，但后来删除了**
   - `test/test_ring_grab.py` 顶部注释写着：“不再应用旧的相机→夹持中心固定偏置；X 轴重新标定后直接使用 locator 给出的云台系环心坐标”；
   - `locator/out/camera_tcp_offset.yaml` 已删除；
   - 2026-12-26 的历史报告 `test/doc/camera_tcp_offset.report.md` 记录：
     ```text
     d_C = (+1.11, -36.92, +177.73) mm   (相机坐标系)
     样本：6 有效 / 7，8 轴留出补偿后误差 2.7~2.9 mm
     ```
     其中 `+177.7 mm` 主要是相机光心到夹持 TCP 的竖直高度差，水平分量 `-36.9 mm` 在相机 Y 方向（约对应机器人 Y 方向），但这是旧 X 轴标定/旧几何条件下的结果，不能直接当作当前偏置使用，只作为线索。
   - 现在三环放置直接使用 `ctx.act.place(x,y)`，没有任何相机→TCP 的平面固定偏置补偿。

2. **达妙零角 2026-12-31 改过 +1.5°**
   - 提交 `aa59563`：`ARM_YAW_ZERO_DEG` 从 `179.1°` 改为 `180.6°`；
   - 这会使所有非 look 目标的 IK 目标反馈角整体变化 1.5°；在 r≈200 mm 处约 5.2 mm 切向偏差，三环方向不同（不是机器人系里的同一个固定向量），但可能叠加在其他误差上。

3. **照片里的顶面偏移包含高度视差**
   - 物料高 60 mm，相机在 look 位高度 `Zc ≈ 286.5 mm`（相对 z=0 平面）；
   - 顶面在 z=60 mm 处，若物块底面中心正好在环心，顶面在 z=0 平面反投影的视在位置会被放大 `Zc/(Zc-60) = 286.5/226.5 ≈ 1.265` 倍：
     ```text
     P_top_apparent(z=0) ≈ C2 + 1.265 × (P_ring(0) - C2)
     ```
   - 相对环心的视在偏移（机器人系）约为：
     - 1号环 `P=(0.1415,-0.1533)`：约 `(+34, -3) mm`（顶面往车头 +X，图像向左）
     - 2号环 `P=(-0.0039,-0.1608)`：约 `(-4, -5) mm`
     - 3号环 `P=(-0.1601,-0.1689)`：约 `(-44, -7) mm`
   - 因此单看物块顶面相对环心的偏移，会明显看到“外侧环向外偏、方向随环位不同”的现象；这是否能完全解释现场看到的偏置，需要结合底面中心测量判断。

4. **另一个现象：`ARM_GRIP_OFFSET_MM` 与上位机 Z 修正**
   - 上位机 `GRIP_HEIGHT_M = 0.03574 m`、`FIRMWARE_GRIP_OFFSET_M = 0.030 m`，`place` 发送前补 `+0.00574 m`；
   - 固件内部 `Solve` 对 51~54 使用 `grip=30 mm`，所以 `place` 时 `h = 0.00574×1000 + 30 = 35.74 mm`；
   - 这只是 Z 方向，若固定偏置是 XY 平面，需要查相机外参/夹爪侧偏/达妙零角，而不是这个高度修正。

## 7. 希望上位 AI 帮忙判断的问题

1. 照片里三个物块相对环心的偏移，是否主要是 **60 mm 高度造成的顶面投影视差**，还是确实存在 **机械臂 TCP 在机器人系 XY 平面上的固定偏置**？
2. 如果是固定偏置，可能的来源按优先级判断：
   - 相机外参 `C2/M` 与真实云台系原点是否有一致平移偏差；
   - 固件 `GEO_TIP_SIDE_MM=10.55 mm` 侧偏方向/符号；
   - `ARM_YAW_ZERO_DEG=180.6°` 与实际机械零位是否存在残余角度差（表现为随半径变化的切向误差，不是固定向量）；
   - X 轴 Flash 标定 `zero_mm=188.0325 / mm_per_rev=-124.4625 / min=120.5` 是否与实际硬限位/回转半径一致；
   - 旧 `camera_tcp_offset` 偏置是否仍有部分没有消除。
3. 建议下一步如何定量测量：例如用闭合夹爪尖端/指针在 `z=0.03574 m` 高度依次停在三环坐标，拍照测量实际落点与印刷环心；或者直接在固件里记录 `place` 目标 `(r,θ,h)` 与 `calx pose` 实测 `(r,h,fb)` 做闭环对照。

## 8. 复现命令

```bash
# 三环视觉坐标（会先回固定 look 位）
cd /home/baimi/robocup2027_noros
.venv/bin/python test/test_ring_coords.py --look --repeat 2

# 从料盘取 3 块放到 1/2/3 号环（place 52）
.venv/bin/python test/test_place_rings.py --execute --rings 1,2,3

# 读取下位机标定和当前姿态
python3 /tmp/robocmd.py ping
python3 /tmp/robocmd.py calx status
python3 /tmp/robocmd.py calx pose

# 手动回 look 位并抓图
python3 /tmp/robocmd.py move 0 0 0.25 40
ffmpeg -hide_banner -loglevel error -f v4l2 -video_size 1280x720 \
  -i /dev/video0 -frames:v 1 -y /tmp/look_after_place.jpg
```

## 9. 附件文件

- `ring_place_offset_look.jpg` — look 位原图 1280x720
- `ring_place_offset_look_annotated.jpg` — 叠加视觉环心与坐标的标注图
- `ring_place_offset_crop_1.jpg` / `ring_place_offset_crop_2.jpg` / `ring_place_offset_crop_3.jpg` — 三个环位局部放大
