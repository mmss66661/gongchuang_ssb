# 工创小车 · STM32 下位机

鹿小班 STM32F103ZET6 和 STM32F407ZGT6 共用一套控制代码。工程包含四轮麦克纳姆底盘、X/Z 机械臂、达妙回转轴、夹爪和三槽料盘的控制与标定，以及可离线运行的三维仿真。

## 从这里开始

- [场地与车载相机 YOLO 仿真](boards/场地视觉仿真.md)
- [上位机联调、当前相机姿态和 55 号动作](boards/视觉上位机联调.md)
- [整车解算与测量记录](boards/整车解算.md)
- [X、Z 单圈编码器读数](boards/XZ位置恢复.md)
- [夹爪和料盘调试](boards/双舵机调试.md)
- [车尾与麦轮建模](boards/rear/车尾建模.md)

**联调固件上电进入待机首页。** 按 K8 才进入手动标定。Flash 已有 X 轴限位标定时，上电会自动先把 Z 升到固定 look 高度，再低速执行一次 X 内端回零（按住 K8 可跳过）；其余情况下不自动运动。上位机心跳仅更新在线状态，动作按自身时限执行。5 号电机负责 X 伸缩，6 号负责 Z 升降，点动目标在实测机械端点以内各留 512 个计数。详见 [X、Z 轴读数与限位](boards/XZ位置恢复.md)。

## 构建固件

使用 CMake 3.22 或更新版本、Ninja 和 Arm GNU Toolchain。将工具加入 PATH，在仓库根目录为目标板运行相应命令。

| 主控 | 配置 | 编译 | 生成文件 |
|---|---|---|---|
| STM32F407ZGT6 | `cmake --preset Release` | `cmake --build --preset Release` | `HEX/F407ZGT6.hex` |
| STM32F103ZET6 | `cmake --preset F103ZET6-Release` | `cmake --build --preset F103ZET6-Release` | `HEX/F103ZET6.hex` |

Release 构建在本地生成固定文件名的 HEX，编译不会自动烧录。两块板的 CubeMX 配置分别在 [F407 工程](gongchuang.ioc) 和 [F103 工程](boards/F103ZET6/gongchuang_F103ZET6.ioc)。

## 离线仿真和测试

下载或克隆完整仓库，用支持 WebGL 的浏览器打开 `boards/整车运动仿真.html` 或 `boards/整车解算台.html`。保留相邻的 `sim` 目录。仿真使用已包含的轻量网格，无需安装 Fusion 或连接实车。双击 `boards/start_vision.cmd` 可启动带 YOLO 识别的版本，首次使用需按上方文档准备本机模型与运行环境。

可用 Node.js 和主机 C 编译器运行测试。

```sh
node tests/simulation_test.cjs
gcc -std=c99 -ICore/Inc Core/Src/kinematics.c tests/kinematics_test.c -lm -o kin_test
./kin_test
```

独立 STEP 文件未纳入版本管理。要使用仿真页的 STEP 下载按钮，需在本地生成对应文件。重建麦轮时需自行提供原始 `REV-45-1655.step`，放入 `boards/rear/`。车尾和轮毂的未测尺寸仅供装配预览。
