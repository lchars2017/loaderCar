# loaderCar 铲斗小车固件

Arduino Mega 2560 上的自主铲斗小车固件：沿指定轨迹行驶，用四关节工作臂在装料区把货物铲进铲斗，再运到卸货点倒入料斗。面向 2026 Warman 设计竞赛任务（[规则原文](docs/2026-Warman.pdf)），全程自主运行，不接受遥控。

工程按 `hal → control → app` 分层，上层只依赖 [src/hal/hal.h](src/hal/hal.h) 中的抽象接口。因此同一套控制代码可以在 PC 上用模拟 HAL 直接编译和测试，不需要接硬件。

## 硬件

| 部分 | 型号 |
|---|---|
| 主控 | Arduino Mega 2560（ATmega2560，16 MHz，256 KB Flash / 8 KB SRAM） |
| 行走 | JGB37-520 编码器电机 ×4，左侧两路、右侧两路分别并联，L298N 双 H 桥驱动 |
| 工作臂 | DS3218MG 舵机 ×4：大臂、小臂、铲斗翻转、铲斗旋转 |
| 测距 | HC-SR04 ×2，左前 / 右前各一个，两路交替触发 |
| 姿态 | MPU6050（I2C）：陀螺仪做航向，加速度计只取重力方向 |
| 供电 | 7.4 V 锂电池；LM2596S 降到 6 V 单独给舵机供电 |

接线细节见 [docs/hardware.md](docs/hardware.md)；代码中的引脚常量从 [src/config/config_table.h:130](src/config/config_table.h#L130) 开始。注意 D26～D37 和 A0～A7 没有中断功能，编码器和超声波 Echo 不能接在这些脚上。

## 快速开始

### 1. 准备环境

需要 Python 3 和 PlatformIO：

```bash
pip install platformio
```

首次编译时 PlatformIO 会自动安装 `atmelavr` 平台、avr-gcc 工具链和 Arduino 框架。舵机库随仓库提供（`libs/Servo`，1.3.0），不需要联网下载。

### 2. 编译、下载、看串口

```bash
python -m platformio run                        # 编译固件
python -m platformio run -t upload              # 编译并下载到板子
python -m platformio device monitor -b 115200   # 打开串口监视器
python -m platformio run -t clean               # 清理构建产物
```

上电后小车先自检，状态灯（D13）各行状态下的含义：

| 灯 | 含义 |
|---|---|
| 慢闪 | 待命，可以启动 |
| 快闪 | 任务执行中 |
| 急促闪烁 | 故障，用 `reset` 复位 |
| 常亮 | 任务结束（规则要求的视觉信号） |

在串口里输入 `start` 开始任务，`halt` 急停，`state` 查看当前状态。

### 3. PC 端单元测试

不需要硬件，也不需要 PlatformIO：

```bash
python script/host_test.py                    # 编译并运行全部用例
python script/host_test.py --filter mobility  # 只跑名字含 mobility 的套件
python script/host_test.py --no-run           # 只编译不运行
python script/host_test.py --sanitize         # 打开未定义行为检查
```

测试用 `test/mock/` 中的模拟 HAL 代替硬件；`src/main.cpp`、`src/hal/dev/dev_drivers.cpp`、`src/hal/mcu/mcu_services.cpp` 这三个文件在 PC 端不参与编译。PC 上没有 g++ 时脚本会改用 pip 安装的 `ziglang`。

## 串口命令

每条一行，不区分大小写：

| 命令 | 作用 |
|---|---|
| `start` / `stop` / `halt` / `reset` | 启动任务 / 减速停车 / 急停 / 复位故障 |
| `state` | 查询当前状态和错误码 |
| `motor <左> <右>` | 手动设置电机输出（千分比），500 ms 无新指令自动停车 |
| `move straight <距离mm> <速度mm/s>` | 直线行驶，距离为负表示后退 |
| `move turn <角度0.1°> <角速度°/s>` | 原地转向 |
| `joint <编号> <角度0.1°>` | 调节单个关节 |
| `pose <编号>` | 转到预设姿态 |
| `seq scoop` / `seq dump` | 单独执行铲取 / 卸货序列 |
| `params` | 逐行列出全部配置项 |
| `get <配置项>` / `set <配置项> <值>` / `save` | 读取 / 修改 / 保存配置到 EEPROM |
| `cal ...` | 标定：超声安装几何、IMU 零位、工作臂端点/姿态/下斗；见 [docs/calibration.md](docs/calibration.md) |
| `log on` / `log bin` / `log off` | 文字遥测 / 二进制遥测 / 关闭 |
| `tasks` | 查看各周期任务的执行时间 |
| `help` | 帮助 |

## 代码结构

```text
src/
├─ main.cpp              唯一装配具体硬件的地方
├─ hal/                  硬件抽象层（唯一允许包含 Arduino.h 的层）
│  ├─ hal.h              上层可用的全部抽象接口
│  ├─ dev/               L298N、舵机、HC-SR04、编码器、串口驱动
│  └─ mcu/               millis/micros、GPIO、看门狗、EEPROM、Flash
├─ control/              与硬件无关的算法
│  ├─ mobility/          底盘差速运动学、移动指令、里程计
│  ├─ detection/         超声波测距、滤波、两路配对
│  ├─ perception/        地标检测、位姿推算、距离对位
│  └─ bucket/            四关节工作臂插补与限位
├─ app/                  调度、指令仲裁、任务状态机、串口调试
├─ osa/                  裸机周期任务调度器、事件队列、临界区
└─ config/               参数表、引脚、轨迹段和动作序列表
test/
├─ mock/                 模拟 HAL
├─ support/              测试用整车装配与模拟场地（RobotRig）
├─ unit/                 单元测试
└─ framework/            测试框架
config/robot_params.h    人工配置的机构、车身和场地尺寸
docs/                    硬件、软件设计和上手指南
libs/Servo/              第三方 Servo 库 1.3.0
```

## 参数改在哪里

| 想改的东西 | 去哪 |
|---|---|
| 机构尺寸、车身尺寸、传感器安装位置、场地尺寸 | [config/robot_params.h](config/robot_params.h)，编译期常量，改完要重新编译 |
| 速度、加减速、滤波、超时、对位阈值等控制参数 | [src/config/config_table.h](src/config/config_table.h) 的 `CONFIG_TABLE` 清单，可在运行时用串口 `set` / `save` 调整 |
| 单机安装偏差、关节脉宽端点、预设姿态、下斗距离 | 独立标定块，用串口 `cal` 命令采集/写入；见 [docs/calibration.md](docs/calibration.md) |
| 引脚、舵机脉宽、看门狗开关 | 同上文件后半部分的硬件 IO 常量，改完要重新编译 |
| 轨迹段和铲取 / 卸货动作序列 | [src/config/mission_table.cpp](src/config/mission_table.cpp) |
| 任务状态流程 | [src/app/mission/mission_sm.cpp](src/app/mission/mission_sm.cpp) |

新增一个可调参数只需在 `CONFIG_TABLE` 中加一行 `X(名称, 默认值, 最小值, 最大值)`，枚举、默认值表和参数名表会自动生成；参数数量或顺序变化后要把 `CONFIG_VERSION` 加 1。

## 上板前注意

1. **默认参数多为标定占位值**：轮距、电机死区 / 增益、舵机限位、预设姿态、目标距离等参数在表里都标了「标定」或「待硬件确认」，只是让程序能跑起来。实车量过之后用串口 `set` 确认、`save` 写进 EEPROM。
2. **看门狗默认开启**（`WATCHDOG_ENABLE = 1`，2 s）。旧版 Mega 2560 的引导程序复位后不关看门狗会导致反复重启，确认板子支持看门狗复位后再上电。
3. 上板前先跑一遍 `python script/host_test.py`，固件和单元测试都必须没有警告。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/quickstart.md](docs/quickstart.md) | 启动链、调度器、模块细节、串口命令、上板检查 |
| [docs/calibration.md](docs/calibration.md) | 超声安装几何、IMU 零位、工作臂端点/姿态/下斗的标定流程 |
| [docs/hardware.md](docs/hardware.md) | 硬件型号、供电结构、接线方式 |
| [docs/software.md](docs/software.md) | 需求、详细设计、设计决策和待确认事项 |
| [CLAUDE.md](CLAUDE.md) | 代码分层、注释规范、测试约定和开发命令 |