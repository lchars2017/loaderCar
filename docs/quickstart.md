# loaderCar 快速入门

> 读者：第一次接触本固件的开发者。
> 读完本文应能：说清程序从复位到 `loop()` 的启动链，找到各功能的代码位置，完成编译、下载、串口调试和 PC 测试。
> 配套文档：[hardware.md](hardware.md)（硬件）、[software.md](software.md)（需求、详细设计、待确认事项）。

## 1. 一页总览

**平台**：Arduino Mega 2560（ATmega2560，16 MHz，256 KB Flash，8 KB SRAM），PlatformIO + Arduino 框架，avr-gcc 7.3.0。

**代码约定**：

- 分层：`hal` → `control` → `app`，上层只依赖 `hal/hal.h` 中的抽象接口；
- 全静态分配：不使用 `new`、`malloc`、`String`、异常和 RTTI；
- 周期任务必须非阻塞，中断服务程序只记录时间或置标志；
- 单位：距离 mm，速度 mm/s，角度 0.1°，角速度 mrad/s，时间 ms / µs，电机输出千分比（-1000～1000）。

**最短上手**：

```bash
python -m platformio run                        # 编译固件
python -m platformio run -t upload              # 编译并下载
python -m platformio device monitor -b 115200   # 打开串口
python script/host_test.py                      # PC 端编译并运行单元测试
```

**应用入口**：[src/main.cpp](../src/main.cpp)。`setup()` 装配整车，`loop()` 调用 `osa::taskRunOnce()`。

## 2. 代码地图

```text
loaderCar/
├─ src/
│  ├─ main.cpp                 唯一装配具体硬件的地方
│  ├─ hal/
│  │  ├─ hal.h                 上层可用的全部硬件抽象接口
│  │  ├─ dev/                  TB6612、舵机、HC-SR04、编码器、串口驱动
│  │  └─ mcu/                  millis/micros、GPIO、看门狗、EEPROM、Flash
│  ├─ control/
│  │  ├─ mobility/             底盘、移动指令、里程计
│  │  ├─ detection/            超声波测距与滤波
│  │  ├─ perception/           地标检测、位姿推算、距离对位
│  │  └─ bucket/               四关节工作臂
│  ├─ app/
│  │  ├─ robot_system.*        整车装配、周期任务登记
│  │  ├─ robot_api.*           统一指令入口、仲裁、互锁、故障
│  │  ├─ mission/              任务状态机、轨迹段、动作序列
│  │  └─ console/              串口调试指令源
│  ├─ osa/                     裸机调度器、事件队列、临界区
│  └─ config/                  参数表、轨迹/动作表、引脚
├─ test/
│  ├─ mock/                    模拟 HAL
│  ├─ support/                 测试用整车装配
│  └─ unit/                    单元测试
├─ libs/Servo/                 本地 Servo 1.3.0
├─ script/host_test.py         PC 端编译运行测试
└─ platformio.ini
```

### 按需求找代码

| 想做的事 | 先看 |
|---|---|
| 改引脚、电机方向、舵机脉宽 | [src/config/config_table.h](../src/config/config_table.h) |
| 改速度、加速度、轮距、对位参数 | 同上，`CONFIG_TABLE` 清单 |
| 改轨迹段、铲取/卸货步骤 | [src/config/mission_table.cpp](../src/config/mission_table.cpp) |
| 改任务状态流程 | [src/app/mission/mission_sm.cpp](../src/app/mission/mission_sm.cpp) |
| 改指令仲裁、互锁、故障处理 | [src/app/robot_api.cpp](../src/app/robot_api.cpp) |
| 改底盘运动学、速度规划 | [src/control/mobility/](../src/control/mobility/) |
| 改超声波滤波、地标检测 | [src/control/detection/](../src/control/detection/)、[src/control/perception/](../src/control/perception/) |
| 改工作臂插补、限位 | [src/control/bucket/bucket_controller.cpp](../src/control/bucket/bucket_controller.cpp) |
| 换电机、传感器、串口驱动 | [src/hal/dev/](../src/hal/dev/) |
| 改调度周期、任务预算 | [src/app/robot_system.cpp](../src/app/robot_system.cpp) |
| 加串口命令 | [src/app/console/serial_console.cpp](../src/app/console/serial_console.cpp) |

## 3. 启动链：从复位到 loop

### 3.1 真正的 `main()` 在 Arduino 框架里

工程里没有 `int main()`。C 入口来自 Arduino 框架的 `cores/arduino/main.cpp`：

```cpp
int main(void) {
  init();          // 开中断，配置 Timer0 给 millis()/micros()，ADC 等
  initVariant();
  setup();         // 由 src/main.cpp 提供
  for (;;) {
    loop();        // 由 src/main.cpp 提供
    if (serialEventRun) serialEventRun();
  }
}
```

上电到 `main()` 之前的过程：

```text
地址 0x0000  复位向量
  → __init / .init2   清 r1，设置栈指针
  → .init4            __do_copy_data  把 .data 初值从 Flash 复制到 RAM
                      __do_clear_bss  清零 .bss
  → .init6            __do_global_ctors 调用 .ctors 中的全局构造函数
  → .init9            call main
main():
  init() → initVariant() → setup() → for (;;) loop()
```

这段由链接脚本和 avr-libc 的启动代码共同完成，详见第 6 节。

### 3.2 `setup()`：装配整车

[src/main.cpp](../src/main.cpp) 做四件事：

1. **全局设备对象**：`Tb6612Motor` × 4（每路一个电机）、`MotorPair` × 2（左右各一组）、`ServoPwm` × 4、`HcSr04Range` × 2（左前、右前）、`Mpu6050`、`WheelEncoder` × 2、`HardwareSerialPort`。它们在 `main()` 之前完成构造（或被编译器折叠成 `.data` 的静态初值），构造函数只保存引脚号，不操作硬件。
2. 用这些对象拼出 `HalDevices` 聚合体。
3. `static RobotSystem system(devices);`：`RobotSystem` 对象很大，放在函数内静态区，第一次进入 `setup()` 时构造。
4. 先打开编码器中断，再读取启动模式跳线，最后初始化整车：

```cpp
left_encoder.begin();
right_encoder.begin();
hal::pinConfig(PIN_BOOT_MODE, hal::PinInputPullup);
const bool run_mode = !hal::pinRead(PIN_BOOT_MODE);  // 低电平 = 运行模式
system.init(millis(), run_mode);
```

先 `begin()` 编码器是为了不丢第一个计数。`PIN_BOOT_MODE` 只在 `setup()` 里读一次并锁存，
之后运行中不再改变，见 [config_table.h](../src/config/config_table.h)。

### 3.3 `RobotSystem` 的构造和 `init()`

`RobotSystem` 的构造函数负责“接线”：

- `DriveBase` 拿到左右电机和 `TimeOdometry`（初始里程计）；
- 两个 `RangeProbe` 各包一路超声波，`StereoRange` 把它们配对；
- `AttitudeEstimator` 拿到 IMU，没装时换成读取总是失败的 `NullImu`；
- `HeadingFusionOdometry` 拿到姿态估计；左右编码器都非空时以 `EncoderOdometry` 为轮速来源，否则用按指令速度积分的 `TimeOdometry`；
- 装了 IMU 时 `DriveBase` 用航向融合里程计推算位姿，没装时直接用轮式里程计；
- `BucketController` 拿到 4 个舵机指针；
- `RobotApi` 拿到移动、底盘、双路测距、地标检测、位姿估计、对位、姿态和工作臂；
- `SerialConsole` 拿到串口和 `RobotApi`；
- 没有调试串口时使用空实现的 `NullSerialPort`。

`RobotSystem::init()` 的顺序：

1. `cfg::load()`，EEPROM 内容无效则 `cfg::defaults()`；
2. `base_.begin()`、`bucket_.begin()`、`stereo_.begin()`、`attitude_.begin()`：电机输出 0、舵机立即回行驶姿态、超声波引脚初始化、姿态传感器初始化；
3. 两个里程计、`PoseEstimator` 和 `HeadingFusionOdometry` 清零；
4. `applyConfig()`：把轮距、最大速度、加减速度、电机死区/增益、编码器每计数距离写入各模块；
5. 配置 LED 和启动信号引脚；
6. `api_.begin()`，并按启动模式配置：`setRunMode(run_mode, auto_start)`（运行模式且上电复位时自动启动任务）；
7. `serial_->begin(DEBUG_BAUD)`、`console_.begin()`（打印 `mode=run` / `mode=debug`）；
8. 装了 IMU 时校准陀螺仪零偏：`attitude_.calibrate()` 连读几十个样本，约 100 ms。**上电时小车必须静止**，否则零偏会被算错；
9. 向 `osa` 登记 6 个周期任务；
10. 打开 2 s 看门狗（`WATCHDOG_ENABLE` 为 1 时）。

登记的任务：

| 任务 | 周期 | 预算 | 内容 |
|---|---|---|---|
| `taskSafety` | 10 ms | 100 µs | 故障判断、防撞、手动超时、喂狗、状态灯 |
| `taskMotion` | 20 ms | 1500 µs | 重新应用配置，推进 `Mobility` → `DriveBase` → 电机和里程计；航向融合在这里读一次 MPU6050，所以预算最大 |
| `taskBucket` | 20 ms | 300 µs | 工作臂插补并写舵机 |
| `taskRange` | 60 ms | 200 µs | 每次只推进一路超声波，左右交替；取样本、中值/低通滤波 |
| `taskMission` | 20 ms | 500 µs | 地标检测、任务状态机、事件和超时 |
| `taskConsole` | 10 ms | 500 µs | 串口命令解析和遥测 |

预算只用于统计超时，不会抢占任务。

### 3.4 `loop()` 与调度器

```cpp
void loop() {
  osa::taskRunOnce();
}
```

[src/osa/osa.cpp](../src/osa/osa.cpp) 的调度器是一张静态任务表：

- `taskAdd()` 以 `micros() + period` 作为第一次执行时刻，任务在登记后过一个周期才第一次运行；
- `taskRunOnce()` 按登记顺序检查 `now - next_us`，用有符号差处理 `micros()` 回绕；
- 到期就执行，并记录 `last_us`、`max_us`、`overruns`；
- 执行完后 `next_us += period`；延误超过一个周期时直接对齐当前时间，**不补跑**；
- `cycleComplete()` 在所有任务都至少跑过一次后返回 true，`RobotApi::updateSafety()` 此时才喂狗。某个任务卡住不返回时，安全任务不会再次运行，看门狗最终复位。

## 4. 运行期架构

### 4.1 指令链路

所有指令源（任务流程、串口、以后的外部控制器）都调用同一个入口：

```text
Mission / Console / External
        │  Command
        ▼
RobotApi::command()
  ├─ StopMotion / Halt：绕过仲裁，任何指令源立即生效
  ├─ ResetFault
  ├─ 有故障 → 拒绝一切运动指令
  ├─ authorize(source)：指令源仲裁
  └─ dispatch(type)：行驶、转向、工作臂、动作序列、改参数、手动电机
```

互锁集中在 `RobotApi`：

- 只有工作臂处于行驶姿态时才允许高速行驶；
- 小车正在行驶时不允许转动工作臂；
- 小车、工作臂、动作序列都空闲时才允许改配置；
- 单独执行铲取/卸货序列只允许在待命状态。

### 4.2 控制与感知

```text
Mobility（梯形速度、直线/转向/弧线、开环、超时）
  └─ DriveBase（v/ω → 左右轮速 → 死区+增益 → 电机输出；更新里程计）
       └─ HeadingFusionOdometry（装了 IMU 时）
            ├─ EncoderOdometry：按编码器计数增量推算位姿
            └─ AttitudeEstimator：陀螺仪航向，用编码器差速修正漂移
         没装 IMU 时直接接 EncoderOdometry；没有编码器时接 TimeOdometry
```

| 模块 | 关键行为 |
|---|---|
| `DriveBase` | 差速运动学：左轮 = v − ωB/2，右轮 = v + ωB/2；加速度/减速度限制；电机死区补偿和增益标定 |
| `Mobility` | 梯形速度曲线，开始减速位置由 `剩余距离 = v²/(2a)` 决定；指令超时 |
| `RangeProbe` | 单路：按周期触发；60 ms 无回波记为 `NoEcho`；5 点中值滤波得到 `raw()`，再一阶低通得到 `filtered()` |
| `StereoRange` | 两路交替触发，每次只推进一路；两路都有效且看同一参考面时输出平均距离和相对角 `θ = atan2(dR − dL, b)` |
| `LandmarkDetector` | `ReachWall`（带滞回）、`JumpNear/JumpFar`、`Stuck`（有前进指令但距离不再减小） |
| `PoseEstimator` | 以里程计为基础，加一维“沿车头方向”的距离修正 |
| `ApproachController` | 距离通道的 P 控制，速度限幅，进入死区就停车；被 `StereoAlignController` 复用 |
| `StereoAlignController` | 距离通道出车速，相对角通道出角速度；相对角无效时只做距离对位 |
| `AttitudeEstimator` | 陀螺仪积分航向并减零偏，用编码器差速修正漂移；IMU 失效降级为编码器航向；加速度计只求俯仰/横滚 |
| `BucketController` | 四关节角度 → 限位 → 脉宽；同步插补；启动延时错峰；无角度反馈，“到位”即插补时间结束 |

### 4.3 任务状态机

[src/app/mission/mission_sm.cpp](../src/app/mission/mission_sm.cpp) 的状态流程：

```text
INIT → SELF_CHECK → STANDBY → GO_TO_B → ALIGN_B → SCOOP
     → GO_TO_C → ALIGN_C → DUMP ─┬─→ GO_TO_B（还有批次且剩余时间够）
                                  └─→ RETURN → FINISHED
任何运行状态超时/故障 ──────────────→ FAULT（只有 ResetFault 能退出）
```

- `SELF_CHECK` 要等到两路超声波各来一个新的有效样本、并且 IMU 正常，才进入 `STANDBY`；不满足就由超时进入 `FAULT`；
- `STANDBY` 停车并把工作臂转到行驶姿态，等 `StartMission` 或启动信号；
- `GO_TO_B/C` 用 `TrajectoryRunner` 走轨迹段表：第一批用 Start Zone → Dump Zone 的表，之后各批从 Hopper 回 Dump Zone；`RETURN` 用回终点区的表。段类型有直线、原地转向、弧线、`ToRange`（测距到目标值结束）；
- `ALIGN_B/C` 用平均距离和相对角一起对位；`ALIGN_C` 要求车头与参考面垂直，相对角也进死区才算完成，停稳 3 个周期后才继续；
- `SCOOP/DUMP` 用 `Sequencer` 逐步执行动作序列，每一步有超时，`Drive` 步可以“顶住障碍”提前结束；
- `DUMP` 完成后，如果批次没跑完、并且“已用时间 + 一批的估计时间”没有超过任务预算，就回到 `GO_TO_B` 再铲一批，否则进入 `RETURN`；
- `RETURN → FINISHED` 走回终点区，停车并让工作臂回行驶姿态，状态灯转为常亮。

### 4.4 配置系统

[src/config/config_table.h](../src/config/config_table.h) 用 X-Macro 维护一张参数清单：

```cpp
#define CONFIG_TABLE(X)                         \
  X(wheel_base_mm, 200, 50, 500)                \
  X(max_speed_mm_s, 300, 20, 1000)              \
  ...
```

`config.h` / `config.cpp` 由这张清单生成枚举、默认值/范围表和参数名表。运行时：

- `cfg::get(cfg::Id::max_speed_mm_s)` 读取；
- `cfg::set(cfg::Id::max_speed_mm_s, 250)` 修改，超范围拒绝；
- `cfg::save()` / `cfg::load()` 写入/读取 EEPROM，带版本号和 CRC。

硬件 IO（引脚、脉宽范围、看门狗开关）是编译期常量，不占 RAM 和 EEPROM，修改后需要重新编译。

## 5. 编译、下载、调试

### 5.1 环境

- Python 3 + PlatformIO；
- 第一次编译时 PlatformIO 会自动安装 `atmelavr` 平台、avr-gcc 工具链和 Arduino 框架；
- 舵机库在 [libs/Servo/](../libs/Servo/)，不需要联网下载。

### 5.2 常用命令

| 命令 | 作用 |
|---|---|
| `python -m platformio run` | 编译固件 |
| `python -m platformio run -t upload` | 编译并下载 |
| `python -m platformio device monitor -b 115200` | 打开串口监视器 |
| `python -m platformio run -t clean` | 清理构建产物 |
| `python script/host_test.py` | PC 端编译并运行单元测试 |
| `python script/host_test.py --no-run` | 只编译测试 |

### 5.3 实际编译参数

编译（节选）：

```text
avr-g++ -c -fno-exceptions -fno-threadsafe-statics -fpermissive \
  -std=gnu++11 -mmcu=atmega2560 -Os -Wall -Wextra \
  -ffunction-sections -fdata-sections -flto \
  -DF_CPU=16000000L -DARDUINO=10808 \
  -Ilibs/Servo/src -I.../EEPROM/src -Isrc \
  -I.../cores/arduino -I.../variants/mega
```

链接（PlatformIO 的 AVR 框架默认值）：

```text
-Os -Wl,--gc-sections -flto -fuse-linker-plugin -mmcu=atmega2560
```

要点：

- `-Os` 优化尺寸，`-flto` 做链接时优化；
- `-ffunction-sections -fdata-sections` 配合 `--gc-sections` 删除未引用代码；
- `-fno-exceptions`、`-fno-threadsafe-statics` 适合 8 KB SRAM 的裸机环境；
- `-fpermissive` 是 Arduino 框架的默认项。

当前构建的占用（`platformio run` 输出）：

```text
RAM:   3272 bytes / 8192 bytes   (39.9%)
Flash: 41314 bytes / 253952 bytes (16.3%)
```

### 5.4 PC 端单元测试

[script/host_test.py](../script/host_test.py) 使用 g++ / clang++ / `zig c++`（按顺序查找），C++17、`-O1`，编译 `src/` 和 `test/` 下所有 `.cpp`，但排除：

- `src/main.cpp`
- `src/hal/dev/dev_drivers.cpp`
- `src/hal/mcu/mcu_services.cpp`

这三处由 `test/mock/` 中的模拟 HAL 代替。测试覆盖 API、工作臂、配置、控制台、任务状态机、移动、OS 适配层、感知和测距。

### 5.5 串口命令

串口命令由 [src/app/console/serial_console.cpp](../src/app/console/serial_console.cpp) 解析，每条一行，不区分大小写：

| 命令 | 作用 |
|---|---|
| `start` / `stop` / `halt` / `reset` | 启动任务 / 减速停车 / 急停 / 复位故障 |
| `state` | 查询当前状态和错误码 |
| `info` | 固件版本、运行时间、空闲 RAM、复位原因 |
| `motor <左> <右> [ms]` | 手动设置电机输出（千分比），超时自动停车 |
| `move straight <距离mm> <速度mm/s>` | 直线行驶，距离为负数表示后退 |
| `move turn <角度0.1°> <角速度°/s>` | 原地转向 |
| `move arc <角度0.1°> <半径mm> <速度mm/s>` | 圆弧行驶 |
| `move openloop <车速> <角速度> [ms]` | 开环速度控制，超时自动停车 |
| `joint <编号> <角度0.1°>` / `pose <编号>` / `hold` | 调节关节 / 转到预设姿态 / 保持 |
| `pulse <关节> <脉宽µs> [ms]` | 直接写舵机原始脉宽，超时解除 |
| `enc` / `range` | 编码器原始计数 / 两路超声波原始回波 |
| `pin get <n>` / `pin set <n> <0\|1> [ms]` / `pin mode <n> in\|up\|out` | GPIO 读写，输出超时恢复输入 |
| `seq scoop` / `seq dump` | 单独执行铲取 / 卸货序列 |
| `params [前缀]` / `param <配置项>` | 列出配置项 / 查看范围和默认值 |
| `get <配置项>` / `set <配置项> <值>` / `defaults` / `save` | 读取 / 修改 / 恢复默认 / 保存配置 |
| `cal status` / `cal get` / `cal set` / `cal save` | 标定块状态、读取、写入和保存 |
| `cal range ...` / `cal imu level` / `cal arm ...` | 超声、IMU、工作臂的半自动标定，见 [calibration.md](calibration.md) |
| `calib` | 重新校准陀螺仪零偏（小车必须静止） |
| `log on` / `log bin` / `log off` | 文字遥测 / 二进制遥测 / 关闭 |
| `tasks` | 查看各周期任务的执行时间 |
| `help` | 帮助 |

串口 Shell 默认带 `loaderCar> ` 提示符、字符回显、退格、命令历史和上下键召回。只读命令随时可用；
`motor`、`pulse`、`move openloop`、`pin` 等直接操作外设的写入命令只在待命、空闲时允许，并带超时。

## 6. 链接脚本与初始化过程

### 6.1 使用哪个链接脚本

工程里没有自己的 `.ld` 文件，`platformio.ini` 也没有 `board_build.ldscript`，所以使用工具链自带的：

```text
~/.platformio/packages/toolchain-atmelavr/avr/lib/ldscripts/avr6.x
```

选择过程：

1. `-mmcu=atmega2560` 让 GCC 读取 `device-specs/specs-atmega2560`；
2. 该文件声明核心是 **avr6**，并通过 `*link_arch: %{mmcu=*:-m%*}` 把 `-m avr6` 传给链接器；
3. `avr-ld -m avr6` 自动选择 `ldscripts/avr6.x`；
4. specs 还传了 `-Tdata 0x800200`，指定 RAM 中 `.data` 的起始地址。

如果需要自己的链接脚本，在 `platformio.ini` 中加：

```ini
board_build.ldscript = ldscript.ld
```

或者通过 `-Wl,-T,...` 传入。

### 6.2 `avr6.x` 的关键内容

链接脚本本身不执行初始化，它只做两件事：**按顺序摆放段**、**定义启动代码需要的符号**。

```ld
MEMORY {
  text   (rx)  : ORIGIN = 0,        LENGTH = __TEXT_REGION_LENGTH__
  data   (rw!x): ORIGIN = 0x800200, LENGTH = __DATA_REGION_LENGTH__
  eeprom (rw!x): ORIGIN = 0x810000, LENGTH = __EEPROM_REGION_LENGTH__
}

.text : {
  *(.vectors) KEEP(*(.vectors))

  __ctors_start = . ;
  *(.ctors)
  __ctors_end = . ;

  *(.init0)
  *(.init1)
  *(.init2)   /* Clear __zero_reg__, set up stack pointer. */
  *(.init3)
  *(.init4)   /* Initialize data and BSS. */
  *(.init5)
  *(.init6)   /* C++ constructors. */
  *(.init7)
  *(.init8)
  *(.init9)   /* Call main(). */

  *(.text) *(.text.*)

  *(.fini9) ... *(.fini0)
}

.data : {
  PROVIDE (__data_start = .) ;
  *(.data) *(.data*) *(.rodata) *(.rodata*)
  PROVIDE (__data_end = .) ;
} > data AT> text

.bss : {
  PROVIDE (__bss_start = .) ;
  *(.bss) *(.bss*) *(COMMON)
  PROVIDE (__bss_end = .) ;
} > data

__data_load_start = LOADADDR(.data);
```

含义：

- `.vectors` 放在地址 0，复位向量是第一条指令；
- `.ctors` 是 **C++ 全局构造函数指针表**，由链接器收集，范围由 `__ctors_start` / `__ctors_end` 标出；
- `.init0`～`.init9` 是 avr-libc 的启动代码段，链接脚本强制按 0→9 的顺序排列；
- `.data` 的 **VMA 在 RAM（0x800200）**，**LMA 在 Flash**（`AT> text`），上电后要把初值从 Flash 复制到 RAM；
- `.bss` 紧接 `.data`，上电后清零；
- `__data_start`、`__data_load_start`、`__data_end`、`__bss_start`、`__bss_end` 是链接脚本和启动代码之间的“契约”。

### 6.3 启动代码如何使用这些符号

以当前一次构建的 ELF 为例（地址会随代码变化）：

```text
0x0000  复位向量        jmp 0x0C32
0x0C32  __init / .init2 eor r1,r1；SP = 0x21FF
        .init4         __do_copy_data : Flash 0x98E0 → RAM 0x800200，0x882 字节
                       __do_clear_bss : 0x800A82 → 0x800EC8
        .init6         __do_global_ctors : 遍历 __ctors_start(0x0C30) ~ __ctors_end(0x0C32)
        .init9         call main(0x8118) ; jmp _exit
```

用 `avr-nm` 可以直接看到这些符号：

```text
__ctors_start       0x0C30
__ctors_end         0x0C32
__init              0x0C32
main                0x8118
__data_start        0x800200
__data_load_start   0x98E0
__data_end          0x800A82
__bss_start         0x800A82
__bss_end           0x800EC8
```

当前 `.ctors` 只有一个 2 字节表项，说明大部分 static 对象的构造被编译器折叠成了 `.data` 的静态初值；只有需要运行时构造的对象才会出现在表里。

### 6.4 对本工程对象初始化的含义

- [src/main.cpp](../src/main.cpp) 里的 `motor_lf`/`motor_rf`/`motor_lr`/`motor_rr`、`left_motor`/`right_motor`（两个 `MotorPair`）、4 个 `servo_*`、`range_sensor`、两个 `WheelEncoder`、`debug_port` 都是全局对象。它们的构造函数在 `main()` 之前由 `.ctors` 调用（或被折叠成静态初值），但**只保存引脚号/引用，不操作硬件**。
- `static RobotSystem system(devices);` 是函数内静态对象，在第一次执行 `setup()` 时构造，不在 `.ctors` 里。
- 真正的硬件初始化（`pinMode`、`analogWrite`、`Servo::attach`、`Serial.begin`、PCINT 中断、看门狗）全部是显式代码，发生在 `setup()` 和 `RobotSystem::init()` 中，而不是链接脚本或全局构造函数里。
- 不同编译单元之间的全局构造顺序在 C++ 中没有保证；本工程没有依赖这种顺序，`HardwareSerialPort` 只保存 `Serial` 的引用，`Serial.begin()` 在之后才调用。

## 7. 上板前检查与已知限制

1. **Echo 和编码器必须接在有中断功能的引脚上**：当前接法是超声波 Echo = A8 / A9，编码器 A 相、B 相接 A10～A13，Trig = A0 / A1。Trig 是输出脚，不需要中断，接在 A0/A1 没有问题；但 Echo 和编码器不能改到 D26～D37 或 A0～A7，这些脚没有中断功能，`digitalPinToPCMSK()` 拿不到 PCMSK/PCICR 指针，回波和计数都不会工作。可选的中断脚：引脚变化中断 D10～D13、D50～D53、D14、D15、A8～A15；外部中断 D2、D3、D18、D19（D20、D21 已给 MPU6050）。
2. **配置默认值多为占位值**：轮距、电机死区/增益、舵机限位、预设姿态、目标距离等标有“标定”或“待硬件确认”的参数，需要实测后通过串口 `set` / `save` 写入 EEPROM。[config/robot_params.h](../config/robot_params.h) 中标「待实测」的机构尺寸同理，改完要重新编译。
3. **看门狗**：`WATCHDOG_ENABLE = 1`。旧版 Mega 2560 的引导程序如果复位后不关闭看门狗，会造成反复重启；确认板子支持看门狗复位（例如 Optiboot）后再启用，否则先改为 0。
4. **启动信号和电池检测默认关闭**：`PIN_START_SIGNAL` 和 `PIN_BATTERY_SENSE` 都是 -1，表示没有对应硬件，目前只能用串口的 `start` 命令启动任务，也没有低电压保护。接上实物后改这两个宏并重新编译。
5. **启动模式跳线**：`PIN_BOOT_MODE = 4`（D4），上电读一次。悬空（内部上拉）= 调试模式，等串口命令；用跳线帽短接到 GND = 运行模式，自检完成后自动开始比赛流程，串口只能安全停车和复位。运行模式只在「上电复位」时自动启动，看门狗/欠压复位后回到待命。
6. **上电自检需要两路超声波和 IMU 同时正常**：`SELF_CHECK` 要等到两路超声波各来一个新的有效样本、并且 `imu_healthy` 为真才进入 `STANDBY`，否则超时进 `FAULT`。台面上调试时注意传感器的朝向和距离。
7. **工作臂没有角度反馈**：舵机不带位置回读，「到位」的判据是插补时间结束，实际角度取决于舵机负载和脉宽标定。限位和预设姿态是纯开环的，卡住或堵转不会被检测到，标定时要留余量。
8. **TB6612 模块**：`Vin+` 接 7.4V（允许 5.5～15 V），J4 的 `STBY` 接 D34 并由固件在 `begin()` 中拉高；模块自带稳压，不需要另接逻辑电源。电机插 6P 插座前要按板上丝印核对线序（A、D 与 B、C 镜像），详见 [hardware.md](hardware.md) 第 3 节。

## 8. 建议阅读顺序

1. [src/main.cpp](../src/main.cpp)：看装配和入口；
2. [src/app/robot_system.h](../src/app/robot_system.h) / [robot_system.cpp](../src/app/robot_system.cpp)：看模块关系和任务登记；
3. [src/osa/osa.h](../src/osa/osa.h) / [osa.cpp](../src/osa/osa.cpp)：看调度器和事件队列；
4. [src/app/robot_api.cpp](../src/app/robot_api.cpp)：看统一指令入口、仲裁、互锁、安全；
5. [src/app/mission/mission_sm.cpp](../src/app/mission/mission_sm.cpp)：看任务流程；
6. 按需读 `control/` 下的移动、测距、感知、工作臂；
7. 需要改硬件时再看 `hal/dev/` 和 [src/config/config_table.h](../src/config/config_table.h)。

更完整的需求、设计取舍和待确认事项见 [software.md](software.md)；硬件型号和接线见 [hardware.md](hardware.md)。