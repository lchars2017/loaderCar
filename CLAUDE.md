# loaderCar 项目约定

铲斗小车固件（Arduino Mega 2560，PlatformIO）。源码按 `src/hal → src/control → src/app`
分层，上层只依赖 HAL 抽象接口，因此可以在 PC 上用模拟 HAL 编译和测试。

## 注释规范（强制）

**所有源文件和所有函数都必须有 Doxygen 风格的注释。** 这条规范适用于 `src/` 和
`test/` 下的 C/C++ 代码；`libs/`（第三方 Servo 库）和 `build/`、`.pio/`（生成目录）
不在此列。

### 文件头

每个 `.h` / `.cpp` 文件的第一段注释必须是 Doxygen 文件头：

```cpp
/**
 * @file src/control/mobility/drive_base.h
 * @brief 底盘：差速运动学、加减速限制、轮速到电机输出的换算。
 * @details
 * 车体速度 v（mm/s）和角速度 ω（mrad/s）→ 左右轮速度 → 电机输出（千分比）。
 * 轮距为 B 时：左轮 = v − ω × B / 2，右轮 = v + ω × B / 2。
 */
```

- `@file` 使用从项目根目录开始的路径。
- `@brief` 一句话说明文件职责。
- `@details` 放原有的设计说明、硬件约束、调用约定等；内容多时保留原有段落。
- 文件头的描述使用中文，与代码中的其他注释保持一致。

### 函数和方法

声明处（头文件）是文档的唯一来源，实现（`.cpp`）中不重复写同一份参数说明，
避免文档与代码脱节。只有在 `.cpp` 中没有头文件声明的函数（匿名命名空间中的
辅助函数、文件内的 `static` 函数）才在定义处写注释。

```cpp
/**
 * @brief 行驶一段直线距离。
 * @param[in] dist_mm 距离，单位 mm，负数表示后退。
 * @param[in] speed_mm_s 车速，单位 mm/s。
 * @return 指令被接受时返回 MoveStatus::Running，参数不合法时返回 MoveStatus::Failed。
 */
MoveStatus driveStraight(int32_t dist_mm, uint16_t speed_mm_s);
```

约定：

- 每个函数必须有 `@brief`；有参数时逐个写 `@param[in]` / `@param[out]` /
  `@param[in,out]`；有返回值时写 `@return`；`void` 函数不写 `@return`。
- 参数说明中写明单位和取值范围（例如 `0.1°`、`mm/s`、`千分比`），沿用代码中
  已有的单位约定。
- 重要约束用 `@note`，可能导致复位、损坏或安全问题的用 `@warning`。
- 不写 `@author`、`@date`、`@version` 等没有维护价值的标签。
- 现有的行内 `//` 注释继续保留，用来说明实现细节；不要为了加 Doxygen 注释
  而删除它们。
- 修改函数签名或行为时，必须同步更新对应的 Doxygen 注释。

### 类型和枚举

类、结构体、枚举在声明前加 `/** @brief ... */`；枚举值用行尾 `///< ...` 说明
（原有的 `// ...` 行尾注释可以改为 `///<`）。结构体成员的行尾注释同理。

### 测试代码

- 每个测试文件要有文件头，说明该文件覆盖的功能。
- 测试辅助函数（例如 `waitBucket`、`runCommand`）按上面的函数规范写注释。
- `TEST(套件, 用例)` 宏生成的用例由用例名表达意图，不要求逐个写 Doxygen 注释；
  用例内部的检查用行内 `//` 注释说明关键假设。

## 构建和测试

```bash
python -m platformio run             # 编译固件
python -m platformio run -t upload   # 编译并下载
python script/host_test.py           # 在 PC 上编译并运行单元测试
```

`script/host_test.py` 不编译 `main.cpp`、`hal/dev/dev_drivers.cpp` 和
`hal/mcu/mcu_services.cpp`，这三处由 `test/mock/` 中的模拟实现代替。

- `python script/host_test.py --filter 套件名`：只运行名字包含该字符串的套件。
- `python script/host_test.py --sanitize`：打开未定义行为检查，用来排查可疑的崩溃。
- 固件和单元测试必须都没有警告；改动之后两者都要重新跑一遍。
- 测试程序崩溃时会打印出错的调用栈（函数、源文件、行号）；测试环境还在每块动态
  内存后面放了哨兵，越界写入会报告 `HEAP OVERFLOW`。
- PC 端没有安装 g++ 时，`host_test.py` 会改用 pip 安装的 `ziglang`（`pip install ziglang`）。

## 测试约定

- `test/unit/` 是用例，`test/mock/` 是 HAL 的模拟实现，`test/support/` 是集成测试环境
  （`RobotRig` 用模拟 HAL 装配整车并模拟一块矩形场地），`test/framework/` 是测试框架。
- 测试环境对象的成员指针要在声明处初始化：成员初始化列表先于构造函数体执行，
  在函数体里给指针数组赋值再传给其他成员就已经太晚了。
- 每个用例开头调用 `cfg::defaults()`（或构造会调用它的测试环境），不依赖前一个用例
  留下的配置；修改配置项要在构造 `RobotRig` **之后**进行，它的构造函数会重新加载默认值。

## 硬件约束（ATmega2560）

- D26～D37（PORTA、PORTC）和 A0～A7（PORTF）都没有中断功能，编码器和超声波的 Echo
  不能接在它们上面（但适合做普通数字输出，例如电机方向控制）。有中断功能的引脚：
  - 引脚变化中断：D10～D13、D50～D53；D14、D15；**A8～A15**
  - 外部中断：D2、D3、D18、D19（D20、D21 已用于 MPU6050，不能再占用）
- 当前分配：电机 PWM 接 D5～D8，方向接 D26～D33，STBY 接 D34；超声波 Echo 接 A8、A9；
  编码器接 A10～A13（A 相、B 相都接）。定义在 `src/config/config_table.h` 的
  `PIN_MOTOR_*`、`PIN_RANGE*`、`PIN_ENC_*`。
- 使用 `Servo` 库会占用 Timer5，导致 **D44、D45、D46 失去 PWM 功能**，电机 PWM 端不得使用这三个引脚。
- 两路超声波必须交替触发（每个 60 ms 窗口只触发一路），由 `StereoRange` 负责；
  `RangeSensor` 驱动本身只管一路。
- MPU6050 走 I2C，读取一次约 0.5 ms，只在底盘控制任务里读（通过航向融合里程计），
  不要在别的任务里再读。加速度计只用于重力方向，不用于位置积分。
- 配置表中的数值按 `int16_t` 保存，取值范围 −32768～32767；参数名称不能超过
  `cfg::kNameMaxLen - 1` 个字符。

### 四轮 TB6612 驱动方案（定稿）

底盘 4 个轮子由 **1 块 TB6612 四路电机驱动模块**（板上 2 片 TB6612FNG）驱动，每路 H 桥只带 1 个电机（避免单通道并联两电机过流/发热）：

- **Motor A**（J4）：右后轮
- **Motor B**（J4）：右前轮
- **Motor C**（J6）：左前轮
- **Motor D**（J6）：左后轮

（2026-12-12 用 `wheel` 命令逐路实测确认。）

| 模块 | 端子 | 连接对象 | 说明 |
|---|---|---|---|
| **TB6612** | `Vin+` / `GND` | 7.4V 电池正极（经总开关） / 公共地 | 带稳压版，输入 5.5～15V，无需外部逻辑电源；板载 5V/3.3V 输出不要与主控 5V 并接 |
| **TB6612** | J4 `STBY` | Mega 2560 **D34** | 两片 TB6612 共用，高电平工作、低电平待机 |
| **TB6612** | J4 `PWMA` / `AIN1` / `AIN2` | Mega 2560 **D5** / **D26** / **D27** | Motor A = 右后轮调速与方向 |
| **TB6612** | J4 `E1A` / `E1B` | 不接 | 右后轮编码器，固件不读 |
| **TB6612** | J4 `PWMB` / `BIN1` / `BIN2` | Mega 2560 **D6** / **D28** / **D29** | Motor B = 右前轮调速与方向 |
| **TB6612** | J4 `E2A` / `E2B` | Mega 2560 **A12** / **A13** | 右前轮编码器 A/B 相（右编码器） |
| **TB6612** | J6 `PWMC` / `CIN1` / `CIN2` | Mega 2560 **D7** / **D30** / **D31** | Motor C = 左前轮调速与方向 |
| **TB6612** | J6 `E3A` / `E3B` | Mega 2560 **A10** / **A11** | 左前轮编码器 A/B 相（左编码器） |
| **TB6612** | J6 `PWMD` / `DIN1` / `DIN2` | Mega 2560 **D8** / **D32** / **D33** | Motor D = 左后轮调速与方向 |
| **TB6612** | J6 `E4A` / `E4B` | 不接 | 左后轮编码器，固件不读 |
| **TB6612** | Motor A～D 6P 插座 | 4 个 MG310 电机 | A=右后、B=右前、C=左前、D=左后；插座含电机电源、编码器电源（3V3）、GND、E 相，插线前核对丝印线序 |

约定与注意事项：
- **PWM 直接调速**：TB6612 每路都有独立 PWM 端，没有 L298N 的 `ENA`/`ENB` 跳线帽，任何占空比都能调速；
  `setPower()` 的千分比直接换算成 0～255 的 PWM。STBY 由驱动在 `begin()` 中拉高。
- **PWM 定时器隔离**：4 路 PWM 端占用 D5（Timer3）和 D6～D8（Timer4），避开 Timer0（`millis()`）和 Timer5（`Servo` 库）。
- **不浪费中断引脚**：8 路方向控制放在无中断功能的 D26～D33，STBY 放在 D34，保留 D2/D3/D18/D19 及 A8～A15 给传感器与编码器。
- **上电安全**：复位后到固件 `begin()` 之前 D26～D33 悬空，若模块 STBY 上拉，轮子可能抖动/自转；在 STBY 与 GND 之间加 10 kΩ 下拉（或 8 路 IN 各加下拉）。
- **软件控制**：底盘仍按左右差速控制（`MotorPair` 把一路输出分给同侧前后两个通道）——左侧输出同步驱动左前（Motor C）和左后（Motor D），右侧输出同步驱动右前（Motor B）和右后（Motor A）；4 个电机各自支持独立的 `INVERT` 方向反转配置，方便单轮纠偏与单轮调试。
- **电机**：MG310 霍尔编码器电机，左前编码器（Motor C 的 E3A/E3B）接 A10/A11，右前编码器（Motor B 的 E2A/E2B）接 A12/A13；使用板上 6P 插座时编码器由模块 3.3V 供电，手工接线时 VCC 接模块 3V3（或 5V，以电机规格为准），不要接电池电压。
- **实测方向**：两个后轮（Motor D、Motor A）正向输出时反转，`MOTOR_LR_INVERT`、`MOTOR_RR_INVERT` 已设为 1。

## 参数放在哪里

- **`config/robot_params.h`**：需要人工配置的物理尺寸——机构（大臂、小臂、铲斗）、
  车身、传感器的安装位置、场地和各个区域的尺寸。编译期常量，修改后重新编译。
- **`src/config/config_table.h`**：运行中可以用串口命令调整并保存到 EEPROM 的控制参数
  （速度、滤波、超时、对位等），以及引脚定义。
- **`src/config/mission_table.cpp`**：轨迹段表和动作序列表。
- 新增一个需要标定的量时：描述「物体有多大、装在哪里」的放 `config/`；
  描述「控制回路怎么调」的放配置表。

## 目录职责

- `config/`：人工配置的整车和场地尺寸（`robot_params.h`）。
- `src/hal/`：唯一允许包含 `Arduino.h`、操作寄存器的层（`hal/dev/`、`hal/mcu/`）。
- `src/control/`：移动、工作臂、测距、姿态、感知等与硬件无关的算法。
- `src/app/`：调度接口、任务状态机、串口调试、航向融合、整车装配。
- `src/config/`：运行时可调的参数清单、硬件 IO 常量、轨迹段表和动作序列表。
- `libs/`：第三方库（目前只有 `Servo` 1.3.0）。
- `test/`：单元测试、模拟 HAL、集成测试环境。
- `script/`：PC 端测试、遥测记录和绘图等脚本。