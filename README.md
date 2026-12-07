# mc02_motor_test

基于达妙 **DM-MC02（STM32H723VGT6）** 的精简单电机速度闭环与拨弹测试工程，支持按 **目标发弹频率（Hz）+ 拨弹盘每圈弹数 + 电机减速比** 自动换算目标转速，并具备加速度斜坡缓启动、抗积分饱和与堵转保护。

## 目录结构

```text
application/
  motor_test.h      # 外部可配置宏、状态机与遥测结构定义
  motor_test.c      # 参数表、斜坡速度 PI 控制、堵转与故障保护
  robot.h / robot.c # BSP 初始化与 1 ms FreeRTOS 测试任务入口
bsp/
  bsp_init.h        # DWT 计时与 RTT 日志初始化
  can/              # FDCAN 收发与过滤器封装
  dwt/              # Cortex-M7 DWT 微秒/毫秒计时
  log/              # SEGGER RTT 日志输出
modules/motor/DMmotor/
  dmmotor.h / .c    # 达妙电机 MIT 协议编解码
tests/
  test_motor_test.c # 主机单元测试（含 5 种电机/ID/按键极性/堵转/射频换算）
  run_motor_tests.py
```

## 参数配置（`application/motor_test.h`）

均支持通过头文件修改或编译器 `-D...` 参数覆盖：

- `MOTOR_TEST_MOTOR`：选择电机型号（`1=M3508`、`2=GM6020`、`3=DM4310`、`4=DM8009`、`5=M2006`，默认 `M2006`）
- `MOTOR_TEST_MOTOR_ID`：电机 CAN ID（DJI `1..8` / GM6020 `1..7` / DM `1..15`）
- `MOTOR_TEST_KEY_ACTIVE_LEVEL`：按键 `PA15` 有效电平（默认 `GPIO_PIN_RESET`）
- `MOTOR_TEST_FIRE_RATE_HZ`：目标发弹频率（默认 `20.0f` Hz）
- `MOTOR_TEST_BULLETS_PER_REV`：拨弹盘每圈弹丸数（默认 `8.0f`）；M2006 在 20 Hz、外接传动比 1:1 时，目标转子速度约 565.49 rad/s（5400 rpm），拨盘为 150 rpm。
- `MOTOR_TEST_EXTERNAL_GEAR_RATIO`：拨盘与电机输出轴间外接减速比（直连为 `1.0f`）

转速换算公式：

$$\omega_{\text{feedback}} = \frac{\text{MOTOR\_TEST\_FIRE\_RATE\_HZ}}{\text{MOTOR\_TEST\_BULLETS\_PER\_REV}} \times 2\pi \times \text{TotalGearRatio}$$

各电机减速比、PI 参数、限幅与堵转阈值集中定义在 `application/motor_test.c` 的 `kMotorProfiles[]` 表中：

| 电机 | 固有减速比 | 20 Hz @ 10 发/圈默认转速 | 反馈轴 | 限幅 |
| :--- | :--- | :--- | :--- | :--- |
| M3508 | `3591 / 187` (~19.20) | ~241.3 rad/s | 转子 | ±2000 (~2.44 A) |
| M2006 | `36` | ~452.4 rad/s | 转子 | ±5000 (~5 A) |
| GM6020 | `1` | ~12.57 rad/s | 输出轴 | ±3000 (电压) |
| DM4310 | `1` | ~12.57 rad/s | 输出轴 | ±0.5 N.m |
| DM8009 | `1` | ~12.57 rad/s | 输出轴 | ±1.5 N.m |

## 控制与保护

- **按键启停**：`PA15` 消抖 `20 ms`，上电按住不启动；短按启动/停止，运行期间可通过调试器实时修改 `motor_test_speed_rad_s`。
- **遥测观察**：`motor_test_status` 提供当前状态 `state`、故障码 `error`、`feedback_speed_rad_s`、`feedback_fire_rate_hz`、`reference_speed_rad_s`、`output` 及收发计数。
- **保护机制**：
  - `MOTOR_TEST_ERROR_FEEDBACK`：启动 `500 ms` 未收到有效使能反馈或运行中 `100 ms` 掉线
  - `MOTOR_TEST_ERROR_MOTOR`：温度 `>= 70°C` 或达妙驱动器报错
  - `MOTOR_TEST_ERROR_STALL`：高输出（`>= 70%` 限幅）且转速持续低于堵转阈值超过 `500 ms`
  - `MOTOR_TEST_ERROR_CAN_TX` / `TARGET` / `TIMING`：CAN 入队失败、目标非有限数或任务间隔 `> 20 ms`

## 构建与测试

```sh
# 主机单元测试（需要 gcc 与 Python）
python tests/run_motor_tests.py

# 主机测试 + 全 5 种电机 ARM 固件编译验证
python tests/run_motor_tests.py --firmware

# 默认构建（使用 motor_test.h 中的配置）
cmake --preset Debug -DMOTOR_TEST_MOTOR=
cmake --build --preset Debug --parallel 4

# 或指定电机型号（1=M3508, 2=GM6020, 3=DM4310, 4=DM8009, 5=M2006）
cmake --preset Debug -DMOTOR_TEST_MOTOR=5
cmake --build --preset Debug --parallel 4
```
