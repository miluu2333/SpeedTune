# SpeedTune 2.20 · 双轮速度环板端 PID 自整定

独立 C 核，固定 8 ms 控制周期。通过编码器反馈完成前馈辨识、参数调整、双向阶跃、扰动、扫频和两轮连续复验。整定过程可在微控制器上独立运行。主机模型用于离线复测。

本仓库按 [MIT 许可证](LICENSE) 发布独立 C 核、仿真和测试。板级驱动、硬件工程和预编译固件由各移植项目单独维护。

## 在主机上复测

安装 Python 3 和 GCC，在终端执行以下命令。

```sh
git clone https://github.com/miluu2333/SpeedTune.git
cd SpeedTune
python verify.py
```

脚本在临时目录编译 C99 测试，检查 53 项保护与接管、12 个标准工况、9 个补充工况。标准工况逐项比对 `tests/ground_pid_matrix.csv`。程序重新生成 `data/period_replay.csv` 和 `data/period_summary.csv`。

53 项保护与接管检查全部通过。标准电机模型通过 9/12，补充模型通过 6/9。高速小力矩模型在重载时可能无法满足减速要求。模型采用 1920 计数/轮端转、0.25 ms 积分步长、1.8 A 限流和 0.82 传动效率。电机参数与负载为构造值。模型中的零 PWM 具有反电动势阻尼，实际驱动器的滑行特性、负载和制动距离需要实测。

## 移植到微控制器

### 1. 确定输入和输出单位

将 [speed_tune.c](src/speed_tune.c) 加入编译，包含 [speed_tune.h](src/speed_tune.h)，链接 C 标准库和数学库。核心使用 `memset`、`sqrt` 和 `atan2`。C99 编译器可直接编译，GCC 链接时加 `-lm`。若用 C++ 调用，保持核心按 C 编译，在 C++ 侧用 `extern "C"` 包含头文件。将 `SpeedTune` 静态分配到可写 RAM，按目标编译器的 `sizeof(SpeedTune)` 预留空间。核心使用至少 16 位的 `int` 和至少 32 位的 `long`。

| 接口 | 约定 |
| --- | --- |
| 计时 | 每 8 ms 采样一次，每次采样调用一次 `st_tick`。若错过周期，关断驱动并结束本次整定。 |
| 编码器 | 传入左、右轮上一拍的有符号原始增量。前进为正，后退为负，保留 ±1。若硬件提供累计值，先按计数器位宽处理回绕再求差。 |
| PWM | `wheel[0].pwm` 对应左轮，`wheel[1].pwm` 对应右轮。符号控制方向，绝对值除以 10000 为占空比。±1600 对应 ±16%。 |
| 零输出 | 整定中的零 PWM 用于等待静止和制动。默认模型按电桥使能、零 PWM 处理。终止或外部故障时由板级代码关断电桥。 |

轮端每转计数等于电机轴每转实际计数乘减速比。若编码器已装在轮端，直接用轮端计数。默认 1920 计数/转时，`10` 和 `20` 计数/拍分别约为 39.1 和 78.1 RPM。

### 2. 校核目标与保护

以下参数在 [speed_tune.h](src/speed_tune.h) 中。换电机、驱动或编码器时，先按目标转速和场地重新换算，再重跑仿真和边界检查。

| 参数 | 默认值与含义 |
| --- | --- |
| `ST_LOW`、`ST_HIGH` | 10、20 计数/拍。目标计数 = 目标 RPM × 轮端每转计数 × 0.008 ÷ 60。 |
| `ST_CENTER`、`ST_AMPLITUDE` | 扫频中心 15，幅值 6 计数/拍。同步核对扫频和阶跃速度范围。 |
| `ST_MAX_PWM`、`ST_SPEED_LIMIT` | 1600 和 32 计数/拍。确认驱动上限、起动探测及三档前馈占空比。 |
| `ST_RADIUS`、`ST_COAST_RESERVE` | 37500 和 9400 计数。差值 28100 为单轮相对起点的硬断驱线。 |
| `ST_TWIST_LIMIT`、`ST_PATH_LIMIT` | 左右轮累计位置差 450 计数，每轮绝对累计行程 300000 计数。 |
| `ST_MAX_ROUNDS`、`ST_TIME_LIMIT` | 最多 14 轮、27000 拍，即 216 秒。 |

单轮行程 = 编码器计数 × π × 轮径 ÷ 轮端每转计数。默认轮径 65 mm 时硬断驱线约 2.99 m，另预留约 1 m 滑行距离。地面测试至少需要 10 m 平整直线净空，起点两侧各留 5 m。首次先架空核对电机方向、编码器符号、急停和驱动关断，再按实测滑行距离、车身长度和场地余量确定测试范围。编码器里程在打滑时会失真。

### 3. 接入整定状态机

下面的 C 示例只在操作者明确启动后运行。板级代码实现三个回调。定时器中断可锁存两轮计数并检查超时，主循环消费一次采样。急停和周期超时必须能独立关断驱动，不能依赖下一次主循环正常执行。

```c
#include "speed_tune.h"

/* 由板级代码实现。保护故障应锁存，直到人工复位。 */
extern int board_ready(void);
extern void board_apply_pwm(int left, int right);
extern void board_disable_bridge(void);

static SpeedTune tune;
static int tuning;

void tune_start(void)
{
    board_disable_bridge();
    tuning = 0;
    if (!board_ready()) return;
    st_start(&tune);
    tuning = 1;
}

void tune_every_8ms(int left_delta, int right_delta)
{
    if (!tuning) return;
    if (board_ready()) {
        st_tick(&tune, left_delta, right_delta);
        if (tune.phase != ST_PASS && tune.phase != ST_FAIL && board_ready()) {
            board_apply_pwm(tune.wheel[0].pwm, tune.wheel[1].pwm);
            return;
        }
    }
    board_disable_bridge();
    tuning = 0;
}
```

`board_ready()` 应检查急停、供电、驱动故障和调度超时。电桥关闭且车辆已停稳后再启动。板级输出函数也应检查故障锁存，避免在急停后重新使能。整定会自动前进、倒车、回中和制动，期间不要同时运行其他速度控制器。

### 4. 读取参数并接管

整定结束后检查 `tune.phase` 和 `tune.fault`。只有 `ST_PASS` 且板级保护正常时才使用参数。每轮的 `gain_p`、`gain_i`、`gain_d` 为 Q7 定点数，除以 128 得到该离散控制器的系数。正反向前馈分别保存在 `feed[0]`、`feed[1]`，减速补偿在 `decel_enabled` 和 `decel_q7[]` 中。参数保存在 RAM，重新调用 `st_start` 会清空。直接接管可保留前馈、积分限幅和减速补偿。

1. 保持电桥关闭，确认停稳后调用 `st_run_begin(&tune)`。只有返回 `ST_RUN_OK` 才进入运行模式。
2. 每 8 ms 调用 `st_run_tick(&tune, ref_left, ref_right, left_delta, right_delta)`。每轮目标可取 0、10 至 20、−20 至 −10 计数/拍。起步或换向时，控制器等待该轮连续 12 拍零输出且无编码器增量。
3. 仅当返回 `ST_RUN_OK` 且板级保护正常时施加双轮 PWM。其他返回值立即关闭电桥并退出运行模式。行程和场地保护由运行应用自行管理。

### 5. 失败定位

| 现象 | 检查位置 |
| --- | --- |
| `ST_NO_RESPONSE` 或 `ST_REVERSE` | 核对电机和编码器接线、正负号、起动占空比。 |
| `ST_BAD_PROBE` | 检查三档前馈的实际占空比、速度平台及相邻档位的跨度。 |
| `ST_MISMATCH`、`ST_DISTANCE` 或 `ST_G_SPACE` | 检查左右轮偏差、起点、行程和制动预留。 |
| `ST_G_COAST_SLOW` | 同一轮同一方向至少两次减速时，连续 128 ms 零 PWM 仍未达到 90% 的速度变化量。核对负载和驱动器零 PWM 制动模式。 |
| `ST_CRITERIA` 或 `ST_STEP_NO_PROGRESS` | 查看 `wheel[i].issue` 位掩码、阶跃统计 `stats` 和扫频 `bins`，定位未达标指标。 |

完整枚举见 [头文件](src/speed_tune.h)。失败时可用 `sample_phase`、`sample_dir`、`sample_tick`、`sample_y[]` 和 `sample_pwm[]` 查看最后一个控制周期。整定故障码与接管返回码分开解释。

## 控制周期实验

`experiments/period.py` 读取 `data/calibration.csv`，其中保存 9 个通过的标准工况的左轮正反向参数。每个方案重放 18 条轨迹。8 ms 基线逐条核对原 C 代码的上升和下降 T90、额外负载掉速和恢复时间。全部 72 项指标一致。

所有方案使用相同物理速度目标和执行器延迟（0、8 或 16 ms）。目标统一为每 8 ms 的 10 → 20 → 10 计数。测速按窗口换算至同一单位。积分按周期比例缩放，微分按反比缩放，阶跃补偿保持 8 ms 衰减。4、2、1 ms 方案仅为离线重放，使用固定增益，未重新整定。每次重放时长 3200 ms。

| 控制周期 | 测速窗口 | 阶跃 MAE | 负载 MAE | 稳态 PWM 变化量/秒 |
| --- | --- | ---: | ---: | ---: |
| 8 ms | 8 ms | 0.4647 | 0.7159 | 2079.7 |
| 4 ms | 4 ms | 0.4476 | 0.7185 | 4246.6 |
| 4 ms | 8 ms | 0.4558 | 0.7207 | 2144.9 |
| 2 ms | 2 ms | 0.4627 | 0.7193 | 68693.9 |
| 2 ms | 8 ms | 0.4536 | 0.7096 | 5358.6 |
| 1 ms | 1 ms | 1.1488 | 0.5372 | 507477.5 |
| 1 ms | 8 ms | 0.4495 | 0.7056 | 18990.3 |

MAE 是以模型真实角速度计算的平均绝对误差，单位为计数/8 ms。阶跃区间为 600–2200 ms，额外负载区间为 2200–3000 ms。稳态 PWM 变化量为 900–1300 ms 和 1750–2150 ms 内相邻命令绝对差的累计值除以 0.8 秒，单位为 PWM 万分比刻度/秒。所有方案用同一 8 ms 计数窗口评估 T90 和恢复时间，以便对照。

本仓库的整定核心固定 8 ms。若更换周期，还需重新设计前馈采点、扫频频率、阶跃门槛、静止与保护计时。仅修改定时器会改变这些试验的实际含义。

## 方法参考

算法背景包括 [sTune 阶跃辨识](https://github.com/Dlloydev/sTune/blob/94147e1a91036672667f186089614b0db9c525ed/src/sTune.cpp) 和 [WPILib SysId 前馈分析](https://github.com/wpilibsuite/sysid/blob/fdfb95b2a1ee03a1dc23d03e8417f89d60cc7227/sysid-application/src/main/native/cpp/analysis/FeedforwardAnalysis.cpp)。测速误差可参考[增量编码器计数法与测周期法](https://www.mdpi.com/1424-8220/22/14/5127)。
