# BIOBUZZ 第一版

此版本使用仓库原有的 FTC SDK 12.0.0。比赛程序在 [TeamCode 的 Java 源码](src/main/java/org/firstinspires/ftc/teamcode/) 中。

## 填写新车配置

在 [Config.java](src/main/java/org/firstinspires/ftc/teamcode/Config.java) 填好每个要启用的模块，再构建并部署。空字符串、`null` 和 `NaN` 表示待确认或待校准。模块发现所需配置缺失或无效时，会在遥测中显示原因。

- **底盘**：填四轮硬件配置名和各轮方向。采用四轮麦克纳姆布局，底盘功率上限为 1.0。实车直流马达型号为 goBILDA 5000-0002-0001。
- **Pinpoint**：填设备名、测距轮偏移、分辨率和方向。开局位姿与目标坐标使用同一个场地坐标系，平移用英寸、逆时针角度为正。炮台转轴偏移相对于 Pinpoint 跟踪的车体参考点，向前和向左为正。
- **炮台**：确认两只舵机使用位置模式。分别填写两只舵机的右端、正前方和左端指令。机械端点和变化率按 1:2 传动后的炮台轴标定，单位为度和度/秒。正前方为 0°，右端为负，左端为正。比赛遥测显示目标角和下发轴角。START 下发一次正前方指令，从第一轮比赛循环开始按轴角变化率跟踪。
- **Scoop**：填独立舵机名称、收回位和取球位。按一下 `□` 切换一次。本机测试请核对展开、收回和运动中与炮台、球路的间隙，再在比赛中并行使用。
- **Gate**：填舵机名称、实测挡球位和放球位。`TeleOp` 在 `START` 发出挡球指令。
- **飞轮**：一个飞轮由两台马达驱动同一根轴。分别填写两台马达的名称和方向，使正功率推动轴朝同一方向旋转。填写飞轮轴每圈对应的主马达编码器计数、发射与测试 RPM、轴速上限和到速容差。预热 RPM 可以单独配置，留空时跟随计划发射转速。定位临时丢帧时沿用飞轮现有设定，位姿恢复后继续更新。距离表留空时使用固定发射 RPM。启用动态转速时，在 `FLYWHEEL_RPM_BY_DISTANCE_INCHES` 按从近到远写入至少两组实测的 `{距离（英寸）, 转速（RPM）}`。距离从炮台转轴量到场地瞄准点，超出标定区间时使用最近的端点转速。计划 RPM 随距离更新，Gate 开始打开时锁定本次 RPM。
- **吸取与发射**：分别填写两台吸取马达的设备名和正方向。两台共用收球、反转和送料功率。短反转默认停用；需要时填写反转功率与时长。按实车填写飞轮到速等待上限、`GATE_OPEN_DELAY_MS`（开门等待）、`SHOT_FEED_MS`（送料时长）和 `GATE_CLOSE_DELAY_MS`（关门等待）。三段时长的初值 `0` 都表示待标定。可用 `SHOT_FEED_POWER` 单独设送料功率，留空则沿用普通吸取功率。单机构测试通过后再把 `SHOOTING_ENABLED` 打开。

## 驾驶站入口

比赛中底盘指令直接响应手柄。一帧驾驶输入无效时，四轮在该轮归零，下一帧有效输入可直接恢复驾驶。Pinpoint 和机构控制持续更新。驾驶站遥测由 SDK 在发送时生成。支持自定义批量读取的 Pinpoint 固件只传输状态、周期及 X/Y/航向，AUTO 路线循环只处理位姿和行驶指令。

| 入口 | 操作 |
|---|---|
| `BIOBUZZ TeleOp` / `BIOBUZZ TeleOp B` | 单独练习从方案 A / B 的固定起点初始化。PS5 手柄 1 左摇杆平移，右摇杆横轴转向。`△` 切换车身方向和场地方向，`○` 切换自动瞄准和回正锁定，`×` 关闭飞轮预热，`R2` 发射，按住 `L2` 收球，`□` 切换 Scoop。 |
| `Robot Tuning` | 在源码中设置 `TUNING_TEST` 后编译部署。按 `INIT` 查看配置，按 `START` 执行单项调试。`NONE` 查看当前位姿和飞轮读数。 |
| `BIOBUZZ Auto` / `BIOBUZZ Auto B` | 从方案 A / B 的起点执行对应路点，结束时保存开局方案和 Pinpoint 位姿。 |
| `BIOBUZZ TeleOp AUTO` | 两个 AUTO 都预选此入口。TeleOp 继承开局方案和 Pinpoint 场地位姿。 |

炮台端点超出可转范围或位姿不可用时，自动瞄准暂停更新舵机指令，回正仍可使用。场地方向模式丢失位姿时暂停平移，右摇杆仍能转向。位姿恢复后继续场地平移，也可按 `△` 切回车身方向。比赛开局让车静止在配置的起点，等 Pinpoint 读回起始位姿并显示 READY 再按 START。读回位置与起点相差须在 0.5 英寸内，航向须在 2° 内。若开赛时起点尚未确认，仍可用车身方向驾驶和炮台回正。若遥测提示 Pinpoint 丢失场地基准，回到已知起点重新初始化。

`Robot Tuning` 的可选项为 `NONE`、`TURRET_PRIMARY_CENTER`、`TURRET_SECONDARY_CENTER`、`TURRET_CENTER`、`TURRET_MIN`（右端）、`TURRET_MAX`（左端）、`GATE_BLOCK`、`GATE_OPEN`、`SCOOP_RETRACT`、`SCOOP_DEPLOY` 和 `FLYWHEEL_PIDF`。单只舵机找正前方时先解除同轴机械耦合。连接后按正前方、右端和左端分别测试成对动作。首次成对指令从正前方开始，随后按炮台轴角变化率移动。遥测显示指令轴角和两路舵机下发值。

Pinpoint 起始位姿在 `BIOBUZZ TeleOp` 的 INIT 阶段校准并检查。Robot Tuning 的舵机固定位置和飞轮目标 RPM 在 START 下发一次，炮台扫端点和飞轮控制在循环中运行。第一轮上车验证顺序为 Pinpoint 读数、炮台正前方和左右端、Gate 挡球位、底盘方向、边开车边瞄准、按键回正和停止。Gate 和飞轮先用空球路单独测试，确认舵机动作、飞轮转向、实测 RPM 和 STOP 后的滑停。

## 开局方案、半场选点与 AUTO

| 方案 | 起始位姿 | 首个瞄准点 | AUTO 路点 |
|---|---|---|---|
| A | `START_X_INCHES`、`START_Y_INCHES`、`START_HEADING_DEGREES` | `OPENING_A_TARGET` | `AUTO_WAYPOINTS` |
| B | `START_B_X_INCHES`、`START_B_Y_INCHES`、`START_B_HEADING_DEGREES` | `OPENING_B_TARGET` | `AUTO_B_WAYPOINTS` |

- 在场地坐标系中选 `TARGET_SWITCH_AXIS` 的 `X` 或 `Y`，设置 `TARGET_SWITCH_BOUNDARY_INCHES`。低坐标半场用 `TARGET_X_INCHES` / `TARGET_Y_INCHES`，高坐标半场用 `TARGET_HIGH_X_INCHES` / `TARGET_HIGH_Y_INCHES`。`TARGET_SWITCH_HYSTERESIS_INCHES` 可用于减轻临界线附近来回切换。选点依据是 Pinpoint 的车身位置。遥测显示当前目标及是否锁定。
- 开局目标填 `LOW` 或 `HIGH` 时，TeleOp 从指定点开始，车首次实际跨半场后才按新半场选点。填 `BY_POSITION` 时直接按 TeleOp 起始位姿的半场选点。`TARGET_SWITCH_AXIS` 留 `null` 时始终使用首个目标，`BY_POSITION` 此时使用低侧坐标。
- 发射请求受理时锁定目标坐标。炮台继续按实时位姿跟踪该坐标，计划 RPM 在开 Gate 前可随距离更新。开 Gate 后保持本次 RPM，发射结束后恢复半场切换。
- 两套路点表按行填写 `{场地 X 英寸, 场地 Y 英寸, 车头航向度}`，航向以场地 X 正向为零、逆时针为正。AUTO 从所选方案的起点建立场地基准，按照路点顺序控制底盘。到达中间点时同一轮计算下一点的底盘指令。路点为空时原地等待。途中失去位姿会停车等待。到达最后一个路点或停止 AUTO 时停车。
- 赛前摆好车，选择对应的 AUTO 入口。INIT 等 Pinpoint 显示 READY，核对驾驶站的「开局方案」「位姿」和「目标 X/Y」。AUTO 停止时若读数暂时丢失，使用同一场地基准下最近的有效位姿，并按它原有的采样时间判断是否过期。切换到预选的 `BIOBUZZ TeleOp AUTO` 后，START 用新读数核对 AUTO 的结束位姿。交接失败时会显示原因。

## 飞轮 PID / PIDF 调试

1. 在 `Config.java` 填一组 `FLYWHEEL_PIDF` 系数和目标轴速 `FLYWHEEL_TEST_RPM`，选择 `TUNING_TEST = TuningTest.FLYWHEEL_PIDF` 后重新部署。只调 PID 时令 F 为 0。
2. 在驾驶站选 `Robot Tuning`，按 START 观察转向、实测轴速、误差、两台共用功率和到速状态。按 STOP 时两台马达收到零功率指令。
3. 比赛和调参使用同一套双马达共轴速度控制。

TeamCode 用主马达编码器测轴速，在每轮循环计算一次 PIDF。两台马达都用 `RUN_WITHOUT_ENCODER` 接收这个功率值。该模式允许读取编码器，闭环计算由 TeamCode 执行。系数基于 RPM、秒和 0 到 1 功率，需按这套尺度重新实测标定。

## 发射顺序

TeleOp 开局先下发 Gate 挡球指令，并自动开始飞轮预热。Gate 挡球位未配置时，飞轮仍按自身配置预热。关门延时结束后可按住 `L2` 收球。两个扳机达到 50% 行程视为按下。按 `×` 可关闭本场预热。空闲时按 `R2` 请求一次放球。受理时检查瞄准状态、目标 RPM 和机构配置，并锁定本次目标。预热关闭时，飞轮只为本次发射升速，发射结束或取消后停止。

1. 停止两台吸取马达。配置了短反转时，执行短反转后停下。
2. 炮台下发角进入容差、射距有效且飞轮实测轴速到速时，立即命令 Gate 打开并锁定本次 RPM。炮台到位判断依据下发角，实物跟随速度需在车上标定。开门条件未满足时最多等到 `SHOT_READY_TIMEOUT_MS`。超时取消本次请求，Gate 保持挡球位。
3. 等完 `GATE_OPEN_DELAY_MS` 后，两台吸取一起正转。各阶段的计时从对应动作下发后开始，开门和送料按各自设定的时间推进。临时丢失目标、炮台位置变化或轴速波动仍继续本次周期。
4. `SHOT_FEED_MS` 结束时先停送料，再关 Gate。等完 `GATE_CLOSE_DELAY_MS` 后，若仍按住 `L2` 就恢复收球。预热开启时，飞轮回到预热转速。若已按 `×` 关闭预热，飞轮停转。

遥测显示当前阶段、吸取动作、锁定目标和实测 RPM。手动收球停止指令若有一次写入失败，先继续将两台吸取马达归零，成功后恢复 `L2`。送料结束时若吸取未能停下，由 FTC SDK 报告异常并执行 STOP，按停吸取、停飞轮、关 Gate 的顺序清理。STOP 先停吸取和飞轮，再下发挡球位。一次请求对应一次定时送料，实车测试时核对 Gate 开门时间和一次窗口的实际出球颗数。
