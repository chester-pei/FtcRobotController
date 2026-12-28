# 比赛程序 · 公开比赛版

[仓库首页](https://github.com/chester-pei/FtcRobotController/tree/master)　/　[项目目录](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ)　·　[比赛程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%AF%94%E8%B5%9B%E7%A8%8B%E5%BA%8F)　·　[测试程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%B5%8B%E8%AF%95%E7%A8%8B%E5%BA%8F)　·　[历史版本](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E5%8E%86%E5%8F%B2%E7%89%88%E6%9C%AC)

**使用分支**　[`codex/biobuzz-v1`](https://github.com/chester-pei/FtcRobotController/tree/codex/biobuzz-v1)　·　[程序说明](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/BIOBUZZ.md)　·　[整车配置](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config.java)

## 比赛时选择的程序

A、B 为两套开局。自动结束后需要接续定位时选 `BIOBUZZ TeleOp AUTO`。

| 用途 | 驾驶站名称 | 类型 | 入口源码 |
| --- | --- | --- | --- |
| 自动 A | BIOBUZZ Auto | Autonomous | [CompetitionAuto.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionAuto.java) |
| 自动 B | BIOBUZZ Auto B | Autonomous | [CompetitionAutoB.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionAutoB.java) |
| 手动 A | BIOBUZZ TeleOp | TeleOp | [CompetitionTeleOp.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionTeleOp.java) |
| 自动结束后接手动 | BIOBUZZ TeleOp AUTO | TeleOp | [AutoHandoffTeleOp.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/AutoHandoffTeleOp.java) |
| 手动 B | BIOBUZZ TeleOp B | TeleOp | [CompetitionTeleOpB.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionTeleOpB.java) |

## 比赛源码与共用模块

| 功能 | 源码 |
| --- | --- |
| 整车与配置 | [Config.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config.java) · [Robot.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java) · [Hardware.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Hardware.java) · [MotorOutputs.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MotorOutputs.java) |
| 底盘与定位 | [Drive.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Drive.java) · [PinpointLocalization.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalization.java) · [FieldVelocity.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FieldVelocity.java) |
| 自动路线 | [AutoRoute.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutoRoute.java) |
| 炮台与目标 | [Aim.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Aim.java) · [TargetSelector.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TargetSelector.java) · [Turret.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Turret.java) |
| 飞轮与射距 | [Flywheel.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Flywheel.java) · [ShotRpmLookup.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ShotRpmLookup.java) |
| 球路与机构 | [Intake.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Intake.java) · [ShotSequence.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ShotSequence.java) · [Scoop.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Scoop.java) · [Gate.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Gate.java) |

本分支的调参入口见[测试程序目录](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%B5%8B%E8%AF%95%E7%A8%8B%E5%BA%8F)。
