# 历史版本 · 公开版

[仓库首页](https://github.com/chester-pei/FtcRobotController/tree/master)　/　[项目目录](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ)　·　[比赛程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%AF%94%E8%B5%9B%E7%A8%8B%E5%BA%8F)　·　[测试程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%B5%8B%E8%AF%95%E7%A8%8B%E5%BA%8F)　·　[历史版本](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E5%8E%86%E5%8F%B2%E7%89%88%E6%9C%AC)

## 初版程序

[`master`](https://github.com/chester-pei/FtcRobotController/tree/master)　·　[程序说明](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/BIOBUZZ.md)

初版 AUTO 标有 `@Disabled`。需要 A/B 自动程序时请打开[比赛程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%AF%94%E8%B5%9B%E7%A8%8B%E5%BA%8F)。

| 用途 | 驾驶站名称 | 类型 | 入口源码 |
| --- | --- | --- | --- |
| 自动 A | BIOBUZZ Auto | Autonomous · 已禁用 | [CompetitionAuto.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionAuto.java) |
| 手动 A | BIOBUZZ TeleOp | TeleOp | [CompetitionTeleOp.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionTeleOp.java) |

### 初版调试入口

| 用途 | 驾驶站名称 | 类型 | 入口源码 |
| --- | --- | --- | --- |
| 整车调试 | BIOBUZZ Debug | TeleOp | [RobotDebug.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotDebug.java) |
| 整车标定 | Robot Tuning | TeleOp | [RobotTuning.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotTuning.java) |

| 功能 | 源码 |
| --- | --- |
| 整车与配置 | [Config.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config.java) · [Robot.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java) · [Hardware.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Hardware.java) |
| 底盘与定位 | [Drive.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Drive.java) · [PinpointLocalization.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalization.java) |
| 炮台与目标 | [Aim.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Aim.java) · [Turret.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Turret.java) |
| 球路与机构 | [Gate.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Gate.java) |
