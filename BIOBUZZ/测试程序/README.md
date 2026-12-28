# 测试程序 · 公开版调试与标定

[仓库首页](https://github.com/chester-pei/FtcRobotController/tree/master)　/　[项目目录](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ)　·　[比赛程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%AF%94%E8%B5%9B%E7%A8%8B%E5%BA%8F)　·　[测试程序](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%B5%8B%E8%AF%95%E7%A8%8B%E5%BA%8F)　·　[历史版本](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E5%8E%86%E5%8F%B2%E7%89%88%E6%9C%AC)

## 公开比赛版 · 参数标定

[`codex/biobuzz-v1`](https://github.com/chester-pei/FtcRobotController/tree/codex/biobuzz-v1)　·　[程序说明](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/BIOBUZZ.md)　·　[Config.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config.java)

| 用途 | 驾驶站名称 | 类型 | 入口源码 |
| --- | --- | --- | --- |
| 整车标定 | Robot Tuning | TeleOp | [RobotTuning.java](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotTuning.java) |

## 初版 · 独立调试和标定

[`master`](https://github.com/chester-pei/FtcRobotController/tree/master)　·　[程序说明](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/BIOBUZZ.md)　·　[Config.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config.java)

| 用途 | 驾驶站名称 | 类型 | 入口源码 |
| --- | --- | --- | --- |
| 整车调试 | BIOBUZZ Debug | TeleOp | [RobotDebug.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotDebug.java) |
| 整车标定 | Robot Tuning | TeleOp | [RobotTuning.java](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotTuning.java) |

这两个公开分支都没有单独的 TeamCode 单元测试源集。[FTC SDK 示例](https://github.com/chester-pei/FtcRobotController/tree/master/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples)单独存放。
