# BIOBUZZ · 公开版

查看 A/B 自动和手动程序请选 **公开比赛版**。公开版的调参入口随所在分支提供。

| 用途 | 切换到哪个分支 | 常用文件 |
| --- | --- | --- |
| [**公开比赛版**](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%AF%94%E8%B5%9B%E7%A8%8B%E5%BA%8F) | [`codex/biobuzz-v1`](https://github.com/chester-pei/FtcRobotController/tree/codex/biobuzz-v1) | [程序说明](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/BIOBUZZ.md) · [配置](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config.java) · [手动](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionTeleOp.java) · [自动](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/CompetitionAuto.java) |
| [**测试与调参**](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E6%B5%8B%E8%AF%95%E7%A8%8B%E5%BA%8F) | [`codex/biobuzz-v1`](https://github.com/chester-pei/FtcRobotController/tree/codex/biobuzz-v1)、[`master`](https://github.com/chester-pei/FtcRobotController/tree/master) | [Robot Tuning](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotTuning.java) · [初版 Debug](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RobotDebug.java) |
| [历史版本](https://github.com/chester-pei/FtcRobotController/tree/master/BIOBUZZ/%E5%8E%86%E5%8F%B2%E7%89%88%E6%9C%AC) | [`master`](https://github.com/chester-pei/FtcRobotController/tree/master) | 初版手动、调试与已禁用的自动入口 |

[FTC SDK 示例](https://github.com/chester-pei/FtcRobotController/tree/master/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples)

在 GitHub Desktop 中点击 **Fetch origin**，再从 **Current Branch** 选择上表中的分支。首页所在的 `master` 保留初版源码。浏览链接不会切换本地分支。

## 按文件用途查找

比赛和测试目录都链接到对应分支的原文件。同名文件可能有不同实现，核对分支后再比较参数。

| 分支 | 操作文档 | 主程序 Java | 单元测试 Java | 调参源集 Java | TeamCode |
| --- | --- | --- | --- | --- | --- |
| [`codex/biobuzz-v1`](https://github.com/chester-pei/FtcRobotController/tree/codex/biobuzz-v1) | [程序说明](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/BIOBUZZ.md) | [23 个文件](https://github.com/chester-pei/FtcRobotController/tree/codex/biobuzz-v1/TeamCode/src/main) | — | — | [构建配置](https://github.com/chester-pei/FtcRobotController/blob/codex/biobuzz-v1/TeamCode/build.gradle) |
| [`master`](https://github.com/chester-pei/FtcRobotController/tree/master) | [程序说明](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/BIOBUZZ.md) | [12 个文件](https://github.com/chester-pei/FtcRobotController/tree/master/TeamCode/src/main) | — | — | [构建配置](https://github.com/chester-pei/FtcRobotController/blob/master/TeamCode/build.gradle) |

## 工程与 SDK

| 目录 | 内容 |
| --- | --- |
| [TeamCode](https://github.com/chester-pei/FtcRobotController/tree/master/TeamCode) | 车队程序、资源与模块配置。各版本源码从上表打开。 |
| [FtcRobotController](https://github.com/chester-pei/FtcRobotController/tree/master/FtcRobotController) | SDK 应用、示例及注册入口 |
| [doc](https://github.com/chester-pei/FtcRobotController/tree/master/doc) | 授权资料与图片。车队操作说明随分支提供。 |
| [build.gradle](https://github.com/chester-pei/FtcRobotController/blob/master/build.gradle) · [settings.gradle](https://github.com/chester-pei/FtcRobotController/blob/master/settings.gradle) · [gradle](https://github.com/chester-pei/FtcRobotController/tree/master/gradle) | 项目构建与 Gradle Wrapper |
| [libs](https://github.com/chester-pei/FtcRobotController/tree/master/libs) · [.github](https://github.com/chester-pei/FtcRobotController/tree/master/.github) · [LICENSE](https://github.com/chester-pei/FtcRobotController/blob/master/LICENSE) | 项目依赖、协作模板与许可证 |

[返回首页](https://github.com/chester-pei/FtcRobotController/tree/master)
