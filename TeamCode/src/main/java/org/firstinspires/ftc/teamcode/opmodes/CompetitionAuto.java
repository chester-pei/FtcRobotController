package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "BIOBUZZ Auto", group = "BIOBUZZ")
@Disabled
public final class CompetitionAuto extends OpMode {
    @Override
    public void init() {
        telemetry.addLine("Autonomous route is pending");
        telemetry.update();
    }

    @Override
    public void loop() {
        // 路线确定后在这里推进自动赛状态，并调用 Robot 的机构接口。
    }
}
