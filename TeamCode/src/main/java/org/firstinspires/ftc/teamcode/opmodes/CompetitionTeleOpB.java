package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Config;

@TeleOp(name = "BIOBUZZ TeleOp B", group = "BIOBUZZ")
public final class CompetitionTeleOpB extends CompetitionTeleOp {
    @Override
    protected Config.Opening opening() {
        return Config.Opening.B;
    }
}
