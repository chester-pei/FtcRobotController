package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Config;

@Autonomous(name = "BIOBUZZ Auto B", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp AUTO")
public final class CompetitionAutoB extends CompetitionAuto {
    @Override
    protected Config.Opening opening() {
        return Config.Opening.B;
    }
}
