package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BIOBUZZ TeleOp AUTO", group = "BIOBUZZ")
public final class AutoHandoffTeleOp extends CompetitionTeleOp {
    @Override
    protected boolean useAutoHandoff() {
        return true;
    }
}
