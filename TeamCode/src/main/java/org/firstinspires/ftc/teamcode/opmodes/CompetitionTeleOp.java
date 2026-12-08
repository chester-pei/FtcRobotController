package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public final class CompetitionTeleOp extends OpMode {
    private Robot robot;
    private boolean previousFrontLockButton;
    private boolean previousShootButton;
    private boolean intakeButtonArmed;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        init_loop();
    }

    @Override
    public void init_loop() {
        robot.updateLocalization();
        showStatus();
    }

    @Override
    public void start() {
        // 开赛前一直按住右肩键时，先松开，再按下才会切换。
        previousFrontLockButton = gamepad1.right_bumper;
        // START 前已按住的发射或吸取键，须松开后才接受新操作。
        previousShootButton = gamepad1.a;
        intakeButtonArmed = !gamepad1.left_bumper;
        robot.beginMatch();
    }

    @Override
    public void loop() {
        boolean frontLockButton = gamepad1.right_bumper;
        boolean toggleFrontLock = frontLockButton && !previousFrontLockButton;
        previousFrontLockButton = frontLockButton;
        boolean shootButton = gamepad1.a;
        boolean shootPressedEdge = shootButton && !previousShootButton;
        previousShootButton = shootButton;
        boolean intakeButton = gamepad1.left_bumper;
        if (!intakeButton) {
            intakeButtonArmed = true;
        }

        robot.updateLocalization();
        // 底盘接口的正方向依次为前、左、逆时针。
        robot.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        robot.updateMatchTurret(toggleFrontLock);
        robot.updateMatchMechanisms(shootPressedEdge, intakeButtonArmed && intakeButton);
        showStatus();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void showStatus() {
        telemetry.addData("Gamepad 1", "Left stick: drive | Right stick: turn | RB: auto/front lock");
        telemetry.addData("Gamepad 1 mechanisms", "A: spin up and shoot | Hold LB: intake");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
