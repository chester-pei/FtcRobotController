package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 保留最近一次放球的指令事件，避免遥测刷新时漏掉过渡阶段。 */
final class ShotTiming {
    private static final class Sample {
        final long timeNanos;
        final double fieldVx;
        final double fieldVy;
        final double targetDegrees;
        final double commandedDegrees;
        final double shaftRpm;

        Sample(long timeNanos, FieldVelocity velocity, double targetDegrees, double commandedDegrees, double shaftRpm) {
            this.timeNanos = timeNanos;
            fieldVx = velocity == null ? Double.NaN : velocity.x();
            fieldVy = velocity == null ? Double.NaN : velocity.y();
            this.targetDegrees = targetDegrees;
            this.commandedDegrees = commandedDegrees;
            this.shaftRpm = shaftRpm;
        }

        void addTelemetry(Telemetry telemetry, String label, long acceptedNanos) {
            telemetry.addData(label, "+%.0f ms | X/Y %.1f / %.1f in/s | 目标/指令 %.1f / %.1f° | 实测 %.0f RPM",
                    (timeNanos - acceptedNanos) / 1_000_000.0, fieldVx, fieldVy, targetDegrees, commandedDegrees, shaftRpm);
        }
    }

    private FieldVelocity velocity;
    private double targetDegrees = Double.NaN;
    private double commandedDegrees = Double.NaN;
    private Sample accepted;
    private Sample gateOpened;
    private Sample feedingStarted;

    void setFrame(FieldVelocity velocity, double targetDegrees, double commandedDegrees) {
        this.velocity = velocity;
        this.targetDegrees = targetDegrees;
        this.commandedDegrees = commandedDegrees;
    }

    void accept(long now, double shaftRpm) {
        accepted = sample(now, shaftRpm);
        gateOpened = null;
        feedingStarted = null;
    }

    void openGate(long now, double shaftRpm) {
        gateOpened = sample(now, shaftRpm);
    }

    void feed(long now, double shaftRpm) {
        feedingStarted = sample(now, shaftRpm);
    }

    void addTelemetry(Telemetry telemetry) {
        if (accepted == null) {
            return;
        }
        accepted.addTelemetry(telemetry, "上次放球 · 受理 R2", accepted.timeNanos);
        if (gateOpened != null) {
            gateOpened.addTelemetry(telemetry, "上次放球 · 下发开门", accepted.timeNanos);
        }
        if (feedingStarted != null) {
            feedingStarted.addTelemetry(telemetry, "上次放球 · 开始送料", accepted.timeNanos);
        }
    }

    private Sample sample(long now, double shaftRpm) {
        return new Sample(now, velocity, targetDegrees, commandedDegrees, shaftRpm);
    }
}
