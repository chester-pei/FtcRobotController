package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 从连续有效的 Pinpoint 位姿估算场地平移速度，单位为英寸/秒。 */
final class FieldVelocity {
    private Pose2D previousPose;
    private long previousTimeNanos;
    private double x = Double.NaN;
    private double y = Double.NaN;

    void update(Pose2D pose, long now) {
        double dt = (now - previousTimeNanos) * 1e-9;
        if (pose == null || previousPose == null || dt <= 0 || dt > .25) {
            x = Double.NaN;
            y = Double.NaN;
        } else if (dt < .02) {
            // 累积足够的采样间隔后再做差分。
            return;
        } else {
            double sampleX = (pose.getX(DistanceUnit.INCH) - previousPose.getX(DistanceUnit.INCH)) / dt;
            double sampleY = (pose.getY(DistanceUnit.INCH) - previousPose.getY(DistanceUnit.INCH)) / dt;
            double weight = dt / (.06 + dt);
            boolean hadEstimate = isAvailable();
            x = hadEstimate ? x + weight * (sampleX - x) : sampleX;
            y = hadEstimate ? y + weight * (sampleY - y) : sampleY;
        }
        previousPose = pose;
        previousTimeNanos = now;
    }

    boolean isAvailable() {
        return Double.isFinite(x) && Double.isFinite(y);
    }

    double x() {
        return x;
    }

    double y() {
        return y;
    }
}
