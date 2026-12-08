package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 用同一场地坐标系里的车身位姿和目标点计算炮台角及水平距离。 */
public final class Aim {
    static final class Target {
        final double degrees;
        final double distanceInches;

        private Target(double degrees, double distanceInches) {
            this.degrees = degrees;
            this.distanceInches = distanceInches;
        }
    }

    private static final Target INVALID = new Target(Double.NaN, Double.NaN);

    private Aim() {
    }

    /**
     * 偏移从 Pinpoint 跟踪点量到炮台轴心，单位为英寸，沿车体向前和向左为正。
     * 返回相对车头的角度，逆时针为正；位姿无效或目标与轴心重合时返回 NaN。
     */
    public static double targetDegrees(
            Pose2D pose,
            double targetXInches,
            double targetYInches,
            double turretForwardInches,
            double turretLeftInches
    ) {
        return solve(pose, targetXInches, targetYInches, turretForwardInches, turretLeftInches).degrees;
    }

    static Target solve(
            Pose2D pose,
            double targetXInches,
            double targetYInches,
            double turretForwardInches,
            double turretLeftInches
    ) {
        if (pose == null) {
            return INVALID;
        }

        double heading = pose.getHeading(AngleUnit.RADIANS);
        double fieldDeltaX = targetXInches - pose.getX(DistanceUnit.INCH);
        double fieldDeltaY = targetYInches - pose.getY(DistanceUnit.INCH);
        double cosHeading = Math.cos(heading);
        double sinHeading = Math.sin(heading);

        // 将目标向量转入车体坐标，再减去炮台轴心偏移。
        double forward = cosHeading * fieldDeltaX + sinHeading * fieldDeltaY - turretForwardInches;
        double left = -sinHeading * fieldDeltaX + cosHeading * fieldDeltaY - turretLeftInches;
        double distanceInches = Math.hypot(forward, left);
        if (!Double.isFinite(distanceInches) || distanceInches < 1e-9) {
            return INVALID;
        }

        double angle = Math.toDegrees(Math.atan2(left, forward));
        return new Target(angle >= 180 ? angle - 360 : angle, distanceInches);
    }
}
