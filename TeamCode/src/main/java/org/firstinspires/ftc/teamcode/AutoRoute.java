package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 按 Pinpoint 场地位姿顺序追踪 {X, Y, 航向} 路点。Robot 将计算结果交给 Drive。 */
final class AutoRoute {
    static final class Command {
        double forward;
        double left;
        double turn;

        private Command set(double forward, double left, double turn) {
            this.forward = forward;
            this.left = left;
            this.turn = turn;
            return this;
        }
    }

    // 只供 Robot 在同一轮写入底盘。下一轮会覆写。
    private final Command command = new Command();
    private final double[][] waypoints;
    private int nextWaypoint;
    private String status;

    AutoRoute(double[][] configuredWaypoints) {
        if (configuredWaypoints != null && configuredWaypoints.length == 0) {
            waypoints = configuredWaypoints;
            status = "未配置 AUTO 路点，原地等待";
        } else if (!settingsValid(configuredWaypoints)) {
            waypoints = new double[0][];
            status = "AUTO 路点或控制参数无效";
        } else {
            waypoints = configuredWaypoints;
            status = "等待 Pinpoint 位姿";
        }
    }

    Command update(Pose2D pose) {
        if (nextWaypoint == waypoints.length) {
            return command.set(0, 0, 0);
        }
        if (pose == null) {
            status = "没有有效 Pinpoint 位姿，暂停移动";
            return command.set(0, 0, 0);
        }

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.RADIANS);
        double headingDegrees = pose.getHeading(AngleUnit.DEGREES);
        while (nextWaypoint < waypoints.length) {
            double[] waypoint = waypoints[nextWaypoint];
            double dx = waypoint[0] - x;
            double dy = waypoint[1] - y;
            double distance = Math.hypot(dx, dy);
            double headingError = AngleUnit.normalizeDegrees(waypoint[2] - headingDegrees);
            boolean positionReached = distance <= Config.AUTO_POSITION_TOLERANCE_INCHES;
            if (positionReached && Math.abs(headingError) <= Config.AUTO_HEADING_TOLERANCE_DEGREES) {
                nextWaypoint++;
                continue;
            }

            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);
            double forward = cosHeading * dx + sinHeading * dy;
            double left = -sinHeading * dx + cosHeading * dy;
            double max = Config.AUTO_MAX_COMMAND;
            double scale = positionReached ? 0 : Math.min(Config.AUTO_TRANSLATION_GAIN, max / distance);
            double turn = Range.clip(headingError * Config.AUTO_TURN_GAIN, -max, max);
            status = null;
            return command.set(forward * scale, left * scale, turn);
        }

        status = "AUTO 路线完成";
        return command.set(0, 0, 0);
    }

    String status() {
        return status == null ? "前往路点 " + (nextWaypoint + 1) + " / " + waypoints.length : status;
    }

    private static boolean settingsValid(double[][] waypoints) {
        if (waypoints == null || !positiveFinite(Config.AUTO_TRANSLATION_GAIN)
                || !positiveFinite(Config.AUTO_TURN_GAIN) || !positiveFinite(Config.AUTO_MAX_COMMAND)
                || Config.AUTO_MAX_COMMAND > 1 || !positiveFinite(Config.AUTO_POSITION_TOLERANCE_INCHES)
                || !positiveFinite(Config.AUTO_HEADING_TOLERANCE_DEGREES)
                || Config.AUTO_HEADING_TOLERANCE_DEGREES > 180) {
            return false;
        }
        for (double[] point : waypoints) {
            if (point == null || point.length != 3 || !Double.isFinite(point[0])
                    || !Double.isFinite(point[1]) || !Double.isFinite(point[2])) {
                return false;
            }
        }
        return true;
    }

    private static boolean positiveFinite(double value) {
        return Double.isFinite(value) && value > 0;
    }
}
