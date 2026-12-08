package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 按 Pinpoint 场地位姿顺序追踪 {X, Y, 航向} 路点。Robot 将计算结果交给 Drive。 */
final class AutoRoute {
    static final class Command {
        final double forward;
        final double left;
        final double turn;

        Command(double forward, double left, double turn) {
            this.forward = forward;
            this.left = left;
            this.turn = turn;
        }
    }

    private static final Command NO_MOTION = new Command(0, 0, 0);
    private final double[][] waypoints = Config.AUTO_WAYPOINTS;
    private int nextWaypoint;
    private boolean done;
    private String status;

    AutoRoute() {
        if (waypoints != null && waypoints.length == 0) {
            done = true;
            status = "未配置 AUTO 路点，原地等待";
        } else if (!settingsValid()) {
            done = true;
            status = "AUTO 路点或控制参数无效";
        } else {
            status = "等待 Pinpoint 位姿";
        }
    }

    Command update(Pose2D pose) {
        if (done) {
            return NO_MOTION;
        }
        if (pose == null) {
            status = "没有有效 Pinpoint 位姿，暂停移动";
            return NO_MOTION;
        }

        double[] waypoint = waypoints[nextWaypoint];
        double dx = waypoint[0] - pose.getX(DistanceUnit.INCH);
        double dy = waypoint[1] - pose.getY(DistanceUnit.INCH);
        double distance = Math.hypot(dx, dy);
        double headingError = AngleUnit.normalizeDegrees(waypoint[2] - pose.getHeading(AngleUnit.DEGREES));
        boolean positionReached = distance <= Config.AUTO_POSITION_TOLERANCE_INCHES;
        if (positionReached && Math.abs(headingError) <= Config.AUTO_HEADING_TOLERANCE_DEGREES) {
            nextWaypoint++;
            done = nextWaypoint == waypoints.length;
            status = done ? "AUTO 路线完成" : "到达路点 " + nextWaypoint + "，准备下一点";
            return NO_MOTION;
        }

        double heading = pose.getHeading(AngleUnit.RADIANS);
        double forward = Math.cos(heading) * dx + Math.sin(heading) * dy;
        double left = -Math.sin(heading) * dx + Math.cos(heading) * dy;
        double max = Config.AUTO_MAX_COMMAND;
        double scale = positionReached ? 0 : Math.min(Config.AUTO_TRANSLATION_GAIN, max / distance);
        double turn = Range.clip(headingError * Config.AUTO_TURN_GAIN, -max, max);
        status = "前往路点 " + (nextWaypoint + 1) + " / " + waypoints.length;
        return new Command(forward * scale, left * scale, turn);
    }

    String status() {
        return status;
    }

    private boolean settingsValid() {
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
