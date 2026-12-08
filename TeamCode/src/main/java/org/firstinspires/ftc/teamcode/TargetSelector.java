package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 根据 Pinpoint 场地坐标选择半场目标。一次放球打开 Gate 后暂时锁住选点。 */
final class TargetSelector {
    static final class Point {
        final double x;
        final double y;
        final String label;

        Point(double x, double y, String label) {
            this.x = x;
            this.y = y;
            this.label = label;
        }

        boolean isConfigured() {
            return Double.isFinite(x) && Double.isFinite(y);
        }
    }

    private final Config.TargetSwitchAxis axis = Config.TARGET_SWITCH_AXIS;
    private final double boundary = Config.TARGET_SWITCH_BOUNDARY_INCHES;
    private final double hysteresis = Config.TARGET_SWITCH_HYSTERESIS_INCHES;
    private final Point low = new Point(Config.TARGET_X_INCHES, Config.TARGET_Y_INCHES,
            axis == null ? "固定目标" : "低坐标半场目标");
    private final Point high = new Point(Config.TARGET_HIGH_X_INCHES, Config.TARGET_HIGH_Y_INCHES, "高坐标半场目标");
    private final String issue;
    private Point selected;

    TargetSelector() {
        if (!low.isConfigured()) {
            issue = "请配置目标坐标";
        } else if (axis != null && (!high.isConfigured() || !Double.isFinite(boundary)
                || !Double.isFinite(hysteresis) || hysteresis < 0)) {
            issue = "请配置第二目标、半场分界坐标和滞回宽度";
        } else {
            issue = null;
        }
    }

    Point update(Pose2D pose, boolean locked) {
        if (issue != null) {
            return null;
        }
        if (axis == null) {
            selected = low;
        } else if (pose != null && !locked) {
            double position = axis == Config.TargetSwitchAxis.X
                    ? pose.getX(DistanceUnit.INCH) : pose.getY(DistanceUnit.INCH);
            if (selected == null) {
                selected = position >= boundary ? high : low;
            } else if (selected == low && position >= boundary + hysteresis) {
                selected = high;
            } else if (selected == high && position < boundary - hysteresis) {
                selected = low;
            }
        }
        return selected;
    }

    String status() {
        if (issue != null) {
            return issue;
        }
        return selected == null ? "等待定位选择半场目标" : selected.label;
    }
}
