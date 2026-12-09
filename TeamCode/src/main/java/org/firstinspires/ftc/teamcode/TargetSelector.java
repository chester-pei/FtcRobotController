package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 先使用开局目标，之后根据 Pinpoint 所在半场切换。发射期间沿用当前目标。 */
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
    private final Point openingPoint;
    private Point currentHalf;
    private Point selected;
    private boolean crossedBoundary;

    TargetSelector(Config.OpeningTarget initialTarget) {
        if (initialTarget == Config.OpeningTarget.HIGH) {
            openingPoint = high;
        } else {
            openingPoint = initialTarget == Config.OpeningTarget.LOW || axis == null ? low : null;
        }
        if (!low.isConfigured()) {
            issue = "请配置目标坐标";
        } else if ((axis != null || openingPoint == high) && !high.isConfigured()) {
            issue = "请配置第二目标坐标";
        } else if (axis != null && (!Double.isFinite(boundary) || !Double.isFinite(hysteresis) || hysteresis < 0)) {
            issue = "请配置半场分界坐标和滞回宽度";
        } else {
            issue = null;
        }
        reset();
    }

    void reset() {
        currentHalf = null;
        selected = openingPoint;
        crossedBoundary = false;
    }

    Point update(Pose2D pose, boolean locked) {
        if (issue != null) {
            return null;
        }
        if (axis != null && pose != null) {
            double position = axis == Config.TargetSwitchAxis.X
                    ? pose.getX(DistanceUnit.INCH) : pose.getY(DistanceUnit.INCH);
            if (currentHalf == null) {
                currentHalf = position >= boundary ? high : low;
            } else if (currentHalf == low && position >= boundary + hysteresis) {
                currentHalf = high;
                crossedBoundary = true;
            } else if (currentHalf == high && position < boundary - hysteresis) {
                currentHalf = low;
                crossedBoundary = true;
            }
        }
        // 锁靶只冻结本次目标。车辆所在半场照常更新，锁靶结束后立即应用。
        // 已指定开局目标时，第一次实际跨线后才使用半场目标。
        if (!locked && (selected == null || crossedBoundary)) {
            selected = currentHalf;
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
