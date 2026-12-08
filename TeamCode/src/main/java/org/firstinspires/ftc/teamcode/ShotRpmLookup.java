package org.firstinspires.ftc.teamcode;

/** 每行是实测靶距（英寸）及对应的飞轮轴转速（RPM）。 */
final class ShotRpmLookup {
    private static final double[][] NO_POINTS = new double[0][];

    private final boolean enabled;
    private final double[][] points;
    private final String status;

    ShotRpmLookup(double[][] points, double maxRpm) {
        enabled = points == null || points.length != 0;
        if (!enabled) {
            this.points = NO_POINTS;
            status = "距离表为空，使用固定转速";
            return;
        }

        String issue = findConfigurationIssue(points, maxRpm);
        if (issue != null) {
            this.points = NO_POINTS;
            status = issue;
            return;
        }

        this.points = new double[points.length][];
        for (int i = 0; i < points.length; i++) {
            this.points[i] = points[i].clone();
        }
        status = "距离转速表就绪，标定点 " + points.length + " 个";
    }

    boolean isEnabled() {
        return enabled;
    }

    String status() {
        return status;
    }

    double rpmForDistance(double distanceInches) {
        if (points.length == 0 || !positiveFinite(distanceInches)) {
            return Double.NaN;
        }

        // 超出标定区间时，使用最近的已测端点转速。
        if (distanceInches <= points[0][0]) {
            return points[0][1];
        }
        for (int i = 1; i < points.length; i++) {
            double[] upper = points[i];
            if (distanceInches <= upper[0]) {
                double[] lower = points[i - 1];
                double fraction = (distanceInches - lower[0]) / (upper[0] - lower[0]);
                return lower[1] + fraction * (upper[1] - lower[1]);
            }
        }
        return points[points.length - 1][1];
    }

    private static String findConfigurationIssue(double[][] points, double maxRpm) {
        if (points == null || points.length < 2) {
            return "距离转速表至少需要两个标定点";
        }
        if (!positiveFinite(maxRpm)) {
            return "请设置有效的飞轮转速上限，再使用距离转速表";
        }

        double lastDistance = 0;
        for (int i = 0; i < points.length; i++) {
            double[] point = points[i];
            if (point == null || point.length != 2 || !positiveFinite(point[0])
                    || point[0] <= lastDistance || !positiveFinite(point[1]) || point[1] > maxRpm) {
                return "距离转速表第 " + (i + 1) + " 行无效：距离须递增，转速须为正且不超过上限";
            }
            lastDistance = point[0];
        }
        return null;
    }

    private static boolean positiveFinite(double value) {
        return Double.isFinite(value) && value > 0;
    }
}
