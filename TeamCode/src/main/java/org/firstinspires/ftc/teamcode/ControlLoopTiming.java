package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 在遥测刷新之间累计周期和执行时间，每轮只更新数值。 */
final class ControlLoopTiming {
    private static final double NANOS_PER_MILLISECOND = 1_000_000.0;

    private long previousStartNanos;
    private long periodSumNanos;
    private long maxPeriodNanos;
    private int periodSamples;
    private long workSumNanos;
    private long maxWorkNanos;
    private int workSamples;

    void record(long startNanos, long endNanos) {
        if (previousStartNanos != 0) {
            long periodNanos = startNanos - previousStartNanos;
            periodSumNanos += periodNanos;
            maxPeriodNanos = Math.max(maxPeriodNanos, periodNanos);
            periodSamples++;
        }
        previousStartNanos = startNanos;

        long workNanos = endNanos - startNanos;
        workSumNanos += workNanos;
        maxWorkNanos = Math.max(maxWorkNanos, workNanos);
        workSamples++;
    }

    void addTelemetry(Telemetry telemetry) {
        if (periodSamples > 0) {
            telemetry.addData("控制周期 平均/峰值 (ms)", "%.1f / %.1f",
                    periodSumNanos / NANOS_PER_MILLISECOND / periodSamples,
                    maxPeriodNanos / NANOS_PER_MILLISECOND);
        }
        if (workSamples > 0) {
            telemetry.addData("控制执行 平均/峰值 (ms)", "%.1f / %.1f",
                    workSumNanos / NANOS_PER_MILLISECOND / workSamples,
                    maxWorkNanos / NANOS_PER_MILLISECOND);
        }
        periodSumNanos = 0;
        maxPeriodNanos = 0;
        periodSamples = 0;
        workSumNanos = 0;
        maxWorkNanos = 0;
        workSamples = 0;
    }
}
