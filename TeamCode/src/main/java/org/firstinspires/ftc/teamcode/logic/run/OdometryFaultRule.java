package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;

/** The one odometry fault rule of AUTO and TeleOp: too many loops in a row, or too many of the last loops, without a good reading. */
final class OdometryFaultRule {
    /** Which of the last loops were faults (a ring), and how many. */
    private final boolean[] window = new boolean[Run.ODOMETRY_FAULT_WINDOW_LOOPS];
    private int windowNext;
    private int windowFaults;
    /** Loops in a row without a READY Pinpoint. */
    private int faultsInARow;

    /** Once per loop; true = this loop had a fault. */
    void count(boolean faulted) {
        faultsInARow = faulted ? faultsInARow + 1 : 0;
    }

    /** True if the last loop was not READY. */
    boolean faultedNow() {
        return faultsInARow > 0;
    }

    boolean tooManyInARow() {
        return faultsInARow >= Run.ODOMETRY_FAULT_LOOPS;
    }

    /**
     * After {@link #count}: why the odometry is lost, or null. {@code windowMax} 0 = no window rule. One bad read now and then is
     * normal.
     */
    String why(String fault, int windowMax) {
        if (tooManyInARow()) {
            return String.format(Locale.ROOT, "the odometry reports a fault (%s) for %d loops in a row: check the Pinpoint I2C and pod cables",
                    fault, faultsInARow);
        }
        if (windowMax > 0 && faultsInWindow(!fault.isEmpty()) >= windowMax) {
            return String.format(Locale.ROOT, "the odometry reports a fault in %d of the last %d loops (last: %s): check the Pinpoint I2C and pod cables",
                    windowFaults, window.length, fault.isEmpty() ? "READY" : fault);
        }
        return null;
    }

    private int faultsInWindow(boolean faulted) {
        windowFaults += (faulted ? 1 : 0) - (window[windowNext] ? 1 : 0);
        window[windowNext] = faulted;
        windowNext = (windowNext + 1) % window.length;
        return windowFaults;
    }
}
