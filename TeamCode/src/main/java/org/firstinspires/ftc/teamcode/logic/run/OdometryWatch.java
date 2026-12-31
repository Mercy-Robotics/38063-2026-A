package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.HeadingCrossCheck;

/**
 * Checks the Pinpoint every loop. A dead Pinpoint keeps its last pose, so a move would never arrive and the robot would push at full
 * speed: the run then stops for good.
 */
final class OdometryWatch {
    private final RouteExecutor run;
    private final HeadingCrossCheck crossCheck =
            new HeadingCrossCheck(Run.HEADING_CROSS_CHECK_DEG, Run.HEADING_CROSS_CHECK_LOOPS, Run.HEADING_CROSS_CHECK_IMU_JUMP_DEG);
    private boolean crossCheckNoteLogged;
    private final OdometryFaultRule rule = new OdometryFaultRule();
    /** True once the odometry showed the start pose after START. */
    boolean startPoseSeen;
    /** True once it failed: zero drive power from then on, and no pose for the TeleOp. */
    boolean failed;

    OdometryWatch(RouteExecutor run) {
        this.run = run;
    }

    /** True if the last loop was not READY. */
    boolean faultedNow() {
        return rule.faultedNow();
    }

    /** Checks this loop; returns why the run must stop, or null. */
    String check(String fault, double sinceStartSec) {
        rule.count(!fault.isEmpty());
        String why = startPoseSeen ? faultWhileRunning(fault) : waitForStartPose(fault, sinceStartSec);
        failed |= why != null;
        return why;
    }

    /** The run has already stopped: a fault that lasts means the stop pose cannot be held either. */
    void checkAfterStop(String fault) {
        rule.count(!fault.isEmpty());
        failed |= rule.tooManyInARow();
    }

    private String faultWhileRunning(String fault) {
        String why = rule.why(fault, run.cfg.odometryFaultWindowMax);
        if (why != null) {
            return why;
        }
        if (fault.isEmpty() && headingsDisagree()) {
            return String.format(Locale.ROOT, "the Pinpoint heading and the hub IMU disagree by %.0f deg: the Pinpoint gyro drifts"
                    + " (moved while it zeroed?) or it restarted; keep hands off after INIT and check the Pinpoint cable",
                    Math.toDegrees(Math.abs(crossCheck.lastDiffRad())));
        }
        return null;
    }

    /** Only a clean read may confirm the start pose; until then the robot gets zero power. */
    private String waitForStartPose(String fault, double sinceStartSec) {
        Pose2 start = run.route.startPose();
        startPoseSeen = fault.isEmpty() && run.pose.distanceTo(start) <= Run.START_POSE_TOL_IN
                && Angles.distance(run.pose.heading, start.heading) <= Math.toRadians(Run.START_POSE_TOL_DEG);
        if (startPoseSeen || sinceStartSec <= Run.START_POSE_CONFIRM_SEC) {
            return null;
        }
        return "the odometry never showed the start pose " + start + " (it says " + run.pose
                + (fault.isEmpty() ? "" : ", " + fault) + "): the Pinpoint did not take it, check its I2C cable";
    }

    private boolean headingsDisagree() {
        boolean disagree = crossCheck.update(run.pose.heading, run.cur.imuYawRad);
        if (!crossCheck.note().isEmpty() && !crossCheckNoteLogged) {
            crossCheckNoteLogged = true;
            run.event(crossCheck.note());
        }
        return disagree;
    }
}
