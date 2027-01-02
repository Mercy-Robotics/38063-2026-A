package org.firstinspires.ftc.teamcode.opmodes.teleop;

import java.util.function.BooleanSupplier;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.logic.driving.FieldCentric;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/** BioBuzzRobot's small rules without hardware, so unit tests can check them. Sticks are {forward, strafe (+ = left), turn (+ = ccw), push}. */
final class TeleOpRules {
    private TeleOpRules() {
    }

    // ---- alliance

    /** A stick pushed less than this is at rest for the alliance choice: pressing a stick in tilts it a little. */
    static final double STICK_AT_REST = 0.2;
    static final String STOP_TO_CHOOSE_LINE = "Stop to change the alliance";

    /** Both sticks at rest and, if the odometry can tell, no motion (in/s, rad/s). */
    static boolean standsStill(double stickSize, boolean motionKnown, double speedInS, double omegaRadS) {
        return stickSize <= STICK_AT_REST && (!motionKnown || Math.abs(speedInS) <= BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_IN_S
                && Math.abs(omegaRadS) <= Math.toRadians(BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_DEG_S));
    }

    /** Top of the screen while nobody chose the alliance. PLAY still works: a team must be able to drive. */
    static String[] allianceNotChosen(Alliance used, boolean afterPlay) {
        return new String[]{">>> ALLIANCE NOT CHOSEN <<<",
                afterPlay ? "Drives as " + used + ". To choose hold " + Controls.ALLIANCE_HOLD_BUTTON.shortLabel() + " and" : "PLAY now drives as " + used,
                Controls.ALLIANCE_RED_BUTTON.label() + ": RED, " + Controls.ALLIANCE_BLUE_BUTTON.label() + ": BLUE"};
    }

    // ---- sticks

    /** Factor for a stick of size {@code mag}: 0 inside the dead zone {@code db}, then stretched back to 0..1 (no jump, never 0/0). */
    static double deadbandScale(double mag, double db) {
        return mag <= db || mag < 1e-9 ? 0.0 : (mag - db) / (1.0 - db) / mag;
    }

    /** Turns the stick push into the robot frame for field-centric drive, in place. {@code headingFromUpRad} is measured from "stick up". */
    static void rotateToField(double[] sticks, double headingFromUpRad) {
        // stick right = -strafe because strafe + is LEFT
        FieldCentric.Push push = FieldCentric.toRobotFrame(-sticks[1], sticks[0], headingFromUpRad);
        sticks[0] = push.forward;
        sticks[1] = -push.right;
    }

    /**
     * True = turn the sticks field-centric. Never once the odometry is lost: its heading may be wrong, and a wrong heading pushes the
     * robot the wrong way. Robot-centric needs no sensor.
     */
    static boolean fieldCentricSticks(boolean fieldCentric, boolean assistDriving, boolean pinpointLost, boolean odometryLost) {
        return fieldCentric && !assistDriving && !pinpointLost && !odometryLost;
    }

    /** {@link #driveFirst} in place. Call after {@link #rotateToField}, so the wheels never get more than full power. */
    static void mixTurn(double[] sticks, double minTurn) {
        double[] mixed = driveFirst(sticks[0], sticks[1], sticks[2], minTurn);
        sticks[0] = mixed[0];
        sticks[1] = mixed[1];
        sticks[2] = mixed[2];
    }

    /**
     * Forward, strafe, turn (each -1..1) that fit the wheels (|f| + |s| + |t| at most 1): the drive keeps its power, the turn gets what
     * is left but at least {@code minTurn} (0-1) of its stick. minTurn 1 = the wheels scale everything down alike.
     */
    static double[] driveFirst(double f, double s, double t, double minTurn) {
        double drive = Math.abs(f) + Math.abs(s);
        double sum = drive + Math.abs(t);
        if (sum <= 1.0 || minTurn >= 1.0) {
            return new double[]{f, s, t};
        }
        double turn = Math.min(Math.abs(t), Math.max(minTurn * Math.abs(t), 1.0 - drive));
        double d = drive > 1e-9 ? Math.min(1.0, (1.0 - turn) / drive) : 0.0;
        return new double[]{f * d, s * d, Math.copySign(turn, t)};
    }

    /**
     * The heading for field-centric drive (rad): the one set by AUTO or the View hold, else odometry's (it starts facing away from the
     * driver). The camera never changes it, so an auto-shoot cannot turn the driver's "up".
     */
    static double driveHeadingRad(Pose2 odom, FieldPoseEstimator est) {
        if (odom == null) {
            return Double.NaN;
        }
        return est.driveHeadingKnown() ? est.driveHeading() : odom.heading;
    }

    /** The "Sticks" line: what the sticks really do now. {@code legacy} = the backup drive; {@code assistDriving} = an assist drives. */
    static String sticksLine(boolean legacy, boolean fieldCentric, boolean assistDriving, boolean headingKnown, boolean pinpointLost,
                             Button modeButton, Button headingButton, Button slowButton) {
        if (legacy) {
            return "robot-centric, LEGACY (" + slowButton.shortLabel() + " slow)";
        }
        if (!fieldCentric) {
            return "robot (" + modeButton.shortLabel() + " field)";
        }
        if (assistDriving) {
            return "robot-centric (assist)";
        }
        if (pinpointLost) {
            return "robot-centric: Pinpoint NOT READY";
        }
        return headingKnown ? "FIELD (" + modeButton.shortLabel() + " robot)" : "FIELD; hold " + headingButton.shortLabel() + ": set heading";
    }

    // ---- assists

    /**
     * True = skip the slow hub IMU read this loop: auto-aim aligns or feeds and the heading follows the Pinpoint. {@code imuNeeded} =
     * the heading may follow the IMU (HUB_IMU, or the gyros disagreed).
     */
    static boolean skipImuRead(AutoShootController.State prev, boolean imuNeeded) {
        return (prev == AutoShootController.State.ALIGN || prev == AutoShootController.State.FEED) && !imuNeeded;
    }

    /**
     * Auto-score: the intake runs IN only while the feeder feeds, to push the POLLEN aboard to it. Otherwise off, so the robot never
     * holds more than 4 (a loose POLLEN under the intake while it feeds is a small G407 risk).
     */
    static boolean autoScoreIntakeOn(AutoShootController.Outputs out) {
        return out != null && out.state == AutoShootController.State.FEED && out.feederOn;
    }

    /** A button held while {@code busy} is blocked until it is let go, so its feature never starts by itself when busy ends. */
    static boolean blockedUntilRelease(boolean held, boolean wasBlocked, boolean busy) {
        return held && (wasBlocked || busy);
    }

    /** True while the FLOWER assist drives or its shovel may still be in a FLOWER. {@code fa} null = never. */
    static boolean flowerBusy(FlowerAssist fa) {
        return fa != null && (fa.driving() || fa.waitingToStow() || fa.state() == FlowerAssist.State.HAND || fa.handOutNow());
    }

    /**
     * After a failed loop. Each part runs even if one before it throws. The shovel is stowed only if it cannot be in a FLOWER; if that
     * check throws, it stays where it is.
     */
    static void afterLoopError(BooleanSupplier shovelMayBeInFlower, Runnable stowShovel, Runnable... parts) {
        attempt(() -> {
            if (!shovelMayBeInFlower.getAsBoolean()) {
                stowShovel.run();
            }
        });
        for (Runnable part : parts) {
            attempt(part);
        }
    }

    private static void attempt(Runnable part) {
        try {
            part.run();
        } catch (RuntimeException ignored) {
            // the next part still runs
        }
    }

    /** True if an AprilTag reset keeps the robot still: auto-score holds no PLANNED field spot (that spot would move with the reset). */
    static boolean tagResetKeepsHold(AutoShootController.Outputs out) {
        return out == null || out.driveMode != AutoShootController.DriveMode.HOLD || out.holdInPlace;
    }
}
