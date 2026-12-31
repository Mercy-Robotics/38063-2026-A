package org.firstinspires.ftc.teamcode.opmodes.diagnostics.pathtests;

import static com.pedropathing.api.Paths.line;

import java.util.Locale;

import com.kinetic.KineticTestGuard;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GuardedPinpointLocalizer;
import org.firstinspires.ftc.teamcode.hardware.RouteRunnerHardware;
import org.firstinspires.ftc.teamcode.hardware.WheelReadout;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.run.OdometryStop;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * A Pedro path test: drives from (0, 0) to (x, y) and back, facing +y (+x is the robot's right) wherever it is put down.
 * Hold A to drive; letting go, X, B, Back, a blocked robot, lost odometry (AUTO's fault rule), a lost gamepad or a lost Driver
 * Station link stops it. Not in competition mode.
 * If it drifts or does not return to the start, retune {@code pedro/Constants.java}.
 */
abstract class PathTest extends OpMode {
    // Safety stop: a leg takes about 2 s; 60 in is 12 in past the turn-around.
    private static final double LEG_TIMEOUT_SEC = 6.0;
    private static final double MAX_FROM_START_IN = 60.0;
    private static final double RUN_TIMEOUT_SEC = 2.0 * LEG_TIMEOUT_SEC;
    private static final int STOPPED = 9;

    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(0, 0, 90);
    private final Pose turnAround;

    // Path following needs full power, so Kinetic's 0.6 power limit is off here.
    private final KineticTestGuard guard = KineticTestGuard.drive(KineticTestGuard.Tier.HOLD).allowFullDrivePower(true)
            .timeLimit(RUN_TIMEOUT_SEC);
    private WheelReadout wheels;
    private Follower follower;
    private GuardedPinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private OdometryStop odometryStop;
    private long playNanos;
    private Path outbound;
    private Path inbound;
    // 0 = ready, 1 = driving out, 2 = driving back, STOPPED
    private int pathState;
    private long legStartNanos;
    private String stopReason = "";

    /** @param xIn and @param yIn the turn-around point (in) */
    PathTest(double xIn, double yIn) {
        turnAround = poses.of(xIn, yIn, 90);
    }

    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_DRIVE);
        pathState = 0;
        localizer = Constants.guardedLocalizer(hardwareMap);
        follower = Constants.create(hardwareMap, localizer);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
        odometryStop = new OdometryStop();
        follower.setPose(start);
        wheels = new WheelReadout(hardwareMap, true);
        outbound = line(start, turnAround).linear(start, turnAround);
        inbound = line(turnAround, start).linear(turnAround, start);
    }

    @Override
    public void start() {
        playNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();
        if (pathState == STOPPED) {
            follower.update();            // update() is what sends zero power to the wheels
            telemetry.addLine("STOPPED: " + stopReason);
            telemetry.addLine("Press STOP on the Driver Station.");
            telemetry.update();
            return;
        }
        follower.update();
        String lost = odometryStop.check(RouteRunnerHardware.odometryFault(pinpoint, localizer),
                (System.nanoTime() - playNanos) / 1.0e9, false);
        if (lost != null) {
            ActionLog.log("ODOMETRY LOST: " + lost);
            stopReason = "odometry lost, check Pinpoint";
            stopDriving();
            return;
        }
        Pose current = follower.pose();
        DashboardHooks.pose(new Pose2(current.x(), current.y(), current.heading()), Double.NaN, Double.NaN, Double.NaN, 0);
        wheels.send();
        double movedIn = Math.hypot(current.x() - start.x(), current.y() - start.y());
        double legSec = (System.nanoTime() - legStartNanos) / 1.0e9;
        if ((pathState == 1 || pathState == 2) && follower.isBusy() && (legSec > LEG_TIMEOUT_SEC || movedIn > MAX_FROM_START_IN)) {
            stopReason = String.format(Locale.US, "leg %.1f s, %.0f in from start", legSec, movedIn);
            stopDriving();
            return;
        }
        if (pathState == 0 && !startAsked()) {
            return;
        }
        double speed = Math.hypot(follower.velocity().vx, follower.velocity().vy);
        if (guard.mustStop(gamepad1, gamepad2, wheels.largestPower(), speed, follower.velocity().omega)) {
            stopReason = guard.reason();
            stopDriving();
            return;
        }
        // compare with a tape measure
        telemetry.addData("Pose x, y (in)", String.format(Locale.US, "%.1f, %.1f", current.x(), current.y()));
        telemetry.addData("Leg time (s)", String.format(Locale.US, "%.1f", legSec));
        telemetry.update();
        if (pathState < 2 && !follower.isBusy()) {
            follower.follow(pathState == 0 ? outbound : inbound);
            legStartNanos = System.nanoTime();
            pathState++;
        }
    }

    /** True once a person pressed A and the guard let the test start. */
    private boolean startAsked() {
        if (guard.confirmed(gamepad1, gamepad2) && guard.arm()) {
            return true;
        }
        telemetry.addLine("Clear 5 ft around the robot, then HOLD A");
        telemetry.addLine(guard.reason());
        telemetry.update();
        return false;
    }

    private void stopDriving() {
        follower.stop();
        pathState = STOPPED;
    }
}
