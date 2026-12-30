package org.firstinspires.ftc.teamcode.kinetic;

import java.util.Collections;
import java.util.HashMap;
import java.util.Map;

import com.kinetic.auto.KineticHolonomicController;
import com.kinetic.auto.KineticMecanum;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;
import com.kinetic.auto.KineticTrajectoryGenerator;

import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;

/**
 * Drives with Kinetic: its trajectory (where the robot should be at each moment), its controller (corrects errors) and its wheel math.
 * No hardware here, so the simulation runs the same code. Gains are live on the dashboard under Auto/Controller.
 */
public final class KineticFollower {
    /** TUNE: the target slows down when the robot is this far off it (in), so the robot stays on the drawn path and turns at the drawn place. */
    static final double SLOW_FROM_IN = 1.5;
    /** TUNE: the target waits when the robot is this far off (in), so a blocked robot does not lunge when it comes free. */
    static final double WAIT_FOR_ROBOT_IN = 5.0;
    /** TUNE: odometry and motors are this late (s): the robot corrects from where it will be then. No effect at rest. */
    static final double LEAD_SEC = 0.05;
    /** TUNE: at rest this close (in, deg) the wheels stay off; pushing on would only shake the robot. */
    static final double REST_IN = 0.4;
    static final double REST_DEG = 0.7;
    /** Shorter than this (in) is not a path: hold the end. */
    private static final double MIN_PATH_IN = 0.1;

    private final KineticProject project;
    private final KineticMecanum wheels;
    private final KineticHolonomicController controller;
    private Map<String, KineticPath> drawn = Collections.emptyMap();

    private DriveCommand active;
    private KineticTrajectory trajectory;
    private double clockSec;
    private double pace = 1.0;
    private double lastSec = Double.NaN;
    private Pose2 target;

    public KineticFollower(KineticProject project) {
        this.project = project;
        this.wheels = KineticMecanum.fromProject(project);
        this.controller = new KineticHolonomicController(project.controller);
    }

    /** The paths drawn in the Auto Builder, in this match's alliance frame. */
    public void setPaths(Map<String, KineticPath> paths) {
        drawn = new HashMap<String, KineticPath>(paths);
    }

    /** Wheel powers {front left, front right, back left, back right} for this loop; speeds in in/s and rad/s, field frame. */
    public double[] update(DriveCommand command, Pose2 measured, double vx, double vy, double omega, double nowSec) {
        double dt = Double.isNaN(lastSec) ? 0.02 : Math.max(0.0, nowSec - lastSec);
        lastSec = nowSec;
        if (command.kind == DriveCommand.Kind.ROBOT) {
            active = null;
            trajectory = null;
            target = null;
            return mix(command.forward, command.strafe, command.turn);
        }
        if (isNew(command)) {
            start(command, measured, vx, vy);
        } else if (trajectory != null) {
            clockSec += dt * pace;
        }
        active = command;
        Pose2 pose = new Pose2(measured.x + vx * LEAD_SEC, measured.y + vy * LEAD_SEC, measured.heading + omega * LEAD_SEC);
        KineticTrajectory.State want = wanted(command);
        pace = pace(want, pose);
        want = slowed(want, pace);
        target = new Pose2(want.x, want.y, Math.toRadians(want.rotationDeg));
        if (want.velIn < 1e-6 && Math.abs(want.angVelDeg) < 1e-6 && pose.distanceTo(target) <= REST_IN
                && Angles.distance(pose.heading, target.heading) <= Math.toRadians(REST_DEG)) {
            controller.calculate(want, new double[] {pose.x, pose.y, pose.heading}, dt);     // keeps its error up to date
            return new double[4];
        }
        double[] v = controller.calculate(want, new double[] {pose.x, pose.y, pose.heading}, dt);
        double along = Math.toRadians(want.headingDeg);
        return wheels.fieldRelative(v[0], v[1], v[2], pose.heading, want.accIn * Math.cos(along), want.accIn * Math.sin(along), 0.0);
    }

    /** How fast the target may go on, 0-1: slower while the robot is behind it or beside the path; a robot ahead of it does not count. */
    private static double pace(KineticTrajectory.State want, Pose2 pose) {
        double along = Math.toRadians(want.headingDeg);
        double dx = want.x - pose.x;
        double dy = want.y - pose.y;
        double behind = Math.max(0.0, dx * Math.cos(along) + dy * Math.sin(along));
        double beside = -dx * Math.sin(along) + dy * Math.cos(along);
        double off = Math.hypot(behind, beside);
        return Math.max(0.0, Math.min(1.0, (WAIT_FOR_ROBOT_IN - off) / (WAIT_FOR_ROBOT_IN - SLOW_FROM_IN)));
    }

    /** The same place on the path, passed at this share of the speed. */
    private static KineticTrajectory.State slowed(KineticTrajectory.State s, double share) {
        double[] v = s.toArray();
        v[KineticTrajectory.VEL] *= share;
        v[KineticTrajectory.ANG_VEL] *= share;
        v[KineticTrajectory.ACC] *= share;
        return new KineticTrajectory.State(v);
    }

    /** Forget the move; the next command starts fresh (after a pose reset or a stop). */
    public void reset() {
        active = null;
        trajectory = null;
        target = null;
        controller.reset();
    }

    /** Where the robot should be now; null while the camera steers. */
    public Pose2 target() {
        return target;
    }

    /** Distance (in) from the target at the last update. */
    public double errorIn() {
        return target == null ? 0.0 : controller.lastErrorDistanceIn();
    }

    /** The path being driven, or null. */
    public KineticTrajectory trajectory() {
        return trajectory;
    }

    private boolean isNew(DriveCommand c) {
        if (active == null || active.kind != c.kind) {
            return true;
        }
        switch (c.kind) {
            case LEG:
                return active.leg != c.leg;
            case WAYPOINTS:
                return active.waypoints != c.waypoints;
            default:
                return false;           // HOLD: the target simply moves
        }
    }

    private void start(DriveCommand c, Pose2 pose, double vx, double vy) {
        controller.reset();
        clockSec = 0.0;
        pace = 1.0;
        trajectory = null;
        if (c.kind == DriveCommand.Kind.HOLD) {
            return;
        }
        DrivePath leg = c.leg;
        if (leg == null && (c.waypoints.size() > 1 || c.turnHoldIn > 0.0 || c.turnSettleIn > 0.0)) {
            startCorners(c, pose, vx, vy);
            return;
        }
        if (leg == null) {
            leg = DrivePath.straight(pose, c.pose);
        }
        if (leg.length() < MIN_PATH_IN) {
            return;
        }
        double d = leg.directionAt(0.0);
        double speed = Math.max(0.0, vx * Math.cos(d) + vy * Math.sin(d));
        KineticPath path = leg.fileName() == null ? null : drawn.get(leg.fileName());
        if (path == null) {
            path = KineticLegs.withinReach(KineticLegs.of("move", leg, KineticLegs.limits(project.defaultConstraints, c.motion)), project);
        }
        trajectory = KineticTrajectoryGenerator.generate(KineticLegs.startingAt(path, pose, speed), project);
    }

    /** A planned way round: straight lines through every waypoint, a stop at each corner, turning where the planner's wall check turned. */
    private void startCorners(DriveCommand c, Pose2 pose, double vx, double vy) {
        HeadingProfile way = HeadingProfile.build(pose, c.waypoints, c.pose.heading, c.turnHoldIn, c.turnSettleIn);
        if (way.isEmpty()) {
            return;
        }
        KineticPath path = KineticLegs.withinReach(KineticLegs.corners("move", way, c.pose, KineticLegs.limits(project.defaultConstraints, c.motion)),
                project);
        double d = Math.atan2(way.y(1) - way.y(0), way.x(1) - way.x(0));
        double speed = Math.max(0.0, vx * Math.cos(d) + vy * Math.sin(d));
        trajectory = KineticTrajectoryGenerator.generate(KineticLegs.startingAt(path, pose, speed), project);
    }

    private KineticTrajectory.State wanted(DriveCommand c) {
        if (trajectory == null) {
            return rest(c.pose);
        }
        if (clockSec >= trajectory.totalTimeS()) {
            KineticTrajectory.State end = trajectory.finalState();
            return rest(Pose2.ofDegrees(end.x, end.y, end.rotationDeg));
        }
        return trajectory.sample(clockSec);
    }

    private static KineticTrajectory.State rest(Pose2 p) {
        double[] s = new double[KineticTrajectory.STATE_SIZE];
        s[KineticTrajectory.X] = p.x;
        s[KineticTrajectory.Y] = p.y;
        s[KineticTrajectory.ROTATION] = p.headingDegrees();
        return new KineticTrajectory.State(s);
    }

    /** Robot-centric power (-1..1): forward +, strafe + = left, turn + = counter-clockwise. */
    static double[] mix(double forward, double strafe, double turn) {
        double f = finite(forward);
        double s = finite(strafe);
        double t = finite(turn);
        double[] p = {f - s - t, f + s + t, f + s - t, f - s + t};
        double most = 1.0;
        for (double v : p) {
            most = Math.max(most, Math.abs(v));
        }
        for (int i = 0; i < p.length; i++) {
            p[i] /= most;
        }
        return p;
    }

    private static double finite(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : v;
    }
}
