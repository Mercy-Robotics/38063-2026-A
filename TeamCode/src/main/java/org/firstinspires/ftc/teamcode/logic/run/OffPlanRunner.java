package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;

/**
 * Instead of a DRIVE leg whose drawn curve would hit something, because the robot is not where the leg was planned to start: straight to
 * the leg's end, or the planner's way round.
 */
final class OffPlanRunner extends StepRunner {
    /** The leg is checked every this many inches. */
    private static final double CHECK_STEP_IN = 1.0;

    private final Pose2 target;
    private final Mover mover;

    private OffPlanRunner(RouteExecutor run, Pose2 target, DriveCommand command) {
        super(run);
        this.target = target;
        this.mover = new Mover(run, target, command);
        show(RouteExecutor.Phase.DRIVING, "off the plan: a checked way to " + target);
    }

    /** Null if the robot is where the leg was planned from, the leg is clear from here too, or there is no better way. */
    static StepRunner insteadOf(RouteExecutor run, Step.Drive step) {
        if (!run.offPlan()) {
            return null;
        }
        Pose2 here = run.here();
        DrivePath leg = DrivePath.of(here, step);
        Pose2 end = leg.end();
        if (isClear(run, leg)) {
            return null;
        }
        DriveCommand command;
        if (run.closePlanner.legIsSafe(here, end, false)) {
            command = Mover.straightTo(run, end);
        } else {
            ScoringPlanner.Route way = run.checkedWay(end);
            command = way == null || way.waypoints.isEmpty() ? null : Mover.along(run, end, way);
        }
        if (command == null) {
            run.event("not where this leg was planned from, and no checked way to its end " + end + ": the leg runs as drawn");
            return null;
        }
        run.event("not where this leg was planned from, and it would hit something from here: a checked way to its end " + end);
        return new OffPlanRunner(run, end, command);
    }

    private static boolean isClear(RouteExecutor run, DrivePath leg) {
        if (Math.abs(leg.preTurnSignedRadians()) > Math.toRadians(Run.PRE_TURN_MIN_DEG)
                && !run.closePlanner.holdIsSafe(run.here(), run.here().withHeading(leg.headingAt(0.0)))) {
            return false;
        }
        int steps = (int) Math.ceil(leg.length() / CHECK_STEP_IN);
        for (int i = 1; i <= steps; i++) {
            double s = leg.length() * i / steps;
            Point2 p = leg.pointAt(s);
            if (!run.closePlanner.standingPoseFree(new Pose2(p.x, p.y, leg.headingAt(s)))) {
                return false;
            }
        }
        return true;
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        RouteExecutor.spin(out, run.preSpinTps(run.index));
        return mover.tick(out) && endAt(target, mover.timedOut,
                "the checked way did not arrive in time: given up, the route goes on from where the robot is");
    }
}
