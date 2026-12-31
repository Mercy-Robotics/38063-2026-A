package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import com.kinetic.auto.KineticMecanum;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RouteWorld;
import org.junit.Test;

/** Runs the Auto Builder routes with Kinetic's follower on the simulated mecanum robot (lag, dead zone, old poses). */
public class KineticDriveSimTest {
    /** Slower than the measured robot, and as measured. */
    private static final double[] TOP_SHARE = {1.0, 1.2};

    /** Both alliances, both park ends. */
    static List<AutoRoute> routes() {
        KineticRoutes k = KineticRoutesTest.shipped();
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute red : k.all()) {
            AutoRoute other = k.withParkSide(red, RouteCatalog.PLANNED_PARK_SIDE.other());
            for (Alliance a : Alliance.values()) {
                out.add(red.forAlliance(a));
                if (other != null) {
                    out.add(other.forAlliance(a));
                }
            }
        }
        return out;
    }

    static RouteWorld world(AutoRoute r, double topShare) {
        KineticRoutes k = KineticRoutesTest.shipped();
        RouteWorld w = new RouteWorld(r.analyze());
        KineticFollower f = new KineticFollower(k.project);
        f.setPaths(k.pathsFor(r.alliance()));
        w.wheelDrive = (cmd, pose, vx, vy, omega, now) -> f.update(cmd, pose, vx, vy, omega, now);
        w.realisticDrive = true;
        w.realTopShare = topShare;
        return w;
    }

    private static boolean parked(RouteWorld w) {
        return w.executor.finished() && w.inLoadingZone() && w.t <= GameRules.AUTO_DURATION_SEC + 2 * RouteWorld.DT;
    }

    private static String line(AutoRoute r, RouteWorld w, double top) {
        return String.format(Locale.ROOT, "%-34s %-4s top %.1f end %5.2f plan %5.2f held %d shots %d clip=%s problems=%s", r.id(), r.alliance(), top, w.t,
                w.plan.totalSeconds(), w.balls, w.shotTimes.size(), w.clipTicks > 0 ? w.clipTicks + " " + w.firstClip : "-", w.executor.failures());
    }

    @Test
    public void theCheckerAcceptsEveryDrawnRoute() {
        StringBuilder bad = new StringBuilder();
        for (AutoRoute r : routes()) {
            for (Issue i : RouteValidator.check(r)) {
                if (i.isError()) {
                    bad.append(r.id()).append('/').append(r.alliance()).append(": ").append(i).append('\n');
                }
            }
        }
        assertTrue(bad.toString(), bad.length() == 0);
    }

    /** The partner tips when planned: every shot of the plan is fired and the robot parks in time without touching anything. */
    @Test
    public void everyRouteRunsAsPlanned() {
        StringBuilder bad = new StringBuilder();
        for (AutoRoute r : routes()) {
            for (double top : TOP_SHARE) {
                RouteWorld w = world(r, top);
                if (!Double.isNaN(r.partnerTipSec())) {
                    w.partnerTipAt = r.partnerTipSec();
                }
                w.runUntilFinished(31.0);
                String line = line(r, w, top);
                System.out.println(line);
                if (!parked(w) || w.clipTicks > 0 || !w.executor.failures().isEmpty() || w.shotTimes.size() != w.plan.pollenShot()
                        || w.maxHeld > GameRules.POLLEN_CAPACITY || w.shotsAtDownCell > 0 || w.badShots > 0) {
                    bad.append(line).append('\n');
                }
            }
        }
        assertTrue(bad.toString(), bad.length() == 0);
    }

    /** The follower gets a turn only every 40 ms, as in the slower loops of the hub logs: still as planned, touching nothing. */
    @Test
    public void everyRouteRunsWithSlowLoops() {
        StringBuilder bad = new StringBuilder();
        for (AutoRoute r : routes()) {
            for (double top : TOP_SHARE) {
                RouteWorld w = world(r, top);
                RouteWorld.WheelDrive every = w.wheelDrive;
                double[][] kept = new double[1][];
                int[] loop = {0};
                w.wheelDrive = (cmd, pose, vx, vy, omega, now) -> {
                    if (loop[0]++ % 2 == 0) {
                        kept[0] = every.powers(cmd, pose, vx, vy, omega, now);
                    }
                    return kept[0];
                };
                if (!Double.isNaN(r.partnerTipSec())) {
                    w.partnerTipAt = r.partnerTipSec();
                }
                w.runUntilFinished(31.0);
                if (!parked(w) || w.clipTicks > 0 || w.shotTimes.size() != w.plan.pollenShot() || w.shotsAtDownCell > 0) {
                    bad.append("slow ").append(line(r, w, top)).append('\n');
                }
            }
        }
        assertTrue(bad.toString(), bad.length() == 0);
    }

    /** The friction power (kStatic) and the acceleration power (kA) of the settings reach the wheels: Kinetic drops both when kV is 0. */
    @Test
    public void theFrictionAndAccelerationPowersCount() {
        KineticProject p = KineticRoutesTest.shipped().project;
        KineticMecanum wheels = KineticMecanum.fromProject(p);
        double steady = wheels.robotRelative(1.0, 0.0, 0.0, 0.0, 0.0, 0.0)[0];
        assertTrue("friction power: " + steady, steady > p.controller.kStatic);
        assertTrue("acceleration power", wheels.robotRelative(1.0, 0.0, 0.0, 100.0, 0.0, 0.0)[0] > steady + 0.1);
    }

    /** No partner tip at all: the robot gives up, takes the no-tip steps and still parks. */
    @Test
    public void everyRouteParksWhenNobodyTips() {
        StringBuilder bad = new StringBuilder();
        for (AutoRoute r : routes()) {
            if (Double.isNaN(r.partnerTipSec())) {
                continue;
            }
            RouteWorld w = world(r, 1.0);
            w.runUntilFinished(31.0);
            String line = "no tip " + line(r, w, 1.0);
            System.out.println(line);
            if (!parked(w) || w.clipTicks > 0 || w.shotsAtDownCell > 0 || w.maxHeld > GameRules.POLLEN_CAPACITY) {
                bad.append(line).append('\n');
            }
        }
        assertTrue(bad.toString(), bad.length() == 0);
    }

    /** A tip just before the give-up time: the late branch still parks. */
    @Test
    public void everyRouteParksAfterALateTip() {
        StringBuilder bad = new StringBuilder();
        for (AutoRoute r : routes()) {
            RouteAnalysis plan = r.analyze();
            double giveUp = Double.NaN;
            for (RouteAnalysis.StepInfo s : plan.steps()) {
                if (s.step instanceof Step.WaitForTip) {
                    giveUp = ((Step.WaitForTip) s.step).giveUpSec();
                }
            }
            if (Double.isNaN(giveUp)) {
                continue;
            }
            RouteWorld w = world(r, 1.0);
            w.partnerTipAt = giveUp - 1.5;
            w.runUntilFinished(31.0);
            String line = "late " + line(r, w, 1.0);
            System.out.println(line);
            if (!parked(w) || w.clipTicks > 0 || w.shotsAtDownCell > 0 || w.maxHeld > GameRules.POLLEN_CAPACITY) {
                bad.append(line).append('\n');
            }
        }
        assertTrue(bad.toString(), bad.length() == 0);
    }

    /** Dead odometry: the wheels must stop, never follow a path blind. */
    @Test
    public void deadOdometryStopsTheRobot() {
        for (AutoRoute r : routes()) {
            RouteWorld w = world(r, 1.0);
            w.odometryDeadFrom = 5.0;
            w.runFor(8.0);
            DriveCommand d = w.lastOut.drive;
            assertTrue(r.id() + ": stopped for the odometry: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("odometry"));
            assertTrue(r.id() + ": drives without odometry: " + d, d.kind == DriveCommand.Kind.ROBOT
                    && d.forward == 0.0 && d.strafe == 0.0 && d.turn == 0.0);
        }
    }

    /** The simulated robot: runner and follower get the same pose reading, 3 loops old (RouteWorld's REAL_LAG_TICKS). */
    @Test
    public void theRunnerAndTheFollowerSeeTheSameOldPose() {
        RouteWorld w = world(routes().get(0), 1.0);
        RouteWorld.WheelDrive every = w.wheelDrive;
        Pose2[] follower = new Pose2[1];
        w.wheelDrive = (cmd, pose, vx, vy, omega, now) -> {
            follower[0] = pose;
            return every.powers(cmd, pose, vx, vy, omega, now);
        };
        List<Pose2> truth = new ArrayList<Pose2>();
        for (int i = 0; i < 500; i++) {
            truth.add(w.pose());
            w.tick();
            assertSame("loop " + i, w.lastIn.pose, follower[0]);
            if (i >= 3) {
                assertEquals("x in loop " + i, truth.get(i - 3).x, w.lastIn.pose.x, 1e-9);
                assertEquals("y in loop " + i, truth.get(i - 3).y, w.lastIn.pose.y, 1e-9);
            }
        }
        assertTrue("test premise: it drove", truth.get(0).distanceTo(w.pose()) > 6.0);
    }

    /** A planned way round the HIVE: through every corner, turning where the planner's wall check turned, ending on the pose. */
    @Test
    public void aMoveWithCornersGoesThroughThemAll() {
        Pose2 from = Pose2.ofDegrees(40.0, 100.0, 140.0);
        Pose2 to = Pose2.ofDegrees(27.0, 112.0, 80.0);
        List<double[]> points = Arrays.asList(new double[] {32.0, 100.0}, new double[] {to.x, to.y});
        for (double[] holdSettle : new double[][] {{0.0, 0.0}, {3.0, 4.0}}) {
            KineticFollower f = new KineticFollower(KineticRoutesTest.shipped().project);
            f.update(DriveCommand.waypoints(points, to, holdSettle[0], holdSettle[1], null), from, 0.0, 0.0, 0.0, 0.0);
            HeadingProfile way = HeadingProfile.build(from, points, to.heading, holdSettle[0], holdSettle[1]);
            KineticTrajectory t = f.trajectory();
            double nearest = Double.POSITIVE_INFINITY;
            for (int i = 0; i < t.size(); i++) {
                KineticTrajectory.State s = t.state(i);
                nearest = Math.min(nearest, Math.hypot(s.x - 32.0, s.y - 100.0));
                Pose2 planned = way.poseAt(s.distIn);
                assertEquals("x at " + s.distIn, planned.x, s.x, 0.1);
                assertEquals("y at " + s.distIn, planned.y, s.y, 0.1);
                assertEquals("heading at " + s.distIn, 0.0, Math.toDegrees(Angles.error(planned.heading, Math.toRadians(s.rotationDeg))), 1.0);
            }
            assertEquals("the corner", 0.0, nearest, 0.05);
            assertEquals(to.x, t.finalState().x, 1e-6);
            assertEquals(to.y, t.finalState().y, 1e-6);
            assertEquals(to.headingDegrees(), t.finalState().rotationDeg, 1e-6);
        }
    }

    /** Blocked and pushed 8 in on the way to a shooting pose: the planner's way round has a corner, and the AUTO goes on. */
    @Test
    public void aRobotPushedOffItsWayToAShotDrivesTheWayRound() {
        int runs = 0;
        for (AutoRoute r : routes()) {
            if (!r.id().equals("partner_shoot_flower_park")) {
                continue;
            }
            RouteWorld w = world(r, 1.0);
            w.partnerTipAt = r.partnerTipSec();
            boolean corners = false;
            double legSince = Double.NaN;
            boolean pushed = false;
            while (w.t < 31.0 && !w.executor.finished()) {
                w.tick();
                List<Step> steps = w.executor.route().steps();
                int i = w.executor.stepIndex();
                boolean toShot = w.lastOut.status.phase == RouteExecutor.Phase.MOVING
                        || w.lastOut.status.phase == RouteExecutor.Phase.DRIVING && i + 1 < steps.size() && steps.get(i + 1) instanceof Step.Shoot;
                if (toShot && Double.isNaN(legSince)) {
                    legSince = w.t;
                }
                if (toShot && !pushed && w.t - legSince >= 1.2) {
                    pushed = true;
                    w.x += r.alliance() == Alliance.RED ? -8.0 : 8.0;
                }
                w.frozen = pushed && toShot;
                corners |= w.lastOut.drive.kind == DriveCommand.Kind.WAYPOINTS && w.lastOut.drive.waypoints.size() > 1;
            }
            String line = "pushed " + line(r, w, 1.0);
            System.out.println(line);
            assertTrue("a way with corners: " + line, corners);
            assertTrue(line, w.executor.finished() && w.clipTicks == 0);
            runs++;
        }
        assertTrue("no route tested", runs > 0);
    }
}
