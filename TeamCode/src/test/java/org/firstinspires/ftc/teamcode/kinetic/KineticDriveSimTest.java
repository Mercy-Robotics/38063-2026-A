package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;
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
            assertTrue(r.id() + ": drives without odometry: " + w.lastOut.drive.kind, w.lastOut.drive.kind == DriveCommand.Kind.ROBOT
                    || Math.hypot(w.lastIn.speedInS, 0.0) < 1.0 || w.executor.finished());
        }
    }
}
