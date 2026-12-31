package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.position.PoseGuard;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShootWorld;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/** TeleOp's odometry stop: AUTO's fault rule behind the same pose guard, with a simulated Pinpoint. */
public class OdometryStopTest {
    private static final double DT = ShootWorld.DT;

    /** The Pinpoint behind the guard, with the numbers of Constants.guardedLocalizer and GuardedPinpointLocalizer. */
    private static final class Pinpoint {
        final PoseGuard guard = new PoseGuard(98.7, 540.0, 2.0, 5.0);
        final OdometryStop stop = new OdometryStop();
        double t;
        private double playSec;

        /** PLAY: setPose. */
        void set(Pose2 p) {
            guard.reset(p.x, p.y, p.heading, t);
            playSec = t;
        }

        /** One loop of {@code dt} seconds; true on the loop the stop trips. */
        boolean loop(double dt, double x, double y, double heading, boolean ready, boolean shovelOut) {
            t += dt;
            String fault = guard.check(x, y, heading, ready, t) ? "" : "Pinpoint reading refused: " + guard.rejection();
            return stop.check(fault, t - playSec, shovelOut) != null;
        }

        boolean loop(Pose2 p) {
            return loop(DT, p.x, p.y, p.heading, true, false);
        }
    }

    /** After a restart the Pinpoint reads (0, 0, 0) and counts from there: the truth, seen from where it restarted. */
    private static Pose2 since(Pose2 restart, Pose2 truth) {
        return new Pose2(truth.x - restart.x, truth.y - restart.y, truth.heading - restart.heading);
    }

    /** RT held until {@code when}, then the Pinpoint restarts: auto-score must let go within 5 loops and stay off with RT held. */
    private static void restartWhileRt(AutoShootController.State when) {
        // Beside the HIVE there is a road to drive (APPROACH); against the wall the robot is on the arc already.
        ShootWorld w = new ShootWorld(Alliance.RED, when == AutoShootController.State.APPROACH ? Pose2.ofDegrees(15.0, 60.0, -90)
                : Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90));
        w.ctrlCfg.feedUntilRelease = true;
        Pinpoint p = new Pinpoint();
        p.set(w.pose());
        w.held = true;
        while (w.controller.state() != when && w.t < 12.0) {
            p.loop(w.pose());
            w.step();
        }
        assertEquals(when, w.controller.state());
        assertFalse("no trip before the restart", p.stop.tripped());

        Pose2 restart = w.pose();
        for (int i = 0; i < 100; i++) {
            p.loop(since(restart, w.pose()));
            w.held = !p.stop.tripped();             // BioBuzzRobot: RT counts only while not tripped
            w.step();
            if (i >= 4) {
                assertEquals("loop " + i, AutoShootController.State.IDLE, w.controller.state());
                assertEquals(AutoShootController.DriveMode.MANUAL, w.last.driveMode);
                assertFalse(w.last.feederOn);
            }
        }
        assertTrue(p.stop.tripped());
    }

    @Test
    public void aRestartWhileRtDrivesCancelsIt() {
        restartWhileRt(AutoShootController.State.APPROACH);
    }

    @Test
    public void aRestartDuringAlignCancelsIt() {
        restartWhileRt(AutoShootController.State.ALIGN);
    }

    @Test
    public void aRestartDuringFeedCancelsIt() {
        restartWhileRt(AutoShootController.State.FEED);
    }

    /**
     * The limit of the rule: a restart while driving within about 10 in and 15 deg of the odometry's (0, 0, 0) is refused for only 4
     * loops, then the guard takes it. It is NOT seen, and the position stays wrong by that jump. (A real restart usually also reports
     * not READY for some loops, which counts; a robot standing still reads exactly (0, 0, 0) and trips.)
     */
    @Test
    public void aRestartCloseToTheRealPositionWhileDrivingIsNotSeen() {
        Pinpoint p = new Pinpoint();
        p.set(new Pose2(8.0, 0.0, 0.1));
        assertFalse(p.loop(new Pose2(8.0, 0.0, 0.1)));
        for (int i = 1; i <= 100; i++) {
            p.loop(DT, 0.02 * i, 0.0, 0.001, true, false);
        }
        assertFalse(p.stop.tripped());
    }

    @Test
    public void sixBadReadsInTwentyLoopsTripAndItStaysTripped() {
        Pinpoint p = new Pinpoint();
        Pose2 at = new Pose2(40.0, 40.0, 1.0);
        p.set(at);
        int trips = 0;
        for (int i = 0; i < 100; i++) {
            trips += p.loop(DT, at.x, at.y, at.heading, i % 3 != 0 || i > 30, false) ? 1 : 0;
        }
        assertEquals("one event", 1, trips);
        assertTrue(p.stop.tripped());
    }

    /** PLAY after a long INIT, the start pose a loop late, a calibrating Pinpoint, one slow loop, full speed: no trip. */
    @Test
    public void normalUseDoesNotTrip() {
        Pinpoint p = new Pinpoint();
        p.t = 60.0;
        Pose2 start = Pose2.ofDegrees(58.0, 9.0, -90);
        p.set(start);
        p.loop(DT, 0.0, 0.0, 0.0, true, false);                  // still the old reading
        for (int i = 0; i < 15; i++) {
            p.loop(DT, start.x, start.y, start.heading, false, false);
        }
        double x = start.x;
        double h = start.heading;
        for (double dt : new double[]{DT, 0.005, 0.1}) {
            for (int i = 0; i < 40; i++) {
                x += 61.0 * dt * (i < 20 ? 1 : -1);
                h += Math.toRadians(300.0) * dt;
                p.loop(dt, x, start.y, Math.atan2(Math.sin(h), Math.cos(h)), true, false);
            }
        }
        p.loop(1.5, x + 90.0, start.y, Math.atan2(Math.sin(h), Math.cos(h)), true, false);   // a slow loop while driving
        assertFalse(p.stop.tripped());
    }

    /** A camera correction moves only the field pose: the odometry, and so the guard, sees nothing. */
    @Test
    public void aCameraCorrectionDoesNotTrip() {
        Pinpoint p = new Pinpoint();
        Pose2 odom = Pose2.ofDegrees(58.0, 9.0, -90);
        p.set(odom);
        FieldPoseEstimator est = new FieldPoseEstimator(new FieldModel(), null, FieldPoseEstimator.Config.fromConstants());
        est.seedStart(odom, odom);
        est.snapPosition(new Pose2(30.0, 30.0, odom.heading), odom, 1.0);
        assertEquals(30.0, est.fieldPose().x, 1e-9);
        for (int i = 0; i < 40; i++) {
            p.loop(odom);
        }
        assertFalse(p.stop.tripped());
    }

    /** A Pinpoint that never takes the pose still trips, after the time AUTO gives it. */
    @Test
    public void aPoseThePinpointNeverTakesTrips() {
        OdometryStop stop = new OdometryStop();
        assertNull(stop.check("Pinpoint CALIBRATING", 0.1, false));
        for (int i = 0; i < 4; i++) {
            assertNull(stop.check("Pinpoint CALIBRATING", 0.2, false));
        }
        assertNotNull(stop.check("Pinpoint CALIBRATING", 0.6, false));
    }

    /** Park assist lets go on the trip loop and stays off with D-pad down still held. */
    @Test
    public void parkAssistLetsGoAndStaysOff() {
        FieldModel field = new FieldModel();
        ParkAssist park = new ParkAssist(Alliance.RED, field,
                new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants())),
                ParkAssist.Config.fromConstants());
        OdometryStop stop = new OdometryStop();
        ParkAssist.Inputs in = new ParkAssist.Inputs();
        in.pose = Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
        in.poseTrusted = true;
        park.update(in);                             // D-pad down up once, as at PLAY
        ParkAssist.Outputs out = null;
        for (int i = 1; i <= 100; i++) {
            if (i == 20) {
                assertEquals(ParkAssist.State.DRIVING, park.state());
            }
            stop.check(i < 20 ? "" : "Pinpoint NOT_READY", 10.0, false);
            in.nowSec = i * DT;
            in.parkHeld = !stop.tripped();           // BioBuzzRobot: D-pad down counts only while not tripped
            out = park.update(in);
            if (stop.tripped()) {
                assertEquals("loop " + i, ParkAssist.State.IDLE, out.state);
                assertEquals(AutoShootController.DriveMode.MANUAL, out.driveMode);
            }
        }
        assertTrue(stop.tripped());
    }

    /** The shovel is in a FLOWER when the odometry is lost: it stays out, whatever time passes or the position says. */
    @Test
    public void theShovelInTheFlowerIsNotStowed() {
        FlowerAssist.Config cfg = FlowerAssist.Config.fromConstants();
        FlowerAssist a = new FlowerAssist(new AllianceField(new FieldModel(), Alliance.RED), cfg);
        Pose2 spot = Pose2.ofDegrees(FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN
                + BioBuzzConstants.Robot.FRONT_EXTENT_IN, 47.281, 180);
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.pose = spot;
        in.poseTrusted = true;
        a.update(in);
        in.nowSec = DT;
        in.held = true;
        assertTrue("out in the FLOWER", a.update(in).shovelOut);

        OdometryStop stop = new OdometryStop();
        for (int i = 0; i < 5; i++) {
            stop.check("Pinpoint NOT_READY", 10.0, true);
        }
        assertTrue(stop.shovelStuck());
        in.held = false;                            // BioBuzzRobot: the assist sees LT up once tripped
        in.pose = new Pose2(0.0, 0.0, 0.0);
        boolean lt = true;                          // the driver still holds LT, then lets go
        for (double t = 2 * DT; t < 20.0; t += DT) {
            lt = t < 1.0;
            in.nowSec = t;
            a.update(in);
            a.forceStowed();
            assertTrue("out at " + t + " s", stop.shovelOut(lt));
            assertFalse("a button held at the trip is not a hand press", stop.byHand());
        }
        assertTrue("a new press: by hand", stop.shovelOut(true));
        assertTrue(stop.byHand());
        assertFalse("let go: the driver stowed it", stop.shovelOut(false));
        assertFalse(stop.shovelStuck());
    }
}
