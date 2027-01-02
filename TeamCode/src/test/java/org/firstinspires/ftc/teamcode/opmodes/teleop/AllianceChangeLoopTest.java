package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.hardware.HubImu;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.hardware.WheelReadout;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotGeometry;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * The whole BioBuzzRobot loop, with the real Pedro follower on a simple simulated robot: nobody chose an alliance, the driver drives,
 * stops and changes to BLUE. No motor moves during the change, the sticks keep their directions, and auto-score, the FLOWER collect and
 * park go where a RED robot goes on the field turned half a turn. There is no camera: the test gives the estimator the camera's pose.
 * Both alliances use the same FLOWERs, so the collect only shows that the new assist works.
 */
public class AllianceChangeLoopTest {
    private static final double DT = 0.02;
    private static final FieldModel FIELD = new FieldModel();

    @Before
    public void fieldCentric() {
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
    }

    @After
    public void restore() {
        Kinetic.setDriveMode(BioBuzzConstants.Driving.FIELD_CENTRIC_START ? Kinetic.DriveMode.FIELD : Kinetic.DriveMode.ROBOT);
    }

    /** RT without a camera: the robot drives to its spot and aims at the cell it believes is UP; it never shoots. */
    @Test
    public void autoScoreAimsAtTheBlueCell() throws Exception {
        Pose2 red = Pose2.ofDegrees(40, 30, 90);
        Rig blue = changedToBlue(red);
        blue.pad.right_trigger = 1.0f;
        sameAsRed(blue, red, pad -> pad.right_trigger = 1.0f, 4.0);

        Pose2 at = blue.fieldPose();
        HiveTracker tracker = (HiveTracker) blue.get("tracker");
        double blueError = aimErrorDeg(at, FIELD.cell(Alliance.BLUE, tracker.upSide()));
        double redError = aimErrorDeg(at, FIELD.cell(Alliance.RED, tracker.upSide()));
        assertTrue("aims at BLUE: " + blueError + " deg, RED " + redError, blueError < 5.0 && redError > blueError);
        assertTrue("the flywheel runs, so the pretend motors do notice", blue.moved.toString().contains("flywheel"));
        assertFalse(blue.moved.toString(), blue.moved.toString().contains("feeder"));
    }

    @Test
    public void parkGoesToTheBlueLoadingZone() throws Exception {
        Pose2 red = Pose2.ofDegrees(45, 110, 0);
        Rig blue = changedToBlue(red);
        blue.pad.dpad_down = true;
        sameAsRed(blue, red, pad -> pad.dpad_down = true, 6.0);

        assertEquals(ParkAssist.State.PARKED, ((ParkAssist) blue.get("parkAssist")).state());
        ScoringPlanner planner = new ScoringPlanner(FIELD, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        ParkAssist redZone = new ParkAssist(Alliance.RED, FIELD, planner, ParkAssist.Config.fromConstants());
        Pose2 at = blue.fieldPose();
        assertTrue("in the BLUE zone: " + at, redZone.overlapIn(Alliance.BLUE.toRed(at, FIELD.size())) >= AutoAimSettings.Park.MIN_OVERLAP_IN);
        assertTrue("not in the RED zone: " + at, !(redZone.overlapIn(at) > 0.0));
    }

    @Test
    public void flowerCollectGoesToTheSameFlowerAsRedOnTheTurnedField() throws Exception {
        Pose2 red = Pose2.ofDegrees(30, 50, 180);
        Rig blue = changedToBlue(red);
        blue.pad.left_trigger = 1.0f;
        sameAsRed(blue, red, pad -> pad.left_trigger = 1.0f, 6.0);
        assertTrue("the shovel went out", blue.shovelWasOut);
        assertTrue("the intake ran", blue.moved.toString().contains("intake"));
    }

    private interface Press {
        void on(Gamepad pad);
    }

    /** Runs the BLUE robot and a RED one from the turned pose side by side: both must drive the same way. */
    private void sameAsRed(Rig blue, Pose2 redStart, Press press, double sec) throws Exception {
        Rig red = new Rig();
        red.pad.dpad_left = true;
        red.op.init_loop();
        red.pad.dpad_left = false;
        red.op.start();
        red.run(1.0);
        red.cameraSays(redStart);
        red.run(0.1);
        press.on(red.pad);
        double farthest = 0.0;
        for (double t = 0; t < sec; t += DT) {
            blue.loop();
            red.loop();
            Pose2 turned = Alliance.BLUE.toRed(blue.fieldPose(), FIELD.size());
            Pose2 want = red.fieldPose();
            farthest = Math.max(farthest, want.distanceTo(redStart));
            String where = String.format("%.2f s: RED %s, BLUE turned %s", t, want, turned);
            assertEquals(where, 0.0, turned.distanceTo(want), 2.0);
            assertEquals(where, 0.0, Math.toDegrees(Angles.distance(turned.heading, want.heading)), 5.0);
        }
        assertTrue("it drove only " + farthest + " in", farthest > 5.0);
    }

    /** The driver's part: drive as unchosen RED, try the change while driving, stop, change to BLUE, drive again, stop. */
    private Rig changedToBlue(Pose2 redStart) throws Exception {
        Rig r = new Rig();
        r.op.init_loop();
        r.op.start();
        r.run(0.1);
        r.cameraSays(Pose2.ofDegrees(40, 30, 0));
        r.pad.right_stick_x = 0.5f;
        r.run(0.4);
        r.pad.right_stick_x = 0.0f;
        r.run(0.5);
        r.pad.left_stick_y = -0.6f;
        r.run(0.6);
        double[] before = r.command();
        assertTrue("the turned robot strafes to go up: " + before[1], Math.abs(before[1]) > 0.1);

        r.pad.right_stick_button = true;
        r.pad.dpad_right = true;
        r.run(1.0);
        assertEquals("not while driving", false, r.get("allianceChosen"));
        assertTrue(r.screen.toString(), r.screen.contains(TeleOpRules.STOP_TO_CHOOSE_LINE));
        assertArrayEquals("the sticks still drive", before, r.command(), 1e-3);

        // Sticks at rest, but the thumb tilts the right stick while pressing it in.
        r.pad.left_stick_y = 0.0f;
        r.pad.right_stick_x = 0.15f;
        r.loop();
        int from = r.commands.size();
        assertEquals("RED knows its position", true, ((FieldPoseEstimator) r.get("estimator")).poseKnown());
        r.run(1.5);
        assertEquals(true, r.get("allianceChosen"));
        assertEquals(Alliance.BLUE, r.get("alliance"));
        assertEquals("the position was RED's", false, ((FieldPoseEstimator) r.get("estimator")).poseKnown());
        r.pad.right_stick_x = 0.0f;
        r.pad.right_stick_button = false;
        r.pad.dpad_right = false;
        r.run(1.0);
        for (double[] c : r.commands.subList(from, r.commands.size())) {
            assertArrayEquals("no drive power during the change", new double[3], c, 1e-9);
        }
        assertTrue("no other motor: " + r.moved, r.moved.isEmpty());

        r.pad.left_stick_y = -0.6f;
        r.run(0.6);
        assertArrayEquals("stick up goes the same way as before", before, r.command(), 1e-3);
        r.pad.left_stick_y = 0.0f;
        r.run(1.0);
        r.cameraSays(Alliance.BLUE.fromRed(redStart, FIELD.size()));
        r.run(0.1);
        return r;
    }

    private static double aimErrorDeg(Pose2 robot, CellSpec cell) {
        double want = ShotGeometry.aimHeading(robot, BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN,
                cell.originX, cell.originY);
        return Math.toDegrees(Angles.distance(want, robot.heading));
    }

    /** BioBuzzRobot as INIT leaves it, on simulated wheels. */
    private static final class Rig {
        final BioBuzzRobot op = new BioBuzzRobot();
        final Gamepad pad = new Gamepad();
        final SimRobot robot = new SimRobot();
        final PedroDrive drive = new PedroDrive(new Follower(robot, robot, new Foresight(Constants.foresightConfig))).withoutDashboard();
        final List<double[]> commands = new ArrayList<double[]>();
        /** Every flywheel, feeder and intake power or speed other than 0. */
        final List<String> moved = new ArrayList<String>();
        final List<String> screen = new ArrayList<String>();
        boolean shovelWasOut;
        private double t;

        Rig() throws Exception {
            op.gamepad1 = pad;
            op.gamepad2 = new Gamepad();
            op.telemetry = pretend(Telemetry.class, "screen");
            Launcher launcher = new Launcher();
            launcher.configure(pretend(DcMotorEx.class, "flywheel"), pretend(CRServo.class, "feeder"));
            Intake intake = new Intake();
            intake.configure(pretend(DcMotor.class, "intake"));
            ShotTable table = ShotTable.fromConstants();
            TeleOpPosition position = new TeleOpPosition(FIELD);
            set("launcher", launcher);
            set("intake", intake);
            set("shovel", new Shovel());
            set("mechanisms", new ManualMechanisms(launcher, intake));
            set("drive", drive);
            set("pinpoint", new ReadyPinpoint(pretend(I2cDeviceSynchSimple.class, "i2c")));
            set("wheelReadout", withoutConstructor(WheelReadout.class));
            set("imu", withoutConstructor(HubImu.class));       // not ok: reads NaN
            set("light", new IndicatorLight((Servo) null));
            set("constantsReport", ConstantsCheck.runBioBuzz());
            set("autoShovel", new AutoShovelHold());
            set("table", table);
            set("analyzer", new ClusterAnalyzer(FIELD, ClusterAnalyzer.Config.fromConstants()));
            set("arcPlanner", new ScoringPlanner(FIELD, ScoringPlanner.Config.scoringArc(table)));
            set("parkPlanner", new ScoringPlanner(FIELD, ScoringPlanner.Config.fromConstants(table)));
            set("position", position);
            set("estimator", position.estimator);
        }

        void run(double sec) throws Exception {
            for (double end = t + sec - DT / 2; t < end; ) {
                loop();
            }
        }

        /** One real loop, {@link #DT} later. A loop that fails is only logged by the OpMode, so look. */
        void loop() throws Exception {
            t += DT;
            set("startNanos", System.nanoTime() - (long) (t * 1.0e9));
            screen.clear();
            op.loop();
            if (!Integer.valueOf(0).equals(get("failedLoops"))) {
                Method again = BioBuzzRobot.class.getDeclaredMethod("runLoop");
                again.setAccessible(true);
                try {
                    again.invoke(op);
                } catch (InvocationTargetException e) {
                    throw new AssertionError("the loop failed at " + t + " s", e.getCause());
                }
                throw new AssertionError("a loop failed at " + t + " s");
            }
            commands.add(robot.command.clone());
            shovelWasOut |= ((Shovel) get("shovel")).extended();
        }

        double[] command() {
            return commands.get(commands.size() - 1);
        }

        void cameraSays(Pose2 field) throws Exception {
            ((FieldPoseEstimator) get("estimator")).followPose(field, drive.pose(), t, true);
        }

        Pose2 fieldPose() throws Exception {
            return ((FieldPoseEstimator) get("estimator")).toField(drive.pose());
        }

        Object get(String name) throws Exception {
            return field(name).get(op);
        }

        private void set(String name, Object value) throws Exception {
            field(name).set(op, value);
        }

        private static Field field(String name) throws Exception {
            Field f = BioBuzzRobot.class.getDeclaredField(name);
            f.setAccessible(true);
            return f;
        }

        private <T> T pretend(Class<T> type, String name) {
            return type.cast(Proxy.newProxyInstance(Rig.class.getClassLoader(), new Class<?>[] {type}, (proxy, method, args) -> {
                String call = method.getName();
                if ((call.equals("setPower") || call.equals("setVelocity")) && ((Number) args[0]).doubleValue() != 0.0) {
                    moved.add(name + " " + args[0]);
                }
                if (call.equals("addLine") && args != null) {
                    screen.add(String.valueOf(args[0]));
                }
                Class<?> r = method.getReturnType();
                return r == boolean.class ? (Object) false : r == double.class ? (Object) 0.0 : r == int.class ? (Object) 0 : r == long.class ? (Object) 0L : null;
            }));
        }

        /** Their constructors need the phone library. The object has only default values (null, 0, false). */
        private static Object withoutConstructor(Class<?> type) throws Exception {
            Class<?> unsafe = Class.forName("sun.misc.Unsafe");
            Field one = unsafe.getDeclaredField("theUnsafe");
            one.setAccessible(true);
            return unsafe.getMethod("allocateInstance", Class.class).invoke(one.get(null), type);
        }
    }

    /** Wheels and odometry in one: the speed follows the power with a short lag. Powers: forward +, strafe + = left, turn + = ccw. */
    private static final class SimRobot implements Drivetrain, Localizer {
        private static final double TOP_FORWARD_IN_S = 60.0;
        private static final double TOP_STRAFE_IN_S = 50.0;
        private static final double TOP_TURN_RAD_S = 6.0;
        private static final double LAG_SEC = 0.06;

        final double[] command = new double[3];
        private final double[] speed = new double[3];       // robot frame
        private double x;
        private double y;
        private double heading;

        @Override
        public void update() {
            double[] top = {TOP_FORWARD_IN_S, TOP_STRAFE_IN_S, TOP_TURN_RAD_S};
            for (int i = 0; i < 3; i++) {
                speed[i] += (command[i] * top[i] - speed[i]) * DT / (LAG_SEC + DT);
            }
            Velocity v = state().velocity();
            x += v.vx * DT;
            y += v.vy * DT;
            heading = Angles.normalize(heading + speed[2] * DT);
        }

        @Override
        public MotionState state() {
            double c = Math.cos(heading);
            double s = Math.sin(heading);
            return MotionState.ofVelocity(new Pose(x, y, heading), new Velocity(speed[0] * c - speed[1] * s, speed[0] * s + speed[1] * c, speed[2]));
        }

        @Override
        public void setPose(Pose pose) {
            x = pose.x();
            y = pose.y();
            heading = pose.heading();
        }

        @Override
        public void reset() {
            setPose(Pose.zero());
        }

        @Override
        public void drive(DrivePowers p, boolean flag) {
            command[0] = p.forward();
            command[1] = p.strafe();
            command[2] = p.turn();
            double most = Math.abs(command[0]) + Math.abs(command[1]) + Math.abs(command[2]);
            for (int i = 0; i < 3 && most > 1.0; i++) {
                command[i] /= most;
            }
        }

        /** The largest share (0 to 1) of {@code extra} that fits on top of {@code base} without a wheel over full power. */
        @Override
        public double maxScaling(DrivePowers base, DrivePowers extra) {
            double share = 1.0;
            for (int w = 0; w < 4; w++) {
                double st = w % 2 == 0 ? 1.0 : -1.0;
                double tu = w < 2 ? 1.0 : -1.0;
                double b = base.forward() + st * base.strafe() + tu * base.turn();
                double e = extra.forward() + st * extra.strafe() + tu * extra.turn();
                if (Math.abs(e) > 1e-9) {
                    share = Math.min(share, Math.max(0.0, (1.0 - Math.signum(e) * b) / Math.abs(e)));
                }
            }
            return share;
        }

        @Override
        public void stop() {
            drive(DrivePowers.zero(), false);
        }

        @Override
        public void stop(boolean flag) {
            stop();
        }

        @Override
        public Map<String, Object> debug() {
            return Collections.emptyMap();
        }

        @Override
        public double interpolateVelocity(double forward, double strafe, double angle) {
            return 1.0 / Math.hypot(Math.cos(angle) / forward, Math.sin(angle) / strafe);
        }
    }

    private static final class ReadyPinpoint extends GoBildaPinpointDriver {
        ReadyPinpoint(I2cDeviceSynchSimple device) {
            super(device, true);
        }

        @Override
        public void update() {
        }

        @Override
        public DeviceStatus getDeviceStatus() {
            return DeviceStatus.READY;
        }
    }
}
