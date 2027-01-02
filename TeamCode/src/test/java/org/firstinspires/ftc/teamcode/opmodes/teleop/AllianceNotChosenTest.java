package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Before;
import org.junit.Test;

/** Runs the real INIT loop, PLAY and the alliance buttons of "BioBuzzRobot" with no alliance from an auto. */
public class AllianceNotChosenTest {
    private static final String NOT_CHOSEN = ">>> ALLIANCE NOT CHOSEN <<<";
    private final List<String> screen = new ArrayList<String>();
    private BioBuzzRobot op;

    @Before
    public void setUp() throws Exception {
        op = new BioBuzzRobot();
        op.gamepad1 = new Gamepad();
        op.gamepad2 = new Gamepad();
        op.telemetry = (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {Telemetry.class}, (proxy, method, args) -> {
            if (method.getName().equals("addLine") && args != null) {
                screen.add(String.valueOf(args[0]));
            }
            return method.getReturnType() == boolean.class ? (Object) false : method.getReturnType() == int.class ? (Object) 0 : null;
        });
        set("light", new IndicatorLight((Servo) null));
        set("launcher", new Launcher());
        set("shovel", new Shovel());
        set("autoShovel", new AutoShovelHold());
        set("constantsReport", ConstantsCheck.runBioBuzz());
    }

    @Test
    public void theFirstLineSaysItUntilAPress() throws Exception {
        op.init_loop();
        assertEquals(NOT_CHOSEN, screen.get(0));
        assertTrue(screen.contains("PLAY now drives as RED"));

        op.gamepad1.dpad_right = true;
        loopAgain();
        assertFalse(screen.contains(NOT_CHOSEN));
        assertEquals(Alliance.BLUE, field("alliance").get(op));
    }

    /** RED is also the color without a choice: its press must count all the same. */
    @Test
    public void redCountsAsAChoiceToo() throws Exception {
        op.gamepad1.dpad_left = true;
        loopAgain();
        op.gamepad1.dpad_left = false;
        loopAgain();
        assertFalse(screen.contains(NOT_CHOSEN));
        assertEquals(Alliance.RED, field("alliance").get(op));
    }

    /** Nobody chose before PLAY: RS + D-pad right for 0.5 s makes it BLUE. The sticks keep their directions; the RED start place is dropped. */
    @Test
    public void twoButtonsChooseItAfterPlay() throws Exception {
        play();
        ((TeleOpPosition) field("position").get(op)).start(new Pose2(20, 20, 1.0), ODOM);
        set("estimator", ((TeleOpPosition) field("position").get(op)).estimator);
        double up = headingFromUp();
        Object redPark = field("parkAssist").get(op);

        op.gamepad1.dpad_right = true;
        hold(1.0, 3.0);
        assertEquals("D-pad alone", false, field("allianceChosen").get(op));
        op.gamepad1.right_stick_button = true;
        hold(3.0, 3.4);
        assertEquals("too short", false, field("allianceChosen").get(op));
        hold(3.4, 3.6);
        assertEquals(true, field("allianceChosen").get(op));
        assertEquals(Alliance.BLUE, field("alliance").get(op));
        assertNotSame(redPark, field("parkAssist").get(op));
        assertFalse("RED's start place", ((TeleOpPosition) field("position").get(op)).estimator.poseKnown());
        assertEquals("stick directions", 0.0, Angles.normalize(headingFromUp() - up), 1e-9);

        op.gamepad1.dpad_right = false;
        op.gamepad1.dpad_left = true;
        hold(4.0, 6.0);
        assertEquals("once only", Alliance.BLUE, field("alliance").get(op));
    }

    @Test
    public void redAfterPlayChangesNothingElse() throws Exception {
        play();
        Object park = field("parkAssist").get(op);
        op.gamepad1.right_stick_button = true;
        op.gamepad1.dpad_left = true;
        hold(1.0, 2.0);
        assertEquals(true, field("allianceChosen").get(op));
        assertEquals(Alliance.RED, field("alliance").get(op));
        assertSame(park, field("parkAssist").get(op));
    }

    /** A new assist would not know that the shovel is in a FLOWER, and a held RT would start it at once. */
    @Test
    public void notWhileTheShovelIsOutOrRtIsHeld() throws Exception {
        play();
        op.gamepad1.right_stick_button = true;
        op.gamepad1.dpad_right = true;
        ((Shovel) field("shovel").get(op)).setExtended(true);
        hold(1.0, 2.0);
        assertEquals(false, field("allianceChosen").get(op));
        ((Shovel) field("shovel").get(op)).stow();
        op.gamepad1.right_trigger = 1.0f;
        hold(2.0, 3.0);
        assertEquals(false, field("allianceChosen").get(op));
        op.gamepad1.right_trigger = 0.0f;
        hold(3.0, 4.0);
        assertEquals(Alliance.BLUE, field("alliance").get(op));
    }

    /** A pushed stick: the choice waits, and the screen says why. */
    @Test
    public void notWhileAStickIsPushed() throws Exception {
        play();
        op.gamepad1.right_stick_button = true;
        op.gamepad1.dpad_right = true;
        op.gamepad1.left_stick_y = -0.5f;
        hold(1.0, 3.0);
        assertEquals(false, field("allianceChosen").get(op));
        assertEquals(true, field("stopToChoose").get(op));
        op.gamepad1.left_stick_y = 0.0f;
        op.gamepad1.right_stick_x = 0.15f;       // the thumb tilts it while pressing it in
        hold(3.0, 4.0);
        assertEquals(Alliance.BLUE, field("alliance").get(op));
        assertEquals(false, field("stopToChoose").get(op));
    }

    /** The thumb slips to D-pad down during the choice, right after it, or while RS is let go: no park until a new, later press. */
    @Test
    public void aSlipToDpadDownDoesNotPark() throws Exception {
        play();
        op.gamepad1.right_stick_button = true;
        op.gamepad1.dpad_right = true;
        hold(1.0, 2.0);
        assertEquals(true, field("allianceChosen").get(op));
        op.gamepad1.dpad_right = false;
        op.gamepad1.dpad_down = true;
        hold(2.0, 3.0);
        assertFalse("RS still held", parkCounts());
        op.gamepad1.right_stick_button = false;
        hold(3.05, 5.0);
        assertFalse("still the same press", parkCounts());
        op.gamepad1.dpad_down = false;
        assertFalse(parkCounts());
        op.gamepad1.dpad_down = true;
        assertTrue("a new press parks", parkCounts());
    }

    @Test
    public void parkStaysOffForAMomentAfterTheChoice() throws Exception {
        play();
        op.gamepad1.right_stick_button = true;
        op.gamepad1.dpad_right = true;
        hold(1.0, 2.0);
        op.gamepad1.right_stick_button = false;
        op.gamepad1.dpad_right = false;
        hold(2.05, 2.2);
        op.gamepad1.dpad_down = true;
        assertFalse(parkCounts());
        op.gamepad1.dpad_down = false;
        assertFalse(parkCounts());
        hold(2.2, 3.0);
        op.gamepad1.dpad_down = true;
        assertTrue(parkCounts());
    }

    private boolean parkCounts() throws Exception {
        Method m = BioBuzzRobot.class.getDeclaredMethod("parkButtonCounts");
        m.setAccessible(true);
        return (Boolean) m.invoke(op);
    }

    private static final Pose2 ODOM = new Pose2(-500, 0, 0.3);

    /** The real PLAY without a drive, then an odometry pose. */
    private void play() throws Exception {
        FieldModel field = new FieldModel();
        ShotTable table = ShotTable.fromConstants();
        set("table", table);
        set("arcPlanner", new ScoringPlanner(field, ScoringPlanner.Config.scoringArc(table)));
        set("parkPlanner", new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(table)));
        TeleOpPosition position = new TeleOpPosition(field);
        set("position", position);
        set("estimator", position.estimator);
        op.init_loop();
        op.start();
        set("odom", ODOM);
    }

    private void hold(double fromSec, double toSec) throws Exception {
        Method m = BioBuzzRobot.class.getDeclaredMethod("chooseAllianceAfterPlay");
        m.setAccessible(true);
        for (double t = fromSec; t <= toSec; t += 0.05) {
            set("now", t);
            m.invoke(op);
        }
    }

    private double headingFromUp() throws Exception {
        Method m = BioBuzzRobot.class.getDeclaredMethod("headingFromUpRad", double.class);
        m.setAccessible(true);
        return (Double) m.invoke(op, TeleOpRules.driveHeadingRad(ODOM, (FieldPoseEstimator) field("estimator").get(op)));
    }

    private void loopAgain() {
        screen.clear();
        op.init_loop();
    }

    private void set(String name, Object value) throws Exception {
        field(name).set(op, value);
    }

    private static Field field(String name) throws Exception {
        Field f = BioBuzzRobot.class.getDeclaredField(name);
        f.setAccessible(true);
        return f;
    }
}
