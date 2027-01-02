package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Before;
import org.junit.Test;

/** Runs the real INIT loop of "BioBuzzRobot" with no alliance from an auto. */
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
        set("light", new IndicatorLight(new HardwareMap(null, null)));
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
