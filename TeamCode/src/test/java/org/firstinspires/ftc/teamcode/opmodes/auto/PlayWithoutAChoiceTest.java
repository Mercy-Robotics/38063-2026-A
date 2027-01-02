package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.hardware.RouteDrive;
import org.firstinspires.ftc.teamcode.hardware.RouteRunnerHardware;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.MenuMemory;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Runs the real PLAY, loop and STOP of "Auto Route Picker" on pretend motors with a READY Pinpoint. */
public class PlayWithoutAChoiceTest {
    /** Every power or speed other than 0, and every drive command. */
    private final List<String> moved = new ArrayList<String>();
    private final List<String> screen = new ArrayList<String>();

    @Before
    @After
    public void forgetTheMenu() {
        MenuMemory.clear();
    }

    @Test
    public void noAllianceChosen() throws Exception {
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        MenuMemory.restoreInto(p);
        assertStaysStill(p, "choose your alliance");
    }

    @Test
    public void noRouteChosenAfterAnUnknownOne() throws Exception {
        List<AutoRoute> all = RouteCatalog.all();
        RoutePicker last = new RoutePicker(all, Alliance.BLUE);
        last.select(all.size() - 1);
        MenuMemory.remember(last);
        RoutePicker p = new RoutePicker(all.subList(0, all.size() - 1), Alliance.RED);
        assertFalse(MenuMemory.restoreInto(p));
        assertStaysStill(p, "choose a route");
    }

    /** The same robot runs once the alliance is chosen, so only the missing choice kept it still above. */
    @Test
    public void theSameRobotRunsAfterTheChoice() throws Exception {
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        MenuMemory.restoreInto(p);
        p.buttons(false, false, false, false, false, true, false);
        AutoRoutePicker op = robot(p);
        op.start();
        assertEquals("", get(op, "refusedBecause"));
        assertEquals(true, get(op, "running"));
        op.loop();
        assertFalse("the pretend motors notice a running route", moved.isEmpty());
    }

    private void assertStaysStill(RoutePicker p, String why) throws Exception {
        AutoRoutePicker op = robot(p);
        op.start();
        for (int i = 0; i < 5; i++) {
            op.loop();
        }
        op.stop();
        assertEquals(why, get(op, "refusedShort"));
        assertEquals(false, get(op, "running"));
        assertTrue(screen.toString(), screen.contains(">>> REFUSED: robot stays still") && screen.contains(why));
        assertTrue("no motor gets power: " + moved, moved.isEmpty());
    }

    /** The OpMode as INIT leaves it, with this menu. */
    private AutoRoutePicker robot(RoutePicker p) throws Exception {
        Launcher launcher = new Launcher();
        launcher.configure(pretend(DcMotorEx.class, "flywheel"), pretend(CRServo.class, "feeder"));
        Intake intake = new Intake();
        intake.configure(pretend(DcMotor.class, "intake"));
        Shovel shovel = new Shovel();
        RouteDrive drive = pretend(RouteDrive.class, "drive");
        GoBildaPinpointDriver pinpoint = new ReadyPinpoint(pretend(I2cDeviceSynchSimple.class, "i2c"));
        AutoRoutePicker op = new AutoRoutePicker();
        op.telemetry = pretend(Telemetry.class, "screen");
        set(op, "picker", p);
        set(op, "drive", drive);
        set(op, "pinpoint", pinpoint);
        set(op, "shovel", shovel);
        set(op, "light", new IndicatorLight(new HardwareMap(null, null)));
        set(op, "hardware", new RouteRunnerHardware(drive, launcher, intake, shovel, null, pinpoint, null, null));
        set(op, "initNanos", System.nanoTime());
        moved.clear();
        return op;
    }

    private <T> T pretend(Class<T> type, String name) {
        return type.cast(Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {type}, (proxy, method, args) -> {
            String call = method.getName();
            boolean power = (call.equals("setPower") || call.equals("setVelocity")) && ((Number) args[0]).doubleValue() != 0.0;
            if (power || call.equals("apply")) {
                moved.add(name + " " + call + " " + args[0]);
            }
            if (call.equals("addLine") && args != null) {
                screen.add(String.valueOf(args[0]));
            }
            Class<?> r = method.getReturnType();
            return r == boolean.class ? (Object) false : r == double.class ? (Object) 0.0 : r == int.class ? (Object) 0 : r == long.class ? (Object) 0L : null;
        }));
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

    private static Field field(String name) throws Exception {
        Field f = AutoRoutePicker.class.getDeclaredField(name);
        f.setAccessible(true);
        return f;
    }

    private static void set(AutoRoutePicker op, String name, Object value) throws Exception {
        field(name).set(op, value);
    }

    private static Object get(AutoRoutePicker op, String name) throws Exception {
        return field(name).get(op);
    }
}
