package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/** Kinetic's flywheel control: the same gains as the hub's, sent as power every loop, and the same braking stop. */
public class LauncherKineticTest {
    private static final double EPS = 1e-6;

    private final List<String> log = new ArrayList<>();
    private double measuredTps;
    private boolean saved;
    private Launcher launcher;

    @Before
    public void setUp() {
        saved = BioBuzzConstants.Shooter.FLYWHEEL_KINETIC;
        BioBuzzConstants.Shooter.FLYWHEEL_KINETIC = true;
        launcher = new Launcher();
        launcher.configure(pretendFlywheel(), Pretend.device(CRServo.class, (proxy, method, args) -> null));
    }

    @After
    public void restore() {
        BioBuzzConstants.Shooter.FLYWHEEL_KINETIC = saved;
    }

    /** Hub power = (F x target + P x error) / 32767. At the voltage the gains were tuned at, Kinetic's must be the same. */
    @Test
    public void thePowerIsTheSameAsTheHubsAtTheTuningVoltage() {
        for (double measured : new double[]{900.0, 1100.0, 1125.0, 1150.0}) {
            measuredTps = measured;
            launcher.setTargetVelocity(1125.0);
            launcher.velocity();
            double hub = (BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F * 1125.0 + BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P * (1125.0 - measured))
                    / BioBuzzConstants.Shooter.HUB_FULL_POWER;
            assertEquals("at " + measured, hub, launcher.flywheelPower(), 0.001);
        }
    }

    @Test
    public void spinUpUsesAtMostFullPower() {
        launcher.setTargetVelocity(1125.0);
        launcher.velocity();
        assertEquals(1.0, launcher.flywheelPower(), EPS);
    }

    /** The two kinds of control must never run on one motor. */
    @Test
    public void theHubsSpeedControlIsNeverUsed() {
        launcher.setTargetVelocity(1125.0);
        launcher.velocity();
        launcher.setTargetVelocity(0.0);
        launcher.reverseFlywheel(true);
        launcher.reverseFlywheel(false);
        launcher.setTargetVelocity(1125.0);
        launcher.velocity();
        for (String line : log) {
            assertFalse(line, line.startsWith("velocity") || line.equals("mode RUN_USING_ENCODER") || line.startsWith("pidf"));
        }
    }

    @Test
    public void stoppingBrakesAndStaysStopped() {
        assertTrue(log.toString(), log.contains("zeroPower BRAKE"));
        launcher.setTargetVelocity(1125.0);
        launcher.velocity();
        log.clear();
        launcher.setTargetVelocity(0.0);
        launcher.velocity();
        launcher.velocity();
        assertEquals(Arrays.asList("power 0.0", "power 0.0"), log);
        assertEquals(0.0, launcher.flywheelPower(), EPS);
    }

    @Test
    public void clearingAJamKeepsItsSlowPower() {
        launcher.setTargetVelocity(1125.0);
        launcher.velocity();
        launcher.reverseFlywheel(true);
        log.clear();
        launcher.velocity();
        assertTrue("nothing may replace the unjam power: " + log, log.isEmpty());
        assertEquals(BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER, launcher.flywheelPower(), EPS);
    }

    private DcMotorEx pretendFlywheel() {
        return Pretend.device(DcMotorEx.class, (proxy, method, args) -> {
            switch (method.getName()) {
                case "setMode":
                    log.add("mode " + args[0]);
                    return null;
                case "setPower":
                    log.add("power " + args[0]);
                    return null;
                case "setVelocity":
                    log.add("velocity " + args[0]);
                    return null;
                case "setPIDFCoefficients":
                    log.add("pidf");
                    return null;
                case "setZeroPowerBehavior":
                    log.add("zeroPower " + args[0]);
                    return null;
                case "getVelocity":
                    return measuredTps;
                default:
                    return null;
            }
        });
    }
}
