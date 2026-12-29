package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;

/** Shows the power and speed of the four drive motors on the dashboard. It only reads: no extra hub calls with bulk caching. */
public final class WheelReadout {
    private static final String[] NAMES = {HardwareNames.FRONT_LEFT_MOTOR, HardwareNames.FRONT_RIGHT_MOTOR,
            HardwareNames.BACK_LEFT_MOTOR, HardwareNames.BACK_RIGHT_MOTOR};

    private final DcMotorEx[] motors = new DcMotorEx[NAMES.length];
    private final double sign;

    /** @param forwardIsPositive false if a negative power drives forward (MecanumDrive) */
    public WheelReadout(HardwareMap map, boolean forwardIsPositive) {
        for (int i = 0; i < motors.length; i++) {
            motors[i] = map.tryGet(DcMotorEx.class, NAMES[i]);
        }
        sign = forwardIsPositive ? 1.0 : -1.0;
    }

    /** Call once per loop. */
    public void send() {
        DashboardHooks.send(() -> {
            double[] p = new double[motors.length];
            double[] v = new double[motors.length];
            for (int i = 0; i < motors.length; i++) {
                if (motors[i] == null) {
                    return;
                }
                p[i] = sign * motors[i].getPower();
                v[i] = sign * motors[i].getVelocity();
            }
            DashboardHooks.wheels(p[0], p[1], p[2], p[3]);
            DashboardHooks.wheelSpeeds(v[0], v[1], v[2], v[3]);
        });
    }

    /** The largest wheel power now (0 to 1). */
    public double largestPower() {
        double largest = 0.0;
        for (DcMotorEx m : motors) {
            largest = m == null ? largest : Math.max(largest, Math.abs(m.getPower()));
        }
        return largest;
    }
}
