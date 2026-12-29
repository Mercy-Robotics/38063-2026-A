package org.firstinspires.ftc.teamcode.hardware;

import java.util.Map;

import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.kinetic.KineticFollower;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** The AUTO drive that follows paths with Kinetic instead of Pedro. It owns the drive motors; the Pinpoint is read the same way. */
public final class KineticRouteDrive implements RouteDrive {
    private final GuardedPinpointLocalizer localizer;
    /** Front left, front right, back left, back right; + = forward. */
    private final DcMotorEx[] motors;
    private final KineticFollower follower;
    private KineticTrajectory shown;

    public KineticRouteDrive(HardwareMap map, GuardedPinpointLocalizer localizer, KineticProject project) {
        this.localizer = localizer;
        this.follower = new KineticFollower(project);
        motors = new DcMotorEx[] {
                motor(map, Constants.drivetrainConfig.frontLeftName.get(), Constants.drivetrainConfig.frontLeftDirection.get()),
                motor(map, Constants.drivetrainConfig.frontRightName.get(), Constants.drivetrainConfig.frontRightDirection.get()),
                motor(map, Constants.drivetrainConfig.backLeftName.get(), Constants.drivetrainConfig.backLeftDirection.get()),
                motor(map, Constants.drivetrainConfig.backRightName.get(), Constants.drivetrainConfig.backRightDirection.get())};
    }

    private static DcMotorEx motor(HardwareMap map, String name, DcMotorSimple.Direction direction) {
        DcMotorEx m = map.get(DcMotorEx.class, name);
        m.setDirection(direction);
        m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        return m;
    }

    /** The paths drawn in the Auto Builder, in this match's alliance frame. Call before PLAY's first loop. */
    public void setPaths(Map<String, KineticPath> paths) {
        follower.setPaths(paths);
    }

    @Override
    public void update() {
        localizer.update();
        Velocity v = localizer.state().velocity();
        DashboardHooks.pose(pose(), v.vx, v.vy, v.omega, 0);     // 0 tags: odometry only
    }

    @Override
    public Pose2 pose() {
        Pose p = localizer.state().pose();
        return new Pose2(p.x(), p.y(), p.heading());
    }

    @Override
    public void setPose(Pose2 pose) {
        localizer.setPose(new Pose(pose.x, pose.y, pose.heading));
        follower.reset();
    }

    @Override
    public double speedInPerSec() {
        Velocity v = localizer.state().velocity();
        return Math.hypot(v.vx, v.vy);
    }

    @Override
    public double omegaRadPerSec() {
        return localizer.state().velocity().omega;
    }

    @Override
    public void apply(DriveCommand command) {
        Velocity v = localizer.state().velocity();
        write(follower.update(command, pose(), v.vx, v.vy, v.omega, System.nanoTime() / 1.0e9));
        Pose2 target = follower.target();
        if (target != null) {
            DashboardHooks.target(target);
        }
        if (follower.trajectory() != shown) {
            shown = follower.trajectory();
            if (command.kind == DriveCommand.Kind.LEG) {
                DashboardHooks.leg(command.leg);
            }
        }
    }

    @Override
    public void stop() {
        follower.reset();
        write(new double[4]);
    }

    private void write(double[] power) {
        for (int i = 0; i < motors.length; i++) {
            motors[i].setPower(power[i]);
        }
        DashboardHooks.wheels(power[0], power[1], power[2], power[3]);
    }
}
