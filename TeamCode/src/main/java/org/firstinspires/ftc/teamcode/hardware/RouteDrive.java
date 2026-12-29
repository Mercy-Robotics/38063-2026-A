package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;

/** What the AUTO needs from the drive: Pedro ({@link PedroDrive}) or Kinetic ({@link KineticRouteDrive}). */
public interface RouteDrive {
    /** Reads the odometry. Call once per loop, first. */
    void update();

    /** Odometry pose (in, rad). */
    Pose2 pose();

    /** Tells odometry the real pose (in, rad). */
    void setPose(Pose2 pose);

    /** in/s */
    double speedInPerSec();

    /** rad/s */
    double omegaRadPerSec();

    /** Does what the route runner asks this loop. */
    void apply(DriveCommand command);

    /** Zero power. */
    void stop();
}
