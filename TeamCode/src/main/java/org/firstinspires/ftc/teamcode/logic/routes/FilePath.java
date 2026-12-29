package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** Where a DRIVE step drawn in Kinetic's Auto Builder comes from. Immutable. */
public final class FilePath {
    /** Name of the .kpath file. */
    public final String name;
    /** Drive time (s) of the drawn path, from Kinetic's trajectory. */
    public final double seconds;
    /** The drawn start (this route's alliance). */
    public final Pose2 start;
    /** Number of cubic curves; the control points are start, 2 handles, point, 2 handles, ... end. */
    public final int pieces;

    public FilePath(String name, double seconds, Pose2 start, int pieces) {
        this.name = name;
        this.seconds = seconds;
        this.start = start;
        this.pieces = pieces;
    }
}
