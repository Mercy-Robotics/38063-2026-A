package org.firstinspires.ftc.teamcode.kinetic;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.kinetic.auto.KineticConstraints;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticPathSampler;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;
import com.kinetic.auto.KineticTrajectoryGenerator;

import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.PathPlan;

/** Turns our drive legs into Kinetic paths (cubic curves, Pedro frame, inches and degrees). */
public final class KineticLegs {
    /** Kinetic's frame name for our coordinates. */
    public static final String FRAME = "pedro";
    /** A curve of high degree is cut until the cubic pieces are this close to it (in). */
    private static final double FIT_TOL_IN = 0.05;
    private static final int MAX_PIECES = 12;
    private static final int FIT_SAMPLES = 20;
    /** TUNE: share of the wheels' top speed a path may use; the rest is for corrections. */
    static final double POWER_SHARE = 0.92;
    private static final int LIMITS_PER_CURVE = 10;

    private KineticLegs() {
    }

    /** The leg as a Kinetic path that starts and ends at rest. {@code limits}: top speeds and accelerations. */
    public static KineticPath of(String name, DrivePath leg, KineticConstraints limits) {
        if (!leg.plan().pointTowardsZones().isEmpty()) {
            throw new IllegalArgumentException("a point-towards zone cannot be turned into a Kinetic path yet: " + name);
        }
        List<KineticPath.Waypoint> points = waypoints(cubics(leg));
        KineticPath bare = path(name, points, new ArrayList<KineticPath.RotationTarget>(), leg, limits);
        if (leg.plan().rotationTargets().isEmpty() || leg.length() < 1e-6) {
            return bare;
        }
        // our targets sit at a share of the length, Kinetic's at a curve parameter
        KineticPathSampler sampler = new KineticPathSampler(bare);
        List<KineticPath.RotationTarget> turns = new ArrayList<KineticPath.RotationTarget>();
        for (PathPlan.RotationTarget t : leg.plan().rotationTargets()) {
            turns.add(new KineticPath.RotationTarget(sampler.tAtDistance(t.at * sampler.lengthIn()), Math.toDegrees(t.headingRad)));
        }
        return path(name, points, turns, leg, limits);
    }

    /** Straight lines through the corners of {@code way}, with its heading at each one, ending at {@code end}. */
    static KineticPath corners(String name, HeadingProfile way, Pose2 end, KineticConstraints limits) {
        int last = way.vertexCount() - 1;
        List<KineticPath.Waypoint> points = new ArrayList<KineticPath.Waypoint>();
        List<KineticPath.RotationTarget> turns = new ArrayList<KineticPath.RotationTarget>();
        for (int i = 0; i <= last; i++) {
            points.add(new KineticPath.Waypoint(i == last ? end.x : way.x(i), i == last ? end.y : way.y(i), null, null, null, false));
            if (i > 0 && i < last) {
                turns.add(new KineticPath.RotationTarget(i, Math.toDegrees(way.headingAtVertex(i))));
            }
        }
        return new KineticPath(name, null, FRAME, points, turns, null, null, null, limits, false,
                0.0, Math.toDegrees(way.startHeading()), 0.0, end.headingDegrees(), false, true);
    }

    /** Kinetic limits of a leg: {@code base}, lowered to the leg's own top speed, gentle start and gentle stop. */
    public static KineticConstraints limits(KineticConstraints base, LegMotion m) {
        if (m == null) {
            return base;
        }
        return new KineticConstraints(Math.min(base.maxVelIn, m.cruiseInS), Math.min(base.maxAccIn, m.startAccelInS2),
                Math.min(base.decelIn(), m.endDecelInS2), base.maxAngVelDeg, base.maxAngAccDeg, base.maxCentripetalIn, false);
    }

    private static KineticPath path(String name, List<KineticPath.Waypoint> points, List<KineticPath.RotationTarget> turns, DrivePath leg,
                                    KineticConstraints limits) {
        return new KineticPath(name, null, FRAME, points, turns, null, null, null, limits, false,
                0.0, Math.toDegrees(leg.headingAt(0.0)), 0.0, Math.toDegrees(leg.end().heading), false, true);
    }

    /**
     * The path with top speeds that the wheels can really reach. Mecanum wheels are slower sideways, slowest on a diagonal, and turning
     * takes part of their speed; a target that runs away would make the robot brake late.
     */
    public static KineticPath withinReach(KineticPath path, KineticProject project) {
        KineticTrajectory t = KineticTrajectoryGenerator.generate(path, project);
        double ahead = project.robot.maxWheelSpeedIn * POWER_SHARE;
        double sideways = ahead / project.robot.strafeMultiplierOrDefault();
        int count = LIMITS_PER_CURVE * (path.waypoints.size() - 1);
        double[] slowest = new double[count];
        Arrays.fill(slowest, Double.POSITIVE_INFINITY);
        for (int i = 0; i < t.size(); i++) {
            KineticTrajectory.State s = t.state(i);
            double off = Math.toRadians(s.headingDeg - s.rotationDeg);
            double turnPerIn = s.velIn > 1e-6 ? Math.toRadians(Math.abs(s.angVelDeg)) / s.velIn : 0.0;
            double reach = 1.0 / (Math.abs(Math.cos(off)) / ahead + Math.abs(Math.sin(off)) / sideways + turnPerIn * project.effectiveRadiusIn() / ahead);
            int k = Math.min(count - 1, (int) (s.t * LIMITS_PER_CURVE));
            slowest[k] = Math.min(slowest[k], reach);
        }
        List<KineticPath.ConstraintZone> zones = new ArrayList<KineticPath.ConstraintZone>();
        for (int k = 0; k < count; k++) {
            double from = (double) k / LIMITS_PER_CURVE;
            double to = (k + 1.0) / LIMITS_PER_CURVE;
            KineticConstraints c = at(path, (from + to) / 2.0, project);
            double top = c.unlimited ? slowest[k] : Math.min(c.maxVelIn, slowest[k]);
            if (Double.isInfinite(top)) {
                continue;
            }
            zones.add(new KineticPath.ConstraintZone("reach " + k, from, to, new KineticConstraints(top, c.maxAccIn, c.maxDecIn, c.maxAngVelDeg,
                    c.maxAngAccDeg, c.maxCentripetalIn, false)));
        }
        return new KineticPath(path.name, path.folder, path.frame, path.waypoints, path.rotationTargets, path.eventMarkers, zones, path.pointTowardsZones,
                path.globalConstraints, path.useDefaultConstraints, path.startVelIn, path.startRotationDeg, path.endVelIn, path.endRotationDeg,
                path.reversed, path.holonomic);
    }

    private static KineticConstraints at(KineticPath path, double t, KineticProject project) {
        for (KineticPath.ConstraintZone z : path.constraintZones) {
            if (z.minT <= t && t <= z.maxT) {
                return z.constraints;
            }
        }
        return path.effectiveConstraints(project);
    }

    /** A Kinetic path that starts at the robot instead of its drawn start, already moving at {@code speedInS} along it. */
    public static KineticPath startingAt(KineticPath drawn, Pose2 from, double speedInS) {
        List<KineticPath.Waypoint> points = new ArrayList<KineticPath.Waypoint>(drawn.waypoints);
        KineticPath.Waypoint w = points.get(0);
        points.set(0, new KineticPath.Waypoint(from.x, from.y, null, w.next, w.linkedName, w.locked));
        return new KineticPath(drawn.name, drawn.folder, drawn.frame, points, drawn.rotationTargets, drawn.eventMarkers, drawn.constraintZones,
                drawn.pointTowardsZones, drawn.globalConstraints, drawn.useDefaultConstraints, Math.max(0.0, speedInS), from.headingDegrees(),
                drawn.endVelIn, drawn.endRotationDeg, drawn.reversed, drawn.holonomic);
    }

    private static List<KineticPath.Waypoint> waypoints(List<Point2> c) {
        List<KineticPath.Waypoint> out = new ArrayList<KineticPath.Waypoint>();
        for (int i = 0; i < c.size(); i += 3) {
            Point2 at = c.get(i);
            out.add(new KineticPath.Waypoint(at.x, at.y, i == 0 ? null : handle(at, c.get(i - 1)), i + 1 >= c.size() ? null : handle(at, c.get(i + 1)),
                    null, false));
        }
        return out;
    }

    /** null = the handle sits on its point (a straight end). */
    private static double[] handle(Point2 at, Point2 h) {
        return at.distanceTo(h) < 1e-6 ? null : new double[] {h.x, h.y};
    }

    /** Control points of cubic curves along the leg: start, 2 handles, point, 2 handles, ... end. */
    static List<Point2> cubics(DrivePath leg) {
        List<Point2> c = leg.controlPoints();
        if (leg.pieces() > 1 || leg.degree() == 3) {
            return c;
        }
        List<Point2> out = new ArrayList<Point2>();
        if (leg.degree() <= 1) {
            out.add(c.get(0));
            out.add(c.get(0));
            out.add(c.get(1));
            out.add(c.get(1));
            return out;
        }
        for (int n = 1; n <= MAX_PIECES; n++) {
            out = split(c, n);
            if (n == MAX_PIECES || misses(c, out, n) <= FIT_TOL_IN) {
                break;
            }
        }
        return out;
    }

    /** {@code n} cubics with the curve's own points and directions at the cuts (exact for degree 2 and 3). */
    private static List<Point2> split(List<Point2> c, int n) {
        List<Point2> out = new ArrayList<Point2>();
        double h = 1.0 / n;
        out.add(c.get(0));
        for (int i = 0; i < n; i++) {
            Point2 a = at(c, i * h);
            Point2 b = at(c, (i + 1) * h);
            Point2 da = slope(c, i * h);
            Point2 db = slope(c, (i + 1) * h);
            out.add(new Point2(a.x + da.x * h / 3.0, a.y + da.y * h / 3.0));
            out.add(new Point2(b.x - db.x * h / 3.0, b.y - db.y * h / 3.0));
            out.add(b);
        }
        return out;
    }

    /** Largest distance (in) between the curve and its cubics. */
    private static double misses(List<Point2> c, List<Point2> cubics, int n) {
        double worst = 0.0;
        for (int i = 0; i < n; i++) {
            List<Point2> piece = cubics.subList(3 * i, 3 * i + 4);
            for (int k = 1; k < FIT_SAMPLES; k++) {
                double u = (double) k / FIT_SAMPLES;
                worst = Math.max(worst, at(piece, u).distanceTo(at(c, (i + u) / n)));
            }
        }
        return worst;
    }

    private static Point2 at(List<Point2> c, double t) {
        double[] x = new double[c.size()];
        double[] y = new double[c.size()];
        for (int i = 0; i < x.length; i++) {
            x[i] = c.get(i).x;
            y[i] = c.get(i).y;
        }
        for (int level = x.length - 1; level > 0; level--) {
            for (int i = 0; i < level; i++) {
                x[i] += (x[i + 1] - x[i]) * t;
                y[i] += (y[i + 1] - y[i]) * t;
            }
        }
        return new Point2(x[0], y[0]);
    }

    private static Point2 slope(List<Point2> c, double t) {
        int n = c.size() - 1;
        List<Point2> d = new ArrayList<Point2>();
        for (int i = 0; i < n; i++) {
            d.add(new Point2(n * (c.get(i + 1).x - c.get(i).x), n * (c.get(i + 1).y - c.get(i).y)));
        }
        return at(d, t);
    }
}
