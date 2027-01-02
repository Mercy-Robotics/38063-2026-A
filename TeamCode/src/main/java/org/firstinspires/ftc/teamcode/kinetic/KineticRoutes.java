package org.firstinspires.ftc.teamcode.kinetic;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import com.kinetic.auto.KineticAutoFile;
import com.kinetic.auto.KineticCommandNode;
import com.kinetic.auto.KineticConstraints;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;
import com.kinetic.auto.KineticTrajectoryGenerator;
import com.kinetic.core.AutoFiles;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FilePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.HeadingMode;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.LegStop;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PathPlan;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.ShootTarget;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;
import org.firstinspires.ftc.teamcode.logic.routes.WaitTimes;

/**
 * Reads the autos drawn in Kinetic's Auto Builder into {@link AutoRoute}s, so the checker, the menu and the route runner work on them.
 * An auto is a list of paths and named commands ({@link #COMMAND_HELP}). A named command works where the path before it ends and reads
 * the live tunables on the robot.
 */
public final class KineticRoutes {
    /** The named commands an auto may use. */
    public static final String COMMAND_HELP = "shoot 4; shoot 4 AUDIENCE; shoot 4 REAR; shoot 2 by 12.1; collect side FLOWER; collect rear FLOWER; "
            + "collect GARDEN; wait for tip; wait for tip 9.6; wait until 14.5; park; and as the first step of a group: "
            + "only in the full plan; not without a tip; and: without a tip run <auto>";
    /** First step of a group: its steps are left out when the tip was seen late. */
    public static final String FULL_PLAN = "only in the full plan";
    /** First step of a group: its steps are left out when no tip was seen. */
    public static final String TIP_SEEN = "not without a tip";
    /** Runs the steps of another auto when no tip was seen. */
    public static final String NO_TIP = "without a tip run ";
    /** End of the name of an auto that parks at the other end of the LOADING ZONE. */
    public static final String OTHER_PARK = " other park";

    private static final Pattern SHOOT = Pattern.compile("shoot (\\d+)(?: (AUDIENCE|REAR))?(?: by (\\d+(?:\\.\\d+)?))?");
    private static final Pattern TIP = Pattern.compile("wait for tip(?: (\\d+(?:\\.\\d+)?))?");
    private static final Pattern UNTIL = Pattern.compile("wait until (\\d+(?:\\.\\d+)?)");
    /** Same heading at both ends within this (deg) = the robot holds its heading. */
    private static final double SAME_HEADING_DEG = 0.05;
    /** Point-towards zones become a rotation target every this many degrees. */
    private static final double TURN_SAMPLE_DEG = 2.0;

    /** Route 1 without the rear FLOWER: only here, to compare with route 1 on the robot. Its files are drawn by hand. */
    public static final String SHORT_ROUTE_1 = "self_flower_short_park";
    private static final String SHORT_PREFIX = "R01S";

    /** Menu number and Java route id: "R01" is the auto of route 1. */
    static String prefix(String id) {
        if (id.equals(SHORT_ROUTE_1)) {
            return SHORT_PREFIX;
        }
        return String.format(Locale.ROOT, "R%02d", RouteCatalog.menuNumber(id));
    }

    private final AutoFiles files;
    public final KineticProject project;
    private final Map<String, KineticPath> paths = new HashMap<String, KineticPath>();
    private final Map<String, KineticTrajectory> trajectories = new HashMap<String, KineticTrajectory>();
    private final List<AutoRoute> routes = new ArrayList<AutoRoute>();
    private final Map<String, AutoRoute> otherPark = new HashMap<String, AutoRoute>();
    private final Map<String, String> problems = new LinkedHashMap<String, String>();

    /** Reads every route the files have. Throws if the project file is missing or broken. */
    public KineticRoutes(AutoFiles files) {
        this.files = files;
        project = KineticProject.parse(text(AutoFiles.PROJECT_FILE));
        List<AutoRoute> wanted = new ArrayList<AutoRoute>(RouteCatalog.all());
        if (autoName(SHORT_PREFIX, false) != null) {
            wanted.add(shortRoute1());
        }
        for (AutoRoute java : wanted) {
            String name = autoName(prefix(java.id()), false);
            if (name == null) {
                problems.put(prefix(java.id()), "no auto file");
                continue;
            }
            try {
                routes.add(read(name, java));
            } catch (RuntimeException e) {
                problems.put(name, String.valueOf(e.getMessage()));
            }
        }
    }

    /** Name, text and start of the short route 1; its steps come from its file. */
    private static AutoRoute shortRoute1() {
        AutoRoute r = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        Pose2 s = r.startPose();
        return AutoRoute.builder(SHORT_ROUTE_1).title("SHORT: SHOOT 4, SIDE FLOWER, SHOOT 4, PARK")
                .description("Route 1 without the rear FLOWER: it parks earlier and holds no POLLEN at the end.")
                .startTile(r.startTile()).start(s.x, s.y, s.headingDegrees()).note(r.step(0).note()).build();
    }

    /** Autos that could not be read, and why ("name: reason"). A copy: the other park side is read in the background. */
    public synchronized List<String> problems() {
        List<String> out = new ArrayList<String>();
        for (Map.Entry<String, String> e : problems.entrySet()) {
            out.add(e.getKey() + ": " + e.getValue());
        }
        return out;
    }

    /** All routes that could be read, in menu order (RED). */
    public List<AutoRoute> all() {
        return new ArrayList<AutoRoute>(routes);
    }

    /** The route that parks at the {@code side} end; null if it has no such auto (a team route keeps its park). */
    public synchronized AutoRoute withParkSide(AutoRoute planned, ParkSide side) {
        if (RouteCatalog.hasFixedPark(planned)) {
            return null;
        }
        if (side == RouteCatalog.PLANNED_PARK_SIDE) {
            return planned;
        }
        String name = autoName(prefix(planned.id()), true);
        if (name == null) {
            return null;
        }
        if (!otherPark.containsKey(name)) {
            AutoRoute r = null;
            try {
                r = read(name, planned);
            } catch (RuntimeException e) {
                problems.put(name, String.valueOf(e.getMessage()));
            }
            otherPark.put(name, r);
        }
        return otherPark.get(name);
    }

    /** The drawn paths, turned for the alliance. */
    public synchronized Map<String, KineticPath> pathsFor(Alliance alliance) {
        Map<String, KineticPath> out = new HashMap<String, KineticPath>();
        for (Map.Entry<String, KineticPath> e : paths.entrySet()) {
            out.put(e.getKey(), e.getValue().forAlliance(project, alliance == Alliance.BLUE ? "blue" : "red"));
        }
        return out;
    }

    private String autoName(String prefix, boolean other) {
        for (String name : files.names(AutoFiles.AUTOS_DIR)) {
            if (name.startsWith(prefix + " ") && !name.startsWith(prefix + " no tip") && name.endsWith(OTHER_PARK) == other) {
                return name;
            }
        }
        return null;
    }

    private String text(String rel) {
        byte[] b = files.read(rel);
        if (b == null) {
            throw new IllegalArgumentException("the file " + rel + " is missing");
        }
        return new String(b, StandardCharsets.UTF_8);
    }

    // ---- one auto ----

    /** Collects the steps of one auto. */
    private final class Reader {
        final AutoRoute.Builder out;
        /** Where the robot is after the step added last. */
        Pose2 at;

        Reader(AutoRoute.Builder out, Pose2 start) {
            this.out = out;
            this.at = start;
        }

        void group(KineticCommandNode group, boolean fullPlan, boolean tipSeen, boolean noTip) {
            for (KineticCommandNode n : group.children) {
                if (KineticCommandNode.SEQUENTIAL.equals(n.type)) {
                    boolean gated = !n.children.isEmpty() && KineticCommandNode.NAMED.equals(n.children.get(0).type);
                    String first = gated ? n.children.get(0).name.trim() : "";
                    group(n, fullPlan || first.equals(FULL_PLAN), tipSeen || first.equals(TIP_SEEN), noTip);
                } else if (KineticCommandNode.NAMED.equals(n.type) && (n.name.trim().equals(FULL_PLAN) || n.name.trim().equals(TIP_SEEN))) {
                    if (n != group.children.get(0)) {
                        throw new IllegalArgumentException("\"" + n.name + "\" must be the first step of a group");
                    }
                } else if (KineticCommandNode.NAMED.equals(n.type) && n.name.startsWith(NO_TIP)) {
                    String other = n.name.substring(NO_TIP.length()).trim();
                    Pose2 before = at;
                    group(KineticAutoFile.parse(text(AutoFiles.autoFile(other)), other, null).command, fullPlan, tipSeen, true);
                    at = before;                    // normally these steps are skipped
                } else {
                    out.add(step(n));
                    if (fullPlan) {
                        out.fullPlanOnly();
                    }
                    if (tipSeen) {
                        out.skippedOnGiveUp();
                    }
                    if (noTip) {
                        out.giveUpOnly();
                    }
                }
            }
        }

        private Step step(KineticCommandNode n) {
            if (KineticCommandNode.PATH.equals(n.type)) {
                Step.Drive d = drive(n.path);
                at = d.target();
                return d;
            }
            if (KineticCommandNode.WAIT.equals(n.type)) {
                return new Step.Wait(n.seconds, "");
            }
            if (KineticCommandNode.NAMED.equals(n.type)) {
                return command(n.name.trim(), at);
            }
            throw new IllegalArgumentException("a \"" + n.type + "\" step is not supported: use paths, waits, named commands and sequential groups");
        }
    }

    private synchronized AutoRoute read(String name, AutoRoute java) {
        KineticAutoFile f = KineticAutoFile.parse(text(AutoFiles.autoFile(name)), name, null);
        if (f.startingPose == null) {
            throw new IllegalArgumentException("the auto has no starting pose");
        }
        Pose2 start = Pose2.ofDegrees(f.startingPose[0], f.startingPose[1], f.startingPose[2]);
        AutoRoute.Builder b = AutoRoute.builder(java.id()).title(java.title()).description(java.description()).startTile(java.startTile())
                .start(start.x, start.y, start.headingDegrees());
        b.note(java.step(0).note());
        if (!Double.isNaN(java.partnerTipSec())) {
            b.partnerTipsFirst(java.partnerTipSec());
        }
        new Reader(b, start).group(f.command, false, false, false);
        AutoRoute route = b.build();
        for (Step s : route.steps()) {
            if (s instanceof Step.WaitForTip && ((Step.WaitForTip) s).giveUpByAutoEnd()) {
                return WaitTimes.fill(route);
            }
        }
        return route;
    }

    // ---- named commands ----

    /** The step a named command stands for, done at {@code at}. */
    static Step command(String name, Pose2 at) {
        Matcher m = SHOOT.matcher(name);
        if (m.matches()) {
            ShootTarget target = m.group(2) == null ? ShootTarget.upCell() : ShootTarget.fixedSide(Side.valueOf(m.group(2)));
            Step.Shoot s = new Step.Shoot(target, at, Integer.parseInt(m.group(1)), Double.NaN, "");
            return m.group(3) == null ? s : s.withEndBy(Double.parseDouble(m.group(3)));
        }
        m = TIP.matcher(name);
        if (m.matches()) {
            // a time in the name is kept (agreed with a partner); without one WaitTimes works it out
            return m.group(1) != null ? new Step.WaitForTip(Double.parseDouble(m.group(1)), "")
                    : new Step.WaitForTip(1.0, "").withGiveUpByAutoEnd();
        }
        m = UNTIL.matcher(name);
        if (m.matches()) {
            return Step.Wait.until(Double.parseDouble(m.group(1)), "");
        }
        if (name.equals("collect side FLOWER") || name.equals("collect rear FLOWER")) {
            double[] c = flower(name.equals("collect side FLOWER"));
            return Step.Intake.flower(new Point2(c[0], c[1]), GameRules.FLOWER_POLLEN, "");
        }
        if (name.equals("collect GARDEN")) {
            return garden(at);
        }
        if (name.equals("park")) {
            return new Step.Park(at, "");
        }
        throw new IllegalArgumentException("unknown named command \"" + name + "\"; known: " + COMMAND_HELP);
    }

    /** RED: our FLOWER on the side wall, or the one on the rear wall (in). */
    static double[] flower(boolean side) {
        double[] best = null;
        for (double[] c : FieldGeometry.FLOWER_CENTERS_IN) {
            boolean hit = side ? c[0] < FieldGeometry.SIZE_IN / 4 : c[1] > FieldGeometry.SIZE_IN * 3 / 4 && c[0] < FieldGeometry.SIZE_IN / 2;
            best = hit ? c : best;
        }
        return best;
    }

    /** The GARDEN pick-up straight ahead of its line-up pose. */
    private static Step garden(Pose2 lineUp) {
        Point2 row = new AllianceField(new FieldModel(), Alliance.RED).ownGardenPollenCenter();
        int count = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        Step.Intake probe = new Step.Intake(IntakeSource.GARDEN, row, lineUp, BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC, count, "");
        Pose2 pickUp = StraightPickup.pointBehind(lineUp, -StraightPickup.of(probe).standoffIn);
        return new Step.Intake(IntakeSource.GARDEN, row, pickUp, BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC, count, "");
    }

    // ---- paths ----

    /** The DRIVE step of a drawn path (RED). */
    private Step.Drive drive(String name) {
        KineticPath p = paths.get(name);
        if (p == null) {
            p = KineticLegs.withinReach(KineticPath.parse(text(AutoFiles.pathFile(name)), name, null), project);
            trajectories.put(name, KineticTrajectoryGenerator.generate(p, project));
            paths.put(name, p);
        }
        KineticTrajectory t = trajectories.get(name);
        int n = p.waypoints.size() - 1;
        List<Point2> handles = new ArrayList<Point2>();
        boolean straight = n == 1;
        for (int i = 0; i < n; i++) {
            KineticPath.Waypoint a = p.waypoints.get(i);
            KineticPath.Waypoint b = p.waypoints.get(i + 1);
            straight &= a.next == null && b.prev == null;
            handles.add(a.next == null ? new Point2(a.ax, a.ay) : new Point2(a.next[0], a.next[1]));
            handles.add(b.prev == null ? new Point2(b.ax, b.ay) : new Point2(b.prev[0], b.prev[1]));
            if (i + 1 < n) {
                handles.add(new Point2(b.ax, b.ay));
            }
        }
        if (straight) {
            handles.clear();
        }
        PathPlan plan = turns(p, t);
        for (KineticPath.EventMarker m : p.eventMarkers) {
            plan = plan.withEvent(share(t, m.t), event(m.name));
        }
        KineticPath.Waypoint first = p.waypoints.get(0);
        KineticPath.Waypoint last = p.waypoints.get(n);
        boolean still = plan.rotationTargets().isEmpty()
                && Angles.distance(Math.toRadians(p.startRotationDeg), Math.toRadians(p.endRotationDeg)) <= Math.toRadians(SAME_HEADING_DEG);
        KineticConstraints c = p.effectiveConstraints(project);
        double speed = Math.max(0.05, Math.min(1.0, c.maxVelIn / project.defaultConstraints.maxVelIn));
        LegStop stop = c.decelIn() <= BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2 + 1e-6 && speed < 0.5 ? LegStop.GENTLE : LegStop.AUTO;
        return new Step.Drive(handles, Pose2.ofDegrees(last.ax, last.ay, p.endRotationDeg), still ? HeadingMode.CONSTANT : HeadingMode.LINEAR, null,
                false, speed, name, false, false, stop, plan, "")
                .withFile(new FilePath(name, t.totalTimeS(), Pose2.ofDegrees(first.ax, first.ay, p.startRotationDeg), straight ? 1 : n));
    }

    private static double share(KineticTrajectory t, double at) {
        return t.lengthIn() < 1e-9 ? 1.0 : Math.max(0.0, Math.min(1.0, t.sampler().distanceAtT(at) / t.lengthIn()));
    }

    /** The turns of a path; a point-towards zone is sampled from the trajectory. */
    private static PathPlan turns(KineticPath p, KineticTrajectory t) {
        PathPlan plan = PathPlan.NONE;
        if (p.pointTowardsZones.isEmpty()) {
            for (KineticPath.RotationTarget r : p.rotationTargets) {
                plan = plan.withRotationTarget(share(t, r.t), r.rotationDeg);
            }
            return plan;
        }
        double last = p.startRotationDeg;
        for (int i = 1; i + 1 < t.size(); i++) {
            KineticTrajectory.State s = t.state(i);
            if (Math.abs(Angles.error(Math.toRadians(last), Math.toRadians(s.rotationDeg))) >= Math.toRadians(TURN_SAMPLE_DEG)) {
                plan = plan.withRotationTarget(s.distIn / t.lengthIn(), s.rotationDeg);
                last = s.rotationDeg;
            }
        }
        return plan;
    }

    private static PathPlan.Event event(String name) {
        String n = name.trim().toLowerCase(Locale.ROOT);
        if (n.equals("spin up")) {
            return PathPlan.Event.SPIN_UP;
        }
        if (n.equals("intake on")) {
            return PathPlan.Event.INTAKE_ON;
        }
        if (n.equals("intake off")) {
            return PathPlan.Event.INTAKE_OFF;
        }
        throw new IllegalArgumentException("unknown event marker \"" + name + "\"; known: spin up, intake on, intake off");
    }
}
