package org.firstinspires.ftc.teamcode.kinetic;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import com.kinetic.auto.KineticAutoFile;
import com.kinetic.auto.KineticCommandNode;
import com.kinetic.auto.KineticConstraints;
import com.kinetic.auto.KineticKeepOut;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticPathSampler;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;
import com.kinetic.core.AutoFiles;
import com.kinetic.core.Json;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.PathPlan;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Laptop tool: turns the Java routes into Kinetic Auto Builder files (tools/write-auto-files.sh). It OVERWRITES drawn paths, so it stops
 * when files are there already, unless started with --force.
 */
public final class WriteAutoFilesMain {
    public static final String DEFAULT_DIR = "TeamCode/src/main/assets/kinetic";
    /** MEASURED: top speed (in/s) straight ahead and sideways (Pedro tuner). */
    static final double TOP_FORWARD_IN_S = 60.63;
    static final double TOP_STRAFE_IN_S = 50.62;
    /** Not measured: wheel spacing (in); it only scales how hard the robot turns. */
    private static final double WHEEL_SPACING_IN = 13.5;
    /** TUNE: slowing down at the end of a path (in/s^2); harder and the robot slides past its spot. */
    private static final double BRAKE_IN_S2 = 50.0;
    /** Turning while driving (deg/s, deg/s^2). */
    private static final double TURN_DEG_S = 200.0;
    private static final double TURN_ACCEL_DEG_S2 = 720.0;
    /** First guesses, to be tuned on the robot: correction speed (in/s per in, rad/s per rad) and the power that beats friction. */
    private static final double TRANSLATION_KP = 5.0;
    private static final double ROTATION_KP = 6.0;
    private static final double STATIC_POWER = 0.05;
    /** Power per in/s: full power at the top speed. At 0 Kinetic also ignores STATIC_POWER and ACCEL_POWER. */
    private static final double SPEED_POWER = Math.round(1.0e6 / TOP_FORWARD_IN_S) / 1.0e6;
    /** First guess: power per in/s^2; the motors need about 0.15 s to reach a new speed. */
    private static final double ACCEL_POWER = 0.0025;

    private final Map<String, String> out = new LinkedHashMap<String, String>();
    private final Map<String, Double> commands = new LinkedHashMap<String, Double>();
    private final KineticProject project;

    WriteAutoFilesMain() {
        project = project(Collections.<String, KineticProject.NamedCommandInfo>emptyMap());
    }

    public static void main(String[] args) throws IOException {
        List<String> a = new ArrayList<String>(Arrays.asList(args));
        boolean force = a.remove("--force");
        File dir = new File(a.isEmpty() ? DEFAULT_DIR : a.get(0));
        if (!force && new File(dir, AutoFiles.PROJECT_FILE).exists()) {
            System.err.println(dir + " already has Auto Builder files. Add --force to overwrite them (edits made in Kinetic are lost).");
            System.exit(1);
        }
        Map<String, String> files = files();
        for (Map.Entry<String, String> e : files.entrySet()) {
            File f = new File(dir, e.getKey());
            Files.createDirectories(f.getParentFile().toPath());
            Files.write(f.toPath(), e.getValue().getBytes(StandardCharsets.UTF_8));
        }
        System.out.println(files.size() + " files written to " + dir);
    }

    /** All files by their path below assets/kinetic. */
    static Map<String, String> files() {
        WriteAutoFilesMain w = new WriteAutoFilesMain();
        for (AutoRoute r : RouteCatalog.all()) {
            w.route(r, false);
            if (!RouteCatalog.hasFixedPark(r)) {
                w.route(RouteCatalog.withParkSide(r, RouteCatalog.PLANNED_PARK_SIDE.other()), true);
            }
        }
        Map<String, KineticProject.NamedCommandInfo> info = new LinkedHashMap<String, KineticProject.NamedCommandInfo>();
        for (Map.Entry<String, Double> e : w.commands.entrySet()) {
            info.put(e.getKey(), new KineticProject.NamedCommandInfo(Math.round(e.getValue() * 100.0) / 100.0, describe(e.getKey())));
        }
        w.out.put(AutoFiles.PROJECT_FILE, pretty(project(info).toJson()));
        return w.out;
    }

    // ---- one route ----

    private void route(AutoRoute r, boolean otherPark) {
        String id = KineticRoutes.prefix(r.id());
        RouteAnalysis full = r.analyze();
        List<KineticCommandNode> steps = new ArrayList<KineticCommandNode>();
        List<KineticCommandNode> noTip = new ArrayList<KineticCommandNode>();
        String noTipName = id + " no tip" + (otherPark ? KineticRoutes.OTHER_PARK : "");
        List<KineticCommandNode> group = null;
        String groupGate = "";
        for (int i = 1; i < r.size(); i++) {
            if (r.fullPlanOnly(i) && r.skippedOnGiveUp(i)) {
                throw new IllegalStateException(r.id() + ": step " + i + " has two conditions");
            }
            RouteAnalysis.StepInfo s = r.giveUpOnly(i) ? full.giveUpPlan().step(i) : full.step(i);
            KineticCommandNode n = node(id, i, s, full.timing(), next(r, i));
            if (r.giveUpOnly(i)) {
                if (noTip.isEmpty()) {
                    steps.add(KineticCommandNode.named(command(KineticRoutes.NO_TIP + noTipName, 0.0)));
                }
                noTip.add(n);
                continue;
            }
            String gate = r.fullPlanOnly(i) ? KineticRoutes.FULL_PLAN : r.skippedOnGiveUp(i) ? KineticRoutes.TIP_SEEN : "";
            if (!gate.equals(groupGate)) {
                close(steps, group);
                group = gate.isEmpty() ? null : new ArrayList<KineticCommandNode>(
                        Collections.singletonList(KineticCommandNode.named(command(gate, 0.0))));
                groupGate = gate;
            }
            (group == null ? steps : group).add(n);
        }
        close(steps, group);
        Pose2 start = r.startPose();
        double[] at = {round(start.x), round(start.y), round(start.headingDegrees())};
        String name = id + " " + clean(RouteMenuNames.of(r)) + (otherPark ? KineticRoutes.OTHER_PARK : "");
        auto(name, at, steps);
        if (!noTip.isEmpty()) {
            auto(noTipName, at, noTip);
        }
    }

    private static void close(List<KineticCommandNode> steps, List<KineticCommandNode> group) {
        if (group != null) {
            steps.add(KineticCommandNode.group(KineticCommandNode.SEQUENTIAL, group));
        }
    }

    private void auto(String name, double[] start, List<KineticCommandNode> steps) {
        out.put(AutoFiles.autoFile(name), pretty(new KineticAutoFile(name, null, start, true,
                KineticCommandNode.group(KineticCommandNode.SEQUENTIAL, steps)).toJson()));
    }

    /** The first step after {@code i} that is not a drive; it names the path. */
    private static Step next(AutoRoute r, int i) {
        for (int k = i + 1; k < r.size(); k++) {
            if (r.giveUpOnly(k) == r.giveUpOnly(i) && !(r.step(k) instanceof Step.Drive)) {
                return r.step(k);
            }
        }
        return null;
    }

    private KineticCommandNode node(String id, int index, RouteAnalysis.StepInfo s, TimingModel timing, Step next) {
        if (s.step instanceof Step.Drive) {
            return KineticCommandNode.pathNode(path(id + " " + index + " " + goal(next), s, timing));
        }
        if (s.step instanceof Step.Wait && !((Step.Wait) s.step).isUntil()) {
            return KineticCommandNode.waitNode(((Step.Wait) s.step).seconds());
        }
        return KineticCommandNode.named(command(name(s.step), s.durationSec));
    }

    private static String goal(Step next) {
        if (next instanceof Step.Shoot) {
            return "to shot";
        }
        if (next instanceof Step.Intake) {
            return "to " + ((Step.Intake) next).source();
        }
        return next instanceof Step.Park ? "to park" : "to wait";
    }

    private static String name(Step step) {
        if (step instanceof Step.Shoot) {
            Step.Shoot s = (Step.Shoot) step;
            return "shoot " + s.count() + (s.target().isUpCell() ? "" : " " + s.target().fixedSideOrNull())
                    + (s.hasEndBy() ? " by " + number(s.endBySec()) : "");
        }
        if (step instanceof Step.WaitForTip) {
            Step.WaitForTip w = (Step.WaitForTip) step;
            return "wait for tip" + (w.giveUpByAutoEnd() ? "" : " " + number(w.giveUpSec()));
        }
        if (step instanceof Step.Wait) {
            return "wait until " + number(((Step.Wait) step).untilSec());
        }
        if (step instanceof Step.Intake) {
            Step.Intake in = (Step.Intake) step;
            return in.source() == IntakeSource.GARDEN ? "collect GARDEN"
                    : in.target().x < FieldGeometry.SIZE_IN / 4 ? "collect side FLOWER" : "collect rear FLOWER";
        }
        if (step instanceof Step.Park) {
            return "park";
        }
        throw new IllegalArgumentException("no named command for " + step.describe());
    }

    private String command(String name, double seconds) {
        if (!commands.containsKey(name)) {
            commands.put(name, seconds);
        }
        return name;
    }

    private static String describe(String name) {
        if (name.equals(KineticRoutes.FULL_PLAN)) {
            return "Group condition: left out when the partner's tip was seen late.";
        }
        if (name.equals(KineticRoutes.TIP_SEEN)) {
            return "Group condition: left out when no tip was seen.";
        }
        if (name.startsWith(KineticRoutes.NO_TIP)) {
            return "Runs that auto's steps only when no tip was seen.";
        }
        if (name.startsWith("shoot")) {
            return "Aims with the camera and shoots. Uses the live shooting tunables.";
        }
        if (name.startsWith("collect")) {
            return "Picks up with the live shovel or intake tunables.";
        }
        if (name.startsWith("wait for tip")) {
            return "Waits until the camera sees the HIVE tipped. Without a time, the latest safe time is worked out.";
        }
        return name.equals("park") ? "Ends the auto here." : "Waits until this time on the route clock (s).";
    }

    // ---- one path ----

    private String path(String name, RouteAnalysis.StepInfo s, TimingModel timing) {
        Step.Drive d = (Step.Drive) s.step;
        DrivePath leg = s.path;
        LegMotion m = timing.motion(leg, d.speedFraction(), s.pollenBefore > 0);
        KineticConstraints limits = KineticLegs.limits(project.defaultConstraints, m);
        KineticPath p = KineticLegs.of(name, leg, rounded(limits));
        KineticPathSampler sampler = new KineticPathSampler(p);
        List<KineticPath.EventMarker> markers = new ArrayList<KineticPath.EventMarker>();
        for (PathPlan.EventMarker e : leg.plan().eventMarkers()) {
            String n = e.event.name().toLowerCase(Locale.ROOT).replace('_', ' ');
            command(n, 0.0);
            markers.add(new KineticPath.EventMarker(n, round(sampler.tAtDistance(e.at * sampler.lengthIn())), Double.NaN, null));
        }
        List<KineticPath.ConstraintZone> zones = new ArrayList<KineticPath.ConstraintZone>();
        for (PathPlan.SpeedZone z : leg.plan().speedZones()) {
            double v = Math.min(limits.maxVelIn, BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC * d.speedFraction() * z.speedFraction);
            zones.add(new KineticPath.ConstraintZone("slow", round(sampler.tAtDistance(z.from * sampler.lengthIn())),
                    round(sampler.tAtDistance(z.to * sampler.lengthIn())), rounded(new KineticConstraints(v, limits.maxAccIn, limits.maxDecIn,
                    limits.maxAngVelDeg, limits.maxAngAccDeg, limits.maxCentripetalIn, false))));
        }
        List<KineticPath.Waypoint> points = new ArrayList<KineticPath.Waypoint>();
        for (KineticPath.Waypoint w : p.waypoints) {
            points.add(new KineticPath.Waypoint(round(w.ax), round(w.ay), round(w.prev), round(w.next), null, false));
        }
        List<KineticPath.RotationTarget> turns = new ArrayList<KineticPath.RotationTarget>();
        for (KineticPath.RotationTarget t : p.rotationTargets) {
            turns.add(new KineticPath.RotationTarget(round(t.t), round(t.rotationDeg)));
        }
        String json = json(name, p, points, turns, markers, zones);
        String same = same(json, name);
        if (same != null) {
            return same;
        }
        if (out.containsKey(AutoFiles.pathFile(name))) {
            name += KineticRoutes.OTHER_PARK;           // same step, different path: the other park end
            json = json(name, p, points, turns, markers, zones);
        }
        out.put(AutoFiles.pathFile(name), json);
        return name;
    }

    private static String json(String name, KineticPath p, List<KineticPath.Waypoint> points, List<KineticPath.RotationTarget> turns,
                               List<KineticPath.EventMarker> markers, List<KineticPath.ConstraintZone> zones) {
        return pretty(new KineticPath(name, null, p.frame, points, turns, markers, zones, null, p.globalConstraints, false,
                0.0, round(p.startRotationDeg), 0.0, round(p.endRotationDeg), false, true).toJson());
    }

    /** Name of the file of this route with the same content, or null. */
    private String same(String json, String name) {
        String id = name.substring(0, 3);
        for (Map.Entry<String, String> e : out.entrySet()) {
            String key = e.getKey();
            if (key.startsWith(AutoFiles.PATHS_DIR + "/" + id)) {
                String other = key.substring(AutoFiles.PATHS_DIR.length() + 1, key.lastIndexOf('.'));
                if (e.getValue().equals(json.replace("\"" + name + "\"", "\"" + other + "\""))) {
                    return other;
                }
            }
        }
        return null;
    }

    // ---- the project ----

    private static KineticProject project(Map<String, KineticProject.NamedCommandInfo> commands) {
        double c = FieldGeometry.SIZE_IN / 2.0;
        Map<String, String> from = new LinkedHashMap<String, String>();
        from.put("widthIn", "measured");
        from.put("lengthIn", "measured");
        from.put("maxWheelSpeedIn", "measured");
        from.put("strafeMultiplier", "measured");
        from.put("trackWidthIn", "estimated");
        from.put("wheelbaseIn", "estimated");
        KineticRobotConfig d = KineticRobotConfig.defaults();
        KineticRobotConfig robot = new KineticRobotConfig(BioBuzzConstants.Robot.WIDTH_IN, BioBuzzConstants.Robot.LENGTH_IN, 0.0, "mecanum",
                WHEEL_SPACING_IN, WHEEL_SPACING_IN, d.wheelDiameterIn, TOP_FORWARD_IN_S, Double.NaN, Double.NaN, d.massLb, Double.NaN,
                0.0, 0.0, null, round(TOP_FORWARD_IN_S / TOP_STRAFE_IN_S), from, null);
        KineticConstraints limits = new KineticConstraints(BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC, BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2,
                BRAKE_IN_S2, TURN_DEG_S, TURN_ACCEL_DEG_S2, Double.NaN, false);
        // the app's own keep-out for this field (its corner-to-corner HIVE box)
        KineticKeepOut hive = new KineticKeepOut("preset-hive", "HIVE", KineticKeepOut.RECT, c, c, FieldGeometry.HIVE_FRAME_WIDTH_X_IN,
                FieldGeometry.HIVE_FRAME_DEPTH_Y_IN, 0.0, Double.NaN, null, 1.0, "both", false, true, "preset:biobuzz-2026:hive", null);
        return new KineticProject(KineticLegs.FRAME, KineticProject.DEFAULT_FIELD_PRESET, FieldGeometry.SIZE_IN, 6, robot, true, limits, 1.0,
                "rotate180", "red", new KineticProject.Gains(TRANSLATION_KP, 0, 0, ROTATION_KP, 0, 0, SPEED_POWER, ACCEL_POWER, STATIC_POWER), null,
                Collections.singletonList(hive), 0.0, "warn", commands);
    }

    // ---- text ----

    private static KineticConstraints rounded(KineticConstraints c) {
        return new KineticConstraints(round(c.maxVelIn), round(c.maxAccIn), round(c.maxDecIn), c.maxAngVelDeg, c.maxAngAccDeg, c.maxCentripetalIn, false);
    }

    private static double[] round(double[] p) {
        return p == null ? null : new double[] {round(p[0]), round(p[1])};
    }

    private static double round(double v) {
        return Double.isNaN(v) ? v : Math.round(v * 1000.0) / 1000.0 + 0.0;
    }

    private static String number(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(round(v));
    }

    /** Only characters that Kinetic allows in a file name. */
    private static String clean(String s) {
        String t = s.replaceAll("[^A-Za-z0-9 _-]", " ").replaceAll(" +", " ").trim();
        return t.length() > 40 ? t.substring(0, 40).trim() : t;
    }

    /** JSON with one key per line, as Kinetic writes it. */
    static String pretty(Object v) {
        StringBuilder sb = new StringBuilder();
        pretty(sb, v, "");
        return sb.append('\n').toString();
    }

    private static void pretty(StringBuilder sb, Object v, String indent) {
        String in = indent + "  ";
        if (v instanceof Map && !((Map<?, ?>) v).isEmpty()) {
            String sep = "{\n";
            for (Map.Entry<?, ?> e : ((Map<?, ?>) v).entrySet()) {
                sb.append(sep).append(in);
                Json.writeString(sb, String.valueOf(e.getKey()));
                sb.append(": ");
                pretty(sb, e.getValue(), in);
                sep = ",\n";
            }
            sb.append('\n').append(indent).append('}');
        } else if (v instanceof List && !((List<?>) v).isEmpty()) {
            String sep = "[\n";
            for (Object o : (List<?>) v) {
                sb.append(sep).append(in);
                pretty(sb, o, in);
                sep = ",\n";
            }
            sb.append('\n').append(indent).append(']');
        } else {
            Json.write(sb, v);
        }
    }
}
