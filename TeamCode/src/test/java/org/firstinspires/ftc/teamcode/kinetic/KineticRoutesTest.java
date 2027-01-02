package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.TreeSet;

import com.kinetic.core.AssetLister;
import com.kinetic.core.AssetProvider;
import com.kinetic.core.AutoFiles;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.run.MenuMemory;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.junit.After;
import org.junit.Test;

/** The Java routes, written as Auto Builder files and read back, are the same routes. */
public class KineticRoutesTest {
    private static KineticRoutes read;
    private static KineticRoutes shipped;

    static final class Memory implements AssetProvider, AssetLister {
        private final Map<String, String> files;

        Memory(Map<String, String> files) {
            this.files = files;
        }

        @Override
        public byte[] read(String path) {
            String s = path.startsWith("kinetic/") ? files.get(path.substring(8)) : null;
            return s == null ? null : s.getBytes(StandardCharsets.UTF_8);
        }

        @Override
        public String[] list(String dir) {
            TreeSet<String> names = new TreeSet<String>();
            for (String f : files.keySet()) {
                if (("kinetic/" + f).startsWith(dir + "/")) {
                    names.add(("kinetic/" + f).substring(dir.length() + 1));
                }
            }
            return names.toArray(new String[0]);
        }
    }

    /** The Java routes, written and read back (no files on disk). */
    static synchronized KineticRoutes fresh() {
        if (read == null) {
            read = new KineticRoutes(new AutoFiles(null, new Memory(WriteAutoFilesMain.files())));
        }
        return read;
    }

    /** The files in the app, as drawn (and edited) in Kinetic. */
    static synchronized KineticRoutes shipped() {
        if (shipped == null) {
            try {
                shipped = new KineticRoutes(new AutoFiles(null, new Memory(shippedFiles())));
            } catch (IOException e) {
                throw new IllegalStateException(e);
            }
        }
        return shipped;
    }

    private static Map<String, String> shippedFiles() throws IOException {
        Map<String, String> files = new TreeMap<String, String>();
        File root = new File("src/main/assets/kinetic");
        for (String dir : new String[] {".", "paths", "autos"}) {
            File[] found = new File(root, dir).listFiles();
            for (File f : found == null ? new File[0] : found) {
                if (f.isFile()) {
                    files.put((dir.equals(".") ? "" : dir + "/") + f.getName(), new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
                }
            }
        }
        return files;
    }

    @Test
    public void everyFileInTheAppCanBeRead() {
        KineticRoutes k = shipped();
        for (AutoRoute r : k.all()) {
            k.withParkSide(r, RouteCatalog.PLANNED_PARK_SIDE.other());
        }
        assertTrue(k.problems().toString(), k.problems().isEmpty());
        assertEquals("the menu routes and the short route 1", RouteCatalog.all().size() + 1, k.all().size());
    }

    /** The short route 1 is route 1 without the rear FLOWER, and its plan ends 1 s or more before AUTO does. */
    @Test
    public void theShortRoute1HasTimeToSpare() {
        KineticRoutes k = shipped();
        AutoRoute full = k.all().get(0);
        AutoRoute quick = k.all().get(k.all().size() - 1);
        assertEquals(KineticRoutes.SHORT_ROUTE_1, quick.id());
        for (ParkSide side : ParkSide.values()) {
            AutoRoute a = k.withParkSide(full, side);
            AutoRoute b = k.withParkSide(quick, side);
            double end = b.analyze().totalSeconds();
            System.out.printf("short route 1, park %s: %.2f s, full %.2f s%n", side, end, a.analyze().totalSeconds());
            assertTrue("ends at " + end, end <= GameRules.AUTO_DURATION_SEC - 1.0);
            assertEquals("the same shots", a.analyze().pollenShot(), b.analyze().pollenShot());
            assertEquals(0.0, a.analyze().endPose().distanceTo(b.analyze().endPose()), 0.01);
        }
    }

    /** Route 13 in "Kinetic Auto Routes", then "Auto Route Picker", which has no route 13: the alliance stays, nothing runs until a route is picked. */
    @Test
    public void aMenuWithoutRoute13KeepsTheAllianceAndAsksForARoute() {
        for (Alliance a : Alliance.values()) {
            rememberTheShortRoute1(a);
            assertAsksForARoute(RouteCatalog.all(), a);
        }
    }

    /** The same if the file of route 13 is damaged, or gone, at the next INIT. */
    @Test
    public void aDamagedOrMissingFileKeepsTheAllianceAndAsksForARoute() throws IOException {
        for (String text : new String[] {"{ damaged", null}) {
            Map<String, String> files = shippedFiles();
            for (String f : shippedFiles().keySet()) {
                if (f.startsWith("autos/R01S ")) {
                    files.remove(f);
                    if (text != null) {
                        files.put(f, text);
                    }
                }
            }
            KineticRoutes k = new KineticRoutes(new AutoFiles(null, new Memory(files)));
            assertEquals(text, RouteCatalog.all().size(), k.all().size());
            assertEquals(text == null, k.problems().isEmpty());
            rememberTheShortRoute1(Alliance.BLUE);
            assertAsksForARoute(k.all(), Alliance.BLUE);
        }
    }

    @After
    public void forgetTheMenu() {
        MenuMemory.clear();
    }

    private static void rememberTheShortRoute1(Alliance a) {
        RoutePicker p = new RoutePicker(shipped().all(), Alliance.RED);
        p.select(shipped().all().size() - 1);
        p.setAlliance(a);
        assertEquals(KineticRoutes.SHORT_ROUTE_1, p.choice().route.id());
        MenuMemory.remember(p);
        RoutePicker again = new RoutePicker(shipped().all(), a.opposite());
        assertTrue("the same program opens on it", MenuMemory.restoreInto(again));
        assertEquals(KineticRoutes.SHORT_ROUTE_1, again.choice().route.id());
        assertEquals(a, again.alliance());
        assertTrue(again.readiness(VisionFrame.Status.OK).canStart());
    }

    private static void assertAsksForARoute(List<AutoRoute> routes, Alliance a) {
        for (int init = 1; init <= 2; init++) {         // the second INIT asks again
            RoutePicker p = new RoutePicker(routes, a.opposite());
            assertFalse(MenuMemory.restoreInto(p));
            assertEquals(a, p.alliance());
            press(p, false, false);
            MenuMemory.remember(p);
            assertEquals("Saved route 13 is not in this program. Choose a route.", p.readiness(VisionFrame.Status.OK).refusal);
            List<String> screen = p.screen(VisionFrame.Status.OK, null);
            assertEquals(">>> REFUSED: choose a route", screen.get(0));
            assertEquals("Saved route 13 is not in this program.", screen.get(1));
            for (String line : screen) {
                assertTrue(line, line.length() <= ScreenText.MAX && !line.startsWith("Start"));
            }
        }
        RoutePicker p = new RoutePicker(routes, a.opposite());
        MenuMemory.restoreInto(p);
        press(p, false, true);                          // the alliance alone is not a route
        assertFalse(p.readiness(VisionFrame.Status.OK).canStart());
        int shown = p.routeIndex();
        assertTrue(p.screen(VisionFrame.Status.OK, null).toString().contains("Route " + (shown + 1) + "/"));
        press(p, true, false);
        assertEquals("the first press takes the route on the screen", shown, p.routeIndex());
        assertTrue(p.readiness(VisionFrame.Status.OK).canStart());
        assertEquals(Alliance.BLUE, p.alliance());
        MenuMemory.remember(p);
        assertTrue("the picked route is kept", MenuMemory.restoreInto(new RoutePicker(routes, Alliance.RED)));
    }

    private static void press(RoutePicker p, boolean nextRoute, boolean blue) {
        p.buttons(false, false, false, nextRoute, false, blue, false);
        p.buttons(false, false, false, false, false, false, false);
    }

    @Test
    public void everyRouteComesBack() {
        KineticRoutes k = fresh();
        assertTrue(k.problems().toString(), k.problems().isEmpty());
        assertEquals(RouteCatalog.all().size(), k.all().size());
        StringBuilder wrong = new StringBuilder();
        for (int i = 0; i < k.all().size(); i++) {
            AutoRoute java = RouteCatalog.all().get(i);
            compare(java, k.all().get(i), wrong);
            if (!RouteCatalog.hasFixedPark(java)) {
                AutoRoute other = k.withParkSide(k.all().get(i), RouteCatalog.PLANNED_PARK_SIDE.other());
                assertNotNull(java.id() + " " + k.problems(), other);
                compare(RouteCatalog.withParkSide(java, RouteCatalog.PLANNED_PARK_SIDE.other()), other, wrong);
            }
        }
        assertTrue(wrong.toString(), wrong.length() == 0);
    }

    /** Compares step kinds, poses and driven paths; the no-tip steps may sit elsewhere in the list. */
    private static void compare(AutoRoute java, AutoRoute file, StringBuilder wrong) {
        String id = java.id();
        RouteAnalysis a = java.analyze();
        RouteAnalysis b = file.analyze();
        System.out.printf("%s java %.2f s, file %.2f s%n", id, a.totalSeconds(), b.totalSeconds());
        if (java.size() != file.size()) {
            wrong.append(id).append(": ").append(java.size()).append(" steps, file ").append(file.size()).append('\n');
            return;
        }
        for (int pass = 0; pass < 2; pass++) {
            int j = 0;
            for (int i = 0; i < java.size(); i++) {
                if (java.giveUpOnly(i) != (pass == 1)) {
                    continue;
                }
                while (file.giveUpOnly(j) != (pass == 1)) {
                    j++;
                }
                step(id + " step " + i, (pass == 1 ? a.giveUpPlan() : a).step(i), (pass == 1 ? b.giveUpPlan() : b).step(j), wrong);
                if (java.fullPlanOnly(i) != file.fullPlanOnly(j) || java.skippedOnGiveUp(i) != file.skippedOnGiveUp(j)) {
                    wrong.append(id).append(" step ").append(i).append(": other condition\n");
                }
                j++;
            }
        }
    }

    private static void step(String at, RouteAnalysis.StepInfo a, RouteAnalysis.StepInfo b, StringBuilder wrong) {
        if (a.step.kind() != b.step.kind()) {
            wrong.append(at).append(": ").append(a.step.describe()).append(" became ").append(b.step.describe()).append('\n');
            return;
        }
        if (a.step instanceof Step.WaitForTip) {
            // worked out again from the drawn paths: Kinetic's careful speeds need more time, so the robot may give up earlier, not later
            Step.WaitForTip w = (Step.WaitForTip) a.step;
            Step.WaitForTip v = (Step.WaitForTip) b.step;
            double earlier = w.giveUpSec() - v.giveUpSec();
            if (earlier > 2.0 || earlier < -0.3 || w.hasLateBranch() != v.hasLateBranch()
                    || w.giveUpByAutoEnd() != v.giveUpByAutoEnd()) {
                wrong.append(at).append(": ").append(w.describe()).append(" became ").append(v.describe()).append('\n');
            }
        } else if (!(a.step instanceof Step.Drive) && !(a.step instanceof Step.Start)
                && !a.step.describe().replace("-0 deg", "0 deg").equals(b.step.describe().replace("-0 deg", "0 deg"))) {
            wrong.append(at).append(": ").append(a.step.describe()).append(" became ").append(b.step.describe()).append('\n');
        }
        near(at + " from", a.from, b.from, 0.05, wrong);
        near(at + " to", a.to, b.to, 0.05, wrong);
        if (a.step instanceof Step.Drive && (a.path == null) != (b.path == null)) {
            wrong.append(at).append(": only one of the two has a path\n");
        }
        if (a.path != null && b.path != null) {
            DrivePath p = a.path;
            DrivePath q = b.path;
            for (int i = 0; i <= 20; i++) {
                near(at + " path " + i, p.poseAt(p.length() * i / 20.0), q.poseAt(q.length() * i / 20.0), 0.12, wrong);
            }
            if (Math.abs(a.durationSec - b.durationSec) > 0.25) {
                System.out.printf("   %s drive: java %.2f s, file %.2f s%n", at, a.durationSec, b.durationSec);
            }
            // a drawn path takes longer (Kinetic's careful speeds): within the same window as the give-up time above
            double later = b.durationSec - a.durationSec;
            if (later > 2.0 || later < -0.3) {
                wrong.append(at).append(": the drive takes ").append(later).append(" s longer from the file\n");
            }
        }
    }

    private static void near(String at, Pose2 a, Pose2 b, double tolIn, StringBuilder wrong) {
        double deg = Math.toDegrees(Angles.distance(a.heading, b.heading));
        if (a.distanceTo(b) > tolIn || deg > 0.3) {
            wrong.append(at).append(": ").append(a).append(" became ").append(b).append('\n');
        }
    }
}
