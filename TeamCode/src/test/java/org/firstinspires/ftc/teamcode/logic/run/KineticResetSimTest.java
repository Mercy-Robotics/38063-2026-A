package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.FusedPoseFilter;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * The swap switch for AUTO (Positioning.POSE_FILTER): CURRENT resets the odometry at a shooting stop to the camera average (as before);
 * KINETIC resets it to Kinetic's filter at the same stop.
 */
public class KineticResetSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static RouteWorld run(Alliance a, boolean kinetic, StringBuilder lines) {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(a);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.kineticResets = kinetic;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        w.executor.useShadow(org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose.shadow(w.plan.field().model()));
        w.realOdometryReset = true;
        w.cameraBiasY = -1.0;
        w.partnerTipAt = r.partnerTipSec();
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            for (String line : w.executor.poseCompareLines()) {
                lines.append(line).append('\n');
            }
        }
        return w;
    }

    /** No shadow given (tests, a failed start): no PoseCmp lines, and KINETIC falls back to the camera. */
    @Test
    public void withoutAShadowTheCameraResets() {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(Alliance.RED);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.kineticResets = true;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        w.realOdometryReset = true;
        w.cameraBiasY = -1.0;
        w.partnerTipAt = r.partnerTipSec();
        boolean byTags = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            assertTrue(w.executor.poseCompareLines().isEmpty());
        }
        for (RouteExecutor.Event e : w.executor.events()) {
            byTags |= e.text.startsWith("odometry reset by the AprilTags");
        }
        assertTrue("finished", w.executor.finished());
        assertTrue("reset by the camera", byTags);
    }

    /** The filter breaks after the start: its old pose is never used, the camera resets. */
    @Test
    public void aBrokenFilterLeavesTheResetToTheCamera() {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(Alliance.RED);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.kineticResets = true;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        KineticShadow.Config sc = KineticShadow.Config.fromConstants();
        KineticFusedPose real = new KineticFusedPose(sc);
        FusedPoseFilter breaks = (FusedPoseFilter) Proxy.newProxyInstance(FusedPoseFilter.class.getClassLoader(), new Class<?>[] {FusedPoseFilter.class},
                (proxy, method, args) -> {
                    // once it stands at the second shooting stop: the old pose is near enough to be taken
                    if (method.getName().equals("addOdometry") && w.t > 10.0 && w.executor.phase() == RouteExecutor.Phase.CONFIRMING_TIP) {
                        throw new IllegalStateException("broken");
                    }
                    return method.invoke(real, args);
                });
        w.executor.useShadow(new KineticShadow(w.plan.field().model(), sc, breaks));
        w.realOdometryReset = true;
        w.cameraBiasY = -1.0;
        w.partnerTipAt = r.partnerTipSec();
        boolean failed = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            for (String line : w.executor.poseCompareLines()) {
                failed |= line.contains("FAILED");
            }
        }
        assertTrue("the filter broke", failed);
        assertTrue("finished", w.executor.finished());
        assertTrue("reset by the camera: " + w.executor.events(), w.said("odometry reset by the AprilTags"));
        assertFalse("never by the broken filter", w.said("odometry reset by the Kinetic filter"));
    }

    /** The shipped switch (user, 2026-12-28). */
    @Test
    public void theShippedFilterIsKinetic() {
        assertTrue(AutoAimSettings.Positioning.POSE_FILTER == AutoAimSettings.Positioning.PoseFilter.KINETIC);
        assertTrue(RouteExecutor.Config.fromConstants().kineticResets);
    }

    /** Route 1, both alliances, the camera 1 in off; once CURRENT, once KINETIC. */
    @Test
    public void eachSwitchResetsWithItsOwnFilter() {
        for (Alliance a : Alliance.values()) {
            for (boolean kinetic : new boolean[] {false, true}) {
                StringBuilder lines = new StringBuilder();
                RouteWorld w = run(a, kinetic, lines);
                String what = a + (kinetic ? " KINETIC" : " CURRENT");
                assertTrue(what + ": finished", w.executor.finished());
                boolean byTags = false;
                boolean byKinetic = false;
                for (RouteExecutor.Event e : w.executor.events()) {
                    byTags |= e.text.startsWith("odometry reset by the AprilTags");
                    byKinetic |= e.text.startsWith("odometry reset by the Kinetic filter");
                }
                assertTrue(what + ": reset by its own filter: " + w.executor.events(), kinetic ? byKinetic : byTags);
                assertFalse(what + ": never by the other one", kinetic ? byTags : byKinetic);
                // the odometry was right and the camera reads y 1 in low: a reset moves it that way (the filter maybe only part of it)
                double dy = w.odometryErrorY();
                assertEquals(what + ": the odometry x stays", 0.0, w.odometryErrorX(), 0.15);
                assertTrue(what + ": the odometry y ends " + dy + " in off", dy < (kinetic ? -0.1 : -0.85) && dy > -1.15);
                String log = lines.toString();
                assertTrue(what + ": RESET line", log.contains("RESET where=auto filter=" + (kinetic ? "KINETIC" : "CURRENT")));
                assertTrue(what + ": FIX lines", log.contains("FIX tags="));
                assertTrue(what + ": START line", log.contains("START auto start"));
            }
        }
    }
}
