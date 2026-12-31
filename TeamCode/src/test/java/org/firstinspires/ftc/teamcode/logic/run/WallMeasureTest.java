package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

public class WallMeasureTest {
    private static double closing;
    private static double startGap;

    /** Distance (in) from the robot's outline to the nearest wall. */
    private static double wallGap(RouteWorld w) {
        Rect b = Footprint.of(w.pose()).bounds();
        Rect f = w.plan.field().fieldRect();
        return Math.min(Math.min(b.minX - f.minX, f.maxX - b.maxX), Math.min(b.minY - f.minY, f.maxY - b.maxY));
    }

    private static void one(AutoRoute r, String side, boolean realistic) {
        RouteAnalysis a = r.analyze();
        RouteWorld w = new RouteWorld(a);
        w.realisticDrive = realistic;
        w.sideWallsStop = true;
        w.endWallsStop = true;
        w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
        double sum = 0.0;
        double top = 0.0;
        double from = 0.0;
        String where = "";
        double gap1 = Double.NaN;
        closing = Double.NaN;
        while (w.t < 31.0 && !w.executor.finished()) {
            int i = w.executor.stepIndex();
            String now = i < a.steps().size() ? i + 1 + " " + a.step(i).step.kind() + "/" + w.executor.phase() : "end";
            double gap2 = gap1;
            gap1 = wallGap(w);
            w.tick();
            double p = w.measuredPush;
            if (p > 1e-6 && sum > 0.0 && !now.equals(where)) {
                print(r, side, realistic, where, from, w.t, sum, top);
                sum = 0.0;
                top = 0.0;
            }
            if (p > 1e-6) {
                if (sum == 0.0) {
                    from = w.t;
                    where = now;
                    closing = (gap2 - gap1) / RouteWorld.DT;
                    startGap = gap1;
                }
                sum += p;
                top = Math.max(top, p);
            } else if (sum > 0.0) {
                print(r, side, realistic, where, from, w.t, sum, top);
                sum = 0.0;
                top = 0.0;
            }
        }
        if (sum > 0.0) {
            print(r, side, realistic, where, from, w.t, sum, top);
        }
    }

    private static void print(AutoRoute r, String side, boolean realistic, String where, double from, double to, double sum, double top) {
        System.out.println(String.format(Locale.ROOT, "WALL %d %s %s %s | step %s | %.2f-%.2f s (%.2f s) | closing at %.1f in/s from %.2f in | plan at most %.2f in past the wall",
                RouteCatalog.menuNumber(r.id()), r.alliance(), side, realistic ? "real" : "ideal", where, from, to, to - from, closing, startGap, top));
    }

    @Test
    public void whereEachRouteEnds() {
        for (AutoRoute planned : RouteCatalog.all()) {
            if (RouteCatalog.hasFixedPark(planned)) {
                end(planned, "fixed");
            } else {
                end(RouteCatalog.withParkSide(planned, ParkSide.RIGHT), "RIGHT");
                end(RouteCatalog.withParkSide(planned, ParkSide.LEFT), "LEFT");
            }
        }
    }

    private static void end(AutoRoute r, String side) {
        RouteAnalysis a = r.analyze();
        Rect b = Footprint.of(a.endPose()).bounds();
        Rect f = a.field().fieldRect();
        RouteWorld w = new RouteWorld(a);
        w.realisticDrive = true;
        w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
        while (w.t < 31.0 && !w.executor.finished()) {
            w.tick();
        }
        Rect s = Footprint.of(w.pose()).bounds();
        System.out.println(String.format(Locale.ROOT, "WALL end %d %s: red wall %.1f in, rear wall %.1f in, heading %.0f | sim %.1f, %.1f",
                RouteCatalog.menuNumber(r.id()), side, b.minX - f.minX, f.maxY - b.maxY, Math.toDegrees(a.endPose().heading), s.minX - f.minX, f.maxY - s.maxY));
    }
}
