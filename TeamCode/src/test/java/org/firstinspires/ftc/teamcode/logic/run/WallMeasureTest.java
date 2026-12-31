package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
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

    private static double gap(Rect a, Rect b) {
        double dx = Math.max(0.0, Math.max(b.minX - a.maxX, a.minX - b.maxX));
        double dy = Math.max(0.0, Math.max(b.minY - a.maxY, a.minY - b.maxY));
        return Math.hypot(dx, dy);
    }

    /** The partner stands parked at the other end, 3 in from our park: from when until when is our robot closer than 3 in to it? */
    @Test
    public void partnerAtTheOtherEnd() {
        for (AutoRoute planned : RouteCatalog.all()) {
            if (RouteCatalog.hasFixedPark(planned)) {
                continue;
            }
            for (ParkSide side : ParkSide.values()) {
                RouteAnalysis a = RouteCatalog.withParkSide(planned, side).analyze();
                Rect park = Footprint.of(a.endPose()).bounds();
                boolean hiveEnd = side == ParkSide.LEFT;                 // where the partner is
                double edge = hiveEnd ? park.minY - 3.0 : park.maxY + 3.0;
                double reach = hiveEnd ? edge - 94.584 : 117.274 - edge;
                Rect box = hiveEnd ? new Rect(0.0, 18.0, edge - 18.0, edge) : new Rect(0.0, 18.0, edge, edge + 18.0);
                double first = Double.NaN;
                double last = Double.NaN;
                double least = Double.POSITIVE_INFINITY;
                for (double t = 0.0; t <= a.totalSeconds(); t += 0.05) {
                    double best = Double.POSITIVE_INFINITY;
                    for (RouteAnalysis.StepInfo info : a.steps()) {
                        if (t < info.startSec - 1e-9 || t > info.endSec() + 1e-9) {
                            continue;
                        }
                        for (Pose2 q : a.posesDuring(info, t, Math.min(t + 0.05, info.endSec()))) {
                            best = Math.min(best, gap(Footprint.of(q).bounds(), box));
                        }
                    }
                    if (best < 2.9) {
                        first = Double.isNaN(first) ? t : first;
                        last = t;
                    }
                    least = Math.min(least, best);
                }
                System.out.println(String.format(Locale.ROOT, "WALL other %d we park %s, partner reaches %.1f in: least %.2f, closer than 3 in from %.1f to %.1f s, ends %.1f s",
                        RouteCatalog.menuNumber(planned.id()), side, reach, least, first, last, a.totalSeconds()));
            }
        }
    }
}
