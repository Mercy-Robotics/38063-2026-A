package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

public class WallMeasureTest {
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
        while (w.t < 31.0 && !w.executor.finished()) {
            int i = w.executor.stepIndex();
            String now = i < a.steps().size() ? i + 1 + " " + a.step(i).step.kind() + "/" + w.executor.phase() : "end";
            double beforeX = w.pose().x;
            double beforeY = w.pose().y;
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
                }
                sum += p;
                top = Math.max(top, p / RouteWorld.DT);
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
        System.out.println(String.format(Locale.ROOT, "WALL %d %s %s %s | step %s | %.2f-%.2f s (%.2f s) | pushed %.2f in | top speed into the wall %.1f in/s",
                RouteCatalog.menuNumber(r.id()), r.alliance(), side, realistic ? "real" : "ideal", where, from, to, to - from, sum, top));
    }

    @Test
    public void pushesIntoTheWalls() {
        for (AutoRoute planned : RouteCatalog.all()) {
            for (boolean realistic : new boolean[] {false, true}) {
                if (RouteCatalog.hasFixedPark(planned)) {
                    one(planned, "fixed", realistic);
                } else {
                    one(RouteCatalog.withParkSide(planned, ParkSide.RIGHT), "RIGHT", realistic);
                    one(RouteCatalog.withParkSide(planned, ParkSide.RIGHT).forAlliance(Alliance.BLUE), "RIGHT", realistic);
                }
            }
        }
    }
}
