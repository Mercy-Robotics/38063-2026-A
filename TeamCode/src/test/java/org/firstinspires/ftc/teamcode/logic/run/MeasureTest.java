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
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

public class MeasureTest {
    private static double gap(Rect a, Rect b) {
        double dx = Math.max(0.0, Math.max(b.minX - a.maxX, a.minX - b.maxX));
        double dy = Math.max(0.0, Math.max(b.minY - a.maxY, a.minY - b.maxY));
        return Math.hypot(dx, dy);
    }

    private static void one(AutoRoute r, String side) {
        RouteAnalysis a = r.analyze();
        Rect parked = PartnerTeamRoutes.inFrame(a, PartnerTeamRoutes.COASTSIDE_PARKED);
        Rect crossing = PartnerTeamRoutes.inFrame(a, PartnerTeamRoutes.COASTSIDE_CROSSING);
        double best = Double.POSITIVE_INFINITY;
        double at = 0.0;
        boolean crossed = false;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, 11.0, a.totalSeconds())) {
                double g = gap(Footprint.of(p).bounds(), parked);
                if (g < best) {
                    best = g;
                    at = info.startSec;
                }
            }
            for (Pose2 p : a.posesDuring(info, 9.0, 11.0)) {
                crossed |= Footprint.of(p).overlaps(crossing);
            }
        }
        double end = gap(Footprint.of(a.endPose()).bounds(), parked);
        // the same on the simulated robot
        RouteWorld w = new RouteWorld(a);
        w.realisticDrive = true;
        w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? Math.min(8.0, r.partnerTipSec()) : Double.POSITIVE_INFINITY;
        double sim = Double.POSITIVE_INFINITY;
        boolean simCrossed = false;
        double worst = 0.0;
        while (w.t < 31.0 && !w.executor.finished()) {
            w.tick();
            Rect b = Footprint.of(w.pose()).bounds();
            if (w.t >= 11.0) {
                sim = Math.min(sim, gap(b, parked));
            } else if (w.t >= 9.0) {
                simCrossed |= Footprint.of(w.pose()).overlaps(crossing);
            }
        }
        System.out.println(String.format(Locale.ROOT, "GAP %2d %-34s %-5s park %-5s plan: closest %.2f (step from %.1f s) end %.2f crossing %s total %.2f s pts %d tip by %.1f | sim: closest %.2f end %.2f crossing %s end %.1f s shots %d",
                RouteCatalog.menuNumber(r.id()), r.id(), r.alliance(), side, best, at, end, crossed, a.totalSeconds(), a.points(),
                r.firstTip() == FirstTip.PARTNER ? a.latestPartnerTipSec() : Double.NaN,
                sim, gap(Footprint.of(w.pose()).bounds(), parked), simCrossed, w.t, w.shotTimes.size()));
    }

    /** M&Ms: MERCY MECHS parked from 20 s, over the whole time after it. */
    @Test
    public void gapsToParkedMercyMechs() {
        for (String id : new String[] {PartnerTeamRoutes.M_AND_MS, PartnerTeamRoutes.M_AND_MS_FIRST}) {
            RouteAnalysis a = RouteCatalog.byId(id).analyze();
            Rect parked = PartnerTeamRoutes.inFrame(a, PartnerTeamRoutes.T18233_PARKED);
            double best = Double.POSITIVE_INFINITY;
            for (RouteAnalysis.StepInfo info : a.steps()) {
                for (Pose2 p : a.posesDuring(info, PartnerTeamRoutes.T18233_PARKED_BY_SEC, a.totalSeconds())) {
                    best = Math.min(best, gap(Footprint.of(p).bounds(), parked));
                }
            }
            System.out.println(String.format(Locale.ROOT, "GAPMM %s after 20 s: %.2f, at the end %.2f, ends %.2f s", id, best,
                    gap(Footprint.of(a.endPose()).bounds(), parked), a.totalSeconds()));
        }
    }

    @Test
    public void gapsToParkedCoastside() {
        for (AutoRoute planned : RouteCatalog.all()) {
            if (RouteCatalog.hasFixedPark(planned)) {
                one(planned, "fixed");
                continue;
            }
            for (ParkSide side : ParkSide.values()) {
                one(RouteCatalog.withParkSide(planned, side), side.toString());
            }
        }
    }
}
