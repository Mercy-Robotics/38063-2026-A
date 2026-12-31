package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.GameRules;

/** Works out how long a route may wait for the partner's tip, so nobody has to retype it after a path is changed. */
public final class WaitTimes {
    private static final double STEP_SEC = 0.1; // times are rounded down to this
    private static final double STEPS_PER_SEC = 10.0;

    private WaitTimes() {
    }

    /** The route with the give-up and late times of its first WAIT_FOR_TIP filled in; unchanged if it has none. */
    public static AutoRoute fill(AutoRoute route) {
        int wait = -1;
        for (int i = 0; i < route.size() && wait < 0; i++) {
            wait = route.step(i) instanceof Step.WaitForTip ? i : -1;
        }
        if (wait < 0) {
            return route;
        }
        String note = route.step(wait).note();
        // a first draft that waits as long as it likes
        AutoRoute open = route.withStep(wait, waitStep(GameRules.AUTO_DURATION_SEC, Double.NaN, note), route.partnerTipSec());
        RouteAnalysis draft = open.analyze();
        if (!route.hasFullPlanOnlySteps()) {
            // the no-tip branch must end in time too
            double latest = Math.min(draft.latestGiveUpSec(draft.step(wait)), draft.giveUpBranchLatestSec(draft.step(wait)));
            double giveUp = Math.max(STEP_SEC, floorTenth(latest));
            return route.withStep(wait, waitStep(giveUp, Double.NaN, note), route.partnerTipSec());
        }
        double switchSec = PartnerTipRoutes.switchSec(draft);
        double tipSec = PartnerTipRoutes.plannedPartnerTipSec(switchSec - draft.tipSettleSec(), draft);
        RouteAnalysis late = route.withStep(wait, waitStep(GameRules.AUTO_DURATION_SEC, switchSec, note), tipSec).analyze();
        // the late and no-tip branches must both end in time
        double latest = Math.min(PartnerTipRoutes.latestGiveUp(late.latePlan()), late.giveUpBranchLatestSec(late.step(wait)));
        double giveUp = Math.max(floorTenth(latest), switchSec + STEP_SEC);
        return route.withStep(wait, waitStep(giveUp, switchSec, note), tipSec);
    }

    private static Step waitStep(double giveUpSec, double lateAfterSec, String note) {
        Step.WaitForTip w = new Step.WaitForTip(giveUpSec, note).withGiveUpByAutoEnd();
        return Double.isNaN(lateAfterSec) ? w : w.withLateAfter(lateAfterSec);
    }

    private static double floorTenth(double sec) {
        return Math.floor(sec * STEPS_PER_SEC) / STEPS_PER_SEC;
    }
}
