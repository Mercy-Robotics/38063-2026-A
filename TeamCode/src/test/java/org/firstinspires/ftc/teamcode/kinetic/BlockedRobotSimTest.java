package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.Collectors;

import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.RouteWorld;
import org.junit.Test;

/** Another robot holds ours for a while: the moves after that start off the plan and must still touch nothing. */
public class BlockedRobotSimTest {
    private static final double[] BLOCK_SEC = {3.0, 10.0};
    private static final int FIRST_SEC = 2;
    private static final int LAST_SEC = 18;
    private static final int STEP_SEC = 4;
    @Test
    public void aBlockedKineticAutoTouchesNothing() {
        assertEquals("", touches(KineticDriveSimTest.routes(), true));
    }

    @Test
    public void aBlockedJavaAutoTouchesNothing() {
        assertEquals("", touches(RouteCatalog.all(), false));
    }

    private static String touches(List<AutoRoute> routes, boolean kinetic) {
        return new ArrayList<AutoRoute>(routes).parallelStream().map(r -> {
            StringBuilder bad = new StringBuilder();
            for (double block : BLOCK_SEC) {
                for (int from = FIRST_SEC; from <= LAST_SEC; from += STEP_SEC) {
                    RouteWorld w = kinetic ? KineticDriveSimTest.world(r, 1.0) : new RouteWorld(r.analyze());
                    if (!Double.isNaN(r.partnerTipSec())) {
                        w.partnerTipAt = r.partnerTipSec();
                    }
                    while (!w.executor.finished() && w.t < 31.0) {
                        w.tick();
                        w.frozen = w.t >= from && w.t < from + block;
                    }
                    // pressing on a wall is allowed here: only the HIVE and the FLOWER plates count
                    if (w.firstSolidClip != null) {
                        bad.append(r.id()).append(' ').append(r.alliance()).append(" blocked ").append(from).append(" s for ").append(block)
                                .append(" s: ").append(w.firstSolidClip).append('\n');
                    }
                }
            }
            return bad.toString();
        }).collect(Collectors.joining());
    }
}
