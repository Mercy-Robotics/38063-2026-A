package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CountDownLatch;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/** The other park sides are built on their own thread (a STOP during that build once hung the app), and the next INIT keeps the last menu. */
public class RoutePickerWarmUpTest {
    /** Longest an INIT loop's park line may take while the warm-up runs (ms): it must not wait for the build. */
    private static final long NO_WAIT_MS = 200;
    /** Longest the warm-up may take in a test once it is let go (ms). */
    private static final long WARM_UP_MS = 120_000;
    private static final VisionFrame.Status OK = VisionFrame.Status.OK;

    @After
    public void forgetTheMenu() {
        MenuMemory.clear();
    }

    /** The catalog's park sides; the other side waits for {@code gate} on the warm-up thread only (the test thread never waits). */
    private static RoutePicker.ParkSideRoutes heldOnTheWarmUpThread(final CountDownLatch gate) {
        return new RoutePicker.ParkSideRoutes() {
            @Override
            public AutoRoute build(AutoRoute planned, ParkSide side) {
                if (side != ParkSide.of(planned) && Thread.currentThread().getName().equals("RoutePicker warm-up")) {
                    try {
                        gate.await();
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                }
                return RouteCatalog.withParkSide(planned, side);
            }
        };
    }

    private static boolean awaitSidesChecked(RoutePicker p) throws InterruptedException {
        long end = System.currentTimeMillis() + WARM_UP_MS;
        while (!p.sidesChecked() && System.currentTimeMillis() < end) {
            Thread.sleep(5);
        }
        return p.sidesChecked();
    }

    private static void pressParkSide(RoutePicker p) {
        p.buttons(false, false, false, false, false, false, true);
        p.buttons(false, false, false, false, false, false, false);
    }

    private static int menuIndex(String id) {
        return RouteCatalog.menuNumber(id) - 1;
    }

    /** The warm-up is held (as the 2.5 s build on the Control Hub), the INIT loop asks for the park line and X is pressed. */
    @Test
    public void theParkLineNeverWaitsForTheWarmUpAndMatchesTheOldResultsOnceDone() throws Exception {
        CountDownLatch gate = new CountDownLatch(1);
        RoutePicker warm = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(gate));
        warm.warmUpInBackground();
        assertFalse("the warm-up is running", warm.sidesChecked());
        assertEquals(-1, warm.warmUpMs());
        long t0 = System.nanoTime();
        String line = warm.parkLine();
        long tookMs = (System.nanoTime() - t0) / 1_000_000L;
        assertTrue("the park line took " + tookMs + " ms", tookMs < NO_WAIT_MS);
        assertEquals("Park: RIGHT (HIVE end); LEFT: checking", line);
        pressParkSide(warm);
        assertEquals("X does nothing while it checks", ParkSide.RIGHT, warm.parkSide());
        String why = warm.parkSideRefusal(ParkSide.LEFT);
        assertNotNull(why);
        assertTrue(why, why.startsWith("still checking the LEFT park"));
        assertTrue("the planned side runs meanwhile", warm.readiness(OK).canStart());
        assertTrue(warm.screen(OK, null).toString(), warm.screen(OK, null).contains(line));

        gate.countDown();
        assertTrue("the warm-up ends", awaitSidesChecked(warm));
        assertTrue(warm.warmUpMs() >= 0);
        assertEquals("", warm.warmUpError());

        RoutePicker old = new RoutePicker(RouteCatalog.all(), Alliance.RED);   // builds everything when asked, in this thread
        for (Alliance a : Alliance.values()) {
            for (int i = 0; i < old.routes.size(); i++) {
                warm.select(i);
                old.select(i);
                warm.setAlliance(a);
                old.setAlliance(a);
                String id = old.choice().route.id() + " " + a;
                assertEquals(id, old.parkLine(), warm.parkLine());
                for (ParkSide side : ParkSide.values()) {
                    assertEquals(id + " " + side, old.parkSideRefusal(side), warm.parkSideRefusal(side));
                }
            }
        }
        warm.select(menuIndex(FlowerRoutes.FLOWER_COLLECT_PARK));
        pressParkSide(warm);
        assertEquals("X works once checked", ParkSide.LEFT, warm.parkSide());
        assertEquals(ParkSide.LEFT, ParkSide.of(warm.choice().route.forAlliance(Alliance.RED)));
    }

    /** A second warm-up call while one runs: nothing new starts; the first one ends as usual. */
    @Test
    public void aSecondWarmUpCallDoesNothing() throws Exception {
        CountDownLatch gate = new CountDownLatch(1);
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(gate));
        p.warmUpInBackground();
        p.warmUpInBackground();
        assertFalse(p.sidesChecked());
        gate.countDown();
        assertTrue(awaitSidesChecked(p));
    }

    /** INIT kept BLUE, a FLOWER route and the LEFT park; STOP; INIT again (a new picker, as AutoRoutePicker builds one per INIT). */
    @Test
    public void theNextInitOpensOnTheLastRouteAllianceAndParkSide() {
        RoutePicker first = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        first.select(menuIndex(FlowerRoutes.PARTNER_FLOWER_PARK));
        first.setAlliance(Alliance.BLUE);
        assertTrue(first.setParkSide(ParkSide.LEFT));
        MenuMemory.remember(first);

        RoutePicker next = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        assertTrue(MenuMemory.restoreInto(next));
        assertEquals(Alliance.BLUE, next.alliance());
        assertEquals(FlowerRoutes.PARTNER_FLOWER_PARK, next.choice().route.id());
        assertEquals(ParkSide.LEFT, next.parkSide());
        assertTrue(MenuMemory.describe(), MenuMemory.describe().contains("BLUE") && MenuMemory.describe().contains("LEFT"));
    }

    /** Nothing kept yet (the first INIT after an app start), or a kept route not in the list (the alliance is kept, a route must be picked). */
    @Test
    public void anUnknownRouteKeepsTheAllianceAndAsksForARoute() {
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        int opened = p.routeIndex();
        assertFalse("nothing kept", MenuMemory.restoreInto(p));
        assertEquals("nothing", MenuMemory.describe());
        assertEquals(Alliance.RED, p.alliance());
        assertFalse("nothing kept: it asks for the alliance", p.readiness(OK).canStart());
        pressAlliance(p, Alliance.RED);
        assertTrue(p.readiness(OK).canStart());
        assertFalse("not in the catalog", p.restore("NO_SUCH_ROUTE", 99, Alliance.BLUE, ParkSide.LEFT));
        assertEquals(opened, p.routeIndex());
        assertEquals(Alliance.BLUE, p.alliance());
        assertEquals("Saved route 99 is not in this program. Choose a route.", p.readiness(OK).refusal);

        List<AutoRoute> one = new ArrayList<AutoRoute>();
        one.add(RouteCatalog.byId(RouteCatalog.RED_LEAVE_PARK));
        RoutePicker full = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        full.select(menuIndex(FlowerRoutes.FLOWER_COLLECT_PARK));
        full.setAlliance(Alliance.BLUE);
        MenuMemory.remember(full);
        RoutePicker small = new RoutePicker(one, Alliance.RED);
        assertFalse("the kept route is not in this list", MenuMemory.restoreInto(small));
        assertEquals(Alliance.BLUE, small.alliance());
    }

    /** After an app restart: nothing runs until RED or BLUE is pressed on the gamepad; STOP and INIT then keep it. */
    @Test
    public void afterAnAppRestartTheAllianceMustBeChosen() {
        for (Alliance a : Alliance.values()) {
            MenuMemory.clear();
            for (int init = 1; init <= 2; init++) {          // INIT, STOP, INIT without a choice: it asks again
                RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
                MenuMemory.restoreInto(p);
                p.setAlliance(Alliance.BLUE);                // the laptop's value is no choice
                p.select(menuIndex(FlowerRoutes.PARTNER_FLOWER_PARK));
                pressParkSide(p);
                MenuMemory.remember(p);
                assertEquals("choose your alliance", p.readiness(OK).shortRefusal);
                List<String> screen = p.screen(OK, null);
                assertEquals(">>> CHOOSE YOUR ALLIANCE", screen.get(0));
                assertEquals("D-pad left: RED, D-pad right: BLUE", screen.get(1));
                assertTrue(p.screen(OK, "NO DRIVE").contains(">>> CHOOSE YOUR ALLIANCE"));
                for (String line : screen) {
                    assertTrue(line, line.length() <= ScreenText.MAX && !line.startsWith("Start") && !line.contains("READY"));
                }
            }
            RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
            assertTrue("the route is kept", MenuMemory.restoreInto(p));
            assertEquals(FlowerRoutes.PARTNER_FLOWER_PARK, p.choice().route.id());
            pressAlliance(p, a.opposite());
            pressAlliance(p, a);                             // can be changed until PLAY
            MenuMemory.remember(p);
            assertTrue(p.readiness(OK).canStart());
            assertTrue(p.screen(OK, null).toString(), p.screen(OK, null).toString().contains(a + " alliance"));

            RoutePicker next = new RoutePicker(RouteCatalog.all(), a.opposite());
            assertTrue(MenuMemory.restoreInto(next));
            assertEquals(a, next.alliance());
            assertTrue("STOP and INIT keep the choice", next.readiness(OK).canStart());
        }
    }

    private static void pressAlliance(RoutePicker p, Alliance a) {
        p.buttons(false, false, false, false, a == Alliance.RED, a == Alliance.BLUE, false);
        p.buttons(false, false, false, false, false, false, false);
    }

    /** A team route (fixed park) kept with BLUE: restored, its park stays fixed. */
    @Test
    public void aTeamRouteIsRestoredWithItsFixedPark() {
        RoutePicker first = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        first.select(menuIndex(PartnerTeamRoutes.M_AND_MS));
        first.setAlliance(Alliance.BLUE);
        MenuMemory.remember(first);
        RoutePicker next = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        assertTrue(MenuMemory.restoreInto(next));
        assertEquals(PartnerTeamRoutes.M_AND_MS, next.choice().route.id());
        assertTrue(next.fixedPark());
        assertEquals(Alliance.BLUE, next.alliance());
    }

    /** The kept park side is LEFT, but the new INIT's warm-up has not checked LEFT yet. */
    @Test
    public void aKeptParkSideWaitsForTheWarmUpOrIsPutInAtPlay() throws Exception {
        RoutePicker first = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        first.select(menuIndex(FlowerRoutes.FLOWER_COLLECT_PARK));
        assertTrue(first.setParkSide(ParkSide.LEFT));
        MenuMemory.remember(first);

        CountDownLatch gate = new CountDownLatch(1);
        RoutePicker next = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(gate));
        next.warmUpInBackground();
        assertTrue(MenuMemory.restoreInto(next));
        assertEquals("planned side until LEFT is checked", ParkSide.RIGHT, next.parkSide());
        MenuMemory.remember(next);
        assertTrue("LEFT is still the one kept", MenuMemory.describe().endsWith("park LEFT"));
        gate.countDown();
        assertTrue(awaitSidesChecked(next));
        next.buttons(false, false, false, false, false, false, false);   // the next INIT loop
        assertEquals(ParkSide.LEFT, next.parkSide());

        CountDownLatch never = new CountDownLatch(1);
        RoutePicker atPlay = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(never));
        atPlay.warmUpInBackground();
        assertTrue(MenuMemory.restoreInto(atPlay));
        assertEquals(ParkSide.RIGHT, atPlay.parkSide());
        atPlay.finishRestore();
        assertEquals("put in at PLAY", ParkSide.LEFT, atPlay.parkSide());
        never.countDown();
        assertTrue(awaitSidesChecked(atPlay));
    }
}
