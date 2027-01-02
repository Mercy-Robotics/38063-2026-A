package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;

/**
 * The route menu's last route, alliance and park side, kept from one INIT to the next until the app restarts
 * (a menu that opened on RED again made the robot run RED from the BLUE start).
 */
public final class MenuMemory {
    private static String routeId;
    private static int menuNumber;
    private static Alliance alliance;
    private static ParkSide parkSide;

    private MenuMemory() {
    }

    /** Call every INIT loop and at PLAY. */
    public static synchronized void remember(RoutePicker picker) {
        alliance = picker.mustPickAlliance() ? null : picker.alliance();
        if (picker.mustPickRoute()) {
            return;                 // keep the route that is not in this program: the next INIT must ask again
        }
        routeId = picker.choice().route.id();
        menuNumber = picker.routeIndex() + 1;
        parkSide = picker.parkSideToRemember();
    }

    /**
     * Opens {@code picker} on the kept choice; false if nothing is kept or the route is not in its list
     * (the alliance is kept, a route must be picked). Without a kept alliance the picker asks for one.
     */
    public static synchronized boolean restoreInto(RoutePicker picker) {
        if (alliance == null) {
            picker.askForAlliance();        // RED by itself once made the robot run RED from the BLUE start
        }
        return routeId != null && picker.restore(routeId, menuNumber, alliance, parkSide);
    }

    /** "FLOWER_COLLECT_PARK, BLUE, park LEFT", or "nothing" before the first INIT (for the Act log). */
    public static synchronized String describe() {
        return routeId == null ? "nothing" : routeId + ", " + (alliance == null ? "no alliance chosen" : alliance) + ", park " + parkSide;
    }

    /** Forgets the kept choice (as after an app restart). */
    public static synchronized void clear() {
        routeId = null;
        menuNumber = 0;
        alliance = null;
        parkSide = null;
    }
}
