package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;

/**
 * AUTO's odometry fault rule for BioBuzzRobot and the path tests. Once it trips it stays tripped until the next INIT: after a Pinpoint
 * restart the position is wrong even when the readings look good again. A shovel that was out then stays out: no position says it is
 * clear, so only the driver stows it.
 */
public final class OdometryStop {
    private final OdometryFaultRule rule = new OdometryFaultRule();
    private final ButtonPress handPress = new ButtonPress(true);   // LT held at the trip needs a release first
    /** True once a good reading followed setPose (the Pinpoint may show the new pose a loop late), or the time for it is over. */
    private boolean armed;
    private boolean tripped;
    private boolean shovelStuck;
    private boolean byHand;

    /**
     * Once per loop. {@code fault}: "" = a good reading; {@code sinceSetPoseSec}: s since the odometry got its pose;
     * {@code shovelOut}: the shovel is out now. Returns why on the one loop it trips, else null.
     */
    public String check(String fault, double sinceSetPoseSec, boolean shovelOut) {
        if (tripped) {
            return null;
        }
        rule.count(!fault.isEmpty());
        armed |= fault.isEmpty() || sinceSetPoseSec > Run.START_POSE_CONFIRM_SEC;
        String why = armed ? rule.why(fault, Run.ODOMETRY_FAULT_WINDOW_MAX) : null;
        tripped = why != null;
        shovelStuck = tripped && shovelOut;
        return why;
    }

    public boolean tripped() {
        return tripped;
    }

    /** True while the shovel stays out because it may be in a FLOWER. */
    public boolean shovelStuck() {
        return shovelStuck;
    }

    /**
     * Once per loop after the trip: is the shovel out? A new press of the FLOWER button puts it out by hand, letting go stows it,
     * also one that was stuck out.
     */
    public boolean shovelOut(boolean buttonHeld) {
        if (handPress.pressed(buttonHeld)) {
            byHand = true;
        } else if (!buttonHeld && byHand) {
            byHand = false;
            shovelStuck = false;
        }
        return shovelStuck || byHand;
    }

    /** True while the driver holds the shovel out by hand (the intake runs). */
    public boolean byHand() {
        return byHand;
    }
}
