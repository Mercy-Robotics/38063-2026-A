package org.firstinspires.ftc.teamcode.opmodes.auto;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.core.AutoFiles;
import com.kinetic.core.KineticCore;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GuardedPinpointLocalizer;
import org.firstinspires.ftc.teamcode.hardware.KineticRouteDrive;
import org.firstinspires.ftc.teamcode.hardware.RouteDrive;
import org.firstinspires.ftc.teamcode.kinetic.KineticRoutes;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * The same menu, checks and safety stops as {@link AutoRoutePicker}, but the routes come from the files drawn in Kinetic's Auto Builder
 * and Kinetic drives. NOT YET PROVEN on the robot: use Auto Route Picker in a match until a route has passed here.
 */
@Autonomous(name = "Kinetic Auto Routes", group = "2 Autonomous", preselectTeleOp = "BioBuzzRobot")
public class KineticAutoRoutes extends AutoRoutePicker {
    /** Reading the files can take seconds; the SDK's own limit is 5000 ms, then it restarts the app. */
    private static final int INIT_LIMIT_MS = 20000;

    private KineticRoutes files;
    private KineticRouteDrive kineticDrive;

    public KineticAutoRoutes() {
        msStuckDetectInit = INIT_LIMIT_MS;
    }

    @Override
    public void init() {
        long before = System.nanoTime();
        files = new KineticRoutes(new AutoFiles(KineticCore.get()));     // read again at every INIT, so an edit counts
        long tookMs = (System.nanoTime() - before) / 1000000L;
        super.init();
        ActionLog.log("Auto Builder files read in " + tookMs + " ms");
        for (String p : files.problems()) {
            ActionLog.log("Auto Builder file not usable: " + p);
        }
    }

    @Override
    protected String title() {
        return "Kinetic Auto Routes";
    }

    @Override
    protected String driveName() {
        return "Kinetic";
    }

    @Override
    protected List<AutoRoute> routes() {
        return files.all();
    }

    @Override
    protected RoutePicker.ParkSideRoutes parkSideRoutes() {
        return files::withParkSide;
    }

    @Override
    protected RouteDrive createDrive(HardwareMap map, GuardedPinpointLocalizer odometry) {
        kineticDrive = new KineticRouteDrive(map, odometry, files.project);
        return kineticDrive;
    }

    @Override
    protected void beforeRun(Alliance alliance) {
        kineticDrive.setPaths(files.pathsFor(alliance));
    }

    @Override
    protected List<String> initNotes() {
        List<String> out = new ArrayList<String>();
        out.add("KINETIC DRIVES (not match proven)");
        for (String p : files.problems()) {
            out.add("FILE " + p);
        }
        return out;
    }
}
