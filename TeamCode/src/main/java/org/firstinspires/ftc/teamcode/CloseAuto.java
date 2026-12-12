package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Close starting position: short drive, left turn, then forward and left strafe. */
@Autonomous(name = "Close Auto", group = "Autonomous")
public class CloseAuto extends AutoBase {
    // Approximate timed-distance calibration; tune on the actual field.
    private static final double DRIVE_POWER = 0.30;
    private static final long SIX_INCHES_MS = 400;
    private static final long TURN_TIMEOUT_MS = 1000;

    @Override
    public void runOpMode() {
        initializeRobot();
        telemetry.addLine("Close Auto: forward ~6 in, left 90°, forward ~6 in, strafe left ~6 in");
        telemetry.addLine("Drive distances use timed power and need field calibration.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        robot.imu.resetYaw();
        try {
            driveFor(DRIVE_POWER, 0, 0, SIX_INCHES_MS);
            turnToHeading(90, TURN_TIMEOUT_MS);
            driveFor(DRIVE_POWER, 0, 0, SIX_INCHES_MS);
            driveFor(0, -DRIVE_POWER, 0, SIX_INCHES_MS);
        } finally {
            robot.stop();
        }
    }
}
