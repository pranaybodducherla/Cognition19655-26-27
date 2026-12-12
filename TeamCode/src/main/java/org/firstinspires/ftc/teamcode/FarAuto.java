package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Far starting position: forward about one foot, right turn, then forward two feet. */
@Autonomous(name = "Far Auto", group = "Autonomous")
public class FarAuto extends AutoBase {
    // Approximate timed-distance calibration; tune on the actual field.
    private static final double DRIVE_POWER = 0.30;
    private static final long TWELVE_INCHES_MS = 800;
    private static final long TWENTY_FOUR_INCHES_MS = 1600;
    private static final long TURN_TIMEOUT_MS = 3000;

    @Override
    public void runOpMode() {
        initializeRobot();
        telemetry.addLine("Far Auto: forward ~12 in, right 45°, forward ~24 in");
        telemetry.addLine("Drive distances use timed power and need field calibration.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        robot.imu.resetYaw();
        try {
            driveFor(DRIVE_POWER, 0, 0, TWELVE_INCHES_MS);
            turnToHeading(45, TURN_TIMEOUT_MS);
            driveFor(DRIVE_POWER, 0, 0, TWENTY_FOUR_INCHES_MS);
        } finally {
            robot.stop();
        }
    }
}
