package org.firstinspires.ftc.teamcode36807.OpModes.Examples;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


/**
 * Simple OpMode to check the goBILDA Pinpoint odometry computer.
 * Do not drive the robot. Push it by hand.
 *
 * Keep the robot still after pressing INIT until the status is READY, then press PLAY.
 *
 * 1. Push the robot forward: X should increase. If not, flip X_DIRECTION.
 * 2. Push the robot left: Y should increase. If not, flip Y_DIRECTION.
 * 3. Rotate the robot counterclockwise in place: heading should increase, while X and Y
 *    remain essentially unchanged. If X or Y drifts, check X_POD_OFFSET_MM and Y_POD_OFFSET_MM.
 * 4. Push the robot a measured distance, such as 48 inches: X should match.
 *    If not, check POD_TYPE.
 *
 * Controls (gamepad1):
 *   A - set the position to (0, 0) and the heading to 0
 *   B - reset the position and recalibrate the IMU. Keep the robot still!
 */

@TeleOp(name="Odometry")
public class OdometryDemo extends LinearOpMode {
    // Must match the name in the control hub config.
    static final String PINPOINT_NAME = "pinpoint";

    // These offsets and directions are for BeezyBot. Change them for a different robot.
    // X pod (measures forward): how far sideways from the robot's center? Left is positive.
    static final double X_POD_OFFSET_MM = -76.075;
    // Y pod (measures strafe): how far forward from the robot's center? Forward is positive.
    static final double Y_POD_OFFSET_MM = -84.55;

    static final GoBildaPinpointDriver.EncoderDirection X_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    static final GoBildaPinpointDriver.EncoderDirection Y_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // TODO: Check the pods on the robot. The other option is goBILDA_SWINGARM_POD.
    static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    GoBildaPinpointDriver odom;

    @Override
    public void runOpMode() {
        odom = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        odom.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        odom.setEncoderResolution(POD_TYPE);
        odom.setEncoderDirections(X_DIRECTION, Y_DIRECTION);

        odom.resetPosAndIMU();
        sleep(300); // Give calibration time to start and finish before reading the status.

        // Show the status until the driver presses PLAY.
        while (opModeInInit()) {
            odom.update();
            GoBildaPinpointDriver.DeviceStatus status = odom.getDeviceStatus();

            telemetry.addData("Status", status);
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                telemetry.addLine("Press PLAY, then push the robot");
            } else {
                telemetry.addLine("Not ready. Keep the robot still.");
                telemetry.addLine("If this shows a FAULT, check the pod and sensor cables.");
            }
            telemetry.update();
        }

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                odom.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
            }
            if (gamepad1.bWasPressed()) {
                odom.resetPosAndIMU();
            }

            // Must be called before reading any values.
            odom.update();

            telemetry.addLine("=== PINPOINT TEST ===");
            telemetry.addData("Status", odom.getDeviceStatus());
            telemetry.addData("RobotX", "%.2f in", odom.getPosX(DistanceUnit.INCH));
            telemetry.addData("RobotY", "%.2f in", odom.getPosY(DistanceUnit.INCH));
            telemetry.addData("Heading", "%.1f deg", odom.getHeading(AngleUnit.DEGREES));

            telemetry.addLine();
            telemetry.addData("X Velocity", "%.2f in/s", odom.getVelX(DistanceUnit.INCH));
            telemetry.addData("Y Velocity", "%.2f in/s", odom.getVelY(DistanceUnit.INCH));
            telemetry.addData("Heading Velocity", "%.1f deg/s",
                    odom.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));

            // Raw counts. If one never changes when you push the robot, check that pod's cable.
            telemetry.addLine();
            telemetry.addData("X Encoder", odom.getEncoderX());
            telemetry.addData("Y Encoder", odom.getEncoderY());

            telemetry.addLine();
            telemetry.addLine("A: zero position   B: recalibrate (keep still)");
            telemetry.update();
        }
    }
}
