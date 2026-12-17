package org.firstinspires.ftc.teamcode36807.OpModes.Examples;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode36807.Robots.BeezyBot;


/**
 * Simple OpModes to check a GoBilda odometry.
 * Do not drive the robot.
 * Push the robot forward: X values should increase
 * Push the robot left: y value should increase.
 * Manually rotate the robot inplace: X & Y should remain essentially unchanged
 * while the heading changes.
 *
 * Reconfigure the odometry direction and offset as necessary.
 *
 *
 */

@TeleOp(name="Odometry")
@Disabled
public class OdometryDemo extends LinearOpMode {
    GoBildaPinpointDriver odom;

    @Override
    public void runOpMode() {
        // Change the name 'pinpoint' as necessary to match the control hub config.
        // Call odom.setEncoderDirections() to reverse to x/y as necessary.
        odom = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odom.resetPosAndIMU();

        telemetry.addLine("Push robot");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Must be called before reading position.
            odom.update();

            double x = odom.getPosX(DistanceUnit.INCH);
            double y = odom.getPosY(DistanceUnit.INCH);

            double heading = odom.getHeading(AngleUnit.DEGREES);
            double velocityX = odom.getVelX(DistanceUnit.INCH);
            double velocityY = odom.getVelY(DistanceUnit.INCH);

            telemetry.addLine("=== PINPOINT TEST ===");
            telemetry.addData("RobotX", "%.2f in", x);
            telemetry.addData("RobotY", "%.2f in", y);
            telemetry.addData("Heading", "%.1f deg", heading);

            telemetry.addLine();
            telemetry.addData("X Velocity", "%.2f in/s", velocityX);
            telemetry.addData("Y Velocity", "%.2f in/s", velocityY);

            telemetry.update();
        }
    }
}
