package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import static org.firstinspires.ftc.teamcode.RobotParameters.*;

@TeleOp(name = "Straight Drive with IMU Correction", group = "TeleOp")
public class StraightDriveWithIMU extends LinearOpMode {

    private DcMotor leftFront, leftRear, rightFront, rightRear;
    private GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode() {

        // Initialize motors
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        // Set motor directions
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightRear.setDirection(DcMotor.Direction.FORWARD);

        // Set brake mode
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize Pinpoint Odometry / IMU
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(90, 0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.resetPosAndIMU();

        telemetry.addLine("Press START to test IMU Movement");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        boolean isMovingStraight = false;
        double targetHeading = 0.0;

        while (opModeIsActive()) {

            pinpoint.update();
            Pose2D position = pinpoint.getPosition();
            double currentHeading = position.getHeading(AngleUnit.DEGREES);

            // FORWARD (Y)
            if (gamepad1.y) {
                if (!isMovingStraight) {
                    targetHeading = currentHeading;
                    isMovingStraight = true;
                }

                double error = targetHeading - currentHeading;
                while (error > 180) error -= 360;
                while (error < -180) error += 360;

                double correction = error * TURN_KP;
                double leftMag  = BASE_POWER - correction;
                double rightMag = (BASE_POWER + correction) * FORWARD_RIGHT_TRIM;

                leftFront.setPower(-leftMag);
                leftRear.setPower(leftMag);
                rightFront.setPower(-rightMag);
                rightRear.setPower(rightMag);

                telemetry.addData("Action", "Moving Forward");
            }

            // BACKWARD (A)
            else if (gamepad1.a) {
                if (!isMovingStraight) {
                    targetHeading = currentHeading;
                    isMovingStraight = true;
                }

                double error = targetHeading - currentHeading;
                while (error > 180) error -= 360;
                while (error < -180) error += 360;

                double correction = error * TURN_KP;
                double leftMag  = BASE_POWER + correction;
                double rightMag = (BASE_POWER - correction) * BACKWARD_RIGHT_TRIM;

                leftFront.setPower(leftMag);
                leftRear.setPower(-leftMag);
                rightFront.setPower(rightMag);
                rightRear.setPower(-rightMag);

                telemetry.addData("Action", "Moving Backward");
            }

            // STRAFE RIGHT (X)
            else if (gamepad1.x) {
                isMovingStraight = false;
                leftFront.setPower(STRAFE_POWER);
                leftRear.setPower(-STRAFE_POWER);
                rightFront.setPower(-STRAFE_POWER);
                rightRear.setPower(STRAFE_POWER);

                telemetry.addData("Action", "Strafing Right");
            }

            // STRAFE LEFT (B)
            else if (gamepad1.b) {
                isMovingStraight = false;
                leftFront.setPower(-STRAFE_POWER);
                leftRear.setPower(STRAFE_POWER);
                rightFront.setPower(STRAFE_POWER);
                rightRear.setPower(-STRAFE_POWER);

                telemetry.addData("Action", "Strafing Left");
            }

            // IDLE
            else {
                isMovingStraight = false;
                stopMotors();
                telemetry.addData("Action", "Idle");
            }

            telemetry.addData("Current Heading", "%.2f", currentHeading);
            telemetry.addData("Target Heading", "%.2f", targetHeading);
            telemetry.update();
            sleep(20);
        }
    }

    private void stopMotors() {
        leftFront.setPower(0);
        leftRear.setPower(0);
        rightFront.setPower(0);
        rightRear.setPower(0);
    }
}
