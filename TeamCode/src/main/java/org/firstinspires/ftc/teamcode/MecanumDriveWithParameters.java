package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import static org.firstinspires.ftc.teamcode.RobotParameters.*;

@TeleOp(name = "Mecanum Drive With Parameters", group = "Linear OpMode")
public class MecanumDriveWithParameters extends LinearOpMode {

    private DcMotor leftFront = null;
    private DcMotor rightFront = null;
    private DcMotor leftRear = null;
    private DcMotor rightRear = null;

    @Override
    public void runOpMode() {
        leftFront  = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftRear   = hardwareMap.get(DcMotor.class, "leftRear");
        rightRear  = hardwareMap.get(DcMotor.class, "rightRear");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightRear.setDirection(DcMotor.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized with RobotParameters");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Combined Drive: Forward/Back on BOTH Left & Right Y, Turn on Left X, Strafe on Right X
            double y  = ((-gamepad1.left_stick_y) + (-gamepad1.right_stick_y)) / 2.0 * BASE_POWER; // Forward / Backward (Both Sticks Y)
            double x  = -gamepad1.right_stick_x * STRAFE_POWER; // Strafe Left / Right (Right Stick X)
            double rx = -gamepad1.left_stick_x * BASE_POWER;     // Rotation / Spin (Left Stick X)

            // Standard Mecanum Kinematics Math
            double leftFrontPower  = y + x + rx;
            double leftRearPower   = y - x + rx;
            double rightFrontPower = y - x - rx;
            double rightRearPower  = y + x - rx;

            // Apply right side trim from RobotParameters based on forward/backward direction
            double rightFrontTrimmed = (y >= 0) ? (rightFrontPower * FORWARD_RIGHT_TRIM) : (rightFrontPower * BACKWARD_RIGHT_TRIM);
            double rightRearTrimmed  = (y >= 0) ? (rightRearPower * FORWARD_RIGHT_TRIM) : (rightRearPower * BACKWARD_RIGHT_TRIM);

            // Find the maximum absolute power value calculated
            double max = Math.max(Math.abs(leftFrontPower), Math.abs(leftRearPower));
            max = Math.max(max, Math.abs(rightFrontTrimmed));
            max = Math.max(max, Math.abs(rightRearTrimmed));

            if (max > 1.0) {
                leftFrontPower    /= max;
                leftRearPower     /= max;
                rightFrontTrimmed /= max;
                rightRearTrimmed  /= max;
            }

            leftFront.setPower(leftFrontPower);
            leftRear.setPower(leftRearPower);
            rightFront.setPower(rightFrontTrimmed);
            rightRear.setPower(rightRearTrimmed);

            telemetry.addData("LF Power", "%.2f", leftFrontPower);
            telemetry.addData("LR Power", "%.2f", leftRearPower);
            telemetry.addData("RF Power", "%.2f", rightFrontTrimmed);
            telemetry.addData("RR Power", "%.2f", rightRearTrimmed);
            telemetry.update();
        }
    }
}
