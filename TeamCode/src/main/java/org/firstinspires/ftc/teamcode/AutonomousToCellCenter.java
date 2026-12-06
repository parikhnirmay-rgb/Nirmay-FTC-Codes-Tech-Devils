
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(name = "Cell Center Strafe and Return", group = "Autonomous")
public class AutonomousToCellCenter extends LinearOpMode {

    private DcMotor leftFront, leftRear, rightFront, rightRear;
    private GoBildaPinpointDriver pinpoint;

    // YOUR LATEST FORWARD CALIBRATIONS
    private static final double LF = -0.20;
    private static final double LR = 0.20;
    private static final double RF = -0.20;
    private static final double RR = 0.20;

    // STRAFE POWER

    // DISTANCES IN MM
    private static final double STOP_DISTANCE_MM = 200.0;
    private static final double TOLERANCE_MM = 20.0;
    private static final double TIMEOUT = 10.0;

    // HUSKYLENS CALIBRATION
    private static final double IMAGE_CENTER_X = 160.0;

    private static final double TAG_CENTER_SEPARATION_MM = 0.0;
    private static final double CELL_CENTER_OFFSET_X_MM = 0.0;
    private static final double CELL_CENTER_OFFSET_Y_MM = 0.0;

    private static final double CALIBRATION_WIDTH_PIXELS = 76.0;
    private static final double CALIBRATION_DISTANCE_MM = 300.0;

    private double startX = 0;
    private double startY = 0;

    private double angleDegrees = 0;
    private double distance = 0;
    private double remaining = 0;

    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {

        // =====================================
        // INITIALIZE MOTORS
        // =====================================

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightRear.setDirection(DcMotor.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // =====================================
        // INITIALIZE PINPOINT
        // =====================================

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        pinpoint.setOffsets(90, 0, DistanceUnit.MM);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        pinpoint.resetPosAndIMU();

        // =====================================
        // INITIALIZE HUSKYLENS
        // =====================================

        HuskyLens huskyLens =
                hardwareMap.get(HuskyLens.class, "huskylens");

        if (!huskyLens.knock()) {
            telemetry.addLine("HUSKYLENS NOT CONNECTED");
            telemetry.update();
            return;
        }

        huskyLens.selectAlgorithm(
                HuskyLens.Algorithm.TAG_RECOGNITION
        );

        telemetry.addLine("Ready: Strafe, Forward, Return");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // =====================================
        // FIND LEFTMOST AND RIGHTMOST TAGS
        // =====================================

        HuskyLens.Block leftTag = null;
        HuskyLens.Block rightTag = null;

        while (opModeIsActive()) {

            HuskyLens.Block[] blocks = huskyLens.blocks();

            leftTag = null;
            rightTag = null;

            for (HuskyLens.Block block : blocks) {

                if (block.width <= 0 || block.height <= 0) {
                    continue;
                }

                if (leftTag == null || block.x < leftTag.x) {
                    leftTag = block;
                }

                if (rightTag == null || block.x > rightTag.x) {
                    rightTag = block;
                }
            }

            if (leftTag != null &&
                    rightTag != null &&
                    leftTag != rightTag &&
                    Math.hypot(
                            rightTag.x - leftTag.x,
                            rightTag.y - leftTag.y
                    ) >= 5.0) {
                break;
            }

            telemetry.addLine("WAITING FOR TWO APRILTAGS");
            telemetry.update();
            sleep(50);
        }

        if (!opModeIsActive()) return;

        // =====================================
        // CALCULATE CELL CENTER
        // =====================================

        double middleX = (leftTag.x + rightTag.x) / 2.0;
        double middleY = (leftTag.y + rightTag.y) / 2.0;

        double dx = rightTag.x - leftTag.x;
        double dy = rightTag.y - leftTag.y;

        double pixelSeparation = Math.hypot(dx, dy);

        double unitX = dx / pixelSeparation;
        double unitY = dy / pixelSeparation;

        double perpendicularX = unitY;
        double perpendicularY = -unitX;

        double cellCenterX = middleX;
        double cellCenterY = middleY;

        if (TAG_CENTER_SEPARATION_MM > 0.0) {

            double pixelsPerMM =
                    pixelSeparation / TAG_CENTER_SEPARATION_MM;

            cellCenterX = middleX
                    + (CELL_CENTER_OFFSET_X_MM * unitX
                    + CELL_CENTER_OFFSET_Y_MM * perpendicularX)
                    * pixelsPerMM;

            cellCenterY = middleY
                    + (CELL_CENTER_OFFSET_X_MM * unitY
                    + CELL_CENTER_OFFSET_Y_MM * perpendicularY)
                    * pixelsPerMM;
        }

        // =====================================
        // ANGLE TO CELL CENTER
        // =====================================

        // Your original negated angle
        angleDegrees = -Math.toDegrees(
                Math.atan((cellCenterX - IMAGE_CENTER_X) / 442.0)
        );

        // =====================================
        // DISTANCE CALCULATIONS
        // =====================================

        double estimatedTagDistance =
                CALIBRATION_DISTANCE_MM
                        * CALIBRATION_WIDTH_PIXELS
                        / ((leftTag.width + rightTag.width) / 2.0);

        // SIDEWAYS DISTANCE
        double sidewaysDistance = Math.abs(
                estimatedTagDistance
                        * Math.tan(Math.toRadians(angleDegrees))
        );

        // FORWARD DISTANCE - STOP 20 CM SHORT
        double forwardDistance = Math.max(
                0.0,
                estimatedTagDistance - STOP_DISTANCE_MM
        );

        telemetry.addData("Cell Center X", "%.2f", cellCenterX);
        telemetry.addData("Cell Center Y", "%.2f", cellCenterY);
        telemetry.addData("Angle", "%.2f", angleDegrees);
        telemetry.addData("Strafe Distance", "%.2f mm", sidewaysDistance);
        telemetry.addData("Forward Distance", "%.2f mm", forwardDistance);
        telemetry.update();

        // =====================================
        // MOVEMENT SEQUENCE
        //
        // 0 = STRAFE TO ALIGN
        // 1 = FORWARD
        // 2 = BACKWARD
        // 3 = STRAFE BACK TO START
        // =====================================

        try {

            for (int phase = 0;
                 phase < 4 && opModeIsActive();
                 phase++) {

                stopMotors();

                // WAIT 5 SECONDS BEFORE RETURN
                if (phase == 2) {

                    telemetry.addLine("CELL REACHED");
                    telemetry.addLine("WAITING 5 SECONDS");
                    telemetry.update();

                    sleep(5000);

                    if (!opModeIsActive()) break;
                }

                // RECORD START OF EACH MOVEMENT
                pinpoint.update();

                Pose2D position = pinpoint.getPosition();

                startX = position.getX(DistanceUnit.MM);
                startY = position.getY(DistanceUnit.MM);

                distance = 0;

                if (phase == 0 || phase == 3) {
                    remaining = sidewaysDistance;
                } else {
                    remaining = forwardDistance;
                }

                timer.reset();

                // =====================================
                // EXECUTE CURRENT MOVEMENT
                // =====================================

                while (opModeIsActive()) {

                    pinpoint.update();

                    position = pinpoint.getPosition();

                    double x = position.getX(DistanceUnit.MM);
                    double y = position.getY(DistanceUnit.MM);

                    dx = x - startX;
                    dy = y - startY;

                    distance = Math.hypot(dx, dy);

                    if (phase == 0 || phase == 3) {

                        remaining = sidewaysDistance - distance;

                    } else {

                        remaining = forwardDistance - distance;
                    }

                    // STOP AT TARGET
                    if (remaining <= TOLERANCE_MM) {

                        stopMotors();
                        break;
                    }

                    // SAFETY TIMEOUT
                    if (timer.seconds() >= TIMEOUT) {

                        stopMotors();

                        telemetry.addLine("MOVEMENT TIMEOUT");
                        telemetry.addData("Phase", phase);
                        telemetry.update();

                        return;
                    }

                    // =====================================
                    // PHASE 0: STRAFE TO CELL CENTER
                    // =====================================

                    if (phase == 0) {

                        if (angleDegrees < 0) {

                            // STRAFE RIGHT
                            // CORRECTED MOTOR SIGNS

                            leftFront.setPower(LF);
                            leftRear.setPower(-LR);
                            rightFront.setPower(-RF);
                            rightRear.setPower(RR);

                        } else {

                            // STRAFE LEFT
                            // CORRECTED MOTOR SIGNS

                            leftFront.setPower(-LF);
                            leftRear.setPower(LR);
                            rightFront.setPower(RF);
                            rightRear.setPower(-RR);
                        }
                    }

                    // =====================================
                    // PHASE 1: MOVE FORWARD
                    // =====================================

                    else if (phase == 1) {

                        leftFront.setPower(LF);
                        leftRear.setPower(LR);
                        rightFront.setPower(RF);
                        rightRear.setPower(RR);
                    }

                    // =====================================
                    // PHASE 2: MOVE BACKWARD
                    // =====================================

                    else if (phase == 2) {

                        leftFront.setPower(-LF);
                        leftRear.setPower(-LR);
                        rightFront.setPower(-RF);
                        rightRear.setPower(-RR);
                    }

                    // =====================================
                    // PHASE 3: REVERSE STRAFE
                    // =====================================

                    else if (phase == 3) {

                        if (angleDegrees < 0) {

                            // RETURN LEFT

                            leftFront.setPower(-LF);
                            leftRear.setPower(LR);
                            rightFront.setPower(RF);
                            rightRear.setPower(-RR);

                        } else {

                            // RETURN RIGHT

                            leftFront.setPower(LF);
                            leftRear.setPower(-LR);
                            rightFront.setPower(-RF);
                            rightRear.setPower(RR);
                        }
                    }

                    // =====================================
                    // TELEMETRY
                    // =====================================

                    if (phase == 0) {
                        telemetry.addLine("STEP 1: STRAFE TO CENTER");
                    } else if (phase == 1) {
                        telemetry.addLine("STEP 2: FORWARD");
                    } else if (phase == 2) {
                        telemetry.addLine("STEP 3: BACKWARD");
                    } else {
                        telemetry.addLine("STEP 4: STRAFE TO START");
                    }

                    telemetry.addData("Cell Center X", "%.2f", cellCenterX);
                    telemetry.addData("Angle", "%.2f", angleDegrees);

                    telemetry.addData(
                            "Strafe Target", "%.2f mm",
                            sidewaysDistance
                    );

                    telemetry.addData(
                            "Forward Target", "%.2f mm",
                            forwardDistance
                    );

                    telemetry.addData("Traveled", "%.2f mm", distance);
                    telemetry.addData("Remaining", "%.2f mm", remaining);

                    telemetry.addData("LF Power", "%.2f",
                            leftFront.getPower());
                    telemetry.addData("LR Power", "%.2f",
                            leftRear.getPower());
                    telemetry.addData("RF Power", "%.2f",
                            rightFront.getPower());
                    telemetry.addData("RR Power", "%.2f",
                            rightRear.getPower());

                    telemetry.update();
                    sleep(20);
                }

                stopMotors();

                if (!opModeIsActive()) break;

                // REUSE MEASURED DISTANCES FOR RETURN
                if (phase == 0) {
                    sidewaysDistance = distance;
                } else if (phase == 1) {
                    forwardDistance = distance;
                }
            }

            if (opModeIsActive()) {
                telemetry.addLine("ALL MOVEMENTS COMPLETED");
                telemetry.update();
            }

        } finally {
            stopMotors();
        }
    }

    private void stopMotors() {

        leftFront.setPower(0);
        leftRear.setPower(0);
        rightFront.setPower(0);
        rightRear.setPower(0);
    }
}
