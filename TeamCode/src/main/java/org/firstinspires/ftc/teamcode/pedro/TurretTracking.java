
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

@TeleOp(name = "Turret Tracking", group = "Adon")
public class TurretTracking extends OpMode {

    private PinpointLocalizer localizer;
    private DcMotorEx turret;

    public static double GOAL_X = 57.5;
    public static double GOAL_Y = 57.5;

    public static double START_X = 8;
    public static double START_Y = 8;
    public static double START_HEADING = 0;

    public static double TICKS_PER_DEGREE = 4.107;

    public static double ENCODER_SIGN = 1;

    public static double TURRET_POWER = 1;

    public static double MIN_ANGLE = -90;
    public static double MAX_ANGLE = 90;

    public static double TARGET_UPDATE_THRESHOLD = 2;

    private int lastTargetTicks = Integer.MIN_VALUE;

    @Override
    public void init() {

        localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );

        localizer.setPose(new Pose(
                START_X,
                START_Y,
                Math.toRadians(START_HEADING)
        ));

        turret = hardwareMap.get(DcMotorEx.class, "turret");

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        turret.setPower(TURRET_POWER);
    }

    @Override
    public void loop() {

        localizer.update();

        Pose robotPose = localizer.pose();

        double robotX = robotPose.x();
        double robotY = robotPose.y();
        double robotHeading = Math.toDegrees(robotPose.heading());

        double goalFieldAngle = calculateGoalAngle(
                robotX,
                robotY,
                GOAL_X,
                GOAL_Y
        );

        double requestedRelativeAngle = normalizeDegrees(
                goalFieldAngle - robotHeading
        );

        double desiredRelativeAngle = clamp(
                requestedRelativeAngle,
                MIN_ANGLE,
                MAX_ANGLE
        );

        int targetTicks = angleToTicks(desiredRelativeAngle);

        if (lastTargetTicks == Integer.MIN_VALUE ||
                Math.abs(targetTicks - lastTargetTicks) >= TARGET_UPDATE_THRESHOLD) {

            turret.setTargetPosition(targetTicks);
            lastTargetTicks = targetTicks;
        }

        turret.setPower(TURRET_POWER);

        double currentRelativeAngle = ticksToAngle(
                turret.getCurrentPosition()
        );

        double currentFieldAngle = normalizeDegrees(
                robotHeading + currentRelativeAngle
        );

        double aimingError = normalizeDegrees(
                goalFieldAngle - currentFieldAngle
        );

        telemetry.addLine("=== PEDRO LOCALIZATION ===");
        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);
        telemetry.addData("Robot Heading", "%.2f", robotHeading);

        telemetry.addLine("=== GOAL TRACKING ===");
        telemetry.addData("Goal X", GOAL_X);
        telemetry.addData("Goal Y", GOAL_Y);
        telemetry.addData("Goal Field Angle", "%.2f", goalFieldAngle);

        telemetry.addLine("=== TURRET ===");
        telemetry.addData("Requested Relative Angle", "%.2f", requestedRelativeAngle);
        telemetry.addData("Desired Relative Angle", "%.2f", desiredRelativeAngle);
        telemetry.addData("Current Relative Angle", "%.2f", currentRelativeAngle);
        telemetry.addData("Current Field Angle", "%.2f", currentFieldAngle);

        telemetry.addLine("=== ENCODER ===");
        telemetry.addData("Current Ticks", turret.getCurrentPosition());
        telemetry.addData("Target Ticks", targetTicks);
        telemetry.addData("Aiming Error", "%.2f", aimingError);
        telemetry.addData("Motor Busy", turret.isBusy());

        telemetry.update();
    }

    private double calculateGoalAngle(
            double robotX,
            double robotY,
            double goalX,
            double goalY
    ) {

        return Math.toDegrees(
                Math.atan2(
                        goalY - robotY,
                        goalX - robotX
                )
        );
    }

    private int angleToTicks(double angle) {

        return (int) Math.round(
                angle * TICKS_PER_DEGREE * ENCODER_SIGN
        );
    }

    private double ticksToAngle(int ticks) {

        return ticks / (TICKS_PER_DEGREE * ENCODER_SIGN);
    }

    private double normalizeDegrees(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle <= -180) {
            angle += 360;
        }

        return angle;
    }

    private double clamp(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.setPower(0);
        }
    }
}
