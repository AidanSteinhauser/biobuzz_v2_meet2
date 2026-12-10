package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

@Config
@TeleOp(name = "aTeleop", group = "Adon")
public class aTeleop extends OpMode {

    // Drive motors
    DcMotor leftFront;
    DcMotor rightFront;
    DcMotor leftRear;
    DcMotor rightRear;

    // Launcher
    DcMotorEx launcher1;
    DcMotor launcher2;

    ElapsedTime pidTimer = new ElapsedTime();

    public static double targetVelocity = 1620;

    public static double pN = 0.0034;
    public static double dN = 0;
    public static double closeZone = 350;
    public static double LOOP_TIME = 0.025;
    public static double spinUpPower = 0.95;

    double currentVelocity = 0;
    double error = 0;
    double lastError = 0;
    double pidOutput = 0;

    double feedforwardPower = 0;
    double pCorrection = 0;
    double dCorrection = 0;

    boolean motorsOn = false;

    boolean lastB = false;
    boolean lastLeftStick = false;
    boolean lastRightStick = false;

    // Transfer
    DcMotor transfer;

    double transferPower = 0.7;

    boolean lastTransferA = false;
    boolean lastTransferX = false;
    boolean lastTransferY = false;

    // Tongue
    Servo tongue;

    public static double tongueHigh = 0.02;
    public static double tongueLow = 0.26;

    double tonguePosition = 0;

    boolean tongueLeftWasPressed = false;
    boolean tongueRightWasPressed = false;

    boolean lastTongueUp = false;
    boolean lastTongueDown = false;

    // Intake
    Servo intake;

    public static double intakeHigh = 0.53;
    public static double intakeLow = 0.425;

    double intakePosition = 0.53;

    boolean lastIntakeJoystickUp = false;
    boolean lastIntakeJoystickDown = false;

    boolean lastIntakeDpadUp = false;
    boolean lastIntakeDpadDown = false;

    // Gate
    Servo gate;

    public static double gateOpen = 0.425;
    public static double gateClosed = 0.64;

    // Turret
    PinpointLocalizer localizer;
    DcMotorEx turret;

    public static double GOAL_X = 57.5;
    public static double GOAL_Y = 57.5;

    public static double START_X = 8.5;
    public static double START_Y = 126;
    public static double START_HEADING = 90;

    public static double TICKS_PER_DEGREE = 4.107;
    public static double ENCODER_SIGN = 1;
    public static double TURRET_POWER = 1;

    public static double MIN_ANGLE = -50;
    public static double MAX_ANGLE = 50;

    public static double TARGET_UPDATE_THRESHOLD = 2;
    public static double MANUAL_TURRET_ADJUSTMENT = 2;

    double turretTargetAngle = 0;

    double robotX = START_X;
    double robotY = START_Y;
    double robotHeading = START_HEADING;

    double currentGoalY = GOAL_Y;
    double goalFieldAngle = 0;
    double requestedRelativeAngle = 0;

    int targetTicks = 0;

    boolean lastTurretB = false;
    boolean lastTurretDpadLeft = false;
    boolean lastTurretDpadRight = false;

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        FtcDashboard.getInstance().setTelemetryTransmissionInterval(25);

        // Drive setup
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.FORWARD);
        rightRear.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setPower(0);
        rightFront.setPower(0);
        leftRear.setPower(0);
        rightRear.setPower(0);

        // Launcher setup
        launcher1 = hardwareMap.get(DcMotorEx.class, "launcher1");
        launcher2 = hardwareMap.get(DcMotor.class, "launcher2");

        launcher1.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher2.setDirection(DcMotorSimple.Direction.FORWARD);

        launcher1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        launcher1.setPower(0);
        launcher2.setPower(0);

        // Transfer setup
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setPower(0);

        // Turret setup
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
        turret.setPower(0);

        // Servo setup
        tongue = hardwareMap.get(Servo.class, "tongue");
        intake = hardwareMap.get(Servo.class, "intake");
        gate = hardwareMap.get(Servo.class, "gate");

        tonguePosition = tongueHigh;
        intakePosition = intakeHigh;


        pidTimer.reset();
    }

    @Override
    public void start() {


        tongue.setPosition(tonguePosition);
        intake.setPosition(intakePosition);
        gate.setPosition(gateClosed);

        // Motors only start after START is pressed

        motorsOn = true;
        transferPower = 0.7;


        turret.setPower(TURRET_POWER);

        intakePosition = intakeLow;

        pidTimer.reset();
    }

    double getFeedforwardPower(double target) {

        return (target / 1000.0 + 0.0830816) / 2.16798;
    }

    double runPIDF(double target, double current, double dt) {

        error = target - current;

        double derivative = (error - lastError) / dt;

        feedforwardPower = getFeedforwardPower(target);

        pCorrection = pN * error;
        dCorrection = dN * derivative;

        lastError = error;

        double output = feedforwardPower +
                pCorrection +
                dCorrection;

        return Math.max(0, Math.min(1, output));
    }

    double calculateGoalAngle(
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

    int angleToTicks(double angle) {

        return (int) Math.round(
                angle * TICKS_PER_DEGREE * ENCODER_SIGN
        );
    }

    double ticksToAngle(int ticks) {

        return ticks / (TICKS_PER_DEGREE * ENCODER_SIGN);
    }

    double normalizeDegrees(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle <= -180) {
            angle += 360;
        }

        return angle;
    }

    double clamp(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }

    @Override
    public void loop() {

        // Mecanum drive
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx),
                1
        );

        double frontLeftPower = (y + x + rx) / denominator;
        double frontRightPower = (y - x - rx) / denominator;
        double backLeftPower = (y - x + rx) / denominator;
        double backRightPower = (y + x - rx) / denominator;

        leftFront.setPower(frontLeftPower);
        rightFront.setPower(frontRightPower);
        leftRear.setPower(backLeftPower);
        rightRear.setPower(backRightPower);

        // Launcher toggle
        if (gamepad1.b && !lastB) {

            motorsOn = !motorsOn;

            lastError = 0;
            error = 0;
            pidOutput = 0;

            feedforwardPower = 0;
            pCorrection = 0;
            dCorrection = 0;

            pidTimer.reset();
        }

        if (gamepad1.left_stick_button && !lastLeftStick) {
            targetVelocity -= 10;
        }

        if (gamepad1.right_stick_button && !lastRightStick) {
            targetVelocity += 10;
        }

        targetVelocity = Math.max(0, Math.min(2800, targetVelocity));

        currentVelocity = launcher1.getVelocity();
        error = targetVelocity - currentVelocity;

        if (motorsOn) {

            if (pidTimer.seconds() >= LOOP_TIME) {

                double dt = pidTimer.seconds();

                if (error > closeZone &&
                        currentVelocity < targetVelocity) {

                    pidOutput = spinUpPower;

                    feedforwardPower = getFeedforwardPower(targetVelocity);

                    pCorrection = 0;
                    dCorrection = 0;

                    lastError = error;

                } else {

                    pidOutput = runPIDF(
                            targetVelocity,
                            currentVelocity,
                            dt
                    );
                }

                launcher1.setPower(pidOutput);
                launcher2.setPower(pidOutput);

                pidTimer.reset();
            }

        } else {

            launcher1.setPower(0);
            launcher2.setPower(0);

            currentVelocity = 0;

            pidOutput = 0;
            error = 0;
            lastError = 0;

            feedforwardPower = 0;
            pCorrection = 0;
            dCorrection = 0;

            pidTimer.reset();
        }

        // Transfer
        if (gamepad1.a && !lastTransferA) {
            transferPower = 1.0;
        }

        if (gamepad1.x && !lastTransferX) {
            transferPower = 0;
        }

        if (gamepad1.y && !lastTransferY) {
            transferPower = -1.0;
        }

        transfer.setPower(transferPower);

        // Tongue - Gamepad 1 D-pad
        if (gamepad1.dpad_up) {
            tonguePosition = tongueHigh;
        } else if (gamepad1.dpad_down) {
            tonguePosition = tongueLow;
        }

        if (gamepad1.dpad_left && !tongueLeftWasPressed) {
            tonguePosition += 0.005;
        }

        if (gamepad1.dpad_right && !tongueRightWasPressed) {
            tonguePosition -= 0.005;
        }

        // Tongue - Gamepad 2 right joystick
        boolean tongueJoystickUp = gamepad2.right_stick_y < -0.5;
        boolean tongueJoystickDown = gamepad2.right_stick_y > 0.5;

        if (tongueJoystickUp && !lastTongueUp) {
            tonguePosition = tongueHigh;
        }

        if (tongueJoystickDown && !lastTongueDown) {
            tonguePosition = tongueLow;
        }

        tonguePosition = clamp(
                tonguePosition,
                tongueHigh,
                tongueLow
        );

        tongue.setPosition(tonguePosition);

        // Intake - Gamepad 2 left joystick
        boolean intakeJoystickUp = gamepad2.left_stick_y < -0.5;
        boolean intakeJoystickDown = gamepad2.left_stick_y > 0.5;

        if (intakeJoystickUp && !lastIntakeJoystickUp) {
            intakePosition = intakeHigh;
        }

        if (intakeJoystickDown && !lastIntakeJoystickDown) {
            intakePosition = intakeLow;
        }

        // Intake - Gamepad 2 D-pad
        if (gamepad2.dpad_up && !lastIntakeDpadUp) {
            intakePosition += 0.005;
        }

        if (gamepad2.dpad_down && !lastIntakeDpadDown) {
            intakePosition -= 0.005;
        }

        intakePosition = clamp(intakePosition, 0, 1);
        intake.setPosition(intakePosition);

        // Gate - either gamepad can open it
        if (gamepad1.left_bumper || gamepad2.left_bumper) {
            gate.setPosition(gateOpen);
        } else {
            gate.setPosition(gateClosed);
        }

        // Turret localization
        localizer.update();

        Pose robotPose = localizer.pose();

        robotX = robotPose.x();
        robotY = robotPose.y();
        robotHeading = Math.toDegrees(robotPose.heading());

        // Change goal Y depending on robot Y
        if (robotY > 72) {
            currentGoalY = 86.5;
        } else {
            currentGoalY = GOAL_Y;
        }

        goalFieldAngle = calculateGoalAngle(
                robotX,
                robotY,
                GOAL_X,
                currentGoalY
        );

        // Turret reset
        boolean resetTurret = gamepad2.b && !lastTurretB;

        if (resetTurret) {

            turret.setPower(0);

            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            turretTargetAngle = 0;
            targetTicks = 0;

        } else if (gamepad2.a) {

            // Automatic aiming only while A is held
            requestedRelativeAngle = normalizeDegrees(
                    goalFieldAngle - robotHeading
            );

            turretTargetAngle = clamp(
                    requestedRelativeAngle,
                    MIN_ANGLE,
                    MAX_ANGLE
            );

            targetTicks = angleToTicks(turretTargetAngle);

            if (Math.abs(
                    targetTicks - turret.getTargetPosition()
            ) >= TARGET_UPDATE_THRESHOLD) {

                turret.setTargetPosition(targetTicks);
            }

        } else {

            // Manual adjustments when automatic aiming is not active
            if (gamepad2.dpad_left && !lastTurretDpadLeft) {
                turretTargetAngle += MANUAL_TURRET_ADJUSTMENT;
            }

            if (gamepad2.dpad_right && !lastTurretDpadRight) {
                turretTargetAngle -= MANUAL_TURRET_ADJUSTMENT;
            }

            turretTargetAngle = clamp(
                    turretTargetAngle,
                    MIN_ANGLE,
                    MAX_ANGLE
            );

            targetTicks = angleToTicks(turretTargetAngle);

            if (Math.abs(
                    targetTicks - turret.getTargetPosition()
            ) >= TARGET_UPDATE_THRESHOLD) {

                turret.setTargetPosition(targetTicks);
            }
        }

        // Emergency stop: power is zero only while Y is held
        if (gamepad2.y) {
            turret.setPower(0);
        } else {
            turret.setPower(TURRET_POWER);
        }

        // Update button states
        lastB = gamepad1.b;
        lastLeftStick = gamepad1.left_stick_button;
        lastRightStick = gamepad1.right_stick_button;

        lastTransferA = gamepad1.a;
        lastTransferX = gamepad1.x;
        lastTransferY = gamepad1.y;

        tongueLeftWasPressed = gamepad1.dpad_left;
        tongueRightWasPressed = gamepad1.dpad_right;

        lastTongueUp = tongueJoystickUp;
        lastTongueDown = tongueJoystickDown;

        lastIntakeJoystickUp = intakeJoystickUp;
        lastIntakeJoystickDown = intakeJoystickDown;

        lastIntakeDpadUp = gamepad2.dpad_up;
        lastIntakeDpadDown = gamepad2.dpad_down;

        lastTurretB = gamepad2.b;
        lastTurretDpadLeft = gamepad2.dpad_left;
        lastTurretDpadRight = gamepad2.dpad_right;

        // Telemetry
        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("Front Left", frontLeftPower);
        telemetry.addData("Front Right", frontRightPower);
        telemetry.addData("Back Left", backLeftPower);
        telemetry.addData("Back Right", backRightPower);

        telemetry.addLine("=== LAUNCHER ===");
        telemetry.addData("Motors On", motorsOn);
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Actual Velocity", currentVelocity);
        telemetry.addData("Error", error);
        telemetry.addData("PID Output", pidOutput);
        telemetry.addData("Feedforward", feedforwardPower);
        telemetry.addData("P Correction", pCorrection);
        telemetry.addData("D Correction", dCorrection);
        telemetry.addData("Launcher 1 Power", launcher1.getPower());
        telemetry.addData("Launcher 2 Power", launcher2.getPower());

        telemetry.addLine("=== TRANSFER ===");
        telemetry.addData("Transfer Power", transfer.getPower());

        telemetry.addLine("=== SERVOS ===");
        telemetry.addData("Tongue Position", tonguePosition);
        telemetry.addData("Intake Position", intakePosition);
        telemetry.addData("Gate Open", gamepad1.left_bumper || gamepad2.left_bumper);

        telemetry.addLine("=== LOCALIZATION ===");
        telemetry.addData("Robot X", robotX);
        telemetry.addData("Robot Y", robotY);
        telemetry.addData("Robot Heading", robotHeading);
        telemetry.addData("Goal X", GOAL_X);
        telemetry.addData("Goal Y", currentGoalY);
        telemetry.addData("Goal Field Angle", goalFieldAngle);

        telemetry.addLine("=== TURRET ===");
        telemetry.addData("Target Angle", turretTargetAngle);
        telemetry.addData("Current Angle", ticksToAngle(turret.getCurrentPosition()));
        telemetry.addData("Current Ticks", turret.getCurrentPosition());
        telemetry.addData("Target Ticks", turret.getTargetPosition());
        telemetry.addData("Motor Busy", turret.isBusy());
        telemetry.addData("Emergency Stop", gamepad2.y);

        telemetry.update();
    }

    @Override
    public void stop() {

        leftFront.setPower(0);
        rightFront.setPower(0);
        leftRear.setPower(0);
        rightRear.setPower(0);

        launcher1.setPower(0);
        launcher2.setPower(0);

        transfer.setPower(0);
        turret.setPower(0);
    }
}