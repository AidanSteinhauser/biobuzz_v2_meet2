
package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name = "PIDtest", group = "Adon")
public class PIDtest extends OpMode {

    DcMotorEx launcher1;
    DcMotor launcher2;
    DcMotor transfer;

    ElapsedTime pidTimer = new ElapsedTime();

    public static double targetVelocity = 1520;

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

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        launcher1 = hardwareMap.get(DcMotorEx.class, "launcher1");
        launcher2 = hardwareMap.get(DcMotor.class, "launcher2");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        launcher1.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher2.setDirection(DcMotorSimple.Direction.FORWARD);

        launcher1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FtcDashboard.getInstance().setTelemetryTransmissionInterval(25);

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

    @Override
    public void loop() {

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

        if (gamepad1.a) {
            transfer.setPower(1.0);
        } else {
            transfer.setPower(0);
        }

        lastB = gamepad1.b;
        lastLeftStick = gamepad1.left_stick_button;
        lastRightStick = gamepad1.right_stick_button;

        telemetry.addData("Launcher On", motorsOn);

        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Actual Velocity", currentVelocity);
        telemetry.addData("Error", error);

        telemetry.addData("PIDF Output", pidOutput);

        telemetry.addData("Feedforward Power", feedforwardPower);
        telemetry.addData("P Correction", pCorrection);
        telemetry.addData("D Correction", dCorrection);

        telemetry.addData("Launcher 1 Power", launcher1.getPower());
        telemetry.addData("Launcher 2 Power", launcher2.getPower());

        telemetry.addData("Intake Power", transfer.getPower());

        telemetry.update();
    }
}
