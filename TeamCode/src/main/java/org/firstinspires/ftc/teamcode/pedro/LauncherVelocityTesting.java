
package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
@TeleOp(name = "LauncherVelocityTesting", group = "Adon")
public class LauncherVelocityTesting extends OpMode {

    DcMotorEx launcher1;
    DcMotor launcher2;

    public static double launcherPower = 0.75;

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

        launcher1.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher2.setDirection(DcMotorSimple.Direction.FORWARD);

        launcher1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FtcDashboard.getInstance().setTelemetryTransmissionInterval(25);
    }

    @Override
    public void loop() {

        if (gamepad1.b && !lastB) {
            motorsOn = !motorsOn;
        }

        if (gamepad1.left_stick_button && !lastLeftStick) {
            launcherPower -= 0.01;
        }

        if (gamepad1.right_stick_button && !lastRightStick) {
            launcherPower += 0.01;
        }

        launcherPower = Math.max(0, Math.min(1, launcherPower));

        if (motorsOn) {
            launcher1.setPower(launcherPower);
            launcher2.setPower(launcherPower);
        } else {
            launcher1.setPower(0);
            launcher2.setPower(0);
        }

        double currentVelocity = launcher1.getVelocity();

        lastB = gamepad1.b;
        lastLeftStick = gamepad1.left_stick_button;
        lastRightStick = gamepad1.right_stick_button;

        telemetry.addData("Launcher On", motorsOn);
        telemetry.addData("Commanded Power", launcherPower);
        telemetry.addData("Actual Velocity", currentVelocity);
        telemetry.addData("Launcher 1 Power", launcher1.getPower());
        telemetry.addData("Launcher 2 Power", launcher2.getPower());

        telemetry.update();
    }
}
