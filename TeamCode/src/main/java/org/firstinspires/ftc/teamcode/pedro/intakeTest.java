package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "intakeTest", group = "Adon")
public class intakeTest extends OpMode {

    Servo intake;

    double intakePosition = 0;

    boolean leftWasPressed = false;
    boolean rightWasPressed = false;

    @Override
    public void init() {
        intake = hardwareMap.get(Servo.class, "intake");
        intake.setPosition(intakePosition);
    }

    @Override
    public void loop() {

        if (gamepad1.dpad_up) {
            intakePosition = 0.53;
        } else if (gamepad1.dpad_down) {
            intakePosition = 0.415;
        }

        if (gamepad1.dpad_left && !leftWasPressed) {
            intakePosition += 0.005;
        }

        if (gamepad1.dpad_right && !rightWasPressed) {
            intakePosition -= 0.005;
        }

        leftWasPressed = gamepad1.dpad_left;
        rightWasPressed = gamepad1.dpad_right;

        intakePosition = Math.max(0, Math.min(1, intakePosition));

        intake.setPosition(intakePosition);

        telemetry.addData("intake", intakePosition);
        telemetry.update();

    }
}