package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "tongueTest", group = "Adon")
public class tongueTest extends OpMode {

    Servo tongue;

    double tonguePosition = 0;

    boolean leftWasPressed = false;
    boolean rightWasPressed = false;

    @Override
    public void init() {
        tongue = hardwareMap.get(Servo.class, "tongue");

        tongue.setPosition(tonguePosition);
    }

    @Override
    public void loop() {

        if (gamepad1.dpad_up) {
            tonguePosition = 0;
        } else if (gamepad1.dpad_down) {
            tonguePosition = 0.21;
        }

        if (gamepad1.dpad_left && !leftWasPressed) {
            tonguePosition += 0.005;
        }

        if (gamepad1.dpad_right && !rightWasPressed) {
            tonguePosition -= 0.005;
        }

        leftWasPressed = gamepad1.dpad_left;
        rightWasPressed = gamepad1.dpad_right;

        tonguePosition = Math.max(0, Math.min(1, tonguePosition));

        tongue.setPosition(tonguePosition);

        telemetry.addData("tongue", tonguePosition);
        telemetry.update();

    }
}