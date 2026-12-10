package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "gateServo", group = "Adon")
public class gateServo extends OpMode {

    Servo gate;

    double gatePosition = 0.5;

    DcMotor transfer;

    boolean leftWasPressed = false;
    boolean rightWasPressed = false;

    @Override
    public void init() {
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(gatePosition);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
    }

    @Override
    public void loop() {

        if (gamepad1.a) {
            transfer.setPower(1.0);
        } else if (gamepad1.x) {
            transfer.setPower(-1.0);
        } else {
            transfer.setPower(0);
        }

        if (gamepad1.dpad_up) {
            gatePosition = 0.64; //open
        } else if (gamepad1.dpad_down) {
            gatePosition = 0.425; //closed
        }

        if (gamepad1.dpad_left && !leftWasPressed) {
            gatePosition += 0.005;
        }

        if (gamepad1.dpad_right && !rightWasPressed) {
            gatePosition -= 0.005;
        }

        leftWasPressed = gamepad1.dpad_left;
        rightWasPressed = gamepad1.dpad_right;

        gatePosition = Math.max(0, Math.min(1, gatePosition));

        gate.setPosition(gatePosition);

        telemetry.addData("gate", gatePosition);
        telemetry.update();

    }
}