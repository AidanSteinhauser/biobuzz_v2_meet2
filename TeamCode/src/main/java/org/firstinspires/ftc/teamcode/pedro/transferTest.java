package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "transferTest", group = "Adon")
public class transferTest extends OpMode {

    DcMotor transfer;

    @Override
    public void init() {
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

    }
}