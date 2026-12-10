package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.aTeleop.gateClosed;
import static org.firstinspires.ftc.teamcode.pedro.aTeleop.intakeHigh;
import static org.firstinspires.ftc.teamcode.pedro.aTeleop.tongueHigh;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.AutonMovement;

@Autonomous(name = "park", group = "Auton")
public class park extends OpMode {

    AutonMovement movement;

    Servo gate;

    int step = 0;

    Servo tongue;
    Servo intake;

    @Override
    public void init() {

        movement = new AutonMovement(hardwareMap);


        tongue = hardwareMap.get(Servo.class, "tongue");
        intake = hardwareMap.get(Servo.class, "intake");
        gate = hardwareMap.get(Servo.class, "gate");

        tongue.setPosition(tongueHigh);
        intake.setPosition(intakeHigh);
        gate.setPosition(gateClosed);

    }

    @Override
    public void start() {
        step = 1;
    }

    @Override
    public void loop() {

        movement.update();

        switch (step) {

            case 1:
                if (!movement.isBusy()) {
                    movement.moveBack(0.4, 400);
                    step = 2;
                }
                break;
            case 999:
                movement.stopMotors();
                break;
        }

        telemetry.addData("Step", step);
        telemetry.addData("Busy", movement.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        movement.stopMotors();
    }
}
