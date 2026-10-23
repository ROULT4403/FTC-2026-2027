package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.util.FormatFlagsConversionMismatchException;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="intakeee", group="Linear Opmode")
public class Intake extends LinearOpMode {
    DcMotor intake;

    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class,"intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        waitForStart();
        while (opModeIsActive()){
           double poder = gamepad1.left_stick_y;
           intake.setPower(poder);

        }

}
}


