package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="Blue", group="Linear Opmode")
public class FULL extends LinearOpMode {
    DcMotor FWDright= null;
    private IMU imu;

    GoBildaPinpointDriver odo;
    DcMotor FWDleft= null;
    DcMotor BCKright= null;
    DcMotor BCKleft= null;
    double driveVelocityCap = 1;
    DcMotor intake = null;
    DcMotor torreta = null;
    DcMotorEx shooter1 = null;
    DcMotorEx shooter2 = null;
    Servo tope = null;
    Servo RmpIzq = null;
    Servo RmpDer = null;

    double current_error = 0;
    double current_time = 0;

    double k_p = 0.00220;

    double p = 0;

    double i = 0;

    double d = 0;

    double k_i = 0.0005;

    double max_i = 0.10;

    double k_d = 0.0001;
    double k_f = 0.0005;

    static final double toleranceRPM = 20;
    double output = 0;
    //The variable startime is used as currentime

//    double previous_error = 0;
//    double previous_time = 0;

    boolean camera_enable = true;
    int targetRPM = 0;
    double integral = 0;
    double previousError = 0;
    ElapsedTime pidTimer = new ElapsedTime();

    private Limelight3A limelight;

    //RPM
    double startTime = (System.nanoTime() * 1e-9);
    double endTime = (System.nanoTime() * 1e-9);
    int endTicks = 0;
    int startTicks = 0;
    private int tpos = 0;

    @Override
    public void runOpMode() {

        limelight = hardwareMap.get(Limelight3A.class, "Limelight");
        telemetry.setMsTransmissionInterval(5);
        limelight.pipelineSwitch(0);
        limelight.start();

        pidTimer.reset();

        FWDleft = hardwareMap.get(DcMotor.class, "FWDleft");
        FWDright = hardwareMap.get(DcMotor.class, "FWDright");
        BCKleft = hardwareMap.get(DcMotor.class, "BCKleft");
        BCKright = hardwareMap.get(DcMotor.class, "BCKright");
        intake = hardwareMap.get(DcMotor.class, "intake");
        torreta = hardwareMap.get(DcMotor.class, "torreta");
        shooter1 = hardwareMap.get(DcMotorEx.class,"shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class,"shooter2");
        tope = hardwareMap.get(Servo.class,"tope");
        RmpDer = hardwareMap.get(Servo.class,"RampaDer");
        RmpIzq = hardwareMap.get(Servo.class,"RampaIzq");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);"

        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        torreta.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        torreta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        torreta.setTargetPosition(tpos);
        torreta.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        FWDleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FWDleft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FWDleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        FWDright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FWDright.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FWDright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        BCKright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BCKright.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BCKright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        BCKleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BCKleft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BCKleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        FWDright.setDirection(DcMotorSimple.Direction.REVERSE);
        BCKright.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        odo.setOffsets(-107, -57, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odo.resetPosAndIMU();

//        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
//                RevHubOrientationOnRobot.LogoFacingDirection.UP,
//                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
//        // Without this, the REV Hub's orientation is assumed to be logo up / USB forward
//        imu.initialize(parameters);

        while (opModeIsActive()) {

            double y = gamepad2.left_stick_y;
            double x = -gamepad2.left_stick_x; //*1.1
            double rx = -gamepad2.right_stick_x;

//            odo.setPosition(new Pose2D(DistanceUnit.INCH, +72, -72, AngleUnit.DEGREES, 90));


            if (gamepad2.options) {
                odo.resetPosAndIMU();
            }
            odo.update();

            double botHeading = odo.getHeading(AngleUnit.RADIANS);

            // Rotate the movement direction counter to the bot's rotation
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
////
            //rotX = rotX * 1.1;  // Counteract imperfect strafing
//
//            // Denominator is the largest motor power (absolute value) or 1
//            // This ensures all the powers maintain the same ratio,
//            // but only if at least one is out of the range [-1, 1]
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double frontLeftPower = ((rotY + rotX + rx) / denominator)*driveVelocityCap;
            double backLeftPower = ((rotY - rotX + rx) / denominator)*driveVelocityCap;
            double frontRightPower = ((rotY - rotX - rx) / denominator)*driveVelocityCap;
            double backRightPower = ((rotY + rotX - rx) / denominator)*driveVelocityCap;


//            double denominator =Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
//            double frontLeftPower = ((y + x + rx)/denominator)*driveVelocityCap;
//            double backLeftPower = ((y - x + rx)/denominator)*driveVelocityCap;
//            double frontRightPower = ((y - x - rx)/denominator)*driveVelocityCap;
//            double backRightPower = ((y + x - rx)/denominator)*driveVelocityCap;

            FWDright.setPower(frontRightPower);
            FWDleft.setPower(frontLeftPower);
            BCKright.setPower(backRightPower);
            BCKleft.setPower(backLeftPower);

            // slow down method
            if (gamepad2.right_bumper) {
                driveVelocityCap = .45;
            } else {
                driveVelocityCap = 1;
            }



            if (gamepad2.left_trigger > 0.5){
                intake.setPower(1);
            } else if (gamepad2.left_bumper) {
                intake.setPower(-0.85);
            } else {
                intake.setPower(0);
            }


            LLResult result = limelight.getLatestResult();
//            torreta.setPower(1);
            if (result != null && result.isValid()) {
                double tx = result.getTx();
                if (tx > 0.4) {
                    torreta.setPower(1);
                    tpos += 1;
                } else if (tx < -0.2) {
                    torreta.setPower(1);
                    tpos -= 1;
                } else {
                    torreta.setPower(0);
                }
            }
//            else {
//                tpos = 0;
//                torreta.setPower(1);
//            }
            if (tpos<=-355){
                tpos=-354;
            }
            else if (tpos>=600){
                tpos=599;
            }
            if (gamepad2.dpad_right) {
                tpos += 5;
            } else if (gamepad2.dpad_left) {
                tpos -= 5;
            }



            if (gamepad2.b){
                targetRPM = 205;
            } else if (gamepad2.right_trigger > 0.5){
                targetRPM = (int) (-3.9278*(result.getTy())+159.63918);
            } else {
                targetRPM = 0;
            }

//            endTime = (System.nanoTime() * 1e-9);
//            endTicks = shooter1.getCurrentPosition();
//            double cycletime = (endTime - startTime);
//            double ticksPerSec = (endTicks - startTicks) / cycletime;
//            double rpm = (ticksPerSec / 28) * 60;
//            startTicks = shooter1.getCurrentPosition();
//            startTime = (System.nanoTime() * 1e-9);

//            if (targetRPM > 0) {
//                current_time = startTime;
//                current_error = targetRPM - rpm;
//
//                p = k_p * current_error;
//
//                i += k_i * (current_error * (current_time - startTicks));
//
//
//                if (i > max_i) {
//                    i = max_i;
//                } else if (i < -max_i) {
//                    i = -max_i;
//                }
//
//                d = k_d * (current_error - previous_error) / (current_time - previous_time);
//
//                output = p + i + d;
//                shooter1.setPower(output);
//                shooter2.setPower(output);
//            } else if (targetRPM == 0) {
//                shooter1.setPower(0);
//                shooter2.setPower(0);
//            }

            double targetTicksPerSec = (targetRPM * 28.0) / 60.0;
            double currentTicksPerSec = shooter1.getVelocity();
            double rpm = (currentTicksPerSec / 28.0) * 60.0;

            double dt = pidTimer.seconds();
            pidTimer.reset();
            if (dt <= 0) dt = 0.001;

            if (targetRPM != 0) {
                double error = targetTicksPerSec - currentTicksPerSec;

                double p = k_p * error;

                integral += error * dt;
                integral = Math.max(-max_i / Math.max(k_i, 1e-9), Math.min(max_i / Math.max(k_i, 1e-9), integral));
                double i = k_i * integral;

                double d = k_d * (error - previousError) / dt;
                previousError = error;

                double f = k_f * targetTicksPerSec;

                double output = p + i + d + f;
                output = Math.max(-1.0, Math.min(1.0, output));

                shooter1.setPower(output);
                shooter2.setPower(output);
            }
            else if (gamepad2.x) {
                integral = 0; previousError = 0;
                shooter1.setPower(-0.8);
                shooter2.setPower(-0.8);
            }
            else {
                integral = 0; previousError = 0;
                shooter1.setPower(0);
                shooter2.setPower(0);
            }

            double rpmActual = currentTicksPerSec * 60.0 / 28;

//            if (targetRPM > 0 && Math.abs(targetRPM - rpmActual) <= toleranceRPM) {
//                tope.setPosition(0.9);
//            } else {
//                tope.setPosition(0.7);
//            }

//            previous_error = current_error;
//            previous_time = current_time;

            if (gamepad2.a){
                tope.setPosition(0.9);
            } else {
                tope.setPosition(0.7);
            }

            if (gamepad2.y){
                RmpIzq.setPosition(0);
                RmpDer.setPosition(1);
            } else {
                RmpIzq.setPosition(1);
                RmpDer.setPosition(0);
            }
            double posY = odo.getPosY(DistanceUnit.INCH);
            telemetry.addData("Posición Y Pulgadas/Inches", posY);

            double posX = odo.getPosX(DistanceUnit.INCH);
            telemetry.addData("Posición X Pulgadas/Inches", posX);

            telemetry.addData("tx", result.getTx());
            telemetry.addData("ty", result.getTy());
            telemetry.addData("Torreta", torreta.getCurrentPosition());
            telemetry.addData("RPM shooter", rpmActual);
            telemetry.addData("Target RPM shooter", targetRPM);
            telemetry.update();

        }
    }
}