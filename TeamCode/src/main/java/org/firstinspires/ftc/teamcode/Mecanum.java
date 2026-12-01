package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="Mecanum222222", group="Linear Opmode")
public class Mecanum extends LinearOpMode {
    DcMotor FWDright;
//    DcMotor torreta;
//    Limelight3A limelight;
//    IMU odo;
    DcMotor FWDleft;
    DcMotor BCKright;
    DcMotor BCKleft;
    double driveVelocityCap = 1;

    @Override
    public void runOpMode() {

//        torreta = hardwareMap.get(DcMotor.class, "torreta");

//        limelight.start();

//        torreta.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        torreta.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        torreta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        limelight.pipelineSwitch(0);   // pipeline configurado para AprilTags
//        limelight.start();

//        odo = hardwareMap.get(IMU.class,"odo");
        FWDleft = hardwareMap.get(DcMotor.class, "FWDleft");
        FWDright = hardwareMap.get(DcMotor.class, "FWDright");
        BCKleft = hardwareMap.get(DcMotor.class, "BCKleft");
        BCKright = hardwareMap.get(DcMotor.class, "BCKright");

        FWDleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FWDleft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FWDleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        FWDleft.setDirection(DcMotorSimple.Direction.REVERSE);

        BCKleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BCKleft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BCKleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        BCKleft.setDirection(DcMotorSimple.Direction.REVERSE);



        FWDright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FWDright.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FWDright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        BCKright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BCKright.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BCKright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);




        waitForStart();

//        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
//                RevHubOrientationOnRobot.LogoFacingDirection.UP,
//                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
//        ));
//
//        odo.initialize(parameters);

        while (opModeIsActive()) {



//           if (gamepad1.a){
//               torreta.setPower(0.5);
//
//           } else{
//               torreta.setPower(0);
//           }
//
//           if (gamepad1.b){
//               torreta.setPower(-0.5);
//           }   else{
//                torreta.setPower(0);
//            }


            if (gamepad1.left_bumper) {
                driveVelocityCap = .4;

            } else {
                driveVelocityCap = 1;
            }

//            if (gamepad1.options) {
//                odo.resetYaw();
//            }


            // Agarra el ángulo del pinpoint:
//            double headingRadians = odo.getHeading(AngleUnit.RADIANS);
//            double headingDegrees = Math.toDegrees(headingRadians);


            // Leemos el estado de la conexión y datos del dispositivo
//            String status = odo.getDeviceStatus().toString();


            //Agarra los joysticks para el movimiento:
            double forward = -gamepad1.left_stick_y;
            double strafe  = gamepad1.left_stick_x * 1.1;
            double rotation = gamepad1.right_stick_x;


            //Agarra el angulo del pinpoint:
//            double heading = odo.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
//
//
//            // Field Centric:
//            double roty = strafe * Math.sin(-heading) + forward * Math.cos(-heading);
//            double rotx = strafe * Math.cos(-heading) - forward * Math.sin(-heading);


            //Denominador para que sobrepase la potencia del motor:
            double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotation), 1.0);


            //Formula mecanum:
            double FWDleftPWR  = ((forward + strafe + rotation) / denominator) * driveVelocityCap;
            double FWDrightPWR = ((forward - strafe - rotation) / denominator) * driveVelocityCap;
            double BCKleftPWR  = ((forward - strafe + rotation) / denominator) * driveVelocityCap;
            double BCKrightPWR = ((forward + strafe - rotation) / denominator) * driveVelocityCap;


            //Poder a los motores:
            FWDleft.setPower(FWDleftPWR);
            FWDright.setPower(FWDrightPWR);
            BCKleft.setPower(BCKleftPWR);
            BCKright.setPower(BCKrightPWR);

//            telemetry.addData("Yaw (grados)", Math.toDegrees(heading));
            telemetry.addData("rotation", rotation);
            telemetry.addData("roty / rotx", "%.2f / %.2f", forward, strafe);
            telemetry.addData("FWDleft PWR", FWDleftPWR);
            telemetry.addData("FWDright PWR", FWDrightPWR);
            telemetry.addData("BCKleft PWR", BCKleftPWR);
            telemetry.addData("BCKright PWR", BCKrightPWR);
            telemetry.update();





//            telemetry.addData("=== MONITOREO GO BILDA PINPOINT ===", "");
//            telemetry.addData("Ángulo (Grados)", "%.2f°", Math.toDegrees(heading));
//            telemetry.addData("Ángulo (Radianes)", "%.4f", heading);
//
//            // Imprime los tics crudos que están contando tus ruedas odométricas
//            telemetry.addData("Pod Horizontal (X)", odo.getEncoderX());
//            telemetry.addData("Pod Vertical (Y)", odo.getEncoderY());
//
//            // Si quieres ver las coordenadas calculadas en el campo (en milímetros)
//            telemetry.addData("Posición X (mm)", "%.2f", odo.getPosX(DistanceUnit.MM));
//            telemetry.addData("Posición Y (mm)", "%.2f", odo.getPosY(DistanceUnit.MM));
//
//            telemetry.addData("---------------------------------", "");
//            telemetry.addData("Botón Options", "Presiona para resetear el Norte");
//
//            telemetry.update();


        }


 }
}

