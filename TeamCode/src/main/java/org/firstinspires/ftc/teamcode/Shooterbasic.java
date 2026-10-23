package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import java.util.Timer;
import java.util.TimerTask;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

import android.os.Handler;
import android.os.Looper;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="RAS", group="Linear Opmode")

public class Shooterbasic extends LinearOpMode {

    private double driveVelocityCap = 1;

    Servo palito = null;

    //recently addeed
    DcMotor shoot1 = null;

    //DcMotor shoot2 = null;

    //PID
//    double current_error = 0;
//    double current_time = 0;
//
//    double k_p = 0.1;
//
//    double p = 0;
//
//    double i = 0;
//
//    double d = 0;
//
//    double k_i = 0;
//
//    double max_i = 0;
//
//    double k_d = 0;
//
//    double output = 0;
//    //The variable startime is used as currentime
//
//    double previous_error = 0;
//    double previous_time = 0;

//    The variab
//     +le startime is used as currentime

    int targetRPM = 0;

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

        telemetry.setMsTransmissionInterval(11);

        limelight.pipelineSwitch(0);

        /*
         * Starts polling for data.
         */
        limelight.start();

        //Inicialización de motores

        shoot1 = hardwareMap.get(DcMotor.class, "shooter1");
        //shoot2 = hardwareMap.get(DcMotor.class, "shooter2");
        //palito = hardwareMap.get(Servo.class, "palito");

        shoot1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shoot1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shoot1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shoot1.setDirection(DcMotorSimple.Direction.FORWARD);

        //shoot2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //shoot2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //shoot2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        //shoot2.setDirection(DcMotorSimple.Direction.REVERSE);


        // Espera a que empiece el match
        waitForStart();


        // Loop principal de teleop
        while (opModeIsActive()) {

            //power(output);

            // slow down method
//            if (gamepad2.left_bumper) {
//                driveVelocityCap = .4;
//
//            } else {
//                driveVelocityCap = 1;
//            }
//
//            if (gamepad1.right_trigger > 0.5) {
//                palito.setPosition(1);
//
//            } else {
//                palito.setPosition(0);
//            }


            // Normalizamos si algún valor > 1

            LLResult result = limelight.getLatestResult();
            //RPM
            endTime = (System.nanoTime() * 1e-9);
            endTicks = shoot1.getCurrentPosition();
            double cycletime = (endTime - startTime);
            double ticksPerSec = (endTicks - startTicks) / cycletime;
            double rpm = (ticksPerSec / 28) * 60;
            startTicks = shoot1.getCurrentPosition();
            startTime = (System.nanoTime() * 1e-9);


            //Buttons
            if (gamepad1.b) {
                targetRPM = (int) (-85.38684*(result.getTy())+3476.78737);
            }
            else if (gamepad1.a) {
                 targetRPM = 4300;

            }
            else if (gamepad1.x) {
                targetRPM = 4000;

            }
            else if (gamepad1.y) {
                targetRPM = 3800;

            } else {
                targetRPM = 0;
            }


//            if (tpos >= 3600) {
//                tpos = 3600;
//            }

            if (targetRPM > 0) {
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
                shoot1.setPower(targetRPM);
            } else if (targetRPM == 0) {
                shoot1.setPower(0);
               // shoot2.setPower(0);
            }




//            if (result != null) {
//                if (result.isValid()) {
//                    Pose3D botpose = result.getBotpose();
//                    //telemetry.addData("Torreta", torreta.getPower());
//                    telemetry.addData("Shooter1", shoot1.getPower());
//                    //telemetry.addData("Shooter2", shoot2.getPower());
//                    telemetry.addData("start ticks", startTicks);
//                    telemetry.addData("end ticks", endTicks);
//
//                    telemetry.update();
//
//                }

        }
    }
}
