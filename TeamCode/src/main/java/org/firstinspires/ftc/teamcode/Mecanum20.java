package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Mecanum20 extends LinearOpMode {
    DcMotor FWDright;
    GoBildaPinpointDriver odo;
    DcMotor FWDleft;
    DcMotor BCKright;
    DcMotor BCKleft;

    @Override
    public void runOpMode() {
        // 1. Mapeo de Hardware
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");

        FWDleft = hardwareMap.get(DcMotor.class, "FWDleft");
        FWDright = hardwareMap.get(DcMotor.class, "FWDright");
        BCKleft = hardwareMap.get(DcMotor.class, "BCKleft");
        BCKright = hardwareMap.get(DcMotor.class, "BCKright");

        // Configuración de motores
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

        // 2. Inicialización del IMU (Le cambiamos el nombre a 'imu' para evitar conflictos si usas el Pinpoint después)
        IMU odo = hardwareMap.get(IMU.class, "imu");
        odo.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        // El robot espera a que presiones PLAY
        waitForStart();

        // 3. CICLO PRINCIPAL (Todo el control va aquí adentro)
        while (opModeIsActive()) {

            // Obtener el ángulo actual en radianes
            double heading = odo.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Leer joysticks (NOTA: El eje Y siempre se invierte poniéndole un signo menos al principio)
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x * 1.1; // Multiplicador para corregir la fricción lateral
            double rotation = gamepad1.right_stick_x;

            // Matemática de rotación (Field-Centric)
            double rotX = strafe * Math.cos(-heading) - forward * Math.sin(-heading);
            double rotY = strafe * Math.sin(-heading) + forward * Math.cos(-heading);

            // Denominador para normalizar potencias y no exceder 1.0
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rotation), 1.0);

            // Aplicar la fórmula Mecanum directamente a los motores
            FWDleft.setPower((rotY + rotX + rotation) / denominator);
            FWDright.setPower((rotY - rotX - rotation) / denominator);
            BCKleft.setPower((rotY - rotX + rotation) / denominator);
            BCKright.setPower((rotY + rotX - rotation) / denominator);
        }
    }
}