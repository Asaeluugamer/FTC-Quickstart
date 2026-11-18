package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Control de Pepe y FL", group = "Mecanismos")
public class ControlPepe  extends LinearOpMode {

    private Servo pepe;
    private DcMotor fl;

    @Override
    public void runOpMode() {
        // Inicialización de hardware
        pepe = hardwareMap.get(Servo.class, "Pepe");
        fl = hardwareMap.get(DcMotor.class, "FL");

        // Configuración inicial del motor FL
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // Frena al soltar la palanca

        telemetry.addData("Estado", "Pepe y FL listos. Presiona START.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Control del motor FL con la palanca izquierda vertical (gamepad1.left_stick_y)
            // Se invierte el valor porque hacia arriba entrega valor negativo
            double potenciaFL = -gamepad1.left_stick_y;
            fl.setPower(potenciaFL);

            // Controles del servo Pepe:
            // Botón A -> 0.0
            // Botón X -> 0.5
            // Botón B -> 1.0
            if (gamepad1.a) {
                pepe.setPosition(0.0);
            } else if (gamepad1.x) {
                pepe.setPosition(0.5);
            } else if (gamepad1.b) {
                pepe.setPosition(1.0);
            }

            // Datos mostrados en el Driver Station
            telemetry.addData("Potencia FL", potenciaFL);
            telemetry.addData("Posición Pepe", pepe.getPosition());
            telemetry.update();
        }
    }
}