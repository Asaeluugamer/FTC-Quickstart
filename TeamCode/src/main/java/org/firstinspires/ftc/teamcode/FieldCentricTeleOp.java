package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TeleOp field-centric con "heading hold" (se alinea solo si se va chueco).
 *
 * Controles (gamepad1):
 *   Stick izquierdo  -> moverse (relativo a la cancha, no al robot)
 *   Stick derecho X  -> girar
 *   Gatillo derecho  -> modo lento
 *   D-pad            -> girar a 0 / 90 / 180 / 270 grados
 *   Options (o Back) -> reiniciar "hacia adelante" a donde mira el robot ahora
 *
 * Cuando sueltas el stick de giro, el robot guarda el ángulo en el que quedó y lo
 * mantiene con un controlador PD usando el Pinpoint. Si lo empujan o se desvía
 * al avanzar, se corrige solo.
 */
@TeleOp(name = "Field Centric + Heading Hold", group = "Drive")
public class FieldCentricTeleOp extends LinearOpMode {

    // ---- Ajustes (modifícalos si el robot oscila o corrige muy lento) ----
    public static double HEADING_KP = 1.2;     // fuerza de corrección por radián de error
    public static double HEADING_KD = 0.08;    // amortiguación (frena oscilaciones)
    public static double MAX_CORRECTION = 0.6; // potencia máxima de giro al corregir
    public static double STICK_DEADBAND = 0.05;
    public static double SETTLE_OMEGA = Math.toRadians(30); // rad/s: espera a que deje de girar antes de fijar el ángulo
    public static double SLOW_MODE_SCALE = 0.35;

    @Override
    public void runOpMode() {
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        localizer.setPose(Pose.zero());
        localizer.update();

        double targetHeading = 0;
        boolean holding = true;        // true = el robot mantiene targetHeading
        boolean waitingToSettle = false;

        telemetry.addLine("Listo. Coloca el robot mirando hacia adelante y presiona START.");
        telemetry.update();

        waitForStart();

        localizer.setPose(Pose.zero());
        localizer.update();
        targetHeading = 0;

        while (opModeIsActive()) {
            localizer.update();
            double heading = localizer.pose().heading();
            double omega = localizer.velocity().omega;

            // ---- Reiniciar el "adelante" del field-centric ----
            if (gamepad1.options || gamepad1.back) {
                Pose p = localizer.pose();
                localizer.setPose(new Pose(p.x(), p.y(), 0));
                localizer.update();
                heading = 0;
                targetHeading = 0;
                holding = true;
                waitingToSettle = false;
            }

            // ---- Entradas (adelante = +x, izquierda = +y, giro antihorario = +) ----
            double fieldForward = -gamepad1.left_stick_y;
            double fieldLeft = -gamepad1.left_stick_x;
            double turnInput = -gamepad1.right_stick_x;

            double scale = gamepad1.right_trigger > 0.5 ? SLOW_MODE_SCALE : 1.0;
            fieldForward *= scale;
            fieldLeft *= scale;
            turnInput *= scale;

            // ---- D-pad: girar a un ángulo fijo ----
            if (gamepad1.dpad_up)    { targetHeading = 0;                holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_left)  { targetHeading = Math.PI / 2;      holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_down)  { targetHeading = Math.PI;          holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_right) { targetHeading = -Math.PI / 2;     holding = true; waitingToSettle = false; }

            // ---- Giro: manual o heading hold ----
            double turn;
            if (Math.abs(turnInput) > STICK_DEADBAND) {
                // El piloto está girando: no corregimos
                turn = turnInput;
                holding = false;
                waitingToSettle = true;
            } else if (waitingToSettle) {
                // Soltó el stick: dejamos que termine de girar y luego fijamos el ángulo
                turn = 0;
                if (Math.abs(omega) < SETTLE_OMEGA) {
                    targetHeading = heading;
                    holding = true;
                    waitingToSettle = false;
                }
            } else if (holding) {
                double error = Angle.normalizeSigned(targetHeading - heading);
                turn = HEADING_KP * error - HEADING_KD * omega;
                turn = Range.clip(turn, -MAX_CORRECTION, MAX_CORRECTION);
                if (Math.abs(error) < Math.toRadians(0.5)) turn = 0; // evita temblar
            } else {
                turn = 0;
            }

            // ---- Field-centric: rotar el joystick al marco del robot ----
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            double robotForward = fieldForward * cos + fieldLeft * sin;
            double robotLeft = -fieldForward * sin + fieldLeft * cos;

            drivetrain.drive(new DrivePowers(robotForward, robotLeft, turn), true);

            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addData("Objetivo (deg)", holding ? String.format("%.1f", Math.toDegrees(targetHeading)) : "manual");
            telemetry.addData("Corrección giro", "%.2f", turn);
            telemetry.addData("X / Y (in)", "%.1f / %.1f", localizer.pose().x(), localizer.pose().y());
            telemetry.update();
        }

        drivetrain.stop();
    }
}

