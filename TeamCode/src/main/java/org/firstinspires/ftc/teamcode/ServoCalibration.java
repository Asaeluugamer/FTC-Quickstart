package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Prueba final de la pieza que mueven servo1 y servo2 juntos (uno de cada lado).
 * Usa los mismos presets y la misma dirección que TurretTeleOp.
 *
 * Controles (gamepad1):
 *   A                      -> cambiar entre BASE y ABAJO (igual que en el TeleOp)
 *   X                      -> ir a BASE  (0.130)
 *   B                      -> ir a ABAJO (0.880)
 *   D-pad arriba / abajo   -> mover los dos juntos un poquito (+/- 0.005)
 *   Bumper derecho / izq.  -> mover los dos juntos más (+/- 0.05)
 *   D-pad izq. / der.      -> mover SOLO servo2 un poquito (offset), por si un lado queda chueco
 *
 * Si ajustas algo, pasa los números de la telemetría a TurretTeleOp.java
 * (SERVO_POS_A, SERVO_POS_B y, si no es 0, el offset de servo2).
 */
@TeleOp(name = "Calibrar servos (servo1 + servo2)", group = "Test")
public class ServoCalibration extends LinearOpMode {

    public static String SERVO_LEFT_NAME = "servo1";
    public static String SERVO_RIGHT_NAME = "servo2";
    public static boolean SERVO_RIGHT_REVERSED = true;

    // Mismos presets que TurretTeleOp
    public static double POS_BASE = 0.130;
    public static double POS_ABAJO = 0.880;

    @Override
    public void runOpMode() {
        Servo left = hardwareMap.get(Servo.class, SERVO_LEFT_NAME);
        Servo right = hardwareMap.get(Servo.class, SERVO_RIGHT_NAME);
        right.setDirection(SERVO_RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        double position = POS_BASE;
        double rightOffset = 0.0;
        boolean atAbajo = false;
        boolean lastA = false, lastUp = false, lastDown = false, lastLeft = false, lastRight = false,
                lastLB = false, lastRB = false;

        telemetry.addLine("Al presionar START la pieza va a BASE (" + POS_BASE + ").");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Presets
            if (gamepad1.a && !lastA) {
                atAbajo = !atAbajo;
                position = atAbajo ? POS_ABAJO : POS_BASE;
            }
            if (gamepad1.x) { position = POS_BASE; atAbajo = false; }
            if (gamepad1.b) { position = POS_ABAJO; atAbajo = true; }

            // Ajuste de los dos juntos
            if (gamepad1.dpad_up && !lastUp) position += 0.005;
            if (gamepad1.dpad_down && !lastDown) position -= 0.005;
            if (gamepad1.right_bumper && !lastRB) position += 0.05;
            if (gamepad1.left_bumper && !lastLB) position -= 0.05;

            // Ajuste solo de servo2
            if (gamepad1.dpad_right && !lastRight) rightOffset += 0.005;
            if (gamepad1.dpad_left && !lastLeft) rightOffset -= 0.005;

            lastA = gamepad1.a;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;
            lastLB = gamepad1.left_bumper;
            lastRB = gamepad1.right_bumper;

            position = Math.max(0, Math.min(1, position));
            left.setPosition(position);
            right.setPosition(Math.max(0, Math.min(1, position + rightOffset)));

            telemetry.addData("Preset", atAbajo ? "ABAJO" : "BASE");
            telemetry.addData("Posición (los dos)", "%.3f", position);
            telemetry.addData("Offset servo2", "%.3f", rightOffset);
            telemetry.addLine();
            telemetry.addData("BASE / ABAJO en el TeleOp", "%.3f / %.3f", POS_BASE, POS_ABAJO);
            telemetry.addLine("Si un servo zumba o se calienta, están peleando: ajusta el offset de servo2.");
            telemetry.update();
        }
    }
}