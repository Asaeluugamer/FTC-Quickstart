package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Prueba de la torreta con presets cada 45 grados (0 a 360).
 *
 * Controles (gamepad1):
 *   D-pad arriba / abajo   -> siguiente / anterior preset
 *   Y / A                  -> subir / bajar la potencia MÁXIMA (de 0.05 en 0.05)
 *   X / B                  -> subir / bajar la potencia MÍNIMA (de 0.01 en 0.01)
 *   Bumper der. / izq.     -> subir / bajar KP
 *   RT                     -> prender / apagar el shooter (motor "shooter")
 *   D-pad der. / izq.      -> subir / bajar la velocidad del shooter (de 0.05 en 0.05)
 *   LT (mantener)          -> intake mete piezas (motor "intake"; el mismo empuja al shooter)
 *   Stick derecho arriba/abajo -> intake al máximo en los dos sentidos (abajo = al revés, para desatorar)
 *
 * El shooter usa el subsistema Shooter (sin encoder, compensado con la batería).
 *
 * Cuando encuentres los valores que funcionan bien, cópialos a subsystems/Turret.java:
 *   MAX_POWER -> MAX_POWER
 *   MIN_POWER -> MIN_POWER
 *   KP        -> KP
 */
@TeleOp(name = "Torreta: Presets c/ Ciclo 360 a 0", group = "Robot")
public class AbsoluteEncoderTest extends LinearOpMode {

    private DcMotorEx turretMotor;
    private Shooter shooter;

    /** Velocidad del shooter de 0 a 1 (igual que Shooter.DEFAULT_SPEED). */
    private double shooterSpeed = 0.8;

    private DcMotor intake;
    /** Potencia del intake con LT. Cambia el signo si gira al revés (igual que Intake.INTAKE_POWER). */
    private static final double INTAKE_POWER = 1.0;

    // Constante calibrada por t
    private static final double TICKS_PER_DEGREE = 0.40;

    // ---- Potencia (antes: máx 0.35, mín 0.08, kP 0.05 -> muy poca fuerza) ----
    /** Potencia máxima. Antes era 0.35 y por eso le faltaba fuerza. */
    private double MAX_POWER = 0.8;
    /** Potencia mínima para vencer la fricción cuando está cerca del objetivo. */
    private double MIN_POWER = 0.15;
    /** Potencia por grado de error. */
    private double KP = 0.02;
    /** Frena al llegar para que no se pase (potencia por grado/segundo). */
    private double KD = 0.001;
    /** A menos de este error se considera que ya llegó. */
    private static final double TOLERANCE_DEG = 1.0;

    // Presets cada 45 grados hasta 360°
    private final double[] PRESETS = {0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0, 360.0};
    private int currentPresetIndex = 0; // Inicia en 0°

    @Override
    public void runOpMode() throws InterruptedException {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // Freno activo

        shooter = new Shooter(hardwareMap);
        shooter.stop();

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // potencia directa, sin límite de velocidad por encoder
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);

        telemetry.addData("Estado", "Listo. Presiona Play.");
        telemetry.update();

        waitForStart();

        boolean lastUp = false, lastDown = false;
        boolean lastY = false, lastA = false, lastX = false, lastB = false, lastRB = false, lastLB = false;
        boolean shooterOn = false, lastRT = false, lastDLeft = false, lastDRight = false;
        double lastDegrees = 0;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            // ---- Presets con ciclo envolvente ----
            if (gamepad1.dpad_up && !lastUp) {
                currentPresetIndex++;
                if (currentPresetIndex >= PRESETS.length) currentPresetIndex = 0;
            }
            if (gamepad1.dpad_down && !lastDown) {
                currentPresetIndex--;
                if (currentPresetIndex < 0) currentPresetIndex = PRESETS.length - 1;
            }

            // ---- Ajustes en vivo ----
            if (gamepad1.y && !lastY) MAX_POWER = Math.min(1.0, MAX_POWER + 0.05);
            if (gamepad1.a && !lastA) MAX_POWER = Math.max(0.1, MAX_POWER - 0.05);
            if (gamepad1.x && !lastX) MIN_POWER = Math.min(0.5, MIN_POWER + 0.01);
            if (gamepad1.b && !lastB) MIN_POWER = Math.max(0.0, MIN_POWER - 0.01);
            if (gamepad1.right_bumper && !lastRB) KP += 0.005;
            if (gamepad1.left_bumper && !lastLB) KP = Math.max(0.005, KP - 0.005);

            // ---- Shooter ----
            boolean rt = gamepad1.right_trigger > 0.5;
            if (rt && !lastRT) shooterOn = !shooterOn;
            if (gamepad1.dpad_right && !lastDRight) shooterSpeed = Math.min(1.0, shooterSpeed + 0.05);
            if (gamepad1.dpad_left && !lastDLeft) shooterSpeed = Math.max(0.0, shooterSpeed - 0.05);
            lastRT = rt;
            lastDRight = gamepad1.dpad_right;
            lastDLeft = gamepad1.dpad_left;

            // ---- Intake ----
            double intakePower;
            double stick = -gamepad1.right_stick_y; // arriba = positivo
            if (gamepad1.left_trigger > 0.5) {
                intakePower = INTAKE_POWER;
            } else if (Math.abs(stick) > 0.1) {
                intakePower = Math.signum(stick) * INTAKE_POWER; // siempre al máximo, solo cambia el sentido
            } else {
                intakePower = 0;
            }
            intake.setPower(intakePower);

            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastY = gamepad1.y;
            lastA = gamepad1.a;
            lastX = gamepad1.x;
            lastB = gamepad1.b;
            lastRB = gamepad1.right_bumper;
            lastLB = gamepad1.left_bumper;

            // ---- Control ----
            double targetDegrees = PRESETS[currentPresetIndex];
            int currentTicks = turretMotor.getCurrentPosition();
            double currentDegrees = currentTicks / TICKS_PER_DEGREE;

            double dt = Math.max(timer.seconds(), 1e-3);
            timer.reset();

            shooter.setTarget(shooterOn ? shooterSpeed : 0);
            shooter.update(dt);
            double velocity = (currentDegrees - lastDegrees) / dt; // grados/s
            lastDegrees = currentDegrees;

            double error = targetDegrees - currentDegrees;
            double power;

            if (Math.abs(error) > TOLERANCE_DEG) {
                power = KP * error - KD * velocity;
                // Siempre al menos MIN_POWER para que no se quede trabada antes de llegar
                if (Math.abs(power) < MIN_POWER) power = Math.signum(error) * MIN_POWER;
            } else {
                power = 0.0;
            }

            power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
            turretMotor.setPower(power);

            // ---- Telemetría ----
            telemetry.addData("--- TORRETA CICLO 360° ---", "");
            telemetry.addData("Preset Activo", (currentPresetIndex + 1) + " de " + PRESETS.length);
            telemetry.addData("Ángulo Objetivo", targetDegrees + " °");
            telemetry.addData("Ángulo Actual", String.format("%.2f °", currentDegrees));
            telemetry.addData("Error de Posición", String.format("%.2f °", error));
            telemetry.addData("Potencia enviada", String.format("%.2f", power));
            telemetry.addData("Ticks", currentTicks);
            telemetry.addLine();
            telemetry.addData("MAX_POWER (Y/A)", String.format("%.2f", MAX_POWER));
            telemetry.addData("MIN_POWER (X/B)", String.format("%.2f", MIN_POWER));
            telemetry.addData("KP (RB/LB)", String.format("%.3f", KP));
            telemetry.addLine();
            telemetry.addData("Shooter (RT)", !shooterOn ? "OFF" : (shooter.isReady() ? "LISTO" : "acelerando..."));
            telemetry.addData("Velocidad shooter (D-pad izq/der)", String.format("%.2f", shooterSpeed));
            telemetry.addData("Potencia shooter / batería", String.format("%.2f / %.1f V", shooter.getPower(), shooter.getVoltage()));
            telemetry.addData("Intake (LT / stick der.)", String.format("%.2f", intakePower));
            telemetry.update();
        }

        turretMotor.setPower(0);
        shooter.stop();
        intake.setPower(0);
    }
}
