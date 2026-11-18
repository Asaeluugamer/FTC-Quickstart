package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Torreta: Presets c/ Ciclo 360 a 0", group = "Robot")
public class AbsoluteEncoderTest extends LinearOpMode {

    private DcMotorEx turretMotor;

    // Constante calibrada por ti
    private static final double TICKS_PER_DEGREE = 0.40;

    // Presets cada 45 grados hasta 360°
    private final double[] PRESETS = {0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0, 360.0};
    private int currentPresetIndex = 0; // Inicia en 0°

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() throws InterruptedException {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // Freno activo

        telemetry.addData("Estado", "Listo. Presiona Play.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;

            // Navegación con ciclo envolvente (Loop)
            if (dpadUp && !lastDpadUp) {
                currentPresetIndex++;
                if (currentPresetIndex >= PRESETS.length) {
                    currentPresetIndex = 0; // Al pasar de 360°, regresa directamente a 0° (índice 0)
                }
            }
            if (dpadDown && !lastDpadDown) {
                currentPresetIndex--;
                if (currentPresetIndex < 0) {
                    currentPresetIndex = PRESETS.length - 1; // Si baja desde 0°, se va al último (360°)
                }
            }

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            // Ángulo objetivo actual
            double targetDegrees = PRESETS[currentPresetIndex];

            // Posición actual de la torreta por encoder
            int currentTicks = turretMotor.getCurrentPosition();
            double currentDegrees = currentTicks / TICKS_PER_DEGREE;

            // 1. Control Proporcional (P)
            double error = targetDegrees - currentDegrees;
            double power = error * 0.05;

            // 2. Sistema de Autocorrección Activa
            if (Math.abs(error) > 0.8) {
                if (power > 0 && power < 0.08) power = 0.08;
                if (power < 0 && power > -0.08) power = -0.08;
            } else {
                power = 0.0;
            }

            // Limitar la potencia máxima del motor
            power = Math.max(-0.35, Math.min(0.35, power));

            turretMotor.setPower(power);

            // Telemetría
            telemetry.addData("--- TORRETA CICLO 360° ---", "");
            telemetry.addData("Preset Activo", (currentPresetIndex + 1) + " de " + PRESETS.length);
            telemetry.addData("Ángulo Objetivo", targetDegrees + " °");
            telemetry.addData("Ángulo Actual", String.format("%.2f °", currentDegrees));
            telemetry.addData("Error de Posición", String.format("%.2f °", error));
            telemetry.update();
        }
    }
}