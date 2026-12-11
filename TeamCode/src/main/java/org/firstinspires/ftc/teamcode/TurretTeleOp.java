package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.FieldMap;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ServoPair;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * TeleOp principal. Toda la lógica está en los subsistemas (carpeta subsystems):
 *   Drive     -> chasis field-centric + heading hold + Pinpoint
 *   Turret    -> torreta con auto-apuntado y límite de cable
 *   Shooter   -> shooter sin encoder, compensado con la batería
 *   Intake    -> intake + index (un solo motor)
 *   ServoPair -> pieza de servo1 + servo2
 *   FieldMap  -> alianza, canastas del hive, cuadrantes, zonas de tiro y valores por esquina
 *
 * ANTES DE START (durante INIT) elige la alianza con gamepad1:  X = AZUL   B = ROJA
 * Al darle INIT: torreta mirando al frente del robot y robot en la posición de inicio de su alianza.
 *
 * Controles (gamepad1):
 *   Stick izquierdo   -> moverse (relativo a la cancha)
 *   Stick derecho X   -> girar el robot
 *   LB (mantener)     -> modo lento
 *   D-pad             -> girar el robot a 0 / 90 / 180 / 270 grados
 *   Options (o Back)  -> reiniciar el "adelante"
 *   Y                 -> prender / apagar el auto-apuntado
 *   LT (mantener)     -> intake mete piezas
 *   B o X (mantener)  -> intake al revés
 *   RB                -> prender / apagar el shooter
 *   RT (mantener)     -> lanzar (solo en zona de tiro, shooter LISTO y torreta apuntando)
 *   A                 -> pieza de servos entre BASE y ABAJO
 *
 * Controles (gamepad2):
 *   Bumpers L / R     -> ajuste fino de la puntería
 *   Stick izq. X      -> torreta a mano (con el auto-apuntado apagado)
 */
@TeleOp(name = "Field Centric + Torreta", group = "Drive")
public class TurretTeleOp extends LinearOpMode {

    public static double TRIM_STEP_DEG = 1.0;

    @Override
    public void runOpMode() {
        Drive drive = new Drive(hardwareMap);
        Turret turret = new Turret(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        ServoPair servos = new ServoPair(hardwareMap);
        shooter.stop();

        // ---------- Elegir alianza durante INIT ----------
        FieldMap.Alliance alliance = FieldMap.Alliance.AZUL;
        while (opModeInInit()) {
            if (gamepad1.x) alliance = FieldMap.Alliance.AZUL;
            if (gamepad1.b) alliance = FieldMap.Alliance.ROJA;
            telemetry.addLine("ELIGE ALIANZA:  X = AZUL   |   B = ROJA");
            telemetry.addData("Alianza", alliance == FieldMap.Alliance.AZUL ? ">>> AZUL <<<" : ">>> ROJA <<<");
            telemetry.addLine("Torreta mirando al frente y robot en su posición de inicio. Luego START.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        FieldMap field = new FieldMap(alliance);
        drive.setStartPose(field.startPose());
        servos.base();

        boolean autoAim = true, shooterOn = false, wasLaunching = false;
        double manualTrim = 0;
        boolean lastY = false, lastRB = false, lastA = false, lastLB2 = false, lastRB2 = false;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();

            drive.updateLocalizer();
            Pose pose = drive.pose();
            field.update(pose);

            // ---------- Botones de un toque ----------
            if (gamepad1.options || gamepad1.back) drive.resetHeading();
            if (gamepad1.y && !lastY) autoAim = !autoAim;
            if (gamepad1.right_bumper && !lastRB) shooterOn = !shooterOn;
            if (gamepad1.a && !lastA) servos.toggle();
            if (gamepad2.left_bumper && !lastLB2) manualTrim += TRIM_STEP_DEG;
            if (gamepad2.right_bumper && !lastRB2) manualTrim -= TRIM_STEP_DEG;
            lastY = gamepad1.y;
            lastRB = gamepad1.right_bumper;
            lastA = gamepad1.a;
            lastLB2 = gamepad2.left_bumper;
            lastRB2 = gamepad2.right_bumper;

            // ---------- Manejo ----------
            if (gamepad1.dpad_up) drive.snapTo(0);
            if (gamepad1.dpad_left) drive.snapTo(90);
            if (gamepad1.dpad_down) drive.snapTo(180);
            if (gamepad1.dpad_right) drive.snapTo(-90);
            drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, gamepad1.left_bumper);

            // ---------- Torreta ----------
            double trim = manualTrim + field.trimAt(pose);
            if (autoAim) {
                turret.aim(field.angleToTarget(pose), drive.heading(), drive.omega(), trim, dt);
            } else {
                turret.manual(-gamepad2.left_stick_x);
            }
            boolean aimed = !autoAim || turret.isAimed();

            // ---------- Shooter ----------
            double mapSpeed = field.speedAt(pose);
            double speed = mapSpeed > 0 ? mapSpeed : Shooter.DEFAULT_SPEED;
            shooter.setTarget(shooterOn ? speed : 0);
            shooter.update(dt);

            // ---------- Intake / lanzar (prioridad: al revés > lanzar > meter) ----------
            boolean launching = gamepad1.right_trigger > 0.5 && field.inShootZone() && shooter.isReady() && aimed;
            if (launching && !wasLaunching) shooter.onShot();
            wasLaunching = launching;

            if (gamepad1.b || gamepad1.x) intake.reverse();
            else if (launching) intake.launch();
            else if (gamepad1.left_trigger > 0.5) intake.collect();
            else intake.stop();

            // ---------- Telemetría ----------
            telemetry.addData("Alianza", field.isBlue() ? "AZUL" : "ROJA");
            telemetry.addData("Cuadrante", "%s  (vel %.2f, trim %.1f°)", field.quadrant(), speed, trim);
            telemetry.addData("Apuntando a", "canasta %s (%.0f, %.0f)",
                    field.isAimingLeft() ? "IZQUIERDA" : "DERECHA", field.getTargetX(), field.getTargetY());
            telemetry.addData("Zona de tiro", field.inShootZone() ? "SÍ - puedes lanzar" : "NO - muévete a A-B o E-F");
            telemetry.addData("Robot X / Y / heading", "%.1f / %.1f / %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Distancia al objetivo (in)", "%.1f", field.distanceToTarget(pose));
            telemetry.addData("Auto-apuntado", autoAim ? "ON" : "OFF");
            telemetry.addData("Torreta actual / objetivo", "%.1f° / %.1f°", turret.getDegrees(), turret.getTargetDegrees());
            telemetry.addData("Torreta", turret.isUnwinding() ? "REGRESANDO (dando la vuelta)" : (aimed ? "APUNTANDO" : "moviéndose"));
            telemetry.addData("Shooter", !shooterOn ? "OFF" : (shooter.isReady() ? "LISTO" : "acelerando..."));
            telemetry.addData("Shooter potencia / batería", "%.2f / %.1f V", shooter.getPower(), shooter.getVoltage());
            telemetry.addData("Intake", intake.getState());
            telemetry.addData("Pieza servos", servos.isDown() ? "ABAJO" : "BASE");
            telemetry.update();
        }

        drive.stop();
        turret.stop();
        shooter.stop();
        intake.stop();
    }
}
