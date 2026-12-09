package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TeleOp field-centric + heading hold + torreta que siempre apunta a un punto de la cancha.
 *
 * El Pinpoint sabe dónde está el robot (x, y, ángulo). Con eso se calcula hacia dónde
 * queda el objetivo y se mueve la torreta para que lo apunte, aunque el robot se mueva o gire.
 *
 * Controles (gamepad1):
 *   Stick izquierdo   -> moverse (relativo a la cancha)
 *   Stick derecho X   -> girar el robot
 *   Gatillo derecho   -> modo lento
 *   D-pad             -> girar el robot a 0 / 90 / 180 / 270 grados (relativo al piloto)
 *   Options (o Back)  -> reiniciar el "adelante" (el robot debe mirar como en START_POSE)
 *   Y                 -> activar / desactivar el auto-apuntado de la torreta
 *   Bumpers L / R     -> ajuste fino de la puntería (corre el objetivo unos grados)
 *   Stick izq. X      -> (con auto-apuntado apagado y gatillo izq.) mover la torreta a mano
 *
 * IMPORTANTE: al presionar INIT la torreta debe estar mirando hacia el frente del robot
 * (ahí se pone su encoder en 0) y el robot debe estar en START_POSE.
 */
@TeleOp(name = "Field Centric + Torreta", group = "Drive")
public class TurretTeleOp extends LinearOpMode {

    // ================= POSICIONES EN LA CANCHA (pulgadas, coordenadas de Pedro 0-144) =================
    /** Dónde empieza el robot (la misma que en AutoPath). */
    public static double START_X = 56, START_Y = 8, START_HEADING_DEG = 90;
    /** Punto al que debe apuntar la torreta. CÁMBIALO al centro de tu objetivo. */
    public static double TARGET_X = 12, TARGET_Y = 136;

    // ================= TORRETA =================
    public static String TURRET_MOTOR_NAME = "turretMotor";
    /** Igual que en AbsoluteEncoderTest. */
    public static double TICKS_PER_DEGREE = 0.40;
    /** Ponlo en true si la torreta gira al revés (positivo debe ser giro antihorario visto desde arriba). */
    public static boolean TURRET_REVERSED = false;
    /** Ángulo (grados, relativo al frente del robot) en que queda la torreta con el encoder en 0. */
    public static double TURRET_ZERO_OFFSET_DEG = 0;
    /** Límites para no enredar cables. La torreta nunca sale de este rango. */
    public static double TURRET_MIN_DEG = -180, TURRET_MAX_DEG = 180;

    public static double TURRET_KP = 0.02;        // potencia por grado de error
    public static double TURRET_KD = 0.0015;      // potencia por grado/segundo
    /** Compensa que el robot gire: la torreta gira al revés al mismo tiempo. */
    public static double TURRET_KF_ROBOT_TURN = 0.0025; // potencia por grado/segundo del robot
    public static double TURRET_MIN_POWER = 0.06; // para vencer la fricción
    public static double TURRET_MAX_POWER = 0.7;
    public static double TURRET_TOLERANCE_DEG = 1.0;
    public static double TRIM_STEP_DEG = 1.0;

    // ================= DRIVE (igual que FieldCentricTeleOp) =================
    public static double HEADING_KP = 1.2;
    public static double HEADING_KD = 0.08;
    public static double MAX_CORRECTION = 0.6;
    public static double STICK_DEADBAND = 0.05;
    public static double SETTLE_OMEGA = Math.toRadians(30);
    public static double SLOW_MODE_SCALE = 0.35;

    private DcMotorEx turret;

    @Override
    public void runOpMode() {
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        turret = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        double startHeading = Math.toRadians(START_HEADING_DEG);
        Pose startPose = new Pose(START_X, START_Y, startHeading);
        localizer.setPose(startPose);
        localizer.update();

        telemetry.addLine("Torreta mirando al frente y robot en START_POSE. Presiona START.");
        telemetry.update();

        waitForStart();

        localizer.setPose(startPose);
        localizer.update();

        // "Adelante" del piloto = hacia donde mira el robot al empezar
        double driverForwardHeading = startHeading;
        double targetHeading = startHeading;
        boolean holding = true;
        boolean waitingToSettle = false;

        boolean autoAim = true;
        boolean lastY = false, lastLB = false, lastRB = false;
        double trimDeg = 0;

        double lastTurretDeg = turretDegrees();
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();

            localizer.update();
            Pose pose = localizer.pose();
            double heading = pose.heading();
            double omega = localizer.velocity().omega; // rad/s del robot

            // ---------- Botones ----------
            if (gamepad1.options || gamepad1.back) {
                localizer.setPose(new Pose(pose.x(), pose.y(), driverForwardHeading));
                localizer.update();
                pose = localizer.pose();
                heading = driverForwardHeading;
                targetHeading = heading;
                holding = true;
                waitingToSettle = false;
            }
            if (gamepad1.y && !lastY) autoAim = !autoAim;
            if (gamepad1.left_bumper && !lastLB) trimDeg += TRIM_STEP_DEG;
            if (gamepad1.right_bumper && !lastRB) trimDeg -= TRIM_STEP_DEG;
            lastY = gamepad1.y;
            lastLB = gamepad1.left_bumper;
            lastRB = gamepad1.right_bumper;

            // ================= DRIVE FIELD-CENTRIC + HEADING HOLD =================
            boolean manualTurret = !autoAim && gamepad1.left_trigger > 0.5;

            double driverForward = -gamepad1.left_stick_y;
            double driverLeft = manualTurret ? 0 : -gamepad1.left_stick_x;
            double turnInput = -gamepad1.right_stick_x;

            double scale = gamepad1.right_trigger > 0.5 ? SLOW_MODE_SCALE : 1.0;
            driverForward *= scale;
            driverLeft *= scale;
            turnInput *= scale;

            if (gamepad1.dpad_up)    { targetHeading = driverForwardHeading;               holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_left)  { targetHeading = driverForwardHeading + Math.PI / 2; holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_down)  { targetHeading = driverForwardHeading + Math.PI;     holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_right) { targetHeading = driverForwardHeading - Math.PI / 2; holding = true; waitingToSettle = false; }

            double turn;
            if (Math.abs(turnInput) > STICK_DEADBAND) {
                turn = turnInput;
                holding = false;
                waitingToSettle = true;
            } else if (waitingToSettle) {
                turn = 0;
                if (Math.abs(omega) < SETTLE_OMEGA) {
                    targetHeading = heading;
                    holding = true;
                    waitingToSettle = false;
                }
            } else if (holding) {
                double error = Angle.normalizeSigned(targetHeading - heading);
                turn = Range.clip(HEADING_KP * error - HEADING_KD * omega, -MAX_CORRECTION, MAX_CORRECTION);
                if (Math.abs(error) < Math.toRadians(0.5)) turn = 0;
            } else {
                turn = 0;
            }

            // Ángulo del robot relativo al "adelante" del piloto
            double relHeading = heading - driverForwardHeading;
            double cos = Math.cos(relHeading);
            double sin = Math.sin(relHeading);
            double robotForward = driverForward * cos + driverLeft * sin;
            double robotLeft = -driverForward * sin + driverLeft * cos;

            drivetrain.drive(new DrivePowers(robotForward, robotLeft, turn), true);

            // ================= TORRETA =================
            double turretDeg = turretDegrees();
            double turretVel = (turretDeg - lastTurretDeg) / dt; // grados/s
            lastTurretDeg = turretDeg;

            double dx = TARGET_X - pose.x();
            double dy = TARGET_Y - pose.y();
            double fieldAngleToTarget = Math.atan2(dy, dx);
            double distance = Math.hypot(dx, dy);

            // Ángulo que debe tener la torreta respecto al frente del robot
            double wantedRel = Math.toDegrees(Angle.normalizeSigned(fieldAngleToTarget - heading))
                    + trimDeg - TURRET_ZERO_OFFSET_DEG;
            double turretTarget = closestAllowed(wantedRel, turretDeg);

            double turretPower;
            double turretError = turretTarget - turretDeg;
            if (autoAim) {
                double omegaDeg = Math.toDegrees(omega);
                turretPower = TURRET_KP * turretError
                        - TURRET_KD * turretVel
                        - TURRET_KF_ROBOT_TURN * omegaDeg; // si el robot gira a la izquierda, la torreta gira a la derecha
                if (Math.abs(turretError) < TURRET_TOLERANCE_DEG && Math.abs(omegaDeg) < 5) {
                    turretPower = 0;
                } else if (Math.abs(turretPower) < TURRET_MIN_POWER) {
                    turretPower = Math.signum(turretPower) * TURRET_MIN_POWER;
                }
            } else if (manualTurret) {
                turretPower = -gamepad1.left_stick_x * 0.4;
            } else {
                turretPower = 0;
            }

            // Nunca pasar los límites
            if (turretDeg >= TURRET_MAX_DEG && turretPower > 0) turretPower = 0;
            if (turretDeg <= TURRET_MIN_DEG && turretPower < 0) turretPower = 0;

            turretPower = Range.clip(turretPower, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            turret.setPower(TURRET_REVERSED ? -turretPower : turretPower);

            // ================= TELEMETRÍA =================
            telemetry.addData("Robot X / Y (in)", "%.1f / %.1f", pose.x(), pose.y());
            telemetry.addData("Robot heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addData("Distancia al objetivo (in)", "%.1f", distance);
            telemetry.addData("Auto-apuntado", autoAim ? "ON" : "OFF");
            telemetry.addData("Torreta actual (deg)", "%.1f", turretDeg);
            telemetry.addData("Torreta objetivo (deg)", "%.1f", turretTarget);
            telemetry.addData("Error torreta (deg)", "%.1f", turretError);
            telemetry.addData("Ajuste fino (deg)", "%.1f", trimDeg);
            telemetry.update();
        }

        drivetrain.stop();
        turret.setPower(0);
    }

    /** Ángulo actual de la torreta en grados (positivo = antihorario visto desde arriba). */
    private double turretDegrees() {
        double deg = turret.getCurrentPosition() / TICKS_PER_DEGREE;
        return TURRET_REVERSED ? -deg : deg;
    }

    /**
     * De todas las formas de llegar al mismo ángulo (a, a+360, a-360...) escoge la que
     * queda dentro de los límites y más cerca de donde está la torreta ahora.
     */
    private static double closestAllowed(double angleDeg, double currentDeg) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double candidate = angleDeg + 360.0 * k;
            if (candidate < TURRET_MIN_DEG || candidate > TURRET_MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(candidate - currentDeg) < Math.abs(best - currentDeg)) {
                best = candidate;
            }
        }
        if (Double.isNaN(best)) {
            // El objetivo cae en la zona prohibida: se queda en el límite más cercano
            best = Range.clip(angleDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);
        }
        return best;
    }
}