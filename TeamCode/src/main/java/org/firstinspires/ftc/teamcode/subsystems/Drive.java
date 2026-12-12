package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Chasis mecanum field-centric + "heading hold" (se alinea solo si se va chueco).
 * También es dueño del Pinpoint: los demás subsistemas le preguntan dónde está el robot.
 */
public class Drive {

    // ---------- Ajustes ----------
    public static boolean FIELD_CENTRIC = false;
    public static double HEADING_KP = 1.2;
    public static double HEADING_KD = 0.08;
    public static double MAX_CORRECTION = 0.6;
    public static double STICK_DEADBAND = 0.05;
    /** rad/s: espera a que el robot deje de girar antes de fijar el ángulo. */
    public static double SETTLE_OMEGA = Math.toRadians(30);
    public static double SLOW_MODE_SCALE = 0.35;

    private final PinpointLocalizer localizer;
    private final Mecanum drivetrain;

    private double driverForwardHeading = 0; // "adelante" del piloto
    private double targetHeading = 0;
    private boolean holding = true;
    private boolean waitingToSettle = false;
    private double lastTurn = 0;

    public Drive(HardwareMap hardwareMap) {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
    }

    /** Pone la posición inicial. El "adelante" del piloto queda hacia donde mira el robot. */
    public void setStartPose(Pose start) {
        localizer.setPose(start);
        localizer.update();
        driverForwardHeading = start.heading();
        targetHeading = start.heading();
        holding = true;
        waitingToSettle = false;
    }

    /** Lee el Pinpoint. Llámalo al inicio de cada loop. */
    public void updateLocalizer() {
        localizer.update();
    }

    public Pose pose() { return localizer.pose(); }
    public double heading() { return localizer.pose().heading(); }
    /** Velocidad de giro del robot (rad/s, positivo = antihorario). */
    public double omega() { return localizer.velocity().omega; }
    public double getTargetHeading() { return targetHeading; }
    public boolean isHolding() { return holding; }
    public double getTurn() { return lastTurn; }

    /** Reinicia el "adelante": el robot debe estar mirando como al inicio. */
    public void resetHeading() {
        Pose p = localizer.pose();
        localizer.setPose(new Pose(p.x(), p.y(), driverForwardHeading));
        localizer.update();
        targetHeading = driverForwardHeading;
        holding = true;
        waitingToSettle = false;
    }

    /** Girar el robot a un ángulo relativo al "adelante" del piloto (0, 90, 180, -90 grados). */
    public void snapTo(double degreesFromForward) {
        targetHeading = driverForwardHeading + Math.toRadians(degreesFromForward);
        holding = true;
        waitingToSettle = false;
    }

    /**
     * Maneja el robot. Llámalo una vez por loop.
     * @param forward  adelante del piloto (-1 a 1)
     * @param left     izquierda del piloto (-1 a 1)
     * @param turn     giro, positivo = antihorario (-1 a 1)
     * @param slow     modo lento
     */
    public void drive(double forward, double left, double turn, boolean slow) {
        double scale = slow ? SLOW_MODE_SCALE : 1.0;
        forward *= scale;
        left *= scale;
        turn *= scale;

        double heading = heading();
        double omega = omega();

        double turnPower;
        if (Math.abs(turn) > STICK_DEADBAND) {
            turnPower = turn;              // el piloto está girando
            holding = false;
            waitingToSettle = true;
        } else if (waitingToSettle) {
            turnPower = 0;                 // soltó el stick: espera a que termine de girar
            if (Math.abs(omega) < SETTLE_OMEGA) {
                targetHeading = heading;
                holding = true;
                waitingToSettle = false;
            }
        } else if (holding) {
            double error = Angle.normalizeSigned(targetHeading - heading);
            turnPower = Range.clip(HEADING_KP * error - HEADING_KD * omega, -MAX_CORRECTION, MAX_CORRECTION);
            if (Math.abs(error) < Math.toRadians(0.5)) turnPower = 0;
        } else {
            turnPower = 0;
        }

        double robotForward = forward, robotLeft = left;
        if (FIELD_CENTRIC) {
            // Field-centric: rotar el joystick al marco del robot
            double rel = heading - driverForwardHeading;
            double cos = Math.cos(rel), sin = Math.sin(rel);
            robotForward = forward * cos + left * sin;
            robotLeft = -forward * sin + left * cos;
        }

        drivetrain.drive(new DrivePowers(robotForward, robotLeft, turnPower), true);
        lastTurn = turnPower;
    }

    public void stop() {
        drivetrain.stop();
    }
}