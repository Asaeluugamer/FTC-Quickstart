package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.follower.Follower;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

// Procedimientos
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {

    public static Follower createFollower(HardwareMap hardwareMap) {
        return Constants.createFollower(hardwareMap);
    }

    // 1. Motores Mecanum (direcciones)
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    // 2. Sensor Pinpoint (offsets y escalares)
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    // 3. Foresight (velocidades, desaceleraciones y frenado)
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }
    @Tuner
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig), null, null);
    }

    // 4. Pruebas de verificación (Hold, Línea, Curvas)


} 