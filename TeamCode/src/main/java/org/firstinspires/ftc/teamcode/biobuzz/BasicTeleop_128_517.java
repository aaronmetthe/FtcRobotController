package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;               // PINPOINT
import com.qualcomm.hardware.limelightvision.LLResult;                    // LIMELIGHT
import com.qualcomm.hardware.limelightvision.LLResultTypes;               // LIMELIGHT
import com.qualcomm.hardware.limelightvision.Limelight3A;                 // LIMELIGHT
import com.qualcomm.hardware.lynx.LynxModule;                             // faster loop
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;                       // AXON ENCODERS
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;                            // LAUNCH GATE
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;    // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit; // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;       // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;       // LIMELIGHT

import java.util.List;

/*
 * BasicTeleop 12-3-500: BasicTeleop 11-25-3-02 + Limelight + TWO Axon turrets (pollen + nectar)
 * ONE Limelight pipeline, all 16 tags.
 *
 * GAMEPAD 1 (driver)
 *   Left stick ........ drive / strafe
 *   Right stick X ..... turn
 *   Left bumper ....... slow (1/3)
 *   Right bumper ...... extra slow (1/6)
 *   Back .............. reset Pinpoint (robot must be still)
 *   Dpad down ......... flower arms swing DOWN 90 degrees
 *   Dpad up ........... flower arms go back UP
 *
 * GAMEPAD 2 (operator)
 *   Left bumper ....... SHOOT. TAP once = one shot. The gate opens as soon as the robot
 *                       is READY (turret on target + flywheel at the right speed).
 *   Right bumper ...... TEST SHOT. TAP once = gate opens right away, NO READY checks.
 *   Dpad up ........... intake + indexer FORWARD (indexer copies intake)
 *   Dpad down ......... intake + indexer REVERSE
 *   Dpad left ......... intake + indexer OFF (0 power). They also start OFF.
 *
 * The code does ALL the aiming: it picks the hive side it can see best, turns the
 * turrets, and sets the flywheel speed from the distance. Drivers can't change the speed.
 * (Programmers: set TUNING_MODE = true to fill in the speed table, then set it back to false.)
 *
 * TURRETS: Axon servos in SERVO (position) mode. 0 degrees = facing forward
 * (servo position POLLEN_CENTER_POS / NECTAR_CENTER_POS). They don't move during Init;
 * at Play they go to forward. Each can turn TURRET_LIMIT_DEG either way from forward.
 */
@TeleOp(name = "BasicTeleop 12-8-5-17", group = "BioBuzz")
public class BasicTeleop_128_517 extends LinearOpMode {   // must match the file name exactly

    // ======================= HARDWARE NAMES (must match robot config) =======================
    // Flywheel MOTORS (shoot the game pieces)
    static final String POLLEN_FLYWHEEL   = "pollen_flywheel";       // Expansion motor 2 ("turret pollen")
    static final String NECTAR_FLYWHEEL   = "nectar_flywheel";       // Expansion motor 3 ("turret nectar")
    static final String INDEXER           = "indexer";               // Expansion motor 1
    // Turret SERVOS (spin the turrets) - the power wire of each Axon
    static final String POLLEN_TURRET     = "pollen_turret_servo";   // Control servo 3 (Axon, SERVO/position mode)
    static final String NECTAR_TURRET     = "nectar_turret_servo";   // Control servo 4 (Axon, SERVO/position mode)
    // Turret ENCODERS - the feedback (4th) wire of the SAME Axons, read on analog ports
    static final String POLLEN_TURRET_ENC = "pollen_turret_encoder"; // Control Hub analog port 1
    static final String NECTAR_TURRET_ENC = "nectar_turret_encoder"; // Control Hub analog port 2
    // Launch gate - goBILDA dual mode servo in SERVO (position) mode
    static final String LAUNCH_GATE       = "launch_gate";           // Control servo 2
    // Flower arms - goBILDA dual mode servos in SERVO (position) mode
    static final String FLOWER_ARM_0      = "flower_arm_0";          // Control servo 0
    static final String FLOWER_ARM_1      = "flower_arm_1";          // Control servo 1

    // ======================= TUNE THESE =======================
    // Turrets
    static final double TURRET_LIMIT_DEG     = 85;    // max turn EACH way from the START position.
    // Past this, the turret swings around the other way.
    //todo play with 1.0 under this
    static final double SERVO_TO_TURRET      = 1.0;    // servo turns per 1 turret turn (gear ratio)
    // Axon in SERVO (position) mode: servo position 0.0 - 1.0 covers SERVO_RANGE_DEG degrees.
    // TUNE: set the servo to 0.0 and then 1.0 and measure how many degrees it turned.
    static final double SERVO_RANGE_DEG      = 320;
    static final double POLLEN_CENTER_POS    = 0.5;    // servo position where the pollen turret faces FORWARD
    static final double NECTAR_CENTER_POS    = 0.5;    // servo position where the nectar turret faces FORWARD
    static final int    POLLEN_SERVO_DIR     = 1;      // flip to -1 if the pollen turret turns AWAY from the tag
    static final int    NECTAR_SERVO_DIR     = 1;
    static final double TURRET_SETTLE_MS     = 300;    // wait after a big turret move before saying "on target"
    static final double TURRET_KP            = 0.02;   // servo power per degree of error
    static final double TURRET_MAX_POWER     = 0.8;
    static final double TURRET_MIN_POWER     = 0.05;   // overcomes friction near target
    static final double AIM_TOLERANCE_DEG    = 1.5;    // "on target" window
    static final double POINTING_TOLERANCE_DEG = 3.0;  // "pointing at tag X" window (telemetry)
    static final int    POLLEN_ENC_DIRECTION = 1;      // flip to -1 if angle goes DOWN when servo power is +
    static final int    NECTAR_ENC_DIRECTION = 1;
    static final int    AIM_SIGN             = 1;      // flip to -1 if turrets turn AWAY from tags

    // Where the Limelight is mounted
    static final int CAM_ON_CHASSIS = 0, CAM_ON_POLLEN = 1, CAM_ON_NECTAR = 2;
    static final int CAMERA_MOUNT = CAM_ON_CHASSIS;

    // Launch gate (servo position 0.0 - 1.0). goBILDA dual mode servo ~300 deg range,
    // so every 0.1 is about 30 degrees. TUNE on the robot.
    //   GATE_CLOSED = where the gate sits when it's blocking (gate "up")
    //   GATE_OPEN   = where it moves to let a ball through (gate "down")
    //   EXAMPLE ONLY - DO NOT USE THESE NUMBERS:  closed (up) = 0.34,  open (down) = 0.64
    //   Keep both between 0.0 and 1.0, and not right at 0.0 or 1.0 (the servo can jam there).
    static final double GATE_CLOSED          = 0.00;   // gate UP   (blocking)
    static final double GATE_OPEN            = 0.2;  // gate DOWN (lets a ball through) - tested on robot
    static final double GATE_OPEN_MS         = 30000;    // how long the gate stays open per shot

    // Flower arms (servo position 0.0 - 1.0). goBILDA dual mode servo ~300 deg range,
    // so 90 degrees is about 0.30. TUNE on the robot.
    static final double ARM_UP               = 0.0;
    static final double ARM_DOWN             = 0.44;
    static final boolean ARM_1_MIRRORED      = true;   // true if the two arms face each other
    // (one has to turn the opposite way)

    // Flywheels (ticks/sec)
    static final double FLYWHEEL_MAX_TPS     = 2400;   // measure: full power, read getVelocity()
    static final double IDLE_PERCENT         = 0.50;   // speed when no target
    static final double SPEED_TOLERANCE_TPS  = 60;
    static final double POLLEN_MANUAL_LOW    = 1600, POLLEN_MANUAL_HIGH = 1880;   // your current speeds
    static final double NECTAR_MANUAL_LOW    = 1600, NECTAR_MANUAL_HIGH = 1880;   // TUNE for nectar

    // Distance (inches) -> flywheel speed. SEPARATE tables - pollen and nectar fly differently.

    //todo chage powers based on testing
    static final double[] DIST_IN      = {  24,   36,   48,   56,   60,   72,   96 };
    static final double[] POLLEN_SPEED = { .4, .5, .6, .7, .8, .9, 1 };   // TUNE ON FIELD
    static final double[] NECTAR_SPEED = { 1500, 1600, 1700, 1767, 1800, 1880, 2050 };   // TUNE ON FIELD

    // Intake + indexer "forward" power (the direction that was -1 when your old code
    // started the intake). If dpad up runs it the WRONG way, change this to 1.0.
    static final double INTAKE_FORWARD       = -1.0;

    // PROGRAMMERS ONLY. true = gamepad 2 triggers change flywheel speed by 25 (to fill in the
    // speed table). MUST be false for matches.
    static final boolean TUNING_MODE         = false;

    // Which hive sides the code is allowed to aim at (set to your alliance's cells once the
    // real tag IDs are in SIDE_IDS). The code picks the allowed side it sees best.
    static final boolean[] SIDE_ALLOWED      = {true, true, true, true};

    // Behaviour
    static final double LOST_TIMEOUT_SEC     = 0.4;
    static final int    MIN_TAGS_FOR_CENTER  = 4;
    static final double ODO_MAX_SPEED_IN_S   = 10;
    static final double ODO_MAX_TAG_DIST_IN  = 100;
    static final int    PIPELINE             = 0;

    // Real BIOBUZZ tag IDs (game manual Figure 9-17)
    static final int[][] SIDE_IDS = {
            {30, 31, 32, 33},   // Red far (scoring)
            {34, 35, 36, 37},   // Red audience
            {38, 39, 40, 41},   // Blue audience
            {42, 43, 44, 45}    // Blue far (scoring)
    };
    static final String[] SIDE_NAMES = {"Red far", "Red audience", "Blue audience", "Blue far"};
    // ==========================================================

    static final double M_TO_IN = 39.3701;

    // ----- your existing hardware -----
    private DcMotor back_left_motor;
    private DcMotor back_right_motor;
    private DcMotor front_left_motor;
    private DcMotor front_right_motor;
    private DcMotorEx pollenFlywheel;           // was top_fly_wheelleft

    private Servo launchGate;                   // was launch_servo_0 / launch_servo_1
    private Servo flowerArm0, flowerArm1;       // flower arms
    private GoBildaPinpointDriver pinpoint;
    private DcMotor intake_motor;

    // ----- new hardware -----
    private DcMotorEx nectarFlywheel;
    private DcMotor indexer_motor;
    private AxonTurret pollenTurret, nectarTurret;
    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        ElapsedTime launchTimer = new ElapsedTime();
        ElapsedTime sinceLastSeen = new ElapsedTime();
        boolean isLaunching = false;
        boolean manualFlywheel = false;
        double pollenManual = POLLEN_MANUAL_LOW;   // adjustable with the triggers
        double nectarManual = NECTAR_MANUAL_LOW;
        boolean lastLT = false, lastRT = false;
        double lastDistIn = 0;                     // last distance to the target (for tuning)
        int targetSide = 0;                        // start on the first side we're allowed to aim at
        while (!SIDE_ALLOWED[targetSide]) targetSide++;
        boolean wasReady = false;
        boolean lastLB = false, lastRB = false;    // for detecting a TAP (press, not hold)
        boolean shotQueued = false;                // a tapped shot waiting for READY
        // last auto speeds we asked for - used to HOLD speed when a tag blinks out
        double lastPollenAuto = FLYWHEEL_MAX_TPS * IDLE_PERCENT;
        double lastNectarAuto = FLYWHEEL_MAX_TPS * IDLE_PERCENT;

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        back_left_motor = hardwareMap.get(DcMotor.class, "back_left_motor");
        back_right_motor = hardwareMap.get(DcMotor.class, "back_right_motor");
        front_left_motor = hardwareMap.get(DcMotor.class, "front_left_motor");
        front_right_motor = hardwareMap.get(DcMotor.class, "front_right_motor");
        pollenFlywheel = hardwareMap.get(DcMotorEx.class, POLLEN_FLYWHEEL);

        launchGate = hardwareMap.get(Servo.class, LAUNCH_GATE);
        flowerArm0 = hardwareMap.get(Servo.class, FLOWER_ARM_0);
        flowerArm1 = hardwareMap.get(Servo.class, FLOWER_ARM_1);
        intake_motor = hardwareMap.get(DcMotor.class, "intake_motor");

        // ---------- NEW HARDWARE ----------
        nectarFlywheel = hardwareMap.get(DcMotorEx.class, NECTAR_FLYWHEEL);
        indexer_motor  = hardwareMap.get(DcMotor.class, INDEXER);
        pollenTurret = new AxonTurret(
                hardwareMap.get(Servo.class, POLLEN_TURRET),
                hardwareMap.get(AnalogInput.class, POLLEN_TURRET_ENC), POLLEN_ENC_DIRECTION,
                POLLEN_CENTER_POS, POLLEN_SERVO_DIR);
        nectarTurret = new AxonTurret(
                hardwareMap.get(Servo.class, NECTAR_TURRET),
                hardwareMap.get(AnalogInput.class, NECTAR_TURRET_ENC), NECTAR_ENC_DIRECTION,
                NECTAR_CENTER_POS, NECTAR_SERVO_DIR);

        // ---------- PINPOINT SETUP ----------
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);   // update after measuring pods on the robot
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        // ---------- LIMELIGHT SETUP ----------
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        back_left_motor.setDirection(DcMotor.Direction.REVERSE);
        back_right_motor.setDirection(DcMotor.Direction.FORWARD);
        front_left_motor.setDirection(DcMotor.Direction.REVERSE);
        front_right_motor.setDirection(DcMotor.Direction.FORWARD);
        pollenFlywheel.setDirection(DcMotor.Direction.FORWARD);
        nectarFlywheel.setDirection(DcMotor.Direction.FORWARD);
        intake_motor.setDirection(DcMotor.Direction.FORWARD);
        indexer_motor.setDirection(DcMotor.Direction.REVERSE);   // flip if indexer runs backwards

        launchGate.setPosition(GATE_CLOSED);    // gate closed at Init

        flowerArm0.setDirection(Servo.Direction.FORWARD);
        flowerArm1.setDirection(ARM_1_MIRRORED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);


        back_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        indexer_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenFlywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //pollenFlywheel.setVelocityPIDFCoefficients(30, 0, 0, 12);
        nectarFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarFlywheel.setVelocityPIDFCoefficients(300, 0, 0, 50);   // tune separately if needed

        // Zero both turrets where they sit right now
        pollenTurret.zeroHere();
        nectarTurret.zeroHere();
        setFlowerArms(ARM_UP);                  // arms start UP (inside the 18 in starting size)


        while (!isStarted() && !isStopRequested()) {
            pollenTurret.update();
            nectarTurret.update();
            telemetry.addLine("Turrets will move to FORWARD (center position) when you press Play.");
            telemetry.addData("Pollen encoder deg (info)", "%.1f", pollenTurret.getEncoderDeg());
            telemetry.addData("Nectar encoder deg (info)", "%.1f", nectarTurret.getEncoderDeg());
            telemetry.update();
        }
        sinceLastSeen.reset();

        // The STARTING position is the new 0 (in case a turret got bumped during Init)
        pollenTurret.zeroHere();
        nectarTurret.zeroHere();

        setIntake(0);    // INTAKE + INDEXER start OFF (0 power)

        while (opModeIsActive()) {
            pinpoint.update();
            pollenTurret.update();     // must run every loop to track the encoder
            nectarTurret.update();

            // ---------- DRIVE (mecanum) - unchanged ----------
            double y  = -gamepad1.left_stick_y;
            double x  =  gamepad1.left_stick_x * 1.1;
            double rx =  gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double front_left  = (y + x + rx) / denominator;
            double back_left   = (y - x + rx) / denominator;
            double front_right = (y - x - rx) / denominator;
            double back_right  = (y + x - rx) / denominator;

            double speed = 1.0;
            if (gamepad1.left_bumper)  speed = 1.0 / 3;
            if (gamepad1.right_bumper) speed = 1.0 / 6;

            front_left_motor.setPower(front_left * speed);
            front_right_motor.setPower(front_right * speed);
            back_left_motor.setPower(back_left * speed);
            back_right_motor.setPower(back_right * speed);

            // ---------- LIMELIGHT ----------
            double headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);
            double camTurretDeg = cameraTurretDeg();            // 0 if camera is on the chassis
            limelight.updateRobotOrientation(headingDeg + camTurretDeg);

            LLResult result = limelight.getLatestResult();
            List<LLResultTypes.FiducialResult> tags =
                    (result != null && result.isValid()) ? result.getFiducialResults() : null;

            // ---------- CHOOSE HIVE SIDE AUTOMATICALLY ----------
            // The side with the most visible tags wins; if tied, the closest one.
            // If no tags are seen, keep the last side.
            if (tags != null && !tags.isEmpty()) {
                int bestSide = -1, bestCount = 0;
                double bestSideDist = Double.MAX_VALUE;
                for (int side = 0; side < SIDE_IDS.length; side++) {
                    if (!SIDE_ALLOWED[side]) continue;
                    int count = 0;
                    double closest = Double.MAX_VALUE;
                    for (LLResultTypes.FiducialResult tag : tags) {
                        if (!isOnSide(tag.getFiducialId(), side)) continue;
                        Pose3D tp = tag.getTargetPoseCameraSpace();
                        count++;
                        closest = Math.min(closest, Math.hypot(tp.getPosition().x, tp.getPosition().z));
                    }
                    if (count > bestCount || (count == bestCount && count > 0 && closest < bestSideDist)) {
                        bestSide = side; bestCount = count; bestSideDist = closest;
                    }
                }
                if (bestSide >= 0) targetSide = bestSide;
            }

            LLResultTypes.FiducialResult bestTag = null;
            double bestDistIn = Double.MAX_VALUE;
            int sideCount = 0;
            double sumX = 0, sumZ = 0;

            if (tags != null) {
                for (LLResultTypes.FiducialResult tag : tags) {
                    int id = tag.getFiducialId();
                    Pose3D tp = tag.getTargetPoseCameraSpace();
                    double distIn = Math.hypot(tp.getPosition().x, tp.getPosition().z) * M_TO_IN;
                    if (isOnSide(id, targetSide)) {
                        sideCount++;
                        sumX += tp.getPosition().x;
                        sumZ += tp.getPosition().z;
                        if (distIn < bestDistIn) { bestTag = tag; bestDistIn = distIn; }
                    }
                }
            }

            // ---------- AIM BOTH TURRETS ----------
            // "bearing" = angle of the target from robot-forward. Both turrets aim at it.
            double targetBearing;
            double pollenAuto, nectarAuto;
            String mode;

            if (bestTag != null) {
                sinceLastSeen.reset();
                double tx, aimDistIn;
                if (sideCount >= MIN_TAGS_FOR_CENTER) {
                    double avgX = sumX / sideCount, avgZ = sumZ / sideCount;
                    tx = Math.toDegrees(Math.atan2(avgX, avgZ));
                    aimDistIn = Math.hypot(avgX, avgZ) * M_TO_IN;
                    mode = "TRACKING middle of " + sideCount + " tags";
                } else {
                    tx = bestTag.getTargetXDegrees();
                    aimDistIn = bestDistIn;
                    mode = "TRACKING single tag " + bestTag.getFiducialId();
                }
                lastDistIn = aimDistIn;
                targetBearing = camTurretDeg + tx * AIM_SIGN;
                pollenAuto = speedForDistance(aimDistIn, POLLEN_SPEED);
                nectarAuto = speedForDistance(aimDistIn, NECTAR_SPEED);
            } else if (sinceLastSeen.seconds() < LOST_TIMEOUT_SEC) {
                targetBearing = Double.NaN;                     // brief blip: hold still
                pollenAuto = lastPollenAuto;            // keep the last speed we asked for
                nectarAuto = lastNectarAuto;            // (NOT the measured speed - that drifts down)
                mode = "HOLD (lost briefly)";
            } else {
                targetBearing = 0;                              // give up: back to center
                pollenAuto = 0; //FLYWHEEL_MAX_TPS * IDLE_PERCENT;
                nectarAuto = FLYWHEEL_MAX_TPS * IDLE_PERCENT;
                mode = "NO TARGET -> center, 50%";
            }

            double pollenTarget = Double.isNaN(targetBearing) ? 0 : targetBearing;
            double nectarTarget = Double.isNaN(targetBearing) ? 0 : targetBearing;
            double pollenErr = pollenTurret.driveTo(pollenTarget);
            double nectarErr = nectarTurret.driveTo(nectarTarget);

            // ---------- FLYWHEELS ----------
            // Speed is always automatic, except in TUNING_MODE (programmers only)
            if (TUNING_MODE) {
                boolean lt = gamepad2.left_trigger > 0.5, rt = gamepad2.right_trigger > 0.5;
                if (rt && !lastRT) { manualFlywheel = true; pollenManual += 25; nectarManual += 25; }
                if (lt && !lastLT) { manualFlywheel = true; pollenManual -= 25; nectarManual -= 25; }
                if (gamepad2.square) manualFlywheel = false;
                lastLT = lt; lastRT = rt;
            } else {
                manualFlywheel = false;
            }
            pollenManual = Range.clip(pollenManual, 0, FLYWHEEL_MAX_TPS);
            nectarManual = Range.clip(nectarManual, 0, FLYWHEEL_MAX_TPS);

            lastPollenAuto = pollenAuto;
            lastNectarAuto = nectarAuto;

            double pollenSpeed = manualFlywheel ? pollenManual : pollenAuto;
            double nectarSpeed = manualFlywheel ? nectarManual : nectarAuto;
            pollenFlywheel.setPower(pollenSpeed);
            nectarFlywheel.setVelocity(nectarSpeed);

            // ---------- READY? ----------
            boolean pollenReady = bestTag != null && Math.abs(pollenErr) < AIM_TOLERANCE_DEG
                    && Math.abs(pollenFlywheel.getVelocity() - pollenSpeed) < SPEED_TOLERANCE_TPS;
            boolean nectarReady = bestTag != null && Math.abs(nectarErr) < AIM_TOLERANCE_DEG
                    && Math.abs(nectarFlywheel.getVelocity() - nectarSpeed) < SPEED_TOLERANCE_TPS;
            if (pollenReady && !wasReady) gamepad2.rumble(200);
            wasReady = pollenReady;

            // ---------- LAUNCH GATE (TAP = one shot) ----------
            boolean lbTap = gamepad2.left_bumper && !lastLB;    // true only on the press
            boolean rbTap = gamepad2.right_bumper && !lastRB;
            lastLB = gamepad2.left_bumper;
            lastRB = gamepad2.right_bumper;

            if (lbTap) shotQueued = true;                       // remember the shot until READY

            boolean normalShot = shotQueued && pollenReady;     // left bumper: waits for READY
            boolean testShot   = rbTap;                         // right bumper: no checks
            if ((normalShot || testShot) && !isLaunching) {
                launchGate.setPosition(GATE_OPEN);
                launchTimer.reset();
                isLaunching = true;
                if (normalShot) shotQueued = false;             // that queued shot is done
            }
            if (isLaunching && launchTimer.milliseconds() > GATE_OPEN_MS) {
                launchGate.setPosition(GATE_CLOSED);
                isLaunching = false;
            }

            // ---------- INTAKE + INDEXER ----------
            if (gamepad2.dpad_up)   setIntake(INTAKE_FORWARD);    // forward
            if (gamepad2.dpad_down) setIntake(-INTAKE_FORWARD);   // reverse
            if (gamepad2.dpad_left) setIntake(0);                 // stop intake + indexer

            // ---------- FLOWER ARMS (gamepad 1 dpad) ----------
            if (gamepad1.dpad_down) setFlowerArms(ARM_DOWN);
            if (gamepad1.dpad_up)   setFlowerArms(ARM_UP);

            // ---------- PINPOINT RESET ----------
            if (gamepad1.back) pinpoint.resetPosAndIMU();

            // ---------- CORRECT ODOMETRY FROM LIMELIGHT ----------
            boolean odoUpdated = false;
            if (tags != null && !tags.isEmpty() && !gamepad1.back) {
                double speedInS = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH),
                        pinpoint.getVelY(DistanceUnit.INCH));
                boolean camStill = CAMERA_MOUNT == CAM_ON_CHASSIS || Math.abs(camTurretDeg) < 2;
                if (speedInS < ODO_MAX_SPEED_IN_S
                        && closestTagDistance(tags) < ODO_MAX_TAG_DIST_IN && camStill) {
                    Pose3D bot = result.getBotpose_MT2();
                    pinpoint.setPosition(new Pose2D(DistanceUnit.METER,
                            bot.getPosition().x, bot.getPosition().y,
                            AngleUnit.DEGREES, headingDeg));
                    odoUpdated = true;
                }
            }

            // ---------- TELEMETRY ----------
            // Which tag is the POLLEN turret pointing at?
            LLResultTypes.FiducialResult pointedTag = null;
            double pointedErr = Double.MAX_VALUE;
            if (tags != null) {
                for (LLResultTypes.FiducialResult tag : tags) {
                    double tagBearing = camTurretDeg + tag.getTargetXDegrees() * AIM_SIGN;
                    double err = wrap180(tagBearing - pollenTurret.getDeg());
                    if (Math.abs(err) < Math.abs(pointedErr)) { pointedErr = err; pointedTag = tag; }
                }
            }
            if (pointedTag != null && Math.abs(pointedErr) < POINTING_TOLERANCE_DEG) {
                telemetry.addLine(String.format(">>> POLLEN POINTING AT TAG %d  (%s) <<<",
                        pointedTag.getFiducialId(), sideOf(pointedTag.getFiducialId())));
            } else if (pointedTag != null) {
                telemetry.addLine(String.format("Not on a tag - nearest is %d, %.1f deg %s",
                        pointedTag.getFiducialId(), Math.abs(pointedErr),
                        pointedErr > 0 ? "right" : "left"));
            } else {
                telemetry.addLine("No tags seen");
            }
            telemetry.addData("POLLEN READY", pollenReady ? "YES" : "no");
            telemetry.addData("NECTAR READY", nectarReady ? "YES" : "no");
            telemetry.addData("Aiming at", SIDE_NAMES[targetSide] + "  (chosen automatically)");
            if (shotQueued) telemetry.addLine("SHOT QUEUED - fires as soon as READY...");
            telemetry.addData("Mode", mode);
            telemetry.addData("Pollen turret", "%.1f deg  (servo pos %.2f)%s", pollenTurret.getDeg(),
                    pollenTurret.servo.getPosition(), pollenTurret.atLimit() ? "  AT LIMIT" : "");
            telemetry.addData("Nectar turret", "%.1f deg  (servo pos %.2f)%s", nectarTurret.getDeg(),
                    nectarTurret.servo.getPosition(), nectarTurret.atLimit() ? "  AT LIMIT" : "");
            telemetry.addData("Pollen flywheel", "%.1f -> %.1f", pollenFlywheel.getVelocity(), pollenSpeed);
            telemetry.addData("Nectar flywheel", "%.1f -> %.1f", nectarFlywheel.getVelocity(), nectarSpeed);
            telemetry.addData("Flywheel mode", manualFlywheel ? "TUNING (square = auto)" : "AUTO");
            if (manualFlywheel) {
                telemetry.addData("TUNE -> write down", "distance %.0f in  =  pollen speed %.0f",
                        lastDistIn, pollenManual);
            }
            telemetry.addData("Launch gate", isLaunching ? "OPEN" : "closed");
            telemetry.addData("Flower arms", flowerArm0.getPosition() == ARM_DOWN ? "DOWN" : "UP");

            if (tags != null) {
                telemetry.addData("Tags seen", tags.size());
                for (LLResultTypes.FiducialResult tag : tags) {
                    Pose3D tp = tag.getTargetPoseCameraSpace();
                    double distIn = Math.hypot(tp.getPosition().x, tp.getPosition().z) * M_TO_IN;
                    telemetry.addData("  ID " + tag.getFiducialId(), "%s  tx %.1f  dist %.1f in",
                            sideOf(tag.getFiducialId()), tag.getTargetXDegrees(), distIn);
                }
            }

            Pose2D pos = pinpoint.getPosition();
            telemetry.addData("X (in)", "%.1f", pos.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", "%.1f", pos.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.1f", pos.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Odo corrected by Limelight", odoUpdated);
            telemetry.addData("Intake / Indexer power", "%.1f / %.1f",
                    intake_motor.getPower(), indexer_motor.getPower());
            telemetry.addData("Enc FL / FR", "%d / %d",
                    front_left_motor.getCurrentPosition(), front_right_motor.getCurrentPosition());
            telemetry.addData("Enc BL / BR", "%d / %d",
                    back_left_motor.getCurrentPosition(), back_right_motor.getCurrentPosition());
            telemetry.update();
        }

        pollenTurret.stop();
        nectarTurret.stop();
        limelight.stop();
    }

    // ---------- helpers ----------

    /** Any angle -> the same direction between -180 and +180. */
    static double wrap180(double deg) {
        deg = deg % 360.0;
        if (deg > 180)   deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
    }

    /** Both flower arms move together. */
    void setFlowerArms(double position) {
        flowerArm0.setPosition(position);
        flowerArm1.setPosition(position);
    }

    /** Indexer always does exactly what the intake does. */
    void setIntake(double power) {
        intake_motor.setPower(power);
        indexer_motor.setPower(power);
    }

    double cameraTurretDeg() {
        if (CAMERA_MOUNT == CAM_ON_POLLEN) return pollenTurret.getDeg();
        if (CAMERA_MOUNT == CAM_ON_NECTAR) return nectarTurret.getDeg();
        return 0;
    }

    double speedForDistance(double distIn, double[] table) {
        if (distIn <= DIST_IN[0]) return table[0];
        for (int i = 1; i < DIST_IN.length; i++) {
            if (distIn <= DIST_IN[i]) {
                return table[i];
            }
        }
        return table[table.length - 1];
    }

    double closestTagDistance(List<LLResultTypes.FiducialResult> tags) {
        double min = Double.MAX_VALUE;
        for (LLResultTypes.FiducialResult t : tags) {
            Pose3D tp = t.getTargetPoseCameraSpace();
            min = Math.min(min, Math.hypot(tp.getPosition().x, tp.getPosition().z) * M_TO_IN);
        }
        return min;
    }

    boolean isOnSide(int id, int side) {
        for (int s : SIDE_IDS[side]) if (s == id) return true;
        return false;
    }

    String sideOf(int id) {
        for (int i = 0; i < SIDE_IDS.length; i++) if (isOnSide(id, i)) return SIDE_NAMES[i];
        return "Unknown";
    }

    /**
     * One Axon turret in SERVO (position) mode.
     * We tell the servo which ANGLE to go to; the servo holds that angle by itself.
     * angle (degrees, 0 = forward)  ->  servo position (0.0 - 1.0)
     * The analog encoder (4th wire) is only shown on telemetry - aiming does not need it.
     */
    static class AxonTurret {
        final Servo servo;
        final AnalogInput enc;
        final int encDir;
        final double centerPos;  // servo position for 0 degrees (forward)
        final int servoDir;      // +1 or -1
        double lastRaw;          // last encoder reading, 0-360 (info only)
        double encDeg;           // encoder degrees since zero (info only)
        double cmdDeg = 0;       // angle we last told the servo to go to
        double lastTarget = 0;   // same as cmdDeg (kept for telemetry)
        final ElapsedTime sinceMove = new ElapsedTime();

        AxonTurret(Servo servo, AnalogInput enc, int encDir, double centerPos, int servoDir) {
            this.servo = servo;
            this.enc = enc;
            this.encDir = encDir;
            this.centerPos = centerPos;
            this.servoDir = servoDir;
        }

        double readRaw() {
            return enc.getVoltage() / enc.getMaxVoltage() * 360.0;
        }

        /** Resets the encoder count (info only). The servo keeps its own position. */
        void zeroHere() {
            lastRaw = readRaw();
            encDeg = 0;
        }

        /** Encoder tracking for telemetry only. */
        void update() {
            double raw = readRaw();
            double delta = raw - lastRaw;
            if (delta > 180)  delta -= 360;
            if (delta < -180) delta += 360;
            encDeg += delta * encDir;
            lastRaw = raw;
        }

        /** Turret angle in degrees (0 = forward): where we told the servo to go. */
        double getDeg() {
            return cmdDeg;
        }

        /** Encoder angle (info only, may be wrong if the 4th wire isn't connected). */
        double getEncoderDeg() {
            return encDeg / SERVO_TO_TURRET;
        }

        boolean atLimit() {
            return Math.abs(cmdDeg) >= TURRET_LIMIT_DEG - 1;
        }

        /** Angle (degrees) -> servo position (0.0 - 1.0). */
        double degToPos(double deg) {
            return Range.clip(centerPos + servoDir * deg * SERVO_TO_TURRET / SERVO_RANGE_DEG, 0.0, 1.0);
        }

        /**
         * Point the turret at an angle (0 = forward). The angle is limited to
         * +/- TURRET_LIMIT_DEG. Returns 0 when the turret has had time to get there,
         * or a big number while it is still moving (so READY waits).
         */
        double driveTo(double targetDeg) {
            double t = Range.clip(wrap180(targetDeg), -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
            if (Math.abs(t - cmdDeg) > AIM_TOLERANCE_DEG) sinceMove.reset();   // a real move
            cmdDeg = t;
            lastTarget = t;
            servo.setPosition(degToPos(t));
            return (sinceMove.milliseconds() < TURRET_SETTLE_MS) ? 999 : 0;
        }

        void stop() {
            // position servos hold their spot; nothing to do
        }
    }
}
