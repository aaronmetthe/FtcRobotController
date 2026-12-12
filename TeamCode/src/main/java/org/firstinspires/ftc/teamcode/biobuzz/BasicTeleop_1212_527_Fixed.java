package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;               // PINPOINT
import com.qualcomm.hardware.limelightvision.LLResult;                    // LIMELIGHT
import com.qualcomm.hardware.limelightvision.LLResultTypes;               // LIMELIGHT
import com.qualcomm.hardware.limelightvision.Limelight3A;                 // LIMELIGHT
import com.qualcomm.hardware.lynx.LynxModule;                             // faster loop
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PwmControl;                        // full Axon range (500-2500 us)
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;    // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit; // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;       // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;       // LIMELIGHT

import java.util.List;
import java.util.Locale;

/*
 * BasicTeleop 12-9 AARON'S TEST 2  (Aaron's test, turret in SERVO mode)
 *
 * AARON'S TEST 2 - POLLEN TURRET AXON IN SERVO (POSITION) MODE
 *   Same as Aaron's test, except the turret is a normal Servo: the code sends an ANGLE and the
 *   Axon goes there and holds by itself. No encoder wire needed.
 *   - Gearing 91:190 is built in (SERVO_TO_TURRET). The servo's own range limits how far the
 *     turret can turn: about SERVO_RANGE_DEG / 2 / 2.09 each way (the code caps it for you).
 *   - Sends the full Axon pulse range (500-2500 us) so the servo uses all of its travel.
 *   DRIVER HUB CONFIG: pollen_turret_servo = "Servo" (NOT Continuous Rotation).
 *     The encoder (analog) entries can stay - this file doesn't use them.
 *   ONE-TIME SETUP: center + range, see TURRET SETUP below the constants.
 *
 * WHAT'S NEW vs 12-8-5-17
 *   - Pollen flywheel is POWER everywhere (0.0 - 1.0): table, idle, tuning, ready check.
 *   - Pollen flywheel keeps spinning (POLLEN_IDLE_POWER) when no target is seen - no spin-up from 0.
 *   - Voltage BOOST: when the battery sags below NOMINAL_VOLTAGE, pollen power is raised to make up
 *     for it. A fresh battery is never turned DOWN.
 *   - READY check for pollen now works (compares measured speed to the speed that power should reach).
 *   - Gate opens in short pulses (GATE_OPEN_MS) and waits for the flywheel to recover between balls.
 *   - Turret HOLDS its angle during a short tag dropout (it used to snap to center).
 *   - Small turret corrections no longer reset the "settling" timer, so READY can happen while tracking.
 *   - Old continuous-servo turret code and the unused Axon encoder code are removed.
 *   - USE_PINPOINT / USE_NECTAR switches (both OFF for now). With USE_NECTAR off, the nectar
 *     flywheel is never used and the nectar turret stays parked facing forward.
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
 *   Left bumper ....... SHOOT. Each TAP queues one ball (up to MAX_QUEUED_SHOTS).
 *                       Each queued ball fires as soon as the robot is READY
 *                       (turret on target + flywheel back up to speed).
 *   Circle (B) ........ cancel all queued shots
 *   Right bumper ...... DUMP / TEST. Gate stays OPEN while HELD, no READY checks.
 *   Dpad up ........... intake, indexer + pusher FORWARD
 *   Dpad down ......... intake, indexer + pusher REVERSE
 *   Dpad left ......... intake, indexer + pusher OFF (0 power). They all start OFF.
 *                       (Each one has its OWN code and its OWN power setting.)
 *   Triangle / Cross .. AIM TRIM right / left 0.5 deg (fixes a constant aim offset)
 *
 * TURRETS: Axon servos in SERVO (position) mode. 0 degrees = facing forward
 * (servo position POLLEN_CENTER_POS). They don't move during Init (unless you use the setup jog);
 * at Play they go to forward. Each can turn TURRET_LIMIT_DEG either way (capped by the servo's range).
 *
 * FIRST TIME ON THE ROBOT: run it, spin the pollen flywheel at 1.0 (hold right bumper with no ball,
 * or point at a far target), read "Pollen top speed seen" on the Driver Station, and type that
 * number into POLLEN_FULL_TPS. The READY check depends on it.
 */
@TeleOp(name = "BasicTeleop 12-12-5-27 Fixed", group = "BioBuzz")
@SuppressWarnings({"unused", "FieldCanBeLocal", "ConstantConditions"})
public class BasicTeleop_1212_527_Fixed extends LinearOpMode {   // must match the file name exactly

    // ======================= HARDWARE NAMES (must match robot config) =======================
    static final String POLLEN_FLYWHEEL   = "pollen_flywheel";       // Expansion motor 2
    static final String NECTAR_FLYWHEEL   = "nectar_flywheel";       // Expansion motor 3
    static final String INDEXER           = "indexer";               // Expansion motor 1
    static final String PUSHER            = "pusher";                // NEW motor - add "pusher" to the robot config
    static final String POLLEN_TURRET     = "pollen_turret_servo";   // Control servo 3 (Axon, SERVO mode)
    static final String NECTAR_TURRET     = "nectar_turret_servo";   // Control servo 4 (Axon, SERVO mode)
    // Turret ENCODERS - the 4th (feedback) wire of the SAME Axons, on analog ports
    static final String LAUNCH_GATE       = "launch_gate";           // Control servo 2
    static final String FLOWER_ARM_0      = "flower_arm_0";          // Control servo 0
    static final String FLOWER_ARM_1      = "flower_arm_1";          // Control servo 1

    // ======================= WHAT'S INSTALLED =======================
    // Flip to true once that hardware is on the robot, in the robot config, and working.
    // false = the code never touches it (safe even if it's missing from the robot config).
    static final boolean USE_PINPOINT        = false; // Pinpoint odometry - OFF until the pods are mounted + tuned
    static final boolean USE_NECTAR          = false; // nectar flywheel + nectar turret AIMING.
    // When false, the nectar turret stays PARKED facing forward.

    // ======================= TUNE THESE =======================
    // ---- Turrets (Axon in SERVO / position mode) ----
    static final double TURRET_LIMIT_DEG     = 360;     // max TURRET turn EACH way from forward (wires!)
    static final double SERVO_TO_TURRET      = 190.0 / 91.0;  // = 2.09 servo turns per 1 turret turn
    // (turret gear 190 teeth / servo gear 91 teeth)
    // SERVO_RANGE_DEG: how many degrees the SERVO turns from position 0.0 to 1.0.
    // MEASURE IT (setup below). With 180, the turret can only reach about +/-43 deg;
    // with 320 about +/-76. (An Axon programmer can widen the servo's range up to ~355.)
    static final double SERVO_RANGE_DEG      = 360;
    static final double TURRET_SETTLE_MS     = 300;    // after a BIG move, wait this long before "on target"
    static final double TURRET_BIG_MOVE_DEG  = 10;     // a jump bigger than this restarts the settle wait

    // TURRET SETUP (pit only - the turret moves during INIT while you do this):
    //  1. CENTER: press INIT, TAP gamepad 1 Dpad LEFT / RIGHT to step the turret until it points
    //     STRAIGHT AHEAD. Copy "servo pos" from the Driver Station into POLLEN_CENTER_POS.
    //  2. DIRECTION: at Play, if the turret turns AWAY from the tag, set POLLEN_SERVO_DIR = -1.
    //  3. RANGE: step to an end (pos 0.00 or 1.00) and look at how far the turret turned from
    //     straight ahead. SERVO_RANGE_DEG = 2 x that turret angle x 2.09.
    static final double POLLEN_CENTER_POS    = 0.0;    // servo position where the pollen turret faces FORWARD
    // NOTE: near 0.0 or 1.0 the turret can only turn ONE way (see "Turret reach" on the DS).
    // Remeshing the gear so forward is near 0.5 gives reach both ways.
    static final double NECTAR_CENTER_POS    = 0.5;
    static final int    POLLEN_SERVO_DIR     = 1;      // flip to -1 if the pollen turret turns AWAY from the tag
    static final int    NECTAR_SERVO_DIR     = 1;
    static final double POINTING_TOLERANCE_DEG = 3.0;  // "pointing at tag X" window (telemetry)
    static final int    AIM_SIGN             = 1;      // flip to -1 if turrets turn AWAY from tags
    // AIM TRIM: added to every aim (degrees, + = RIGHT). Fixes a constant offset from the camera
    // not pointing perfectly straight or sitting beside the turret. Find it live: gamepad 2
    // Triangle = trim RIGHT 0.5 deg, Cross = trim LEFT 0.5 deg. Then type the number shown
    // on the Driver Station ("Aim trim") in here so it sticks.
    static final double AIM_OFFSET_DEG       =0.0;
    static final double AIM_TRIM_STEP        = 0.5;
    // ANTI-JITTER
    //  - LOCKS onto one tag and keeps aiming at it while it's visible (no jumping between tags).
    //  - Hive side only switches if the current side is lost or another side shows
    //    SIDE_SWITCH_MARGIN more tags.
    //  - Smooths the camera angle (AIM_SMOOTH: 1.0 = no smoothing, lower = calmer but slower)
    //    and ignores changes smaller than AIM_DEADBAND_DEG.
    static final int    SIDE_SWITCH_MARGIN   = 2;
    static final double AIM_SMOOTH           = 0.25;
    static final double AIM_DEADBAND_DEG     = 1.0;
    // INIT JOG (setup only, NOT in matches): during INIT, each TAP of gamepad 1 Dpad LEFT / RIGHT
    // steps the pollen turret servo by this much (hold = repeats). Bumpers = 4x bigger steps.
    static final double INIT_JOG_STEP        = 0.005;

    // Where the Limelight is mounted
    static final int CAM_ON_CHASSIS = 0, CAM_ON_POLLEN = 1, CAM_ON_NECTAR = 2;
    static final int CAMERA_MOUNT = CAM_ON_CHASSIS;

    // ---- Launch gate (servo position 0.0 - 1.0) ----
    static final double GATE_CLOSED          = 0.00;   // gate UP   (blocking)
    static final double GATE_OPEN            = 0.20;   // gate DOWN (lets a ball through) - tested on robot
    static final double GATE_OPEN_MS         = 400;    // TUNE: shortest time that lets exactly ONE ball through
    static final double GATE_RECOVER_MS      = 150;    // minimum time CLOSED between balls
    static final int    MAX_QUEUED_SHOTS     = 4;

    // ---- Flower arms (servo position 0.0 - 1.0) ----
    static final double ARM_UP               = 0.0;
    static final double ARM_DOWN             = 0.44;
    static final boolean ARM_1_MIRRORED      = true;   // true if the two arms face each other

    // ---- POLLEN flywheel: POWER (0.0 - 1.0), no encoder speed control = full motor strength ----
    // Distance (inches) -> pollen power.
    static final double[] DIST_IN            = {  78,  88,  103};
    static final double[] POLLEN_POWER       = { .6, .8, 1};   // TUNE ON FIELD
    // true  = use the NEXT row up (what 12-8-5-17 did - a little extra power)
    // false = blend smoothly between rows (more consistent near the row boundaries)
    static final boolean POLLEN_STEP_UP      = true;
    static final double POLLEN_IDLE_POWER    = 0.90;   // power when no target is seen (keeps the wheel spun up)
    // Measured pollen speed (ticks/sec) at power 1.0 on a ~12.5 V battery. MEASURE IT - see header.
    static final double POLLEN_FULL_TPS      = 2350;
    static final double POLLEN_READY_FRACTION = 0.92;  // READY when speed >= 92% of what this power should reach
    static final double POLLEN_TUNE_STEP     = 0.02;   // TUNING_MODE trigger step

    // Battery boost: below this voltage, pollen power is raised to make up for the sag.
    static final boolean VOLTAGE_BOOST       = true;
    static final double NOMINAL_VOLTAGE      = 12.5;
    static final double VOLTAGE_READ_MS      = 250;    // reading the battery is slow - only every 1/4 s

    // ---- NECTAR flywheel: still VELOCITY (ticks/sec) with PIDF ----
    static final double[] NECTAR_SPEED       = { 1500, 1600, 1700, 1767, 1800, 1880, 2050 };   // TUNE ON FIELD
    static final double NECTAR_IDLE_TPS      = 1200;
    static final double NECTAR_MAX_TPS       = 2400;
    static final double NECTAR_TOLERANCE_TPS = 60;
    static final double NECTAR_TUNE_STEP     = 25;

    // ---- Intake, indexer, pusher speeds: moved down next to their code ----
    // Search for "INTAKE / INDEXER / PUSHER" (near the bottom of the file).

    // PROGRAMMERS ONLY. true = gamepad 2 triggers change flywheel speed (to fill in the tables).
    // Square = back to automatic. MUST be false for matches.
    static final boolean TUNING_MODE         = false;

    // Which hive sides the code is allowed to aim at. The code picks the allowed side it sees best.
    static final boolean[] SIDE_ALLOWED      = {true, true, true, true};

    // Behaviour
    static final double LOST_TIMEOUT_SEC     = 1.5;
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

    static final double M_TO_IN = 25.4;

    @SuppressWarnings("FieldCanBeLocal")
    private DcMotor back_left_motor, back_right_motor, front_left_motor, front_right_motor;
    private DcMotor intake_motor, indexer_motor, pusher_motor;
    private DcMotorEx pollenFlywheel, nectarFlywheel;
    private Servo launchGate, flowerArm0, flowerArm1;
    private AxonTurret pollenTurret, nectarTurret;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        ElapsedTime launchTimer = new ElapsedTime();
        ElapsedTime gateClosedTimer = new ElapsedTime();
        ElapsedTime sinceLastSeen = new ElapsedTime();
        ElapsedTime voltageTimer = new ElapsedTime();
        boolean launching = false;
        int shotsQueued = 0;
        double lastGatePos = -1;

        boolean manualFlywheel = false;
        double pollenManual = POLLEN_POWER[POLLEN_POWER.length - 1];   // power, adjustable with triggers
        double nectarManual = NECTAR_SPEED[NECTAR_SPEED.length - 1];   // ticks/sec
        boolean lastLT = false, lastRT = false, lastLB = false;
        double aimTrim = AIM_OFFSET_DEG;        // live aim trim (gamepad 2 Triangle / Cross)
        int lockedTagId = -1;                   // the tag we're locked onto (-1 = none)
        double smoothBearing = Double.NaN;      // smoothed aim angle
        double sentBearing = 0;                 // aim angle actually sent to the turret (deadband)
        boolean lastTri = false, lastCross = false;
        double lastDistIn = 0;
        int targetSide = 0;
        while (!SIDE_ALLOWED[targetSide]) targetSide++;
        boolean wasReady = false;
        // last auto speeds we asked for - used to HOLD speed when a tag blinks out
        double lastPollenAuto = POLLEN_IDLE_POWER;
        double lastNectarAuto = NECTAR_IDLE_TPS;
        double pollenTopSeen = 0;      // highest pollen speed measured (to fill in POLLEN_FULL_TPS)

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // ---------- HARDWARE ----------
        back_left_motor   = hardwareMap.get(DcMotor.class, "back_left_motor");
        back_right_motor  = hardwareMap.get(DcMotor.class, "back_right_motor");
        front_left_motor  = hardwareMap.get(DcMotor.class, "front_left_motor");
        front_right_motor = hardwareMap.get(DcMotor.class, "front_right_motor");
        intake_motor      = hardwareMap.get(DcMotor.class, "intake_motor");
        indexer_motor     = hardwareMap.get(DcMotor.class, INDEXER);
        pusher_motor      = hardwareMap.get(DcMotor.class, PUSHER);
        pollenFlywheel    = hardwareMap.get(DcMotorEx.class, POLLEN_FLYWHEEL);
        if (USE_NECTAR) nectarFlywheel = hardwareMap.get(DcMotorEx.class, NECTAR_FLYWHEEL);
        launchGate        = hardwareMap.get(Servo.class, LAUNCH_GATE);
        flowerArm0        = hardwareMap.get(Servo.class, FLOWER_ARM_0);
        flowerArm1        = hardwareMap.get(Servo.class, FLOWER_ARM_1);
        pollenTurret = new AxonTurret(hardwareMap.get(Servo.class, POLLEN_TURRET), POLLEN_CENTER_POS, POLLEN_SERVO_DIR);
        // Nectar turret is only touched when USE_NECTAR is on (so its config type doesn't matter yet)
        nectarTurret = new AxonTurret(USE_NECTAR ? hardwareMap.get(Servo.class, NECTAR_TURRET) : null,
                NECTAR_CENTER_POS, NECTAR_SERVO_DIR);

        // ---------- PINPOINT (only if installed) ----------
        if (USE_PINPOINT) {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            pinpoint.setOffsets(0, 0, DistanceUnit.MM);   // update after measuring pods on the robot
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();
        }

        // ---------- LIMELIGHT ----------
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        // ---------- DIRECTIONS + MODES ----------
        back_left_motor.setDirection(DcMotor.Direction.REVERSE);
        back_right_motor.setDirection(DcMotor.Direction.FORWARD);
        front_left_motor.setDirection(DcMotor.Direction.REVERSE);
        front_right_motor.setDirection(DcMotor.Direction.FORWARD);
        intake_motor.setDirection(DcMotor.Direction.FORWARD);
        indexer_motor.setDirection(DcMotor.Direction.REVERSE);   // flip if indexer runs backwards
        pusher_motor.setDirection(DcMotor.Direction.FORWARD);    // flip if pusher runs backwards
        pollenFlywheel.setDirection(DcMotor.Direction.FORWARD);

        back_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        indexer_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pusher_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // works with or without an encoder cable

        // Pollen: plain power = full motor strength (RUN_USING_ENCODER caps it below 100%).
        // getVelocity() still works in this mode - it's only used for READY + telemetry.
        pollenFlywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Flywheels COAST when power drops instead of braking - less to spin back up.
        pollenFlywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        if (USE_NECTAR) {
            nectarFlywheel.setDirection(DcMotor.Direction.FORWARD);
            nectarFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            nectarFlywheel.setVelocityPIDFCoefficients(300, 0, 0, 50);   // tune separately if needed
            nectarFlywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        flowerArm0.setDirection(Servo.Direction.FORWARD);
        flowerArm1.setDirection(ARM_1_MIRRORED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        launchGate.setPosition(GATE_CLOSED);    // gate closed at Init
        setFlowerArms(ARM_UP);                  // arms start UP (inside the 18 in starting size)

        double voltage = readBatteryVoltage();

        double jogPos = POLLEN_CENTER_POS;   // setup jog position (servo 0.0 - 1.0)
        boolean jogUsed = false;
        ElapsedTime jogRepeat = new ElapsedTime();
        while (!isStarted() && !isStopRequested()) {
            // Turrets do NOT move in INIT - unless you TAP gamepad 1 Dpad left/right (setup jog).
            boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right;
            if ((l || r) && jogRepeat.milliseconds() > 200) {
                double step = INIT_JOG_STEP * ((gamepad1.left_bumper || gamepad1.right_bumper) ? 4 : 1);
                jogPos = Range.clip(jogPos + (r ? step : -step) * POLLEN_SERVO_DIR, 0.0, 1.0);
                pollenTurret.servo.setPosition(jogPos);
                jogUsed = true;
                jogRepeat.reset();
            }
            if (!l && !r) jogRepeat.reset();
            telemetry.addLine("SETUP: tap gp1 Dpad L/R (bumper = bigger steps) to point pollen STRAIGHT AHEAD,");
            telemetry.addLine("       then copy 'servo pos' into POLLEN_CENTER_POS. Don't do this in a match.");
            telemetry.addData("Pollen turret", jogUsed
                    ? String.format(Locale.US, "servo pos %.3f   (= %.1f turret deg from POLLEN_CENTER_POS)", jogPos,
                    (jogPos - POLLEN_CENTER_POS) * POLLEN_SERVO_DIR * SERVO_RANGE_DEG / SERVO_TO_TURRET)
                    : "not moved (tap Dpad L/R to jog)");
            telemetry.addData("Turret reach", "LEFT %.0f deg / RIGHT %.0f deg (SERVO_RANGE_DEG %.0f, center %.3f)",
                    -pollenTurret.minDeg(), pollenTurret.maxDeg(), SERVO_RANGE_DEG, POLLEN_CENTER_POS);
            telemetry.addLine("Turrets move to FORWARD when you press Play.");
            telemetry.addData("Battery", "%.2f V", readBatteryVoltage());
            telemetry.addData("POLLEN_FULL_TPS (measure it!)", "%.0f", POLLEN_FULL_TPS);
            telemetry.update();
        }
        sinceLastSeen.reset();
        gateClosedTimer.reset();
        pollenTurret.startSettle();   // turret swings to forward at Play - wait for it before READY
        nectarTurret.startSettle();

        setIntake(0);    // INTAKE, INDEXER and PUSHER all start OFF (0 power)
        setIndexer(0);
        setPusher(0);

        while (opModeIsActive()) {
            if (USE_PINPOINT) pinpoint.update();

            // ---------- BATTERY (slow read, so only every VOLTAGE_READ_MS) ----------
            if (voltageTimer.milliseconds() > VOLTAGE_READ_MS) {
                voltage = readBatteryVoltage();
                voltageTimer.reset();
            }

            // ---------- DRIVE (mecanum) ----------
            double y  = -gamepad1.left_stick_y;
            double x  =  gamepad1.left_stick_x * 1.1;
            double rx =  gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double speed = 1.0;
            if (gamepad1.left_bumper)  speed = 1.0 / 3;
            if (gamepad1.right_bumper) speed = 1.0 / 6;

            front_left_motor.setPower((y + x + rx) / denominator * speed);
            back_left_motor.setPower((y - x + rx) / denominator * speed);
            front_right_motor.setPower((y - x - rx) / denominator * speed);
            back_right_motor.setPower((y + x - rx) / denominator * speed);

            // ---------- LIMELIGHT ----------
            // Heading only matters for the Limelight's field position (odometry), not for aiming.
            double headingDeg = USE_PINPOINT ? pinpoint.getHeading(AngleUnit.DEGREES) : 0;
            double camTurretDeg = cameraTurretDeg();            // 0 if camera is on the chassis
            limelight.updateRobotOrientation(headingDeg + camTurretDeg);

            LLResult result = limelight.getLatestResult();
            List<LLResultTypes.FiducialResult> tags =
                    (result != null && result.isValid()) ? result.getFiducialResults() : null;

            // ---------- CHOOSE HIVE SIDE AUTOMATICALLY ----------
            // The side with the most visible tags wins; if tied, the closest one.
            // STICKY: keep the current side while we still see it, unless another side
            // shows SIDE_SWITCH_MARGIN more tags.
            if (tags != null && !tags.isEmpty()) {
                int bestSide = -1, bestCount = 0, currentCount = 0;
                double bestSideDist = Double.MAX_VALUE;
                for (int side = 0; side < SIDE_IDS.length; side++) {
                    if (!SIDE_ALLOWED[side]) continue;
                    int count = 0;
                    double closest = Double.MAX_VALUE;
                    for (LLResultTypes.FiducialResult tag : tags) {
                        if (!isOnSide(tag.getFiducialId(), side)) continue;
                        count++;
                        closest = Math.min(closest, tagDistIn(tag));
                    }
                    if (side == targetSide) currentCount = count;
                    if (count > bestCount || (count == bestCount && count > 0 && closest < bestSideDist)) {
                        bestSide = side; bestCount = count; bestSideDist = closest;
                    }
                }
                if (bestSide >= 0 && bestSide != targetSide
                        && (currentCount == 0 || bestCount >= currentCount + SIDE_SWITCH_MARGIN)) {
                    targetSide = bestSide;
                    lockedTagId = -1;             // new side: pick a new tag
                }
            }

            // Tag to aim at: the LOCKED tag if we still see it, otherwise the nearest one (then lock it).
            LLResultTypes.FiducialResult bestTag = null, lockedTag = null;
            double bestDistIn = Double.MAX_VALUE;
            if (tags != null) {
                for (LLResultTypes.FiducialResult tag : tags) {
                    if (!isOnSide(tag.getFiducialId(), targetSide)) continue;
                    double distIn = tagDistIn(tag);
                    if (tag.getFiducialId() == lockedTagId) lockedTag = tag;
                    if (distIn < bestDistIn) { bestTag = tag; bestDistIn = distIn; }
                }
            }
            if (lockedTag != null) { bestTag = lockedTag; bestDistIn = tagDistIn(lockedTag); }
            else if (bestTag != null) lockedTagId = bestTag.getFiducialId();

            // ---------- AIM + AUTO SPEEDS ----------
            double targetBearing;                 // angle of the target from robot-forward
            double pollenAuto, nectarAuto;        // pollen = POWER, nectar = ticks/sec
            String mode;

            if (bestTag != null) {
                sinceLastSeen.reset();
                double tx = bestTag.getTargetXDegrees();
                mode = "TRACKING tag " + bestTag.getFiducialId() + " (locked)";
                lastDistIn = bestDistIn;
                double rawBearing = camTurretDeg + tx * AIM_SIGN + aimTrim;
                // smooth the camera noise, then only move for changes bigger than the deadband
                smoothBearing = Double.isNaN(smoothBearing) ? rawBearing
                        : smoothBearing + AIM_SMOOTH * (rawBearing - smoothBearing);
                if (Math.abs(smoothBearing - sentBearing) > AIM_DEADBAND_DEG) sentBearing = smoothBearing;
                targetBearing = sentBearing;
                pollenAuto = lookup(bestDistIn, POLLEN_POWER, POLLEN_STEP_UP);
                nectarAuto = lookup(bestDistIn, NECTAR_SPEED, false);
            } else if (sinceLastSeen.seconds() < LOST_TIMEOUT_SEC) {
                targetBearing = Double.NaN;       // brief blip: turrets HOLD where they are
                pollenAuto = lastPollenAuto;      // and flywheels keep the last speed
                nectarAuto = lastNectarAuto;
                mode = "HOLD (lost briefly)";
            } else {
                lockedTagId = -1;                 // lost for good: forget the tag and the smoothing
                smoothBearing = Double.NaN;
                sentBearing = 0;
                targetBearing = 0;                // give up: back to center, flywheels at idle
                pollenAuto = POLLEN_IDLE_POWER;
                nectarAuto = NECTAR_IDLE_TPS;
                mode = "NO TARGET -> center, flywheels idle";
            }
            lastPollenAuto = pollenAuto;
            lastNectarAuto = nectarAuto;

            // ---------- AIM TRIM (gamepad 2 Triangle = right, Cross = left) ----------
            if (gamepad2.triangle && !lastTri)   aimTrim += AIM_TRIM_STEP;
            if (gamepad2.cross    && !lastCross) aimTrim -= AIM_TRIM_STEP;
            lastTri = gamepad2.triangle; lastCross = gamepad2.cross;

            // Brief tag blip (NaN): HOLD the last target. Returns the error in degrees.
            double pollenErr = pollenTurret.driveTo(Double.isNaN(targetBearing) ? pollenTurret.lastTarget : targetBearing);
            double nectarErr = !USE_NECTAR ? nectarTurret.driveTo(0)      // PARKED facing forward
                    : nectarTurret.driveTo(Double.isNaN(targetBearing) ? nectarTurret.lastTarget : targetBearing);
            boolean pollenAimed = Math.abs(pollenErr) <= POINTING_TOLERANCE_DEG;
            boolean nectarAimed = USE_NECTAR && Math.abs(nectarErr) <= POINTING_TOLERANCE_DEG;

            // ---------- FLYWHEELS ----------
            if (TUNING_MODE) {
                boolean lt = gamepad2.left_trigger > 0.5, rt = gamepad2.right_trigger > 0.5;
                if (rt && !lastRT) { manualFlywheel = true; pollenManual += POLLEN_TUNE_STEP; nectarManual += NECTAR_TUNE_STEP; }
                if (lt && !lastLT) { manualFlywheel = true; pollenManual -= POLLEN_TUNE_STEP; nectarManual -= NECTAR_TUNE_STEP; }
                if (gamepad2.square) manualFlywheel = false;
                lastLT = lt; lastRT = rt;
            } else {
                manualFlywheel = false;
            }
            pollenManual = Range.clip(pollenManual, 0, 1);
            nectarManual = Range.clip(nectarManual, 0, NECTAR_MAX_TPS);

            double pollenPower = manualFlywheel ? pollenManual : pollenAuto;   // what the table asks for
            double nectarSpeed = manualFlywheel ? nectarManual : nectarAuto;

            // Battery boost: a sagging battery gets a little more power. Never turned DOWN.
            double boost = (VOLTAGE_BOOST && voltage > 1) ? Math.max(1.0, NOMINAL_VOLTAGE / voltage) : 1.0;
            double pollenCmd = Range.clip(pollenPower * boost, 0, 1);
            pollenFlywheel.setPower(pollenCmd);
            if (USE_NECTAR) nectarFlywheel.setVelocity(nectarSpeed);

            double pollenVel = pollenFlywheel.getVelocity();
            double nectarVel = USE_NECTAR ? nectarFlywheel.getVelocity() : 0;
            pollenTopSeen = Math.max(pollenTopSeen, pollenVel);

            // Speed this power SHOULD reach. On a low battery even 1.0 can't reach full speed,
            // so the expected speed is capped by what the battery can give.
            double reachable = (voltage > 1) ? voltage / NOMINAL_VOLTAGE : 1.0;
            double pollenExpectedTps = Math.min(pollenPower, reachable) * POLLEN_FULL_TPS;

            // ---------- READY? ----------
            boolean pollenAtSpeed = pollenVel >= pollenExpectedTps * POLLEN_READY_FRACTION;
            boolean pollenReady = bestTag != null && pollenAimed && pollenAtSpeed;
            boolean nectarReady = USE_NECTAR && bestTag != null && nectarAimed
                    && Math.abs(nectarVel - nectarSpeed) < NECTAR_TOLERANCE_TPS;
            if (pollenReady && !wasReady) gamepad2.rumble(200);
            wasReady = pollenReady;

            // ---------- LAUNCH GATE ----------
            // Left bumper TAP = queue one ball. Each ball waits for READY and for the gate to have
            // been closed GATE_RECOVER_MS, so the flywheel gets back up to speed between balls.
            boolean lbTap = gamepad2.left_bumper && !lastLB;
            lastLB = gamepad2.left_bumper;
            if (lbTap && shotsQueued < MAX_QUEUED_SHOTS) shotsQueued++;
            if (gamepad2.circle) shotsQueued = 0;

            if (!launching && shotsQueued > 0 && pollenReady
                    && gateClosedTimer.milliseconds() > GATE_RECOVER_MS) {
                launching = true;
                launchTimer.reset();
                shotsQueued--;
            }
            if (launching && launchTimer.milliseconds() > GATE_OPEN_MS) {
                launching = false;
                gateClosedTimer.reset();
            }
            boolean dumping = gamepad2.right_bumper;           // hold = open, no checks
            if (dumping) gateClosedTimer.reset();               // recovery time starts after a dump too
            double gatePos = (launching || dumping) ? GATE_OPEN : GATE_CLOSED;
            if (gatePos != lastGatePos) {                       // only send when it changes
                launchGate.setPosition(gatePos);
                lastGatePos = gatePos;
            }

            // ---------- INTAKE / INDEXER / PUSHER (speeds + code are in runIntakeIndexerPusher) ----------
            runIntakeIndexerPusher();

            // ---------- FLOWER ARMS ----------
            if (gamepad1.dpad_down) setFlowerArms(ARM_DOWN);
            if (gamepad1.dpad_up)   setFlowerArms(ARM_UP);

            // ---------- PINPOINT RESET ----------
            if (USE_PINPOINT && gamepad1.back) pinpoint.resetPosAndIMU();

            // ---------- CORRECT ODOMETRY FROM LIMELIGHT ----------
            boolean odoUpdated = false;
            if (USE_PINPOINT && tags != null && !tags.isEmpty() && !gamepad1.back) {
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
            LLResultTypes.FiducialResult pointedTag = null;
            double pointedErr = Double.MAX_VALUE;
            if (tags != null) {
                for (LLResultTypes.FiducialResult tag : tags) {
                    double tagBearing = camTurretDeg + tag.getTargetXDegrees() * AIM_SIGN + aimTrim;
                    double err = wrap180(tagBearing - pollenTurret.getDeg());
                    if (Math.abs(err) < Math.abs(pointedErr)) { pointedErr = err; pointedTag = tag; }
                }
            }
            if (pointedTag != null && Math.abs(pointedErr) < POINTING_TOLERANCE_DEG) {
                telemetry.addLine(String.format(Locale.US, ">>> POLLEN POINTING AT TAG %d  (%s) <<<",
                        pointedTag.getFiducialId(), sideOf(pointedTag.getFiducialId())));
            } else if (pointedTag != null) {
                telemetry.addLine(String.format(Locale.US, "Not on a tag - nearest is %d, %.1f deg %s",
                        pointedTag.getFiducialId(), Math.abs(pointedErr),
                        pointedErr > 0 ? "right" : "left"));
            } else {
                telemetry.addLine("No tags seen");
            }
            telemetry.addData("POLLEN READY", pollenReady ? "YES"
                    : String.format(Locale.US, "no  (aim %s, speed %s)", pollenAimed ? "ok" : "turning",
                    pollenAtSpeed ? "ok" : "low"));
            if (USE_NECTAR) telemetry.addData("NECTAR READY", nectarReady ? "YES" : "no");
            telemetry.addData("Shots queued", "%d%s", shotsQueued, dumping ? "   DUMPING (RB held)" : "");
            telemetry.addData("Aiming at", SIDE_NAMES[targetSide] + "  (chosen automatically)");
            telemetry.addData("Mode", mode);
            telemetry.addData("Aim trim", "%+.1f deg  (gp2 Triangle = right, Cross = left -> copy into AIM_OFFSET_DEG)", aimTrim);
            telemetry.addData("Distance", "%.1f in", lastDistIn);
            telemetry.addData("Pollen turret", "%.1f deg  (servo pos %.3f, reach L %.0f / R %.0f)%s", pollenTurret.getDeg(),
                    pollenTurret.lastPos, -pollenTurret.minDeg(), pollenTurret.maxDeg(),
                    pollenTurret.atLimit() ? "  AT LIMIT" : "");
            if (USE_NECTAR) {
                telemetry.addData("Nectar turret", "%.1f deg  (servo pos %.3f)%s", nectarTurret.getDeg(),
                        nectarTurret.lastPos, nectarTurret.atLimit() ? "  AT LIMIT" : "");
            } else {
                telemetry.addData("Nectar turret", "PARKED forward (USE_NECTAR = false)");
            }
            telemetry.addData("Pollen power", "table %.2f  x boost %.3f  = sent %.3f",
                    pollenPower, boost, pollenCmd);
            telemetry.addData("Pollen speed", "%.1f / expected %.1f tps", pollenVel, pollenExpectedTps);
            telemetry.addData("Pollen top speed seen", "%.1f tps  (-> POLLEN_FULL_TPS)", pollenTopSeen);
            if (USE_NECTAR) telemetry.addData("Nectar speed", "%.1f -> %.1f tps", nectarVel, nectarSpeed);
            telemetry.addData("Battery", "%.2f V", voltage);
            telemetry.addData("Flywheel mode", manualFlywheel ? "TUNING (square = auto)" : "AUTO");
            if (manualFlywheel) {
                if (USE_NECTAR) {
                    telemetry.addData("TUNE -> write down", "distance %.1f in = pollen power %.2f, nectar %.0f tps",
                            lastDistIn, pollenManual, nectarManual);
                } else {
                    telemetry.addData("TUNE -> write down", "distance %.1f in = pollen power %.2f",
                            lastDistIn, pollenManual);
                }
            }
            telemetry.addData("Launch gate", (launching || dumping) ? "OPEN" : "closed");
            telemetry.addData("Flower arms", flowerArm0.getPosition() == ARM_DOWN ? "DOWN" : "UP");

            if (tags != null) {
                telemetry.addData("Tags seen", tags.size());
                for (LLResultTypes.FiducialResult tag : tags) {
                    telemetry.addData("  ID " + tag.getFiducialId(), "%s  tx %.1f  dist %.1f in",
                            sideOf(tag.getFiducialId()), tag.getTargetXDegrees(), tagDistIn(tag));
                }
            }

            if (USE_PINPOINT) {
                Pose2D pos = pinpoint.getPosition();
                telemetry.addData("X / Y (in)", "%.1f / %.1f", pos.getX(DistanceUnit.INCH), pos.getY(DistanceUnit.INCH));
                telemetry.addData("Heading (deg)", "%.1f", pos.getHeading(AngleUnit.DEGREES));
                telemetry.addData("Odo corrected by Limelight", odoUpdated);
            }
            telemetry.addData("Intake / Indexer / Pusher power", "%.2f / %.2f / %.2f",
                    intake_motor.getPower(), indexer_motor.getPower(), pusher_motor.getPower());
            telemetry.update();
        }

        pollenFlywheel.setPower(0);
        if (USE_NECTAR) nectarFlywheel.setVelocity(0);
        pollenTurret.stop();
        nectarTurret.stop();
        limelight.stop();
    }

    // ---------- helpers ----------

    /** Any angle -> the same direction between -180 and +180. */
    static double wrap180(double deg) {
        double d = deg % 360.0;
        if (d > 180)   d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    /** Lowest battery voltage across the hubs (the one that limits the motors). */
    double readBatteryVoltage() {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double sv = s.getVoltage();
            if (sv > 1) v = Math.min(v, sv);
        }
        return Double.isInfinite(v) ? 0 : v;
    }

    /** Both flower arms move together. */
    void setFlowerArms(double position) {
        flowerArm0.setPosition(position);
        flowerArm1.setPosition(position);
    }

    // ======================= INTAKE / INDEXER / PUSHER =======================
    // SPEEDS: how fast each one runs FORWARD (dpad up). Dpad down runs it the same speed BACKWARD.
    //   0.0 = stopped, 1.0 = full speed. The minus sign is the direction.
    //   If dpad up runs one of them the WRONG way, flip the sign of THAT one only.
    static final double INTAKE_FORWARD       = -0.85;
    static final double INDEXER_FORWARD      = -1;
    static final double PUSHER_FORWARD       = -1;

    /** Gamepad 2 dpad: up = forward, down = backward, left = off. Each motor has its own code. */
    void runIntakeIndexerPusher() {
        // ---------- INTAKE ----------
        if (gamepad2.dpad_up)   setIntake(INTAKE_FORWARD);     // forward
        if (gamepad2.dpad_down) setIntake(-INTAKE_FORWARD);    // backward
        if (gamepad2.dpad_left) setIntake(0);                  // off

        // ---------- INDEXER ----------
        if (gamepad2.dpad_up)   setIndexer(INDEXER_FORWARD);
        if (gamepad2.dpad_down) setIndexer(-INDEXER_FORWARD);
        if (gamepad2.dpad_left) setIndexer(0);

        // ---------- PUSHER ----------
        if (gamepad2.dpad_up)   setPusher(PUSHER_FORWARD);
        if (gamepad2.dpad_down) setPusher(-PUSHER_FORWARD);
        if (gamepad2.dpad_left) setPusher(0);
    }

    /** Intake only. */
    void setIntake(double power) {
        intake_motor.setPower(power);
    }

    /** Indexer only. */
    void setIndexer(double power) {
        indexer_motor.setPower(power);
    }

    /** Pusher only. */
    void setPusher(double power) {
        pusher_motor.setPower(power);
    }

    @SuppressWarnings("ConstantConditions")
    double cameraTurretDeg() {
        if (CAMERA_MOUNT == CAM_ON_POLLEN) return pollenTurret.getDeg();
        if (CAMERA_MOUNT == CAM_ON_NECTAR) return nectarTurret.getDeg();
        return 0;
    }

    /**
     * Distance -> table value.
     * stepUp = true:  use the NEXT row up (12-8-5-17 behaviour, a little extra power).
     * stepUp = false: blend smoothly between the two nearest rows.
     */
    static double lookup(double distIn, double[] table, boolean stepUp) {
        if (distIn <= DIST_IN[0]) return table[0];
        for (int i = 1; i < DIST_IN.length; i++) {
            if (distIn <= DIST_IN[i]) {
                if (stepUp) return table[i];
                double t = (distIn - DIST_IN[i - 1]) / (DIST_IN[i] - DIST_IN[i - 1]);
                return table[i - 1] + t * (table[i] - table[i - 1]);
            }
        }
        return table[table.length - 1];
    }

    static double tagDistIn(LLResultTypes.FiducialResult tag) {
        Pose3D tp = tag.getTargetPoseCameraSpace();
        return tp.getPosition().z * M_TO_IN;
    }

    static double closestTagDistance(List<LLResultTypes.FiducialResult> tags) {
        double min = Double.MAX_VALUE;
        for (LLResultTypes.FiducialResult t : tags) min = Math.min(min, tagDistIn(t));
        return min;
    }

    static boolean isOnSide(int id, int side) {
        for (int s : SIDE_IDS[side]) if (s == id) return true;
        return false;
    }

    static String sideOf(int id) {
        for (int i = 0; i < SIDE_IDS.length; i++) if (isOnSide(id, i)) return SIDE_NAMES[i];
        return "Unknown";
    }

    /**
     * One Axon turret in SERVO (position) mode. We send an ANGLE; the Axon goes there and holds.
     * turret angle (deg, 0 = forward, + = right) -> servo position (0.0 - 1.0), with the gear ratio.
     * servo == null means "not used" (USE_NECTAR off): every method safely does nothing.
     */
    static class AxonTurret {
        final Servo servo;
        final double centerPos;    // servo position for 0 deg (forward)
        final int servoDir;        // +1 / -1
        double cmdDeg = 0;         // turret angle we last sent
        double lastTarget = 0;     // same as cmdDeg (used to HOLD during a tag blip)
        double lastPos;            // servo position we last sent (telemetry)
        final ElapsedTime sinceBigMove = new ElapsedTime();

        AxonTurret(Servo servo, double centerPos, int servoDir) {
            this.servo = servo;
            this.centerPos = centerPos;
            this.servoDir = servoDir;
            this.lastPos = centerPos;
            // Axons use 500-2500 us for their full travel (the SDK default is narrower)
            if (servo instanceof PwmControl) {
                ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
        }

        void startSettle() { sinceBigMove.reset(); }

        /** Turret angle we commanded (deg, 0 = forward). */
        double getDeg() { return cmdDeg; }

        /** Servo travel (0-1) available toward + turret angles and toward - turret angles. */
        double roomPlus()  { return servoDir > 0 ? 1.0 - centerPos : centerPos; }
        double roomMinus() { return servoDir > 0 ? centerPos : 1.0 - centerPos; }

        /** Furthest RIGHT (+) the turret can go: TURRET_LIMIT_DEG, capped by the servo's end. */
        double maxDeg() {
            return Math.max(0, Math.min(TURRET_LIMIT_DEG, roomPlus() * SERVO_RANGE_DEG / SERVO_TO_TURRET - 2));
        }

        /** Furthest LEFT (-) the turret can go (a negative number). */
        double minDeg() {
            return -Math.max(0, Math.min(TURRET_LIMIT_DEG, roomMinus() * SERVO_RANGE_DEG / SERVO_TO_TURRET - 2));
        }

        boolean atLimit() { return cmdDeg >= maxDeg() - 1 || cmdDeg <= minDeg() + 1; }

        double degToPos(double deg) {
            return Range.clip(centerPos + servoDir * deg * SERVO_TO_TURRET / SERVO_RANGE_DEG, 0.0, 1.0);
        }

        /** Point at a turret angle. Returns 0 when settled, 999 while still swinging after a big move. */
        double driveTo(double targetDeg) {
            double t = Range.clip(wrap180(targetDeg), minDeg(), maxDeg());
            if (Math.abs(t - cmdDeg) > TURRET_BIG_MOVE_DEG) sinceBigMove.reset();
            cmdDeg = t;
            lastTarget = t;
            lastPos = degToPos(t);
            if (servo != null) servo.setPosition(lastPos);
            return (sinceBigMove.milliseconds() < TURRET_SETTLE_MS) ? 999 : 0;
        }

        void stop() { /* position servo holds by itself - nothing to do */ }
    }
}
