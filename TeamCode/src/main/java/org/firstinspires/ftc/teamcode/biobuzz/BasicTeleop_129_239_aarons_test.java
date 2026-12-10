package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;               // PINPOINT
import com.qualcomm.hardware.limelightvision.LLResult;                    // LIMELIGHT
import com.qualcomm.hardware.limelightvision.LLResultTypes;               // LIMELIGHT
import com.qualcomm.hardware.limelightvision.Limelight3A;                 // LIMELIGHT
import com.qualcomm.hardware.lynx.LynxModule;                             // faster loop
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;                       // AXON ENCODERS (4th wire)
import com.qualcomm.robotcore.hardware.CRServo;                           // AXON in CONTINUOUS mode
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

/*
 * BasicTeleop 12-9 AARON'S TEST  (built from BasicTeleop 12-8-5-17)
 *
 * 12-9 EVENING CHANGE - TURRETS ARE CONTINUOUS (CR) SERVOS + ENCODER
 *   The Axon Mode Test showed the turrets are in CONTINUOUS mode, so setPosition() was really
 *   "spin at this speed" - that's why they spun and twisted the wires. Now:
 *   - Each turret is a CRServo. The code reads its angle from the Axon's 4th (encoder) wire on
 *     an analog port, and drives it there with power (TURRET_KP), then stops.
 *   - Gearing 91:190 is built in (SERVO_TO_TURRET). Limit is TURRET_LIMIT_DEG each way.
 *   - SAFETY: if a turret goes RUNAWAY_DEG past its limit, power is cut and the Driver Station
 *     shows RUNAWAY. That almost always means the ENC_DIRECTION for that turret is backwards.
 *   DRIVER HUB CONFIG: turret ports = "Continuous Rotation Servo";
 *     pollen_turret_encoder = Analog Input on Control Hub analog port 1,
 *     nectar_turret_encoder = Analog Input on Control Hub analog port 2.
 *   ONE-TIME SETUP (see TURRET SETUP below the constants).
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
 *   Dpad up ........... intake + indexer FORWARD (indexer copies intake)
 *   Dpad down ......... intake + indexer REVERSE
 *   Dpad left ......... intake + indexer OFF (0 power). They also start OFF.
 *   Triangle / Cross .. AIM TRIM right / left 0.5 deg (fixes a constant aim offset)
 *
 * TURRETS: Axon servos in CONTINUOUS mode, steered by their encoder wires. 0 degrees = facing
 * forward (POLLEN_CENTER_RAW / NECTAR_CENTER_RAW). They don't move during Init;
 * at Play they go to forward. Each can turn TURRET_LIMIT_DEG either way from forward.
 *
 * FIRST TIME ON THE ROBOT: run it, spin the pollen flywheel at 1.0 (hold right bumper with no ball,
 * or point at a far target), read "Pollen top speed seen" on the Driver Station, and type that
 * number into POLLEN_FULL_TPS. The READY check depends on it.
 */
@TeleOp(name = "BasicTeleop 12-9 aarons test", group = "BioBuzz")
public class BasicTeleop_129_239_aarons_test extends LinearOpMode {   // must match the file name exactly

    // ======================= HARDWARE NAMES (must match robot config) =======================
    static final String POLLEN_FLYWHEEL   = "pollen_flywheel";       // Expansion motor 2
    static final String NECTAR_FLYWHEEL   = "nectar_flywheel";       // Expansion motor 3
    static final String INDEXER           = "indexer";               // Expansion motor 1
    static final String POLLEN_TURRET     = "pollen_turret_servo";   // Control servo 3 (Axon, CONTINUOUS mode)
    static final String NECTAR_TURRET     = "nectar_turret_servo";   // Control servo 4 (Axon, CONTINUOUS mode)
    // Turret ENCODERS - the 4th (feedback) wire of the SAME Axons, on analog ports
    static final String POLLEN_TURRET_ENC = "pollen_turret_encoder"; // Control Hub analog port 1
    static final String NECTAR_TURRET_ENC = "nectar_turret_encoder"; // Control Hub analog port 2
    static final String LAUNCH_GATE       = "launch_gate";           // Control servo 2
    static final String FLOWER_ARM_0      = "flower_arm_0";          // Control servo 0
    static final String FLOWER_ARM_1      = "flower_arm_1";          // Control servo 1

    // ======================= WHAT'S INSTALLED =======================
    // Flip to true once that hardware is on the robot, in the robot config, and working.
    // false = the code never touches it (safe even if it's missing from the robot config).
    static final boolean USE_PINPOINT        = true;  // Pinpoint odometry (X/Y/heading, Limelight correction, Back = reset)
    static final boolean USE_NECTAR          = false; // nectar flywheel + nectar turret AIMING.
    // When false, the nectar turret stays PARKED facing forward.

    // ======================= TUNE THESE =======================
    // ---- Turrets (Axon in CONTINUOUS mode + encoder wire) ----
    static final double TURRET_LIMIT_DEG     = 70;     // max TURRET turn EACH way from forward (wires!)
    static final double SERVO_TO_TURRET      = 190.0 / 91.0;  // = 2.09 servo turns per 1 turret turn
    // (turret gear 190 teeth / servo gear 91 teeth)
    static final double TURRET_KP            = 0.02;   // servo power per TURRET degree of error
    static final double TURRET_MAX_POWER     = 0.6;    // top turret speed (lower = gentler)
    static final double TURRET_MIN_POWER     = 0.2;    // Axon needs about this much to actually move (0.05 only buzzed).
    // If the turret wobbles back and forth around the target, lower to 0.15.
    static final double AIM_TOLERANCE_DEG    = 1.5;    // closer than this = stop pushing
    static final double RUNAWAY_DEG          = 20;     // this far PAST the limit = something's wrong, cut power
    // FAST SAFETY: while pushing with at least CHECK_POWER, every CHECK_MS the turret must have moved
    // the way it was pushed. Moved BACKWARDS or NOT AT ALL = cut power (shows a FAULT). Restart to clear.
    static final double CHECK_POWER          = 0.15;
    static final double CHECK_MS             = 300;

    // TURRET SETUP (once, robot on, Driver Station in INIT - turrets don't move in INIT):
    //  1. CENTER_RAW: the encoder "raw" reading when the turret points STRAIGHT AHEAD.
    //     (NaN = "wherever it sits at Play = 0".)
    //  2+3. The turret is too stiff to turn by hand, so run the "Turret Setup" OpMode instead.
    //     It moves the turret slowly with the dpad and TELLS you POWER_DIR, ENC_DIRECTION and CENTER_RAW.
    static final double POLLEN_CENTER_RAW    = Double.NaN;
    static final double NECTAR_CENTER_RAW    = Double.NaN;
    static final int    POLLEN_ENC_DIRECTION = -1;     // FLIPPED 12-9: it ran away CCW with 1.
    // If the turret now holds still but aims to the WRONG side (mirror image), change this back to 1
    // AND set POLLEN_POWER_DIR = -1.
    static final int    NECTAR_ENC_DIRECTION = 1;
    static final int    POLLEN_POWER_DIR     = 1;      // makes + power turn the turret RIGHT
    static final int    NECTAR_POWER_DIR     = 1;
    static final double POINTING_TOLERANCE_DEG = 3.0;  // "pointing at tag X" window (telemetry)
    static final int    AIM_SIGN             = 1;      // flip to -1 if turrets turn AWAY from tags
    // AIM TRIM: added to every aim (degrees, + = RIGHT). Fixes a constant offset from the camera
    // not pointing perfectly straight or sitting beside the turret. Find it live: gamepad 2
    // Triangle = trim RIGHT 0.5 deg, Cross = trim LEFT 0.5 deg. Then type the number shown
    // on the Driver Station ("Aim trim") in here so it sticks.
    static final double AIM_OFFSET_DEG       = 0.0;
    static final double AIM_TRIM_STEP        = 0.5;
    // INIT JOG (setup only, NOT in matches): during INIT, hold gamepad 1 Dpad LEFT / RIGHT to turn
    // the pollen turret so you can point it straight ahead and read "raw" for POLLEN_CENTER_RAW.
    static final double INIT_JOG_POWER       = 1.0;    // full speed (1.0 is the maximum)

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
    static final double[] DIST_IN            = {  24,  36,  48,  56,  60,  72,  96 };
    static final double[] POLLEN_POWER       = { 1.0, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0 };   // TUNE ON FIELD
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

    // Intake + indexer "forward" power. If dpad up runs it the WRONG way, change this to 1.0.
    static final double INTAKE_FORWARD       = -0.85;

    // PROGRAMMERS ONLY. true = gamepad 2 triggers change flywheel speed (to fill in the tables).
    // Square = back to automatic. MUST be false for matches.
    static final boolean TUNING_MODE         = false;

    // Which hive sides the code is allowed to aim at. The code picks the allowed side it sees best.
    static final boolean[] SIDE_ALLOWED      = {true, true, true, true};

    // Behaviour
    static final double LOST_TIMEOUT_SEC     = 1.5;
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

    private DcMotor back_left_motor, back_right_motor, front_left_motor, front_right_motor;
    private DcMotor intake_motor, indexer_motor;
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
        boolean isLaunching = false;
        int shotsQueued = 0;
        double lastGatePos = -1;

        boolean manualFlywheel = false;
        double pollenManual = POLLEN_POWER[POLLEN_POWER.length - 1];   // power, adjustable with triggers
        double nectarManual = NECTAR_SPEED[NECTAR_SPEED.length - 1];   // ticks/sec
        boolean lastLT = false, lastRT = false, lastLB = false;
        double aimTrim = AIM_OFFSET_DEG;        // live aim trim (gamepad 2 Triangle / Cross)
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
        pollenFlywheel    = hardwareMap.get(DcMotorEx.class, POLLEN_FLYWHEEL);
        if (USE_NECTAR) nectarFlywheel = hardwareMap.get(DcMotorEx.class, NECTAR_FLYWHEEL);
        launchGate        = hardwareMap.get(Servo.class, LAUNCH_GATE);
        flowerArm0        = hardwareMap.get(Servo.class, FLOWER_ARM_0);
        flowerArm1        = hardwareMap.get(Servo.class, FLOWER_ARM_1);
        pollenTurret = new AxonTurret("POLLEN", hardwareMap.get(CRServo.class, POLLEN_TURRET),
                hardwareMap.get(AnalogInput.class, POLLEN_TURRET_ENC), POLLEN_ENC_DIRECTION, POLLEN_POWER_DIR);
        nectarTurret = new AxonTurret("NECTAR", hardwareMap.get(CRServo.class, NECTAR_TURRET),
                hardwareMap.get(AnalogInput.class, NECTAR_TURRET_ENC), NECTAR_ENC_DIRECTION, NECTAR_POWER_DIR);
        pollenTurret.stop();    // CR servos: 0 power = stopped
        nectarTurret.stop();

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
        pollenFlywheel.setDirection(DcMotor.Direction.FORWARD);

        back_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        indexer_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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

        while (!isStarted() && !isStopRequested()) {
            // Turrets do NOT move in INIT - unless you HOLD gamepad 1 Dpad left/right (setup jog).
            double jog = gamepad1.dpad_right ? INIT_JOG_POWER : gamepad1.dpad_left ? -INIT_JOG_POWER : 0;
            pollenTurret.servo.setPower(jog * POLLEN_POWER_DIR);
            if (jog != 0) telemetry.addLine("JOGGING pollen turret (setup only - don't do this in a match)");
            telemetry.addLine("SETUP: hold gp1 Dpad L/R to point pollen STRAIGHT AHEAD, copy raw -> POLLEN_CENTER_RAW");
            pollenTurret.zeroToCenter(POLLEN_CENTER_RAW);
            nectarTurret.zeroToCenter(NECTAR_CENTER_RAW);
            telemetry.addLine("Turrets move to FORWARD when you press Play.");
            telemetry.addData("Pollen turret", "deg %.1f   raw %.1f%s", pollenTurret.getDeg(), pollenTurret.readRaw(),
                    Double.isNaN(POLLEN_CENTER_RAW) ? "  (POLLEN_CENTER_RAW not set)" : "");
            telemetry.addData("Nectar turret", "deg %.1f   raw %.1f%s", nectarTurret.getDeg(), nectarTurret.readRaw(),
                    Double.isNaN(NECTAR_CENTER_RAW) ? "  (NECTAR_CENTER_RAW not set)" : "");
            telemetry.addData("Battery", "%.2f V", readBatteryVoltage());
            telemetry.addData("POLLEN_FULL_TPS (measure it!)", "%.0f", POLLEN_FULL_TPS);
            telemetry.update();
        }
        sinceLastSeen.reset();
        gateClosedTimer.reset();
        pollenTurret.stop();     // make sure the INIT jog is off
        // Measure from the FIXED center at Play (a bump during INIT can't move "0")
        pollenTurret.zeroToCenter(POLLEN_CENTER_RAW);
        nectarTurret.zeroToCenter(NECTAR_CENTER_RAW);

        setIntake(0);    // INTAKE + INDEXER start OFF (0 power)

        while (opModeIsActive()) {
            if (USE_PINPOINT) pinpoint.update();
            pollenTurret.update();    // read the encoders FIRST - everything below uses the angle
            nectarTurret.update();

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
            if (tags != null && !tags.isEmpty()) {
                int bestSide = -1, bestCount = 0;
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
                    if (!isOnSide(tag.getFiducialId(), targetSide)) continue;
                    Pose3D tp = tag.getTargetPoseCameraSpace();
                    double distIn = tagDistIn(tag);
                    sideCount++;
                    sumX += tp.getPosition().x;
                    sumZ += tp.getPosition().z;
                    if (distIn < bestDistIn) { bestTag = tag; bestDistIn = distIn; }
                }
            }

            // ---------- AIM + AUTO SPEEDS ----------
            double targetBearing;                 // angle of the target from robot-forward
            double pollenAuto, nectarAuto;        // pollen = POWER, nectar = ticks/sec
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
                targetBearing = camTurretDeg + tx * AIM_SIGN + aimTrim;
                pollenAuto = lookup(aimDistIn, POLLEN_POWER, POLLEN_STEP_UP);
                nectarAuto = lookup(aimDistIn, NECTAR_SPEED, false);
            } else if (sinceLastSeen.seconds() < LOST_TIMEOUT_SEC) {
                targetBearing = Double.NaN;       // brief blip: turrets HOLD where they are
                pollenAuto = lastPollenAuto;      // and flywheels keep the last speed
                nectarAuto = lastNectarAuto;
                mode = "HOLD (lost briefly)";
            } else {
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
            boolean nectarAimed = Math.abs(nectarErr) <= POINTING_TOLERANCE_DEG;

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

            if (!isLaunching && shotsQueued > 0 && pollenReady
                    && gateClosedTimer.milliseconds() > GATE_RECOVER_MS) {
                isLaunching = true;
                launchTimer.reset();
                shotsQueued--;
            }
            if (isLaunching && launchTimer.milliseconds() > GATE_OPEN_MS) {
                isLaunching = false;
                gateClosedTimer.reset();
            }
            boolean dumping = gamepad2.right_bumper;           // hold = open, no checks
            if (dumping) gateClosedTimer.reset();               // recovery time starts after a dump too
            double gatePos = (isLaunching || dumping) ? GATE_OPEN : GATE_CLOSED;
            if (gatePos != lastGatePos) {                       // only send when it changes
                launchGate.setPosition(gatePos);
                lastGatePos = gatePos;
            }

            // ---------- INTAKE + INDEXER ----------
            if (gamepad2.dpad_up)   setIntake(INTAKE_FORWARD);
            if (gamepad2.dpad_down) setIntake(-INTAKE_FORWARD);
            if (gamepad2.dpad_left) setIntake(0);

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
                telemetry.addLine(String.format(">>> POLLEN POINTING AT TAG %d  (%s) <<<",
                        pointedTag.getFiducialId(), sideOf(pointedTag.getFiducialId())));
            } else if (pointedTag != null) {
                telemetry.addLine(String.format("Not on a tag - nearest is %d, %.1f deg %s",
                        pointedTag.getFiducialId(), Math.abs(pointedErr),
                        pointedErr > 0 ? "right" : "left"));
            } else {
                telemetry.addLine("No tags seen");
            }
            telemetry.addData("POLLEN READY", pollenReady ? "YES"
                    : String.format("no  (aim %s, speed %s)", pollenAimed ? "ok" : "turning",
                                    pollenAtSpeed ? "ok" : "low"));
            if (USE_NECTAR) telemetry.addData("NECTAR READY", nectarReady ? "YES" : "no");
            telemetry.addData("Shots queued", "%d%s", shotsQueued, dumping ? "   DUMPING (RB held)" : "");
            telemetry.addData("Aiming at", SIDE_NAMES[targetSide] + "  (chosen automatically)");
            telemetry.addData("Mode", mode);
            telemetry.addData("Aim trim", "%+.1f deg  (gp2 Triangle = right, Cross = left -> copy into AIM_OFFSET_DEG)", aimTrim);
            telemetry.addData("Distance", "%.1f in", lastDistIn);
            telemetry.addData("Pollen turret", "%.1f deg -> target %.1f  (power %.2f)%s", pollenTurret.getDeg(),
                    pollenTurret.lastTarget, pollenTurret.lastPower,
                    pollenTurret.fault != null ? "  STOPPED: " + pollenTurret.fault
                            : pollenTurret.atLimit() ? "  AT LIMIT" : "");
            if (USE_NECTAR) {
                telemetry.addData("Nectar turret", "%.1f deg -> target %.1f  (power %.2f)%s", nectarTurret.getDeg(),
                        nectarTurret.lastTarget, nectarTurret.lastPower,
                        nectarTurret.fault != null ? "  STOPPED: " + nectarTurret.fault
                                : nectarTurret.atLimit() ? "  AT LIMIT" : "");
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
            telemetry.addData("Launch gate", (isLaunching || dumping) ? "OPEN" : "closed");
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
            telemetry.addData("Intake / Indexer power", "%.2f / %.2f",
                    intake_motor.getPower(), indexer_motor.getPower());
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
        deg = deg % 360.0;
        if (deg > 180)   deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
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
        return Math.hypot(tp.getPosition().x, tp.getPosition().z) * M_TO_IN;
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
     * One Axon turret in CONTINUOUS mode, steered by its encoder (4th wire on an analog port).
     * The encoder reads 0-360 for ONE SERVO turn; we count wrap-arounds so it can track
     * more than one servo turn (the servo turns 2.09x per turret turn). update() every loop.
     */
    static class AxonTurret {
        final String name;
        final CRServo servo;
        final AnalogInput enc;
        final int encDir;          // +1/-1: makes the angle go UP when the turret turns RIGHT
        final int powerDir;        // +1/-1: makes + power turn the turret RIGHT
        double lastRaw;            // last encoder reading, 0-360
        double servoDeg;           // total SERVO degrees from center (can go past 360)
        double lastTarget = 0;     // turret angle we're driving to (telemetry + HOLD)
        double lastPower = 0;      // power sent last loop (telemetry)
        String fault = null;       // set = power is CUT until the OpMode restarts (reason shown on DS)
        int checkSign = 0;         // direction we're pushing for the movement check
        double checkStartDeg = 0;
        final ElapsedTime checkTimer = new ElapsedTime();

        AxonTurret(String name, CRServo servo, AnalogInput enc, int encDir, int powerDir) {
            this.name = name;
            this.servo = servo;
            this.enc = enc;
            this.encDir = encDir;
            this.powerDir = powerDir;
        }

        /** Encoder angle of the SERVO, 0-360. */
        double readRaw() {
            return enc.getVoltage() / enc.getMaxVoltage() * 360.0;
        }

        /**
         * Start measuring from a FIXED center reading. Works because the turret stays within
         * TURRET_LIMIT_DEG (70 turret = 146 servo degrees, under 180) of center.
         * centerRaw = NaN: wherever the turret is right now becomes 0.
         */
        void zeroToCenter(double centerRaw) {
            lastRaw = readRaw();
            servoDeg = Double.isNaN(centerRaw) ? 0 : wrap180((lastRaw - centerRaw) * encDir);
        }

        /** Call every loop: adds up encoder movement, including 360 -> 0 wrap-arounds. */
        void update() {
            double raw = readRaw();
            double delta = raw - lastRaw;
            if (delta > 180)  delta -= 360;
            if (delta < -180) delta += 360;
            servoDeg += delta * encDir;
            lastRaw = raw;
        }

        /** TURRET angle in degrees, 0 = forward, + = right. */
        double getDeg() {
            return servoDeg / SERVO_TO_TURRET;
        }

        boolean atLimit() {
            return Math.abs(getDeg()) >= TURRET_LIMIT_DEG - 1;
        }

        /** Drive toward a turret angle (clipped to the limit). Returns the error in degrees. */
        double driveTo(double targetDeg) {
            double t = Range.clip(wrap180(targetDeg), -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
            lastTarget = t;
            double now = getDeg();
            double err = t - now;
            double p = 0;
            if (Math.abs(err) > AIM_TOLERANCE_DEG) {
                p = TURRET_KP * err;
                if (Math.abs(p) < TURRET_MIN_POWER) p = Math.signum(p) * TURRET_MIN_POWER;
                p = Range.clip(p, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            }
            // never push further past a limit
            if (now >= TURRET_LIMIT_DEG && p > 0)  p = 0;
            if (now <= -TURRET_LIMIT_DEG && p < 0) p = 0;
            // FAST CHECK: pushing for CHECK_MS must move the turret the way we push.
            int sgn = Math.abs(p) >= CHECK_POWER ? (int) Math.signum(p) : 0;
            if (sgn != checkSign) {
                checkSign = sgn; checkStartDeg = now; checkTimer.reset();
            } else if (sgn != 0 && checkTimer.milliseconds() > CHECK_MS) {
                double moved = (now - checkStartDeg) * sgn;     // + = moved the way we pushed
                if (moved < -2 && fault == null)
                    fault = "MOVED BACKWARDS - run Turret Setup, fix " + name + "_POWER_DIR / _ENC_DIRECTION";
                else if (Math.abs(moved) < 0.5 && fault == null)
                    fault = "ENCODER NOT CHANGING - check " + name + " encoder port/name (or turret jammed)";
                checkStartDeg = now; checkTimer.reset();
            }
            // RUNAWAY backup: way past the limit = a direction setting is backwards.
            if (Math.abs(now) > TURRET_LIMIT_DEG + RUNAWAY_DEG && fault == null)
                fault = "PAST LIMIT - run Turret Setup, fix " + name + "_POWER_DIR / _ENC_DIRECTION";
            if (fault != null) p = 0;
            lastPower = p;
            servo.setPower(p * powerDir);
            return err;
        }

        void stop() {
            lastPower = 0;
            servo.setPower(0);
        }
    }
}
