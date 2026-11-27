package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;               // PINPOINT
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;    // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit; // PINPOINT
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D; // PINPOINT


@TeleOp(name = "BasicTeleop 11-25-3-02 (Pinpoint)", group = "BioBuzz")
public class BasicTeleop_1125_302 extends LinearOpMode {   // must match the file name exactly

    private DcMotor back_left_motor;
    private DcMotor back_right_motor;
    private DcMotor front_left_motor;
    private DcMotor front_right_motor;
    private DcMotor top_fly_wheelleft;

    private CRServo launch_servo_0;
    private CRServo launch_servo_1;
    private GoBildaPinpointDriver pinpoint;                                // PINPOINT
    private DcMotor intake_motor;

    @Override
    public void runOpMode() {
        ElapsedTime launchTimer = new ElapsedTime();
        boolean isLaunching = false;
        int flipState = 0;

        back_left_motor = hardwareMap.get(DcMotor.class, "back_left_motor");
        back_right_motor = hardwareMap.get(DcMotor.class, "back_right_motor");
        front_left_motor = hardwareMap.get(DcMotor.class, "front_left_motor");
        front_right_motor = hardwareMap.get(DcMotor.class, "front_right_motor");
        top_fly_wheelleft = hardwareMap.get(DcMotor.class, "top_fly_wheelleft");

        launch_servo_0 = hardwareMap.get(CRServo.class, "launch_servo_0");
        launch_servo_1 = hardwareMap.get(CRServo.class, "launch_servo_1");
        intake_motor = hardwareMap.get(DcMotor.class, "intake_motor");
        // ---------- PINPOINT SETUP ----------
        // Use the same settings that worked in PinpointTest.
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);   // update after measuring pods on the robot
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();                    // robot must be sitting still during Init
        // ------------------------------------

        back_left_motor.setDirection(DcMotor.Direction.REVERSE);
        back_right_motor.setDirection(DcMotor.Direction.FORWARD);
        front_left_motor.setDirection(DcMotor.Direction.REVERSE);
        front_right_motor.setDirection(DcMotor.Direction.FORWARD);
        top_fly_wheelleft.setDirection(DcMotor.Direction.FORWARD);
        intake_motor.setDirection(DcMotor.Direction.FORWARD);

        launch_servo_0.setDirection(CRServo.Direction.FORWARD);
        launch_servo_1.setDirection(CRServo.Direction.REVERSE);

        back_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_left_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_right_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        ((DcMotorEx) top_fly_wheelleft).setVelocityPIDFCoefficients(300, 0, 0, 50);

        telemetry.addLine("Ready - press Play");
        telemetry.update();
        waitForStart();

        intake_motor.setPower(-1);   // INTAKE: full power forward from the start

        while (opModeIsActive()) {
            pinpoint.update();                        // PINPOINT: get fresh position every loop

// ---------- DRIVE (mecanum) ----------
            double y  = -gamepad1.left_stick_y;        // forward / back
            double x  =  gamepad1.left_stick_x * 1.1;  // strafe (1.1 makes up for slower strafing)
            double rx =  gamepad1.right_stick_x;       // turn

// Scale so no motor power goes past 1.0 while keeping the direction you asked for
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double front_left  = (y + x + rx) / denominator;
            double back_left   = (y - x + rx) / denominator;
            double front_right = (y - x - rx) / denominator;
            double back_right  = (y + x - rx) / denominator;

// Slow modes
            double speed = 1.0;
            if (gamepad1.left_bumper)  speed = 1.0 / 3;   // precision mode
            if (gamepad1.right_bumper) speed = 1.0 / 6;   // extra-slow mode

            front_left_motor.setPower(front_left * speed);
            front_right_motor.setPower(front_right * speed);
            back_left_motor.setPower(back_left * speed);
            back_right_motor.setPower(back_right * speed);

            // ---------- LAUNCHER ----------
            if (gamepad2.left_bumper && !isLaunching) {
                launch_servo_0.setPower(0.285);
                launch_servo_1.setPower(0.285);
                launchTimer.reset();
                isLaunching = true;
            }
            if (isLaunching && launchTimer.milliseconds() > 2400) {
                launch_servo_0.setPower(0);
                launch_servo_1.setPower(0);
                isLaunching = false;
            }
            if (gamepad2.dpad_down) {
                ((DcMotorEx) top_fly_wheelleft).setVelocity(1600);
            }
            if (gamepad2.dpad_up) {
                ((DcMotorEx) top_fly_wheelleft).setVelocity(1880);
            }

            // ---------- INTAKE ----------
            if (gamepad2.cross) {          // Cross (X) = reverse
                intake_motor.setPower(-1);
            }
            if (gamepad2.triangle) {       // Triangle = forward again
                intake_motor.setPower(1);
            }

            // ---------- PINPOINT RESET ----------
            // Press BACK on gamepad 1 to zero position. Only while the robot is still.
            if (gamepad1.back) {
                pinpoint.resetPosAndIMU();
            }

            // ---------- TELEMETRY ----------
            Pose2D pos = pinpoint.getPosition();      // PINPOINT
            telemetry.addData("X (in)", "%.1f", pos.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", "%.1f", pos.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.1f", pos.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Intake power", intake_motor.getPower());
            telemetry.addData("Flywheel vel", ((DcMotorEx) top_fly_wheelleft).getVelocity());
            telemetry.addData("Launching", isLaunching);
            telemetry.addData("Enc FL / FR", "%d / %d",
                    front_left_motor.getCurrentPosition(), front_right_motor.getCurrentPosition());
            telemetry.addData("Enc BL / BR", "%d / %d",
                    back_left_motor.getCurrentPosition(), back_right_motor.getCurrentPosition());
            telemetry.update();
        }
    }
}

