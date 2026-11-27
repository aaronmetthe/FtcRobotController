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
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;       // PINPOINT

// TEST FILE - drive motors removed.
// Hardware ports are set in the Robot Configuration on the Driver Hub, not in code:
//   intake_motor -> Control Hub, Motor port 0
@TeleOp(name = "Test 11-25 (no drive)", group = "BioBuzz")
public class test1125 extends LinearOpMode {   // must match the file name exactly

    private DcMotor top_fly_wheelleft;
    private DcMotor intake_motor;

    private CRServo launch_servo_0;
    private CRServo launch_servo_1;
    private GoBildaPinpointDriver pinpoint;                                // PINPOINT

    @Override
    public void runOpMode() {
        ElapsedTime launchTimer = new ElapsedTime();
        boolean isLaunching = false;

        top_fly_wheelleft = hardwareMap.get(DcMotor.class, "top_fly_wheelleft");
        intake_motor = hardwareMap.get(DcMotor.class, "intake_motor");

        launch_servo_0 = hardwareMap.get(CRServo.class, "launch_servo_0");
        launch_servo_1 = hardwareMap.get(CRServo.class, "launch_servo_1");

        // ---------- PINPOINT SETUP ----------
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);   // update after measuring pods on the robot
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();                    // robot must be sitting still during Init
        // ------------------------------------

        top_fly_wheelleft.setDirection(DcMotor.Direction.FORWARD);
        intake_motor.setDirection(DcMotor.Direction.FORWARD);

        launch_servo_0.setDirection(CRServo.Direction.FORWARD);
        launch_servo_1.setDirection(CRServo.Direction.REVERSE);

        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        ((DcMotorEx) top_fly_wheelleft).setVelocityPIDFCoefficients(300, 0, 0, 50);

        telemetry.addLine("Ready - press Play");
        telemetry.update();
        waitForStart();

        intake_motor.setPower(-1);   // INTAKE: full power from the start

        while (opModeIsActive()) {
            pinpoint.update();                        // PINPOINT: get fresh position every loop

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
            if (gamepad2.cross) {          // Cross (X)
                intake_motor.setPower(-1);
            }
            if (gamepad2.triangle) {       // Triangle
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
            telemetry.update();
        }
    }
}
