package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * Pollen flywheel test - uses ONLY "pollen_flywheel" (Expansion Hub motor 2),
 * so it runs with your current config.
 *
 * GAMEPAD 1
 *   A ............ stop
 *   X ............ POWER mode 0.5 (no encoder, no speed control)
 *   dpad down .... SPEED mode 1200 (the new idle speed)
 *   dpad left .... SPEED mode 1600 (old low speed)
 *   dpad up ...... SPEED mode 1880 (old high speed)
 *   Y ............ switch gains: OLD (300,0,0,50) <-> GENTLE (30,0,0,12)
 *
 * Watch "Measured speed" and "Amps" while it runs.
 */
@TeleOp(name = "Pollen Flywheel Test", group = "Test")
public class BasicTeleop_flywheel_p_test extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx fly = hardwareMap.get(DcMotorEx.class, "pollen_flywheel");
        fly.setDirection(DcMotor.Direction.FORWARD);
        fly.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean oldGains = true;
        fly.setVelocityPIDFCoefficients(300, 0, 0, 50);

        String mode = "STOPPED";
        double target = 0;
        boolean lastY = false;
        double minSeen = 0, maxSeen = 0;

        telemetry.addLine("Ready - press Play. Flywheel stays off until you press a button.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- choose a test ----
            if (gamepad1.a) {
                fly.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                fly.setVelocity(0);
                fly.setPower(0);
                mode = "STOPPED"; target = 0; minSeen = maxSeen = 0;
            }
            if (gamepad1.x) {
                fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                fly.setPower(0.5);
                mode = "POWER 0.5 (no speed control)"; target = 0; minSeen = maxSeen = 0;
            }
            if (gamepad1.dpad_down) { target = 1200; mode = "SPEED 1200"; minSeen = maxSeen = 0; }
            if (gamepad1.dpad_left) { target = 1600; mode = "SPEED 1600"; minSeen = maxSeen = 0; }
            if (gamepad1.dpad_up)   { target = 1880; mode = "SPEED 1880"; minSeen = maxSeen = 0; }

            if (gamepad1.y && !lastY) {
                oldGains = !oldGains;
                if (oldGains) fly.setVelocityPIDFCoefficients(300, 0, 0, 50);
                else          fly.setVelocityPIDFCoefficients(30, 0, 0, 12);
            }
            lastY = gamepad1.y;

            if (mode.startsWith("SPEED")) {
                fly.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                fly.setVelocity(target);
            }

            // ---- measure ----
            double v = fly.getVelocity();
            if (minSeen == 0 && maxSeen == 0) { minSeen = v; maxSeen = v; }
            minSeen = Math.min(minSeen, v);
            maxSeen = Math.max(maxSeen, v);

            telemetry.addData("Mode", mode);
            telemetry.addData("Gains", oldGains ? "OLD (300,0,0,50)  - Y to switch"
                    : "GENTLE (30,0,0,12) - Y to switch");
            telemetry.addData("Target speed", "%.0f", target);
            telemetry.addData("Measured speed", "%.0f", v);
            telemetry.addData("Lowest / highest seen", "%.0f / %.0f", minSeen, maxSeen);
            telemetry.addData("Amps", "%.2f", fly.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Power being sent", "%.2f", fly.getPower());
            telemetry.addData("Encoder position", fly.getCurrentPosition());
            telemetry.update();
        }
        fly.setPower(0);
    }
}
