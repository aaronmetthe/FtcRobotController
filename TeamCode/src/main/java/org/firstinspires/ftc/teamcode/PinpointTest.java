package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Pinpoint Test", group = "BioBuzz")
public class PinpointTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(0, 0, DistanceUnit.MM);  // placeholder; measure once mounted
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        waitForStart();
        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pos = pinpoint.getPosition();
            telemetry.addData("Status", pinpoint.getDeviceStatus());
            telemetry.addData("X pod raw", pinpoint.getEncoderX());
            telemetry.addData("Y pod raw", pinpoint.getEncoderY());
            telemetry.addData("X (in)", pos.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", pos.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", pos.getHeading(AngleUnit.DEGREES));
            telemetry.update();
        }
    }
}
