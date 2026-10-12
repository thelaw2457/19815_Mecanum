package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

@TeleOp(name = "Webcam Test", group = "Concept")
public class GobildaCameraTest extends LinearOpMode {
    private VisionPortal visionPortal;

    @Override
    public void runOpMode() {
        // Initialize the webcam hardware map name
        WebcamName goBildaCamera = hardwareMap.get(WebcamName.class, "Webcam 1");

        // Build the VisionPortal, adding processors (like AprilTag or ColorBlob) if needed
        visionPortal = new VisionPortal.Builder()
                .setCamera(goBildaCamera)
                // .addProcessor(myVisionProcessor) // Add your OpenCV processor here
                .build( );

        teleopVisionStatus();

        waitForStart();

        while (opModeIsActive()) {
            // Your runtime code here
            telemetry.update();
        }

        visionPortal.close();
    }

    private void teleopVisionStatus() {
        telemetry.addData("Vision Portal Status", visionPortal.getCameraState());
        telemetry.update();
    }
}