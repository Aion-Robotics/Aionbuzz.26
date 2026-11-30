package org.firstinspires.ftc.teamcode.Vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;


@TeleOp
public class AlignE2 extends OpMode {
    private AprilTagProcessor processor;
    private VisionPortal visionPortal;

    @Override
    public void init() {
        processor = new AprilTagProcessor.Builder().build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(processor)
                .build();

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("ETAPA 2 - VISÃO APRILTAG");
        telemetry.addLine("Nenhum motor será acionado");
        telemetry.update();
    }

    @Override
    public void loop() {
        List<AprilTagDetection> deteccoes = processor.getDetections();

        telemetry.addData("Detecções", deteccoes.size());

        for (int i = 0; i < deteccoes.size(); i++) {
            AprilTagDetection deteccao = deteccoes.get(i);

            // O índice fica na legenda; somente doubles vão para %.2f.
            telemetry.addData(
                    "Tag " + i + " pose",
                    "bearing=%.2f range=%.2f roll=%.2f",
                    deteccao.ftcPose == null
                            ? 0.0 : deteccao.ftcPose.bearing,
                    deteccao.ftcPose == null
                            ? 0.0 : deteccao.ftcPose.range,
                    deteccao.ftcPose == null
                            ? 0.0 : deteccao.ftcPose.roll
            );

            if (deteccao instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) deteccao;

                telemetry.addData(
                        "Tag " + i + " tipo",
                        "CLUSTER | metadata=%s",
                        cluster.metadata == null
                                ? "null"
                                : cluster.metadata.name
                );
            } else {
                telemetry.addData(
                        "Tag " + i + " tipo",
                        "NÃO É CLUSTER"
                );
            }
        }

        telemetry.addLine("Observe bearing e range sem mover o robô");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
