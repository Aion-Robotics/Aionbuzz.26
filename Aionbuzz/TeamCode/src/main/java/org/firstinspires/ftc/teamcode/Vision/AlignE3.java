package org.firstinspires.ftc.teamcode.Vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp
public class AlignE3 extends OpMode {

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    // Validado no teste físico: este sinal reduz o bearing observado.
    private static final double SINAL_GIRO = 1.0;
    private static final double MAX_GIRO_TESTE = 0.80;
    private static final double TOLERANCIA_BEARING = 2.0;
    private static final double TIMEOUT_GIRO_SEGUNDOS = 5.0;

    // Leitura observada quando a Hive está alinhada ao eixo de tiro.
    // bearing corrigido = bearing bruto + offset.
    private static final double OFFSET_BEARING_GRAUS = 2.20;

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private AprilTagProcessor processor;
    private VisionPortal visionPortal;
    private final ElapsedTime cronometroGiro = new ElapsedTime();

    private boolean giroAtivo;
    private boolean ultimoA;

    @Override
    public void init() {
        motorDir = hardwareMap.get(DcMotor.class, "motorDir");
        motorEsq = hardwareMap.get(DcMotor.class, "motorEsq");

        motorEsq.setDirection(DcMotorSimple.Direction.REVERSE);
        motorDir.setDirection(DcMotorSimple.Direction.FORWARD);
        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        processor = new AprilTagProcessor.Builder().build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(processor)
                .build();

        parar();
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("ETAPA 3 - GIRO AUTOMÁTICO APRILTAG");
        telemetry.addLine("A = ativa/desativa o giro");
        telemetry.addLine("Avanço e ré bloqueados");
        telemetry.addData("Potência máxima de giro", MAX_GIRO_TESTE);
        telemetry.addData("Offset bearing", OFFSET_BEARING_GRAUS);
        telemetry.update();
    }

    @Override
    public void start() {
        giroAtivo = false;
        ultimoA = false;
        cronometroGiro.reset();
        parar();
    }

    @Override
    public void loop() {
        processarBotao();

        if (giroAtivo && cronometroGiro.seconds() >= TIMEOUT_GIRO_SEGUNDOS) {
            giroAtivo = false;
            parar();
        }

        AprilTagDetection alvo = encontrarMelhorCluster();

        if (!giroAtivo) {
            parar();
            telemetry.addData("Modo", "PARADO");
        } else if (alvo == null || alvo.ftcPose == null) {
            parar();
            telemetry.addData("Modo", "SEM ALVO - PARADO");
        } else {
            double bearingBruto = alvo.ftcPose.bearing;
            double bearingCorrigido = corrigirBearing(bearingBruto);
            double giro = calcularGiro(bearingCorrigido);

            if (Math.abs(bearingCorrigido) <= TOLERANCIA_BEARING) {
                giro = 0.0;
                giroAtivo = false;
                parar();
                telemetry.addLine("Bearing corrigido dentro da tolerância");
            } else {
                aplicarGiro(giro);
            }

            telemetry.addData("Modo", "GIRO AUTOMÁTICO");
            telemetry.addData("Bearing bruto", "%.2f graus", bearingBruto);
            telemetry.addData("Offset bearing", "%.2f graus",
                    OFFSET_BEARING_GRAUS);
            telemetry.addData("Bearing corrigido", "%.2f graus",
                    bearingCorrigido);
            telemetry.addData("Range", "%.2f in", alvo.ftcPose.range);
            telemetry.addData("Giro aplicado", "%.3f", giro);
            telemetry.addData("Potência esquerda", "%.3f", giro);
            telemetry.addData("Potência direita", "%.3f", -giro);
        }

        telemetry.addData("Giro ativo", giroAtivo);
        telemetry.addData("Tempo de giro", "%.2f / %.2f s",
                cronometroGiro.seconds(), TIMEOUT_GIRO_SEGUNDOS);
        telemetry.addData("Avanço", "0.000 - BLOQUEADO");
        telemetry.update();
    }

    private void processarBotao() {
        if (gamepad1.a && !ultimoA) {
            giroAtivo = !giroAtivo;
            if (giroAtivo) {
                cronometroGiro.reset();
            } else {
                parar();
            }
        }
        ultimoA = gamepad1.a;
    }

    private double corrigirBearing(double bearingBruto) {
        return bearingBruto + OFFSET_BEARING_GRAUS;
    }

    private double calcularGiro(double bearingCorrigido) {
        double giroLogico = Range.clip(
                bearingCorrigido * 0.012,
                -MAX_GIRO_TESTE,
                MAX_GIRO_TESTE
        );
        return giroLogico * SINAL_GIRO;
    }

    private void aplicarGiro(double giro) {
        // Potência física desejada: esquerda = +giro, direita = -giro.
        // O motor esquerdo está configurado como REVERSE no SDK.
        motorEsq.setPower(Range.clip(-giro, -1.0, 1.0));
        motorDir.setPower(Range.clip(-giro, -1.0, 1.0));
    }

    private AprilTagDetection encontrarMelhorCluster() {
        List<AprilTagDetection> deteccoes = processor.getDetections();
        AprilTagDetection melhor = null;
        double menorRange = Double.POSITIVE_INFINITY;

        for (AprilTagDetection deteccao : deteccoes) {
            if (!(deteccao instanceof AprilTagClusterDetection)
                    || deteccao.ftcPose == null) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) deteccao;

            if (cluster.metadata == null
                    || Math.abs(deteccao.ftcPose.roll) >= 90.0) {
                continue;
            }

            if (deteccao.ftcPose.range < menorRange) {
                menorRange = deteccao.ftcPose.range;
                melhor = deteccao;
            }
        }

        return melhor;
    }

    private void parar() {
        motorEsq.setPower(0.0);
        motorDir.setPower(0.0);
    }

    @Override
    public void stop() {
        parar();
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
