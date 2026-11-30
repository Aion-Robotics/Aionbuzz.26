package org.firstinspires.ftc.teamcode.Vision;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;


@TeleOp
public class AlignE1 extends OpMode {


    private static final double POTENCIA_TESTE = 0.50;
    private static final double SINAL_AVANCO = -1.0;
    private static final double SINAL_GIRO = -1.0;

    private DcMotor motorDir;
    private DcMotor motorEsq;

    @Override
    public void init() {
        motorDir = hardwareMap.get(DcMotor.class, "motorDir");
        motorEsq = hardwareMap.get(DcMotor.class, "motorEsq");


        motorEsq.setDirection(DcMotorSimple.Direction.REVERSE);
        motorDir.setDirection(DcMotorSimple.Direction.FORWARD);

        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        parar();

        telemetry.addLine("ETAPA 1 - TESTE DA BASE");
        telemetry.addLine("D-pad cima: frente");
        telemetry.addLine("D-pad baixo: ré");
        telemetry.addLine("D-pad esquerda: giro anti-horário");
        telemetry.addLine("D-pad direita: giro horário");
        telemetry.addLine("B: parar");
        telemetry.addData("Potência limitada", POTENCIA_TESTE);
        telemetry.update();
    }

    @Override
    public void loop() {
        double comandoFrente = -gamepad1.left_stick_x;;
        double comandoGiro = -gamepad1.left_stick_y;

        double avanco = comandoFrente * POTENCIA_TESTE * SINAL_AVANCO;
        double giro = comandoGiro * POTENCIA_TESTE * SINAL_GIRO;

        if (gamepad1.b){
            avanco = 0.0;
            giro = 0.0;
        }

        double potenciaEsq = Range.clip(avanco + giro, -1.0, 1.0);
        double potenciaDir = Range.clip(avanco - giro, -1.0, 1.0);


        motorEsq.setPower(potenciaEsq);
        motorDir.setPower(potenciaDir);

        telemetry.addData("Avanço comandado", "%.2f", avanco);
        telemetry.addData("Giro comandado", "%.2f", giro);
        telemetry.addData("Potência motor esquerdo", "%.2f", potenciaEsq);
        telemetry.addData("Potência motor direito", "%.2f", potenciaDir);
        telemetry.addLine("B = PARADA IMEDIATA");
        telemetry.update();
    }

    private void parar() {
        motorEsq.setPower(0.0);
        motorDir.setPower(0.0);
    }

    @Override
    public void stop() {
        parar();
    }
}