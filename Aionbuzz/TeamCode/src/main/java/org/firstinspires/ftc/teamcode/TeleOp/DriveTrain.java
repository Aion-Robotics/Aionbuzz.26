package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@TeleOp (name = "ArcadeDrive")
public class DriveTrain extends OpMode {
    private DcMotor motorDir, motorEsq, motorIntake;
    private static final double POTENCIA_MAXIMA = 0.5;
    private static final double TICKS_POR_VOLTA = 537.6;
    private static final double CIRCUNFERENCIA_RODA = (9.66 * Math.PI);

    @Override
    public void init(){
        initHardware();
        telemetry.addData("Status do Hardware", "Registrado");
    }

    @Override
    public void loop(){
        // Odometria
        double totalDistance = getCurrentDistance();
        telemetry.addData("Distance", "%.0f cm", totalDistance);

        dirigirRobo();
        controlarIntake();
    }

    private void initHardware(){
        // Registra os motores do Drive Train
        motorDir = hardwareMap.get(DcMotor.class, "motorDir");
        motorEsq = hardwareMap.get(DcMotor.class, "motorEsq");
        motorIntake = hardwareMap.get(DcMotor.class, "motorIntake");

        // Reverte o sentido de um dos motores da base
        motorDir.setDirection(DcMotor.Direction.REVERSE);
        motorIntake.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    private double getCurrentDistance() {
        int ticksDir = motorDir.getCurrentPosition();
        int ticksEsq = motorEsq.getCurrentPosition();

        double ticksPercorridos = (ticksDir + ticksEsq) / 2.0;
        double distancia = (ticksPercorridos / TICKS_POR_VOLTA) * CIRCUNFERENCIA_RODA;

        return  Math.round(distancia);
    }
    private void dirigirRobo(){
        double maximoAtual = POTENCIA_MAXIMA;

        // Recebe os valores dos analógicos do controle
        double eixoY = -gamepad1.left_stick_y;
        double eixoX = gamepad1.left_stick_x;

        // Se o botão LB é pressionado, os motores funcionam na capacidade máxima
        if (gamepad1.left_bumper)
            maximoAtual = 1.0;

        // Guarda as potências individuais de cada motor
        double movimentoEsq = Range.clip(eixoY + eixoX, -maximoAtual, maximoAtual);
        double movimentoDir = Range.clip(eixoY - eixoX, -maximoAtual, maximoAtual);

        motorDir.setPower(movimentoDir);
        motorEsq.setPower(movimentoEsq);
    }
    private void controlarIntake(){
        boolean intakeAndTransfer = gamepad1.right_bumper;

        double intakePower = intakeAndTransfer ? 1.0 : 0.0;

        motorIntake.setPower(intakePower);

        telemetry.addData("Status do Coletor",
                intakeAndTransfer ? "Funcionando" : "Parado");
    }
}