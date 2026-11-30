package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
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

        driveRobot();
        runIntakeControl();
    }

    private void initHardware(){
        // Registra os motores do Drive Train
        motorDir = hardwareMap.get(DcMotor.class, "motorDir");
        motorEsq = hardwareMap.get(DcMotor.class, "motorEsq");
        motorIntake = hardwareMap.get(DcMotor.class, "motorIntake");

        // Reverte o sentido de um dos motores da base e do Intake
        motorDir.setDirection(DcMotor.Direction.REVERSE);
        motorIntake.setDirection(DcMotor.Direction.REVERSE);
    }
    private double getCurrentDistance() {
        int ticksDir = motorDir.getCurrentPosition();
        int ticksEsq = motorEsq.getCurrentPosition();

        double ticksPercorridos = (ticksDir + ticksEsq) / 2.0;
        double distancia = (ticksPercorridos / TICKS_POR_VOLTA) * CIRCUNFERENCIA_RODA;

        return  Math.round(distancia);
    }
    private void driveRobot(){
        DcMotor.ZeroPowerBehavior stateMotor;
        double currentMax = POTENCIA_MAXIMA;

        // Recebe os valores dos analógicos do controle
        double stickY = gamepad1.left_stick_x;
        double stickX = -gamepad1.left_stick_y;

        // Se o botão LB é pressionado, os motores funcionam na capacidade máxima
        if (gamepad1.left_bumper)
            currentMax = 1.0;

        // Guarda as potências individuais de cada motor
        double leftMove = Range.clip(stickY - stickX, -currentMax, currentMax);
        double rightMove = Range.clip(stickY + stickX, -currentMax, currentMax);

        motorDir.setPower(rightMove);
        motorEsq.setPower(leftMove);
    }
    private void runIntakeControl(){
        boolean intakeAndTransfer = gamepad1.right_bumper;

        double intakePower = intakeAndTransfer ? 1.0 : 0.0;

        motorIntake.setPower(intakePower);

        telemetry.addData("Status do Coletor",
                intakeAndTransfer ? "Funcionando" : "Parado");
    }
}