package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Repository.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Repository.Movimentacao;
import org.firstinspires.ftc.teamcode.Repository.ShooterController;

@Disabled
@TeleOp(name = "TestTeleOp", group = "TeleOp")
public class TeleOp_Draft extends OpMode {
    Movimentacao drive;
    IntakeTransferController coletor;
    ShooterController shooter;

    @Override
    public void init() {
        // Inicializa as instâncias
        drive = new Movimentacao(hardwareMap);
        shooter = new ShooterController(hardwareMap);
        coletor = new IntakeTransferController(hardwareMap);
    }
    @Override
    public void start(){
        shooter.start();
    }

    @Override
    public void loop() {
        // Recebe os valores dos analógicos do controle
        double eixoY = -gamepad1.left_stick_y;
        double eixoX = gamepad1.left_stick_x;

        // Atribui as potências aos motores
        drive.dirigirArcade(eixoY, eixoX);

        // Caso o RB seja pressionado, o shooter é ativado
        if (gamepad1.right_bumper)
            ativarIntakeTransfer();
        else
            pararColetor();

        if  (gamepad1.right_trigger_pressed)
            ligarShooter();
        else
            shooter.parar();
    }
    @Override
    public void stop(){
        finalizar();
    }

    private void ativarIntakeTransfer(){
        coletor.ligarIntake();
        coletor.ligarTransfer();
    }
    private void pararColetor(){
        coletor.parar();
    }
    private void ligarShooter() {
        shooter.update();
    }
    private void finalizar(){
        drive.parar();
        shooter.parar();
        coletor.parar();
    }
}

