package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class TeleOpMove extends OpMode {
    RobotHardware drive;
    RobotHardware.Config config;
    @Override
    public void init(){
        drive = new RobotHardware(hardwareMap);
        config = RobotHardware.Config.defaults();
    }
    @Override
    public void loop(){
        double potenciaMaxima = config.potenciaMaxima;

        double eixoY = - gamepad1.left_stick_y;
        double eixoX = gamepad1.left_stick_x;

        if (gamepad1.left_bumper)
            potenciaMaxima = 1.0;

        drive.dirigir(eixoY, eixoX, potenciaMaxima);

        if (gamepad1.right_bumper)
            drive.ligarIntake();
        else drive.pararIntake();
    }
    @Override
    public void stop(){
        drive.pararTudo();
    }
}
