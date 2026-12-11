package org.firstinspires.ftc.teamcode.Testes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class TesteAngulacaoServo extends OpMode{


        // Nome e direção iguais aos usados no Regional_teleop2 anexado.
        private static final String NOME_SERVO_ANGULACAO = "servoAngulacao";
        private static final Servo.Direction DIRECAO_SERVO = Servo.Direction.REVERSE;

        // Cópia fiel dos parâmetros do cálculo do TeleOp anexado.
        private static final double DENTES_SERVO = 19.0;
        private static final double DENTES_CAPUZ = 16.0;
        private static final double RELACAO_ENGRENAGEM = DENTES_SERVO / DENTES_CAPUZ;
        private static final double SENTIDO_ENGRENAGEM = 1.0;
        private static final double ANGULO_CAPUZ_ZERO = 5.0;
        private static final double ANGULO_SERVO_ZERO = 25.0;
        private static final double ANGULO_SERVO_MINIMO = 0.0;
        private static final double ANGULO_SERVO_MAXIMO = 300.0;
        private static final double POSICAO_MINIMA = 0.10;
        private static final double POSICAO_MAXIMA = 0.99;

        // Mesmos ângulos dos presets B/X encontrados no arquivo enviado.
        private static final double ANGULO_PRESET_B = 65.0;
        private static final double ANGULO_PRESET_X = 80.0;

        private static final double PASSO_ANGULO_GROSSO = 1.0;
        private static final double PASSO_ANGULO_FINO = 0.1;

        private Servo servoAngulacao;
        private double anguloCapuzAlvo = ANGULO_PRESET_B;
        private double anguloServoCalculado = Double.NaN;
        private double posicaoServoCalculada = Double.NaN;
        private boolean anguloValido;
        private String diagnostico = "Aguardando inicializacao";

        private boolean cimaAnterior;
        private boolean baixoAnterior;
        private boolean esquerdaAnterior;
        private boolean direitaAnterior;
        private boolean bAnterior;
        private boolean xAnterior;

        @Override
        public void init() {
            servoAngulacao = hardwareMap.get(
                    Servo.class, NOME_SERVO_ANGULACAO);
            servoAngulacao.setDirection(Servo.Direction.FORWARD);

            // Posiciona no ângulo inicial B apenas se a conversão estiver válida.
            aplicarAnguloAlvo();
            mostrarTelemetria();
        }

        @Override
        public void loop() {
            boolean cima = gamepad1.dpad_up;
            boolean baixo = gamepad1.dpad_down;
            boolean esquerda = gamepad1.dpad_left;
            boolean direita = gamepad1.dpad_right;
            boolean b = gamepad1.b;
            boolean x = gamepad1.x;

            boolean alterouAlvo = false;

            if (cima && !cimaAnterior) {
                anguloCapuzAlvo += PASSO_ANGULO_GROSSO;
                alterouAlvo = true;
            }
            if (baixo && !baixoAnterior) {
                anguloCapuzAlvo -= PASSO_ANGULO_GROSSO;
                alterouAlvo = true;
            }
            if (direita && !direitaAnterior) {
                anguloCapuzAlvo += PASSO_ANGULO_FINO;
                alterouAlvo = true;
            }
            if (esquerda && !esquerdaAnterior) {
                anguloCapuzAlvo -= PASSO_ANGULO_FINO;
                alterouAlvo = true;
            }

            // Botões B/X apenas carregam os valores atuais para facilitar
            // comparar/calibrar cada preset; não ligam o motor do Shooter aqui.
            if (b && !bAnterior) {
                anguloCapuzAlvo = ANGULO_PRESET_B;
                alterouAlvo = true;
            }
            if (x && !xAnterior) {
                anguloCapuzAlvo = ANGULO_PRESET_X;
                alterouAlvo = true;
            }

            if (alterouAlvo) {
                aplicarAnguloAlvo();
            }

            cimaAnterior = cima;
            baixoAnterior = baixo;
            esquerdaAnterior = esquerda;
            direitaAnterior = direita;
            bAnterior = b;
            xAnterior = x;

            mostrarTelemetria();
        }

        /**
         * Cópia da conversão do método calcularPosicaoServo() do TeleOp anexado.
         * Se o resultado não for válido, não envia uma nova posição ao servo.
         */
        private void aplicarAnguloAlvo() {
            anguloValido = false;
            anguloServoCalculado = Double.NaN;
            posicaoServoCalculada = Double.NaN;

            if (!Double.isFinite(anguloCapuzAlvo)
                    || !Double.isFinite(RELACAO_ENGRENAGEM)
                    || RELACAO_ENGRENAGEM <= 0.0
                    || !Double.isFinite(ANGULO_SERVO_MINIMO)
                    || !Double.isFinite(ANGULO_SERVO_MAXIMO)
                    || ANGULO_SERVO_MAXIMO <= ANGULO_SERVO_MINIMO
                    || !Double.isFinite(POSICAO_MINIMA)
                    || !Double.isFinite(POSICAO_MAXIMA)
                    || POSICAO_MINIMA < 0.0
                    || POSICAO_MAXIMA > 1.0
                    || POSICAO_MAXIMA <= POSICAO_MINIMA) {
                diagnostico = "INVALIDO: conferir constantes/limites";
                return;
            }

            double variacaoCapuz = anguloCapuzAlvo - ANGULO_CAPUZ_ZERO;
            anguloServoCalculado = ANGULO_SERVO_ZERO
                    + SENTIDO_ENGRENAGEM * variacaoCapuz / RELACAO_ENGRENAGEM;

            if (!Double.isFinite(anguloServoCalculado)) {
                diagnostico = "INVALIDO: ângulo calculado não finito";
                return;
            }

            if (anguloServoCalculado < ANGULO_SERVO_MINIMO
                    || anguloServoCalculado > ANGULO_SERVO_MAXIMO) {
                diagnostico = "INVALIDO: ângulo do servo fora dos limites";
                return;
            }

            double proporcao = (anguloServoCalculado - ANGULO_SERVO_MINIMO)
                    / (ANGULO_SERVO_MAXIMO - ANGULO_SERVO_MINIMO);
            double posicao = POSICAO_MINIMA
                    + proporcao * (POSICAO_MAXIMA - POSICAO_MINIMA);

            if (!Double.isFinite(posicao)) {
                diagnostico = "INVALIDO: posição normalizada não finita";
                return;
            }

            posicaoServoCalculada = Range.clip(
                    posicao, POSICAO_MINIMA, POSICAO_MAXIMA);
            servoAngulacao.setPosition(posicaoServoCalculada);
            anguloValido = true;
            diagnostico = "VÁLIDO: comando enviado ao servo";
        }

        private void mostrarTelemetria() {
            telemetry.addLine("TESTE ISOLADO — não aciona motor Shooter");
            telemetry.addData("Ângulo do capuz (copiar para ANGULACAO_B/X)",
                    "%.1f graus", anguloCapuzAlvo);
            telemetry.addData("Ângulo calculado do servo", "%.2f graus",
                    anguloServoCalculado);
            telemetry.addData("Posição normalizada calculada", "%.4f",
                    posicaoServoCalculada);
            telemetry.addData("Posição reportada pelo servo", "%.4f",
                    servoAngulacao.getPosition());
            telemetry.addData("Ângulo válido", anguloValido);
            telemetry.addData("Diagnóstico", diagnostico);
            telemetry.addLine("D-pad cima/baixo: +/-1 grau | esquerda/direita: +/-0,1 grau");
            telemetry.addLine("B carrega ângulo B atual | X carrega ângulo X atual");
            telemetry.update();
        }
    }