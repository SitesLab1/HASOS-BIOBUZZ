package com.example.meepmeep;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.core.entity.Entity;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.ActionEvent;
import com.noahbres.meepmeep.roadrunner.entity.ActionTimeline;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import javax.imageio.ImageIO;
import java.awt.AlphaComposite;
import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.Image;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;

public class MeepMeep {

    //O que mostrar: "SIDE" = RSide/BSide, "PARK" = RPark/BPark, "COMP" = RedComp/BlueComp
    private static final String MODO_PADRAO = "COMP";
    //(quem abre por linha de comando pode escolher com -Dmodo=SIDE)
    private static final String MODO = System.getProperty("modo", MODO_PADRAO);

    //Igual ao PEGAR_FLOWER do RedComp/BlueComp: false = estaciona logo depois do 2o tiro
    private static final boolean PEGAR_FLOWER = false;

    //Limites do robo de verdade (MecanumDrive.PARAMS), para o tempo da simulacao bater com o do robo.
    //Se mudar la, mude aqui: maxWheelVel, maxProfileAccel, maxAngVel, maxAngAccel
    private static final double REAL_VEL = 50;
    private static final double REAL_ACCEL = 50;
    private static final double REAL_ANG_VEL = Math.PI;
    private static final double REAL_ANG_ACCEL = Math.PI;

    //Cada aliança tem a sua conversão (Blue = Red girado 180°)
    interface Conversor {
        Pose2d de(double x, double y, double headingDeg);
    }

    private static Pose2d visualizerRed(double x, double y, double headingDeg) {
        return new Pose2d(y - 72, 72 - x, Math.toRadians(headingDeg - 90));
    }

    private static Pose2d visualizerBlue(double x, double y, double headingDeg) {
        return new Pose2d(72 - y, x - 72, Math.toRadians(headingDeg + 90));
    }

    // =====================================================================
    //  PLANO: monta a rota e guarda cada passo (andar, girar, atirar, ceifador,
    //  intake) para o painel mostrar o que esta acontecendo em cada momento.
    //  Tempos das acoes (iguais ao codigo do robo): tiro 4s, ceifador 0.4s
    // =====================================================================
    static final int MOVER = 0, GIRAR = 1, ESPERA = 2, INSTANTE = 3;

    static class Passo {
        int tipo;
        String texto;      //o que aparece no painel
        double dur;        //so para ESPERA
        String chave;      //"shooter" | "intake" | "ceifador" (ou null)
        boolean valor;     //estado novo (intake/ceifador)
        boolean mudaEstado;
        boolean paralelo;  //roda junto com o proximo trecho, nao ocupa tempo
    }

    static class Plano {
        TrajectoryActionBuilder b;
        final List<Passo> passos = new ArrayList<>();
        double heading;

        Plano(RoadRunnerBotEntity bot, Pose2d start) {
            b = bot.getDrive().actionBuilder(start);
            heading = start.heading.toDouble();
        }

        private Passo novo(int tipo, String texto) {
            Passo p = new Passo();
            p.tipo = tipo;
            p.texto = texto;
            passos.add(p);
            return p;
        }

        // strafeTo no codigo do robo (reta; so anda de lado se o heading nao estiver alinhado)
        Plano mover(Pose2d p) {
            b = b.strafeTo(p.position);
            novo(MOVER, "Andando");
            return this;
        }

        //curva suave ate o ponto, sem girar (splineToConstantHeading no codigo do robo)
        Plano curva(Pose2d p, double tangenteFinal) {
            b = b.splineToConstantHeading(p.position, tangenteFinal);
            novo(MOVER, "Andando em curva");
            return this;
        }

        //curva suave girando enquanto anda (splineToLinearHeading no codigo do robo)
        Plano curvaGirando(Pose2d p, double tangenteFinal) {
            b = b.splineToSplineHeading(p, tangenteFinal);
            novo(MOVER, "Andando em curva (girando)");
            return this;
        }

        Plano tangente(double t) {
            b = b.setTangent(t);
            return this;
        }

        Plano girar(Pose2d p) {
            double alvo = p.heading.toDouble();
            double d = alvo - heading;
            while (d > Math.PI) d -= 2 * Math.PI;
            while (d <= -Math.PI) d += 2 * Math.PI;
            b = b.turnTo(alvo);
            heading = alvo;
            novo(GIRAR, "Girando " + Math.round(Math.toDegrees(d)) + "°");
            return this;
        }

        Plano atirar(double seg) {
            b = b.waitSeconds(seg);
            Passo p = novo(ESPERA, "Atirando (shooter " + String.format("%.1f", seg) + "s)");
            p.dur = seg;
            p.chave = "shooter";
            return this;
        }

        //Ceifador desce/sobe enquanto o robo anda (afterTime(0, ceifador.ceifadorDown()))
        Plano ceifadorAndando(boolean baixo) {
            b = b.afterTime(0, new Action() {
                @Override
                public boolean run(TelemetryPacket packet) {
                    return false;
                }
            });
            Passo p = novo(INSTANTE, null);
            p.chave = "ceifador";
            p.valor = baixo;
            p.mudaEstado = true;
            p.paralelo = true;
            return this;
        }

        Plano ceifador(boolean baixo) {
            b = b.waitSeconds(0.4);
            Passo p = novo(ESPERA, baixo ? "Ceifador DESCENDO" : "Ceifador SUBINDO");
            p.dur = 0.4;
            p.chave = "ceifador";
            p.valor = baixo;
            p.mudaEstado = true;
            return this;
        }

        Plano intake(boolean ligado) {
            Passo p = novo(INSTANTE, ligado ? "Intake ligado" : "Intake desligado");
            p.chave = "intake";
            p.valor = ligado;
            p.mudaEstado = true;
            return this;
        }

        Plano esperar(String texto, double seg) {
            b = b.waitSeconds(seg);
            Passo p = novo(ESPERA, texto);
            p.dur = seg;
            return this;
        }

        Action build() {
            return b.build();
        }
    }

    //Trajeto Red/Blue Comp: os mesmos pontos para as duas alianças
    private static Plano trajeto(RoadRunnerBotEntity bot, Conversor v) {
        //Pose Inicial/Ponto de Partida
        Pose2d start = v.de(56, 8, -90);

        //Pontos
        Pose2d p1  = v.de(56, 16, 180);
        Pose2d p2  = v.de(56, 9, 180);
        Pose2d p3  = v.de(9, 9, 180);
        Pose2d p4a = v.de(24, 9, 180);
        Pose2d p4  = v.de(23.9, 22, 180);
        Pose2d p5  = v.de(23.9, 117.7, 90);
        Pose2d p6  = v.de(63, 117.55, 90);
        Pose2d p7  = v.de(63, 133, 90);
        Pose2d p8  = v.de(63, 117.93, 90);
        Pose2d p9  = v.de(48.5, 118, 90);
        Pose2d p10 = v.de(48.5, 128, 90);
        Pose2d p11 = v.de(46.8, 127, 100);
        Pose2d p12 = v.de(11.3, 106.55, -150);
        Pose2d p13 = v.de(9.1, 107, 180);

        Pose2d p14 = v.de(63, 110, 90);
        Pose2d p15 = v.de(9.1, 110, 180);

        //Igual ao RedComp/BlueComp
        Plano plano = new Plano(bot, start)
                .atirar(4)
                .mover(p1)                      //sai da parede de re
                .girar(p1)                      //gira longe da parede

                .mover(p2)
                .intake(true)
                .mover(p3)
                .esperar("Coletando (intake)", 1.5)
                .intake(false)
                .mover(p4a)                     //de re, reto (sem diagonal)
                .mover(p4)                      //lateral

                .girar(p5)

                .mover(p5)
                .mover(p6)
                .mover(p7)
                .atirar(4);                     //2o tiro: 8 polens

        if (PEGAR_FLOWER) {
            plano.mover(p8)
                    .ceifadorAndando(true)      //ceifador desce enquanto anda ate p9
                    .mover(p9)
                    .intake(true)
                    .mover(p10)

                    .girar(p11)
                    .mover(p11)
                    .intake(false)
                    .atirar(4)
                    .girar(p12)                 //gira para longe da flower
                    .ceifador(false)            //e so depois sobe
                    .mover(p12)
                    .girar(p13)
                    .mover(p13);
        } else {
            plano.mover(p14)                    //de re ate a altura do park
                    .girar(p15)
                    .mover(p15);
        }
        return plano;
    }

    //RSide/BSide: mesmos pontos do Pedro (x, y, heading em graus) do RSide.java
    private static Plano trajetoSide(RoadRunnerBotEntity bot, Conversor v) {
        Pose2d start       = v.de(60.0, 133.1619, 90);   //encostado na parede, deslizado 1,4" para longe da flower
        Pose2d path1       = v.de(60.0, 113.1131, 90);
        Pose2d point2Start = v.de(60.0, 113.1131, 180);
        Pose2d point2      = v.de(46.5952, 112.8554, 180);
        Pose2d point3Start = v.de(46.5952, 112.8554, 90);
        Pose2d point3      = v.de(46.6687, 128.4537, 90);
        Pose2d point4      = v.de(47.2613, 126.3053, 105.4223);
        Pose2d point5      = v.de(10.2604, 108.6079, -154.4384);

        //Igual ao RSide.java / BSide.java
        return new Plano(bot, start)
                .atirar(4)
                .mover(path1)
                .girar(point2Start)
                .mover(point2)
                .girar(point3Start)
                .ceifadorAndando(true)          //ceifador desce enquanto anda ate a flower
                .mover(point3)
                .girar(point4)
                .mover(point4)
                .atirar(4)
                .girar(point5)                  //gira para longe da flower
                .ceifador(false)                //e so depois sobe
                .mover(point5);
    }

    //RPark/BPark: atira 4s e vai ao park so com retas e giros de 90 graus
    private static double headingDe(double x1, double y1, double x2, double y2) {
        return Math.toDegrees(Math.atan2(y2 - y1, x2 - x1)) - 180;
    }

    private static double angulo(Pose2d de, Pose2d ate) {
        return Math.atan2(ate.position.y - de.position.y, ate.position.x - de.position.x);
    }

    private static Plano trajetoPark(RoadRunnerBotEntity bot, Conversor v) {
        Pose2d start = v.de(60, 8, -90);
        Pose2d pB    = v.de(28, 30, -50);
        Pose2d pT    = v.de(7, 116, -90);

        return new Plano(bot, start)
                .atirar(3.5)
                .esperar("Pausa do tiro (shooter gira, portinha fechada)", 0.5)
                .atirar(1.5)
                .tangente(angulo(start, pB))
                .curvaGirando(pB, angulo(pB, pT))
                .curvaGirando(pT, angulo(pB, pT));
    }

    // =====================================================================
    //  PAINEL: desenhado dentro da janela do Meep Meep, um por robo.
    //  Mostra o passo atual e o estado de shooter / intake / ceifador.
    // =====================================================================
    static class Painel implements Entity {
        static class Intervalo {
            double ini, fim;
            String texto, chave;
        }

        static class Mudanca {
            double t;
            String chave;
            boolean valor;
        }

        private final com.noahbres.meepmeep.MeepMeep meepMeep;
        private final RoadRunnerBotEntity bot;
        private final String nome;
        private final Color cor;
        private final boolean ladoEsquerdo;

        private final List<Intervalo> intervalos = new ArrayList<>();
        private final List<Mudanca> mudancas = new ArrayList<>();
        private boolean temTempos = false;
        private double duracao = 0;

        private Field campoTempo;
        private double relogioProprio = 0;

        Painel(com.noahbres.meepmeep.MeepMeep meepMeep, RoadRunnerBotEntity bot, Plano plano,
               String nome, Color cor, boolean ladoEsquerdo) {
            this.meepMeep = meepMeep;
            this.bot = bot;
            this.nome = nome;
            this.cor = cor;
            this.ladoEsquerdo = ladoEsquerdo;

            //Le o tempo da simulacao direto do robo (acompanha pausa, barra de tempo e loop)
            try {
                campoTempo = RoadRunnerBotEntity.class.getDeclaredField("trajectorySequenceElapsedTime");
                campoTempo.setAccessible(true);
            } catch (Exception e) {
                campoTempo = null; //usa relogio proprio
            }

            montarLinhaDoTempo(plano);
        }

        private void montarLinhaDoTempo(Plano plano) {
            ActionTimeline linha = bot.getCurrentActionTimeline();
            if (linha == null) return;
            duracao = linha.getDuration();
            System.out.println("TEMPO " + nome + ": " + String.format("%.2f", duracao) + " s");
            List<ActionEvent> eventos = linha.getEvents();
            for (ActionEvent ev : eventos) System.out.println("EVENTO " + nome + ": " + ev.getA() + " t=" + String.format("%.2f", ev.getTime()));

            //Andares seguidos (strafeTo, strafeTo) podem virar 1 so trajetoria no Road Runner.
            //Testa os dois jeitos de contar e usa o que bate com o numero real de eventos.
            int contaJunta = 0, contaSolta = 0;
            boolean emSequencia = false;
            for (Passo p : plano.passos) {
                if (p.tipo == MOVER) {
                    contaSolta++;
                    if (!emSequencia) contaJunta++;
                    emSequencia = true;
                } else if (p.tipo == GIRAR) {
                    contaJunta++;
                    contaSolta++;
                    emSequencia = false;
                } else {
                    emSequencia = false;
                }
            }
            boolean juntar;
            if (eventos.size() == contaJunta) juntar = true;
            else if (eventos.size() == contaSolta) juntar = false;
            else return; //nao bateu: painel mostra so o relogio

            double t = 0;
            int idx = 0;
            emSequencia = false;
            for (Passo p : plano.passos) {
                if (p.tipo == MOVER || p.tipo == GIRAR) {
                    boolean consome = p.tipo == GIRAR || !(juntar && emSequencia);
                    if (consome) {
                        ActionEvent ev = eventos.get(idx++);
                        Intervalo i = new Intervalo();
                        i.ini = ev.getTime();
                        i.fim = ev.getTime() + ev.getA().getDuration();
                        i.texto = p.texto;
                        intervalos.add(i);
                        t = i.fim;
                    }
                    emSequencia = p.tipo == MOVER;
                } else if (p.tipo == ESPERA) {
                    Intervalo i = new Intervalo();
                    i.ini = t;
                    i.fim = t + p.dur;
                    i.texto = p.texto;
                    i.chave = p.chave;
                    intervalos.add(i);
                    if (p.mudaEstado) addMudanca(t, p.chave, p.valor);
                    t += p.dur;
                    emSequencia = false;
                } else if (p.paralelo) { //roda em paralelo: nao ocupa tempo nem quebra a trajetoria
                    if ("aquecer".equals(p.chave)) {
                        Intervalo i = new Intervalo();
                        i.ini = t;
                        i.fim = t + p.dur;
                        i.chave = "aquecer";
                        intervalos.add(i);
                    } else if (p.mudaEstado) {
                        addMudanca(t, p.chave, p.valor);
                    }
                } else { //INSTANTE
                    addMudanca(t, p.chave, p.valor);
                    emSequencia = false;
                }
            }
            temTempos = true;
        }

        private void addMudanca(double t, String chave, boolean valor) {
            Mudanca m = new Mudanca();
            m.t = t;
            m.chave = chave;
            m.valor = valor;
            mudancas.add(m);
        }

        private double tempoAtual() {
            if (campoTempo != null) {
                try {
                    return campoTempo.getDouble(bot);
                } catch (Exception ignored) {
                }
            }
            return duracao > 0 ? relogioProprio % duracao : relogioProprio;
        }

        private boolean estado(String chave, double t) {
            boolean v = false;
            for (Mudanca m : mudancas) {
                if (m.chave.equals(chave) && m.t <= t) v = m.valor;
            }
            return v;
        }

        private boolean emIntervalo(String chave, double t) {
            for (Intervalo i : intervalos) {
                if (chave.equals(i.chave) && t >= i.ini && t < i.fim) return true;
            }
            return false;
        }

        @Override
        public void update(long deltaTime) {
            relogioProprio += deltaTime / 1e9;
        }

        @Override
        public void render(Graphics2D g, int canvasWidth, int canvasHeight) {
            double t = tempoAtual();

            String agora = "-";
            String depois = "-";
            if (temTempos) {
                List<Intervalo> visiveis = new ArrayList<>();
                for (Intervalo i : intervalos) if (i.texto != null) visiveis.add(i);
                for (int k = 0; k < visiveis.size(); k++) {
                    Intervalo i = visiveis.get(k);
                    if (t >= i.ini && t < i.fim) {
                        agora = i.texto;
                        if (k + 1 < visiveis.size()) depois = visiveis.get(k + 1).texto;
                        break;
                    }
                }
            }

            int w = 215, h = 134, x = ladoEsquerdo ? 8 : canvasWidth - 8 - w, y = 30;

            java.awt.Composite antes = g.getComposite();
            g.setComposite(AlphaComposite.getInstance(AlphaComposite.SRC_OVER, 0.78f));
            g.setColor(new Color(15, 15, 15));
            g.fillRoundRect(x, y, w, h, 8, 8);
            g.setComposite(antes);
            g.setColor(cor);
            g.fillRect(x, y + 6, 4, h - 12);

            int tx = x + 12, ty = y + 18;
            g.setFont(new Font("SansSerif", Font.BOLD, 13));
            g.setColor(cor);
            g.drawString(nome + "   " + String.format("%.1f", t) + " / " + String.format("%.1f", duracao) + " s", tx, ty);

            g.setFont(new Font("SansSerif", Font.PLAIN, 12));
            g.setColor(Color.WHITE);
            ty += 18;
            g.drawString("Agora: " + agora, tx, ty);
            g.setColor(new Color(170, 170, 170));
            ty += 16;
            g.drawString("Depois: " + depois, tx, ty);

            if (temTempos) {
                ty += 22;
                linha(g, tx, ty, "Shooter", emIntervalo("shooter", t), "ATIRANDO", "desligado", new Color(90, 220, 120));
                ty += 17;
                linha(g, tx, ty, "Intake", estado("intake", t), "LIGADO", "desligado", new Color(90, 220, 120));
                ty += 17;
                linha(g, tx, ty, "Ceifador", estado("ceifador", t), "EMBAIXO", "em cima", new Color(255, 170, 40));
            } else {
                ty += 22;
                g.setColor(new Color(255, 170, 40));
                g.drawString("(nao consegui casar os passos", tx, ty);
                g.drawString(" com a simulacao; so o relogio)", tx, ty + 16);
            }
        }

        private void linha(Graphics2D g, int x, int y, String nome, boolean ligado,
                           String textoOn, String textoOff, Color corOn) {
            g.setColor(new Color(200, 200, 200));
            g.drawString(nome, x, y);
            g.setColor(ligado ? corOn : new Color(120, 120, 120));
            g.fillOval(x + 70, y - 10, 11, 11);
            g.drawString(ligado ? textoOn : textoOff, x + 88, y);
        }

        @Override public String getTag() { return "PAINEL_ACOES"; }
        @Override public int getZIndex() { return 100000; }   //sempre por cima
        @Override public void setZIndex(int i) { }
        @Override public com.noahbres.meepmeep.MeepMeep getMeepMeep() { return meepMeep; }
        @Override public void setCanvasDimensions(double w, double h) { }
    }

    //Tamanho da janela (px). A arena e quadrada: usa 85% da altura da tela, para caber inteira.
    //Se ainda ficar grande/pequena, troque por um numero fixo, ex.: return 600;
    private static int tamanhoJanela() {
        int alturaTela = java.awt.Toolkit.getDefaultToolkit().getScreenSize().height;
        return Math.max(400, (int) (alturaTela * 0.85));
    }

    public static void main(String[] args) throws IOException {
        Image campo = ImageIO.read(new File("C:/Users/elain/Downloads/HASOS/Mapa Biobuzz.jpg"));
        com.noahbres.meepmeep.MeepMeep meepMeep = new com.noahbres.meepmeep.MeepMeep(tamanhoJanela());

        RoadRunnerBotEntity botRed = new DefaultBotBuilder(meepMeep)
                .setConstraints(REAL_VEL, REAL_ACCEL, REAL_ANG_VEL, REAL_ANG_ACCEL, 15)
                .setDimensions(16, 16)
                .setColorScheme(new ColorSchemeRedDark())
                .build();

        RoadRunnerBotEntity botBlue = new DefaultBotBuilder(meepMeep)
                .setConstraints(REAL_VEL, REAL_ACCEL, REAL_ANG_VEL, REAL_ANG_ACCEL, 15)
                .setDimensions(16, 16)
                .setColorScheme(new ColorSchemeBlueDark())
                .build();

        meepMeep.setBackground(campo)
                .setDarkMode(true)
                .setBackgroundAlpha(1f);

        Plano planoRed;
        Plano planoBlue;
        if (MODO.equals("SIDE")) {
            planoRed = trajetoSide(botRed, MeepMeep::visualizerRed);
            planoBlue = trajetoSide(botBlue, MeepMeep::visualizerBlue);
        } else if (MODO.equals("PARK")) {
            planoRed = trajetoPark(botRed, MeepMeep::visualizerRed);
            planoBlue = trajetoPark(botBlue, MeepMeep::visualizerBlue);
        } else {
            planoRed = trajeto(botRed, MeepMeep::visualizerRed);
            planoBlue = trajeto(botBlue, MeepMeep::visualizerBlue);
        }
        botRed.runAction(planoRed.build());
        botBlue.runAction(planoBlue.build());

        meepMeep.addEntity(botRed).addEntity(botBlue);
        meepMeep.addEntity(new Painel(meepMeep, botRed, planoRed, "VERMELHO", new Color(235, 70, 70), true));
        meepMeep.addEntity(new Painel(meepMeep, botBlue, planoBlue, "AZUL", new Color(80, 130, 245), false));
        meepMeep.start();
    }
}
