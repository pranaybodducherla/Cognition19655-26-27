package com.example.lib;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.ExtensionsKt;
import com.noahbres.meepmeep.core.entity.Entity;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.geom.Ellipse2D;
import java.awt.geom.RoundRectangle2D;
import java.awt.image.BufferedImage;

public class MeepMeepTesting {
    private static final int CANVAS = 900;
    private static final int FIELD_LEFT = 90;
    private static final int FIELD_TOP = 90;
    private static final int FIELD_SIZE = 720;
    private static final double PX_PER_INCH = FIELD_SIZE / 144.0;
    private static final int CENTER = CANVAS / 2;

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(CANVAS);
        ColorSchemeRedDark redStyle = new ColorSchemeRedDark();

        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setColorScheme(redStyle)
                .setDimensions(17.5, 17.5)
                .setConstraints(42, 36, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        // Red top BIOBUZZ concept: leave the wall, aim and fire, then park.
        bot.runAction(bot.getDrive().actionBuilder(new Pose2d(-63, 10, 0))
                .lineToX(-46)
                .turn(Math.toRadians(-20))
                .waitSeconds(2.85)
                .turn(Math.toRadians(138))
                .strafeTo(new Vector2d(-63, 42))
                .waitSeconds(0.25)
                .build());

        meepMeep.setBackground(makeBioBuzzField())
                .setTheme(redStyle)
                .setDarkMode(true)
                .setBackgroundAlpha(1.0f)
                .addEntity(bot)
                .addEntity(new PollenShotAnimation(meepMeep, bot))
                .start();
    }

    /** A polished schematic of the 2026-27 field, drawn in the standard 144-inch frame. */
    private static BufferedImage makeBioBuzzField() {
        BufferedImage image = new BufferedImage(CANVAS, CANVAS, BufferedImage.TYPE_INT_RGB);
        Graphics2D g = image.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_RENDERING, RenderingHints.VALUE_RENDER_QUALITY);

        g.setColor(new Color(12, 20, 24));
        g.fillRect(0, 0, CANVAS, CANVAS);
        g.setColor(new Color(20, 31, 35));
        g.fill(new RoundRectangle2D.Double(18, 18, CANVAS - 36, CANVAS - 36, 26, 26));

        // Alliance work areas outside opposite field edges.
        g.setColor(new Color(112, 34, 45));
        g.fillRoundRect(22, FIELD_TOP, FIELD_LEFT - 26, FIELD_SIZE, 14, 14);
        g.setColor(new Color(34, 66, 115));
        g.fillRoundRect(FIELD_LEFT + FIELD_SIZE + 4, FIELD_TOP,
                CANVAS - FIELD_LEFT - FIELD_SIZE - 26, FIELD_SIZE, 14, 14);
        g.setFont(new Font("SansSerif", Font.BOLD, 16));
        g.setColor(new Color(255, 210, 214));
        g.drawString("RED ALLIANCE", 20, 72);
        g.setColor(new Color(205, 224, 255));
        g.drawString("BLUE ALLIANCE", 744, 72);

        // Tiled field floor and grid.
        g.setColor(new Color(35, 48, 52));
        g.fillRect(FIELD_LEFT, FIELD_TOP, FIELD_SIZE, FIELD_SIZE);
        g.setStroke(new BasicStroke(1.2f));
        g.setColor(new Color(59, 75, 79));
        for (int i = 1; i < 12; i++) {
            int p = FIELD_LEFT + i * FIELD_SIZE / 12;
            g.drawLine(p, FIELD_TOP, p, FIELD_TOP + FIELD_SIZE);
            p = FIELD_TOP + i * FIELD_SIZE / 12;
            g.drawLine(FIELD_LEFT, p, FIELD_LEFT + FIELD_SIZE, p);
        }
        g.setStroke(new BasicStroke(5f));
        g.setColor(new Color(170, 187, 181));
        g.drawRect(FIELD_LEFT, FIELD_TOP, FIELD_SIZE, FIELD_SIZE);

        // Loading zones and gardens; schematic placement, not a field CAD drawing.
        g.setColor(new Color(224, 62, 75, 185));
        g.fill(new RoundRectangle2D.Double(FIELD_LEFT + 2, FIELD_TOP + 112, 58, 126, 10, 10));
        g.setColor(new Color(87, 151, 255, 185));
        g.fill(new RoundRectangle2D.Double(FIELD_LEFT + FIELD_SIZE - 60,
                FIELD_TOP + FIELD_SIZE - 238, 58, 126, 10, 10));
        g.setColor(new Color(241, 193, 54));
        g.fill(new RoundRectangle2D.Double(FIELD_LEFT + 25, FIELD_TOP + FIELD_SIZE - 54, 118, 28, 9, 9));
        g.setColor(new Color(241, 193, 54));
        g.fill(new RoundRectangle2D.Double(FIELD_LEFT + FIELD_SIZE - 143, FIELD_TOP + 26, 118, 28, 9, 9));

        // Center Hive frame and the two alliance cells.
        g.setStroke(new BasicStroke(9f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
        g.setColor(new Color(190, 204, 199));
        g.drawLine(340, 545, CENTER, 375);
        g.drawLine(CENTER, 375, 560, 545);
        g.drawLine(350, 520, 550, 520);
        g.setColor(new Color(223, 71, 84));
        g.fill(new RoundRectangle2D.Double(345, 392, 92, 68, 17, 17));
        g.setColor(new Color(67, 131, 232));
        g.fill(new RoundRectangle2D.Double(463, 392, 92, 68, 17, 17));
        g.setStroke(new BasicStroke(4f));
        g.setColor(new Color(255, 227, 143));
        g.draw(new RoundRectangle2D.Double(345, 392, 92, 68, 17, 17));
        g.draw(new RoundRectangle2D.Double(463, 392, 92, 68, 17, 17));
        g.setFont(new Font("SansSerif", Font.BOLD, 17));
        g.setColor(Color.WHITE);
        g.drawString("RED CELL", 354, 431);
        g.drawString("BLUE CELL", 469, 431);
        g.setFont(new Font("SansSerif", Font.BOLD, 24));
        g.setColor(new Color(255, 220, 128));
        g.drawString("BIOBUZZ HIVE", 363, 365);

        // Flower stations around the edges, represented as illuminated rings.
        drawFlower(g, 275, 148, new Color(221, 185, 69));
        drawFlower(g, 625, 270, new Color(221, 185, 69));
        drawFlower(g, 625, 630, new Color(221, 185, 69));
        drawFlower(g, 275, 752, new Color(221, 185, 69));

        // Scattered pollen markers add game context without obscuring the route.
        int[][] pollen = {{173, 300}, {190, 320}, {208, 340}, {225, 360},
                {305, 247}, {592, 210}, {214, 687}, {570, 680}, {671, 492}};
        for (int[] p : pollen) {
            g.setColor(new Color(255, 204, 67));
            g.fill(new Ellipse2D.Double(p[0] - 7, p[1] - 7, 14, 14));
            g.setColor(new Color(255, 239, 169));
            g.setStroke(new BasicStroke(2f));
            g.draw(new Ellipse2D.Double(p[0] - 7, p[1] - 7, 14, 14));
        }

        mark(g, -63, 10, new Color(255, 93, 102), "START");
        mark(g, -46, 10, new Color(255, 211, 89), "SHOOT");
        mark(g, -63, 42, new Color(113, 230, 164), "PARK");
        g.setFont(new Font("SansSerif", Font.BOLD, 18));
        g.setColor(new Color(227, 239, 233));
        g.drawString("BIOBUZZ  •  RED TOP AUTO", 310, 52);
        g.setFont(new Font("SansSerif", Font.PLAIN, 12));
        g.setColor(new Color(173, 194, 190));
        g.drawString("LEAVE  /  LAUNCH PRELOAD  /  LOADING-ZONE PARK", 278, 75);

        g.dispose();
        return image;
    }

    private static void drawFlower(Graphics2D g, int x, int y, Color color) {
        g.setColor(new Color(color.getRed(), color.getGreen(), color.getBlue(), 55));
        g.fill(new Ellipse2D.Double(x - 31, y - 31, 62, 62));
        g.setColor(color);
        g.setStroke(new BasicStroke(6f));
        g.draw(new Ellipse2D.Double(x - 22, y - 22, 44, 44));
        g.setColor(new Color(30, 42, 43));
        g.fill(new Ellipse2D.Double(x - 8, y - 8, 16, 16));
    }

    private static void mark(Graphics2D g, double x, double y, Color color, String label) {
        int px = (int) Math.round(CENTER + x * PX_PER_INCH);
        int py = (int) Math.round(CENTER - y * PX_PER_INCH);
        g.setColor(new Color(color.getRed(), color.getGreen(), color.getBlue(), 65));
        g.fill(new Ellipse2D.Double(px - 24, py - 24, 48, 48));
        g.setColor(color);
        g.setStroke(new BasicStroke(3f));
        g.draw(new Ellipse2D.Double(px - 12, py - 12, 24, 24));
        g.setFont(new Font("SansSerif", Font.BOLD, 13));
        g.drawString(label, px + 13, py - 10);
    }

    /** Animated pollen streaks appear during the simulated flywheel shot window. */
    private static final class PollenShotAnimation implements Entity {
        private static final double FIRST_SHOT_SECONDS = 2.15;
        private static final double SHOT_SPACING_SECONDS = 0.48;
        private static final double FLIGHT_SECONDS = 0.42;
        private static final int SHOT_COUNT = 4;

        private final MeepMeep meepMeep;
        private final RoadRunnerBotEntity bot;
        private long animationStartNanos;
        private int zIndex = 8;

        private PollenShotAnimation(MeepMeep meepMeep, RoadRunnerBotEntity bot) {
            this.meepMeep = meepMeep;
            this.bot = bot;
        }

        @Override
        public String getTag() {
            return "BIOBUZZ pollen shot animation";
        }

        @Override
        public int getZIndex() {
            return zIndex;
        }

        @Override
        public void setZIndex(int zIndex) {
            this.zIndex = zIndex;
        }

        @Override
        public MeepMeep getMeepMeep() {
            return meepMeep;
        }

        @Override
        public void update(long ignoredDeltaTime) {
            // Render uses a monotonic clock so the effect stays smooth at any frame rate.
        }

        @Override
        public void setCanvasDimensions(double width, double height) {
            // FieldUtil's conversion follows MeepMeep's current canvas scale.
        }

        @Override
        public void render(Graphics2D graphics, int width, int height) {
            if (animationStartNanos == 0) animationStartNanos = System.nanoTime();
            double elapsed = (System.nanoTime() - animationStartNanos) / 1_000_000_000.0;
            if (bot.getCurrentActionTimeline() != null) {
                double cycleDuration = bot.getCurrentActionTimeline().getDuration();
                if (cycleDuration > 0) elapsed %= cycleDuration;
            }
            Vector2d launch = new Vector2d(-46, 10);
            Vector2d target = new Vector2d(-14, -1.5);
            Vector2d launchPx = ExtensionsKt.toScreenCoord(launch);
            Vector2d targetPx = ExtensionsKt.toScreenCoord(target);
            double radius = Math.max(5.0, ExtensionsKt.scaleInToPixel(1.25));

            for (int shot = 0; shot < SHOT_COUNT; shot++) {
                double flightProgress = (elapsed - FIRST_SHOT_SECONDS
                        - shot * SHOT_SPACING_SECONDS) / FLIGHT_SECONDS;
                if (flightProgress < 0 || flightProgress > 1.25) continue;

                double p = Math.min(1.0, flightProgress);
                double x = launchPx.x + (targetPx.x - launchPx.x) * p;
                double y = launchPx.y + (targetPx.y - launchPx.y) * p;
                Graphics2D shotGraphics = (Graphics2D) graphics.create();
                shotGraphics.setRenderingHint(RenderingHints.KEY_ANTIALIASING,
                        RenderingHints.VALUE_ANTIALIAS_ON);

                if (p < 1.0) {
                    shotGraphics.setColor(new Color(255, 206, 69, 105));
                    shotGraphics.setStroke(new BasicStroke((float) Math.max(2.0, radius * 0.7),
                            BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
                    shotGraphics.drawLine((int) launchPx.x, (int) launchPx.y, (int) x, (int) y);
                    shotGraphics.setColor(new Color(255, 224, 112, 70));
                    shotGraphics.fill(new Ellipse2D.Double(x - radius * 1.8, y - radius * 1.8,
                            radius * 3.6, radius * 3.6));
                    shotGraphics.setColor(new Color(255, 235, 157));
                    shotGraphics.fill(new Ellipse2D.Double(x - radius, y - radius,
                            radius * 2, radius * 2));
                } else {
                    double flash = (1.25 - flightProgress) / 0.25;
                    double flashRadius = radius * (1.0 + Math.max(0.0, flash));
                    shotGraphics.setColor(new Color(255, 210, 87, 100));
                    shotGraphics.fill(new Ellipse2D.Double(targetPx.x - flashRadius * 2,
                            targetPx.y - flashRadius * 2, flashRadius * 4, flashRadius * 4));
                    shotGraphics.setColor(new Color(255, 244, 190, 220));
                    shotGraphics.fill(new Ellipse2D.Double(targetPx.x - radius * 0.8,
                            targetPx.y - radius * 0.8, radius * 1.6, radius * 1.6));
                }
                shotGraphics.dispose();
            }
        }
    }
}



