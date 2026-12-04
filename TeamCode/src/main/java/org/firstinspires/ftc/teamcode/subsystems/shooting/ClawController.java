package org.firstinspires.ftc.teamcode.subsystems.shooting;
import com.qualcomm.robotcore.hardware.Servo;

public class ClawController {
    public static final double CLAW_OPEN = 0.62;
    public static final double CLAW_CLOSED = 0.3;
    public static final long CLAW_CLOSE_MS = 300L;

    private final Servo pollenClaw;
    private final Servo nectarClaw;


    private boolean active = false;
    private long startMs = 0L;

    public ClawController(Servo pollenClaw, Servo nectarClaw) {
        this.pollenClaw = pollenClaw;
        this.nectarClaw = nectarClaw;
        pollenClaw.setPosition(CLAW_OPEN);
        nectarClaw.setPosition(CLAW_OPEN);
    }

    public void trigger(long nowMs) {
        pollenClaw.setPosition(CLAW_CLOSED);
        nectarClaw.setPosition(CLAW_CLOSED);
        active = true;
        startMs = nowMs;
    }

    public void update(long nowMs) {
        if (active && nowMs >= startMs + CLAW_CLOSE_MS) {
            pollenClaw.setPosition(CLAW_OPEN);
            nectarClaw.setPosition(CLAW_OPEN);
            active = false;
        }
    }
}