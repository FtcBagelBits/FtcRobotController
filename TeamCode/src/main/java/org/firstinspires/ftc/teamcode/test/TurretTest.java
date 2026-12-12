package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pollen.PollenConfig;

/*
 * TurretTest ("Calibration Turret")
 *
 * Turns ONE turret left and right. Nothing else on the robot is used, so the turret can be the
 * only thing plugged into the Control Hub.
 *
 * Setup:
 *   In the Driver Station robot configuration, name the turret's port "turret" (or change
 *   TURRET_NAME below). The OpMode works with any of these, and says which one it found:
 *     - a Motor             (any motor type; encoder cable optional)
 *     - a Continuous Rotation Servo
 *     - a Servo             (a normal servo that goes to positions 0.0 - 1.0)
 *
 * Servo range: positions always go from 0.0 to 1.0, but the code decides how far 0.0 and 1.0
 * turn the servo. STANDARD sends 600-2400 microsecond pulses (the SDK default for "Servo").
 * WIDE sends 500-2500, which is the full range of goBILDA 2000 series and REV Smart Robot
 * Servos, so the turret turns farther. WIDE is the default; switch to STANDARD if the servo
 * buzzes or strains at the ends.
 *
 * Controls after START (gamepad 1). Every one of these works, so the team can try them all and
 * pick the one that feels best for the match TeleOp:
 *   D-pad LEFT / RIGHT  -> hold to turn slowly (half of Turret speed)
 *   L1 / R1 bumpers     -> hold to turn at Turret speed
 *   Right stick left/right -> push farther to turn faster (up to Turret speed)
 *   Touchpad            -> slide a finger left or right of the middle (farther = faster)
 *   Triangle            -> motor only: call this spot zero (resets the encoder count)
 * If two are pressed at once, the first one in this list wins.
 *
 * INIT menu: D-pad UP/DOWN selects a row, LEFT/RIGHT edits it, Triangle restores defaults.
 * The turret never moves during INIT.
 *
 * Motor safety: if the turret is told to turn but the encoder shows it is not moving for
 * STALL_SECONDS (it hit something), power is cut until every turret control is let go.
 * This only works once the encoder has counted (no encoder cable = no stall check).
 */
@Disabled // v65: the turret is zip-tied. Do not enable this while it is: it would strain the servo.
@TeleOp(name = "Calibration Turret", group = "4 Calibration")
public class TurretTest extends OpMode {

    // ---- Names and limits ----
    private static final String TURRET_NAME = "turret";

    private static final double DEFAULT_SPEED = 0.30;   // 0.30 = 30% power: slow on purpose
    private static final double SPEED_STEP = 0.05;
    private static final double MIN_SPEED = 0.05;
    private static final double MAX_SPEED = 1.00;

    private static final double STICK_DEADZONE = 0.10;  // ignore tiny stick wobble
    private static final double STALL_SECONDS = 0.75;
    private static final double STALL_TICKS_PER_SEC = 5; // slower than this counts as "not moving"

    // Servo pulse ranges in microseconds: STANDARD is the SDK default, WIDE is the most servos accept
    private static final PwmControl.PwmRange STANDARD_RANGE = new PwmControl.PwmRange(600, 2400);
    private static final PwmControl.PwmRange WIDE_RANGE = new PwmControl.PwmRange(500, 2500);

    // A normal servo moves this far (out of 0.0 - 1.0) per second at speed 1.0.
    private static final double SERVO_TRAVEL_PER_SEC = 0.5;

    // ---- INIT settings (remembered until the Robot Controller app restarts) ----
    private static double rememberedSpeed = DEFAULT_SPEED;
    private static boolean rememberedReversed = false;
    private static boolean rememberedWide = true;
    private double speed;
    private boolean reversed;
    private boolean wide;                 // servo only: WIDE (500-2500) or STANDARD (600-2400)
    private int selectedRow = 0;          // 0 = speed, 1 = direction, 2 = servo range (servo only)

    // ---- The turret: exactly one of these is found ----
    private DcMotorEx motor;
    private CRServo crServo;
    private Servo servo;

    // ---- State ----
    private double servoPosition = 0.5;   // a normal servo starts from the middle
    private boolean servoStarted = false;
    private int lowestTicks, highestTicks;
    private boolean encoderHasCounted = false;
    private int lastTicks;
    private boolean stalled = false;
    private final ElapsedTime notMovingTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    // Used so holding a button only acts once, not every loop
    private boolean upWas, downWas, leftWas, rightWas, triangleWas;

    // 1. Runs once when the driver presses INIT
    @Override
    public void init() {
        // Try each kind of device. Only the one that matches the configuration is found.
        motor = hardwareMap.tryGet(DcMotorEx.class, TURRET_NAME);
        if (motor == null) crServo = hardwareMap.tryGet(CRServo.class, TURRET_NAME);
        if (motor == null && crServo == null) servo = hardwareMap.tryGet(Servo.class, TURRET_NAME);

        if (motor != null) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // hold still when let go
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);           // we set power directly
        } else if (crServo != null) {
            crServo.setPower(0);
        }

        speed = rememberedSpeed;
        reversed = rememberedReversed;
        wide = rememberedWide;
    }

    // The servo range row only exists for a normal servo
    private int rows() {
        return servo != null ? 3 : 2;
    }

    @Override
    public void init_loop() {
        // INIT menu: UP/DOWN picks a row, LEFT/RIGHT changes it, Triangle = defaults
        if (gamepad1.dpad_up && !upWas) selectedRow = (selectedRow + rows() - 1) % rows();
        if (gamepad1.dpad_down && !downWas) selectedRow = (selectedRow + 1) % rows();
        int change = 0;
        if (gamepad1.dpad_left && !leftWas) change = -1;
        if (gamepad1.dpad_right && !rightWas) change = +1;
        if (change != 0 && selectedRow == 0) speed = clamp(roundToStep(speed + change * SPEED_STEP), MIN_SPEED, MAX_SPEED);
        if (change != 0 && selectedRow == 1) reversed = !reversed;
        if (change != 0 && selectedRow == 2) wide = !wide;
        if (gamepad1.triangle && !triangleWas) {
            speed = DEFAULT_SPEED;
            reversed = false;
            wide = true;
        }
        rememberButtons();
        rememberedSpeed = speed;
        rememberedReversed = reversed;
        rememberedWide = wide;

        telemetry.addData("Build", PollenConfig.BUILD);
        telemetry.addData("Turret", foundText());
        if (!found()) {
            telemetry.addLine("No device named \"" + TURRET_NAME + "\" was found.");
            telemetry.addLine("Driver Hub: Configure Robot -> pick the port the turret is plugged into ->");
            telemetry.addLine("set it to Motor, Continuous Rotation Servo or Servo, name it " + TURRET_NAME + ", save, then INIT again.");
            return;
        }
        telemetry.addData((selectedRow == 0 ? "> " : "  ") + "Turret speed", "%.2f (+/- %.2f)", speed, SPEED_STEP);
        telemetry.addData((selectedRow == 1 ? "> " : "  ") + "Direction", reversed ? "REVERSED" : "NORMAL");
        if (servo != null) {
            telemetry.addData((selectedRow == 2 ? "> " : "  ") + "Servo range", rangeText());
        }
        telemetry.addData("Controls", "D-pad UP/DOWN selects; LEFT/RIGHT edits; Triangle = defaults");
        boolean isDefault = Math.abs(speed - DEFAULT_SPEED) < 1e-9 && !reversed && wide;
        telemetry.addData("Settings", isDefault ? "DEFAULTS" : "CHANGED - check before START");
        telemetry.addLine("If LEFT turns the turret right, set Direction to REVERSED.");
    }

    // 2. Runs once when the driver presses PLAY
    @Override
    public void start() {
        rememberButtons();
        // Set the servo's pulse range before its first position is sent (this does not move it)
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(wide ? WIDE_RANGE : STANDARD_RANGE);
        }
        if (motor != null) {
            lastTicks = motor.getCurrentPosition();
            lowestTicks = lastTicks;
            highestTicks = lastTicks;
        }
        notMovingTimer.reset();
        loopTimer.reset();
    }

    // 3. Main loop - runs over and over until STOP is pressed
    @Override
    public void loop() {
        double seconds = loopTimer.seconds();
        loopTimer.reset();

        if (!found()) {
            telemetry.addLine("No turret found. Press STOP, fix the configuration, then INIT again.");
            return;
        }

        // ---- Read the controls. Negative = left, positive = right. ----
        double turn = 0;
        String input = "none";
        if (gamepad1.dpad_left || gamepad1.dpad_right) {
            turn = (gamepad1.dpad_right ? 0.5 : -0.5);
            input = "D-pad (slow)";
        } else if (gamepad1.left_bumper || gamepad1.right_bumper) {
            turn = (gamepad1.right_bumper ? 1.0 : -1.0);
            input = "Bumpers";
        } else if (Math.abs(gamepad1.right_stick_x) > STICK_DEADZONE) {
            turn = gamepad1.right_stick_x;
            input = "Right stick";
        } else if (gamepad1.touchpad_finger_1 && Math.abs(gamepad1.touchpad_finger_1_x) > STICK_DEADZONE) {
            turn = clamp(gamepad1.touchpad_finger_1_x, -1, 1);
            input = "Touchpad";
        }
        if (reversed) turn = -turn;
        double power = turn * speed;

        // ---- Motor ----
        if (motor != null) {
            // Triangle: call this spot zero
            if (gamepad1.triangle && !triangleWas) {
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                lastTicks = 0;
                lowestTicks = 0;
                highestTicks = 0;
            }

            int ticks = motor.getCurrentPosition();
            if (ticks != lastTicks) encoderHasCounted = true;
            lastTicks = ticks;
            lowestTicks = Math.min(lowestTicks, ticks);
            highestTicks = Math.max(highestTicks, ticks);
            double ticksPerSec = motor.getVelocity();

            // Stall check: told to move, but the encoder says it is not moving
            boolean tryingToMove = power != 0;
            boolean moving = Math.abs(ticksPerSec) >= STALL_TICKS_PER_SEC;
            if (!tryingToMove) stalled = false;                 // let go = try again
            if (!tryingToMove || moving || !encoderHasCounted) notMovingTimer.reset();
            if (notMovingTimer.seconds() > STALL_SECONDS && !stalled) {
                stalled = true;
                gamepad1.rumble(300);
            }
            if (stalled) power = 0;

            motor.setPower(power);

            telemetry.addData("Turret", foundText());
            telemetry.addData("Input", input);
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Encoder", encoderHasCounted ? ticks + " ticks" : ticks + " ticks (no counts yet - encoder cable plugged in?)");
            telemetry.addData("Speed", "%.0f ticks/s", ticksPerSec);
            telemetry.addData("Range seen", "%d to %d ticks (Triangle = zero here)", lowestTicks, highestTicks);
            telemetry.addData("Motor current", "%.2f A", motor.getCurrent(CurrentUnit.AMPS));
            if (stalled) telemetry.addLine("NOT MOVING - power cut. Let go of the controls, check for a hard stop or caught wires.");
        }

        // ---- Continuous rotation servo ----
        if (crServo != null) {
            crServo.setPower(power);
            telemetry.addData("Turret", foundText());
            telemetry.addData("Input", input);
            telemetry.addData("Power", "%.2f", power);
        }

        // ---- Normal servo: move the target position a little each loop ----
        if (servo != null) {
            if (power != 0) {
                servoStarted = true;
                servoPosition = clamp(servoPosition + power * SERVO_TRAVEL_PER_SEC * seconds, 0, 1);
            }
            if (servoStarted) servo.setPosition(servoPosition);
            telemetry.addData("Turret", foundText());
            telemetry.addData("Input", input);
            telemetry.addData("Servo position", servoStarted ? String.format("%.3f (%.0f us)", servoPosition, pulseMicros(servoPosition))
                    : "not sent yet (first press moves it to 0.500, the middle)");
            telemetry.addData("Servo range", rangeText());
        }

        telemetry.addLine("Left/right: D-pad (slow), L1/R1, right stick, or touchpad");
        rememberButtons();
    }

    @Override
    public void stop() {
        if (motor != null) motor.setPower(0);
        if (crServo != null) crServo.setPower(0);
    }

    private boolean found() {
        return motor != null || crServo != null || servo != null;
    }

    private String foundText() {
        if (motor != null) return "Motor \"" + TURRET_NAME + "\"";
        if (crServo != null) return "Continuous rotation servo \"" + TURRET_NAME + "\"";
        if (servo != null) return "Servo \"" + TURRET_NAME + "\" (positions 0.0 - 1.0)";
        return "NOT FOUND";
    }

    private String rangeText() {
        if (!(servo instanceof PwmControl)) return "STANDARD (this servo cannot change range)";
        return wide ? "WIDE (500-2500 us)" : "STANDARD (600-2400 us)";
    }

    // The pulse the hub sends for a position: 0.0 = lower end of the range, 1.0 = upper end
    private double pulseMicros(double position) {
        PwmControl.PwmRange range = (servo instanceof PwmControl && wide) ? WIDE_RANGE : STANDARD_RANGE;
        return range.usPulseLower + position * (range.usPulseUpper - range.usPulseLower);
    }

    private void rememberButtons() {
        upWas = gamepad1.dpad_up;
        downWas = gamepad1.dpad_down;
        leftWas = gamepad1.dpad_left;
        rightWas = gamepad1.dpad_right;
        triangleWas = gamepad1.triangle;
    }

    // Keep the speed on exact 0.05 steps (adding 0.05 many times drifts a tiny bit otherwise)
    private static double roundToStep(double value) {
        return Math.round(value / SPEED_STEP) * SPEED_STEP;
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
