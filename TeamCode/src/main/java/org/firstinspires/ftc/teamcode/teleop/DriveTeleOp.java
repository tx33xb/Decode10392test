package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.controllers.Controller;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.aiming.AutoHandoff;
import org.firstinspires.ftc.teamcode.aiming.FieldAim;
import org.firstinspires.ftc.teamcode.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.aiming.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooting.Flywheels;
import org.firstinspires.ftc.teamcode.shooting.Ramp;
import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.StorageCamera;
import org.firstinspires.ftc.teamcode.vision.TargetData;

import java.util.Locale;

/**
 * Field-centric mecanum drive with heading hold and line hold, plus the intake.
 * Heading and position come only from the Pinpoint odometry computer (and its own IMU); the Control Hub's
 * built-in IMU is never used. Pinpoint setup and the correction gains come from the Pedro autotune results
 * in {@link Constants}.
 *
 * GAMEPAD 1 (driver): driving, intake and flywheels
 * Left stick            : move in a straight line (forward = away from driver, regardless of robot heading)
 * Right stick left/right: turn left / right (heading is held when released)
 * Right stick click (R3): reset "forward" to the direction the robot is facing
 * Hold left trigger (L2): run intake forward (blocked while the storage camera sees it full)
 * Hold right trigger(R2): run intake backward
 * Y / △ Triangle        : flywheels on / off (they turn off by themselves 7 s after being turned on)
 * D-pad up / down       : flywheel speed +/- 50 RPM (starts at 3000, 0 to 4500)
 *
 * GAMEPAD 2 (operator): ramp and corner reset
 * Hold left bumper (L1) : ramp servo up (stays where it is when released)
 * Hold right bumper (R1): ramp servo down
 * Red / Blue TeleOps only (the turret always holds straight forward after START; no auto-aim):
 * Hold B / ○ Circle     : corner reset (fixes drift), after holding CORNER_RESET_HOLD_S: robot squarely in either
 *                         of the alliance's corners, back against the alliance wall, facing the other alliance.
 *                         Picks the closer corner, also resets field-centric "forward". 1 rumble = AUDIENCE, 2 = FAR
 *
 * Start: right after this alliance's auto (within AutoHandoff.MAX_AGE_S), TeleOp starts from where the auto left the
 * robot and its turret, so nothing has to be placed. Otherwise (practice without the auto) the robot must sit where
 * the auto parks it (FieldPoses.autoEnd) with the turret straight forward (Turret.START_DEG). Odometry then
 * always drives the aim.
 * Field-centric "forward" is always away from the alliance's drivers (toward the other alliance), whichever way the
 * robot faces at START. With USE_LIMELIGHT the Limelight only fixes small drift whenever an UP CELL is in
 * view. The turret
 * aims at the alliance's AUDIENCE CELL on the audience half of the field and its FAR CELL on the far half. It won't
 * move until the Turret measurements are filled in. Driving still uses the raw Pinpoint and is not affected.
 */
@TeleOp(name = "Drive TeleOp", group = "Competition")
public class DriveTeleOp extends OpMode {

    // ---------- Hardware ----------

    // Names must match the active robot configuration on the Driver Station.
    private static final String FRONT_LEFT_NAME  = "fl_motor";
    private static final String FRONT_RIGHT_NAME = "front_right_motor";
    private static final String BACK_LEFT_NAME   = "back_left_motor";
    private static final String BACK_RIGHT_NAME  = "back_right_motor";

    // Red / Blue: true = the Limelight fixes small odometry drift; false = odometry alone.
    public static boolean USE_LIMELIGHT = true;
    private static final String INTAKE_NAME      = "intake"; // Expansion Hub motor port 0
    // Pinpoint (Control Hub I2C bus 1) name, type, offsets and directions are read from
    // Constants.localizerConfig, so re-running the Pedro tuner and pasting the new Constants updates this too.

    // ---------- Driver input ----------

    // Stick travel ignored around center so a resting stick doesn't creep the robot.
    private static final double DEADZONE = 0.05;

    // Stick response curve: 1.0 = linear, 2.0 = squared (finer control at low speed).
    private static final double INPUT_EXPONENT = 2.0;

    // Left stick within this many degrees of straight forward/back/left/right snaps exactly onto it;
    // anything further off snaps to the nearest 45° diagonal. 45 removes diagonals entirely.
    // Line hold holds the snapped direction.
    private static final double STRAIGHT_SNAP_DEG = 30.0;

    // How far a trigger must be pressed to run the intake.
    private static final double INTAKE_TRIGGER_THRESHOLD = 0.1;

    // Rumble length (ms) when field-centric forward is reset.
    private static final int RESET_RUMBLE_MS = 200;

    // ---------- Drive output ----------

    // Compensates for mecanum strafing being weaker than driving forward: Pedro autotune's top speed forward vs
    // strafing (maxAchievable*Velocity), read from Constants so a re-tune updates it.
    private static final double STRAFE_MULTIPLIER = Constants.foresightConfig.maxAchievableForwardVelocity.get()
            / Constants.foresightConfig.maxAchievableStrafeVelocity.get();

    // Highest power any drive motor is given (1.0 = full power); the defense TeleOps raise it (maxPower()).
    private static final double MAX_POWER = 0.75;
    // Instance values from here on depend on maxPower(), so each TeleOp gets the same tuned corrections at its own
    // top speed. Set in the field initializers; maxPower() must only return a constant.
    @SuppressWarnings("OverridableMethodCallDuringObjectConstruction")
    private final double maxPower = maxPower();
    // The hand-tuned correction values below were tuned with a 0.5 power cap. Scaling them by this keeps the same
    // correction strength in real motor power at any cap.
    private final double TUNED_AT = 0.5 / maxPower;

    // ---------- Intake ----------

    // Intake motor power while a trigger is held (left = forward, right = backward).
    private static final double INTAKE_POWER = 0.9;

    // ---------- Heading hold ----------

    // Turn values below are before max-power scaling (actual motor power = value * maxPower).
    // Turn power per degree of error. Raise if the robot still rotates while driving, lower if it wobbles.
    // Pedro autotune headingFeedback (motor power per radian), read from Constants and turned into per degree.
    private final double HEADING_KP       =
            Math.toRadians(pedroGain(Constants.foresightConfig.headingFeedback.get())) / maxPower;
    // Turn power per deg/s of rotation, pushing against rotation the moment it starts (before error builds).
    // Raise if it overshoots/wobbles back and forth (e.g. as it stops); lower if it buzzes.
    private final double HEADING_KD       = 0.009 * TUNED_AT;
    // Extra turn power added whenever the error is outside the tolerance, to overcome wheel friction
    // so even a 1-2° error gets corrected instead of being too weak to move the robot.
    private final double HEADING_KS       = 0.06 * TUNED_AT;
    // Errors smaller than this (degrees) count as on target, so the robot doesn't buzz in place.
    private static final double HEADING_TOLERANCE = 0.5;
    // HEADING_KS fades in over this many degrees past the tolerance instead of kicking in all at once,
    // so small errors don't cause twitching.
    private static final double HEADING_KS_FADE = 1.5;
    // Most turn power heading hold may use to correct.
    private final double HEADING_MAX_TURN = 0.5 * TUNED_AT;
    // After the turn stick is released, the heading locks once the robot spins slower than this (deg/s),
    // so it locks where the robot actually stops instead of snapping back to where it was mid-turn.
    private static final double HEADING_LOCK_RATE = 15.0;
    // Lock anyway after this long (s), in case the robot keeps rotating (e.g. being pushed).
    private static final double HEADING_LOCK_TIMEOUT = 0.6;
    // When heading hold locks within this many degrees of 0°, 90°, 180° or -90°, it holds exactly that angle,
    // so the robot stays square to the field. 0 = always hold wherever the robot stopped.
    private static final double HEADING_SQUARE_SNAP_DEG = 5.0;
    // A small error that never goes away (e.g. the drivetrain always twisting one way) is added up over time and
    // pushed out within about this many seconds. Shorter = removes it faster, too short = wobble.
    private static final double HEADING_INTEGRAL_TIME = 0.5;
    // Most extra error (degrees) the added-up part may add.
    private static final double HEADING_MAX_INTEGRAL = 3.0;

    // ---------- Odometry corrections ----------

    // Spin damping: while the turn stick is released and heading hold isn't locked, turn power per deg/s
    // of rotation. Brakes a turn the moment you let go so heading hold locks quickly with nothing to undo,
    // and is the only rotation correction in No Heading Hold. Raise if it twists, lower if it shakes.
    // Before MAX_POWER scaling.
    private final double SPIN_DAMPING = 0.015 * TUNED_AT;

    // Line hold: while the left stick points one way, the robot is pulled back onto the straight line it
    // started on. Drive power per inch off the line, split into the robot's own forward and strafe directions
    // since strafing needs more power. Pedro autotune small-error translational gains (secondary, < 2.5 in, motor
    // power per inch), read from Constants. Lower both if it weaves.
    private final double LINE_KP_FORWARD =
            pedroGain(Constants.foresightConfig.forwardTranslational.get()) / maxPower;
    private final double LINE_KP_STRAFE  =
            pedroGain(Constants.foresightConfig.strafeTranslational.get()) / maxPower;
    // Most drive power line hold may use to correct, in each direction.
    private final double LINE_MAX_CORRECTION = 0.3 * TUNED_AT;
    // Line hold corrects where the robot will be this many seconds from now at its current sideways speed,
    // so it pushes back the moment a slide starts instead of waiting for the error to build up.
    // Raise if it still slides off before correcting, lower if it shakes side to side.
    private static final double LINE_LOOKAHEAD = 0.1;
    // After the left stick is released, line hold keeps working until the robot slows below this (in/s),
    // so it doesn't slide sideways while stopping.
    private static final double LINE_RELEASE_SPEED = 3.0;
    // LINE_LOOKAHEAD used while stopping. Longer = more braking of the sideways slide and less pulling back,
    // so the robot doesn't wiggle as it stops. Raise if it still wiggles sideways, lower if it stops off the line.
    private static final double LINE_STOP_LOOKAHEAD = 0.3;
    // A steady pull off the line (e.g. one side of the drivetrain stronger) leaves a small offset the gains alone
    // can't remove; it's added up over time and pushed out within about this many seconds.
    // Shorter = gets back onto the line faster, too short = weaves.
    private static final double LINE_INTEGRAL_TIME = 0.5;
    // Most extra error (in) the added-up part may add.
    private static final double LINE_MAX_INTEGRAL = 2.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake;
    private Flywheels flywheels; // null without turret1 / turret2 in the config
    private Ramp ramp;           // null without both ramp servos in the config
    private boolean lastFlywheelButton = false, lastRpmUp = false, lastRpmDown = false;
    // Flywheels turn themselves off this long (s) after the button turns them on.
    private static final double FLYWHEEL_AUTO_OFF_S = 7.0;
    private final ElapsedTime flywheelsOnFor = new ElapsedTime();
    private GoBildaPinpointDriver pinpoint;
    private StorageCamera storageCamera;
    private FieldAim aim;            // field pose + turret angle; null unless an alliance is chosen (Red / Blue)
    private HiveTargeting targeting; // null without an alliance or with USE_LIMELIGHT off
    private Turret turret;           // null without an alliance or without a turret motor in the config
    private String startFrom = ""; // shown during INIT
    // B / ○ Circle must be held this long (s) for a corner reset, so a bump can't move the field position.
    private static final double CORNER_RESET_HOLD_S = 0.5;
    private final ElapsedTime resetHeld = new ElapsedTime();
    private boolean resetWasDown = false, cornerResetDone = false;

    // Pinpoint heading (deg) that counts as field "forward"; set at start and by the reset button.
    private double headingOffset = 0.0;

    private boolean lineLocked = false;
    private double  lineStickAngle = 0.0; // snapped stick angle the line was started with
    private double  lineAngle  = 0.0;     // field direction of the line (deg, 0 = field forward, 90 = right)
    private double  lineStartForward, lineStartStrafe;
    private double  lineIntegral = 0.0;   // inch-seconds off the line

    private boolean headingLocked = false;
    private double  targetHeading = 0.0;
    private double  headingIntegral = 0.0; // degree-seconds off target
    private final ElapsedTime sinceTurn = new ElapsedTime();

    private boolean lastResetButton = false;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        frontLeft  = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        backLeft   = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRight  = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        storageCamera = new StorageCamera(hardwareMap); // fine without the webcam: never "full" then

        // Defense TeleOps don't set up or use the shooter, ramp, turret or Limelight.
        if (!defense()) {
            if (Flywheels.isConfigured(hardwareMap)) flywheels = new Flywheels(hardwareMap);
            if (Ramp.isConfigured(hardwareMap)) ramp = new Ramp(hardwareMap);
        }

        if (targetAlliance() != null) {
            // Field pose: also what makes field-centric "forward" point away from the drivers.
            aim = new FieldAim(targetAlliance());
            if (!defense() && hardwareMap.tryGet(DcMotor.class, Turret.NAME) != null) turret = new Turret(hardwareMap);
            // Right after this alliance's auto: carry on from where it left the robot and turret. The Pinpoint is
            // reset below, so odometry 0 = this pose.
            // Otherwise the robot sits where the auto parks it, turret forward.
            AutoHandoff.Saved fromAuto = AutoHandoff.take(targetAlliance());
            if (fromAuto != null) {
                aim.setStartPose(fromAuto.x, fromAuto.y, fromAuto.headingDeg, 0, 0, 0);
                if (turret != null) turret.setCurrentAngle(fromAuto.turretDeg);
                startFrom = String.format(Locale.US, "FROM AUTO (%.1f s ago), turret %.0f°", fromAuto.ageS(), fromAuto.turretDeg);
            } else {
                double[] zone = FieldPoses.autoEnd(targetAlliance(), autoDriveIn());
                aim.setStartPose(zone[0], zone[1], zone[2], 0, 0, 0);
                startFrom = "NO AUTO: robot must be where the auto parks, turret forward";
            }
            if (USE_LIMELIGHT && !defense()) {
                targeting = new HiveTargeting(hardwareMap);
                targeting.setAlliance(targetAlliance());
                // The Limelight rides on the turret. Its picture is a moment old, so relocalize asks for a still robot.
                targeting.getTracker().setTurretAngleSource(aim::turretAngleAt);
            }
        }

        String pinpointName = Constants.localizerConfig.name.get();
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, pinpointName);
        if (pinpoint == null) {
            throw new IllegalStateException("No goBILDA Pinpoint named \"" + pinpointName
                    + "\" in the robot config (should be on Control Hub I2C bus 1)");
        }
        // Same setup Pedro's PinpointLocalizer does.
        pinpoint.setOffsets(Constants.localizerConfig.xPodOffset.get(), Constants.localizerConfig.yPodOffset.get(),
                Constants.localizerConfig.offsetUnits.get());
        pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
        pinpoint.setEncoderDirections(Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get());
        pinpoint.resetPosAndIMU(); // robot must sit still for a moment after init

        if (targeting != null) targeting.start();

        telemetry.addData("Status", "Ready - point robot away from driver before start");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        pinpoint.update();
        if (aim != null) {
            telemetry.addData("Start", "%s  (%.1f, %.1f in, %.0f°)", startFrom, aim.getX(), aim.getY(),
                    aim.getHeadingDeg());
            updateAim(false);
        }
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Status", aim != null ? "Ready - check the Start line above"
                : "Ready - point robot away from driver before start");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
        pinpoint.update();
        double pinpointDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        // Red / Blue: the field pose is known, so "forward" is away from the drivers whichever way the robot faces
        // (it may start where the auto parked it). Otherwise: the way the robot faces now.
        headingOffset = aim != null ? pinpointDeg - (aim.getHeadingDeg() - driversForwardDeg()) : pinpointDeg;
        targetHeading = AngleUnit.normalizeDegrees(pinpointDeg - headingOffset); // hold the heading it has
        headingLocked = true;
        headingIntegral = 0.0;
    }

    /** Field heading (deg) of "forward" for the drivers: away from their alliance wall, toward the other alliance. */
    private double driversForwardDeg() {
        double[] corner = FieldAim.startPose(targetAlliance(), Cell.Side.AUDIENCE);
        return corner[2];
    }

    @Override
    public void loop() {
        pinpoint.update();
        // Loop time for the added-up corrections; capped so one slow loop can't add a big jump.
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        // Reset field-centric forward.
        boolean resetButton = gamepad1.right_stick_button;
        if (resetButton && !lastResetButton) {
            headingOffset = pinpoint.getHeading(AngleUnit.DEGREES);
            targetHeading = 0.0;
            headingIntegral = 0.0;
            lineLocked = false;
            gamepad1.rumble(RESET_RUMBLE_MS);
        }
        lastResetButton = resetButton;

        // Pinpoint's own IMU, so heading and position share one frame.
        double heading = AngleUnit.normalizeDegrees(pinpoint.getHeading(AngleUnit.DEGREES) - headingOffset);
        double yawRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        // Robot position (in) along field forward / right. Pinpoint X = forward, Y = left at its reset;
        // rotate into the driver's field frame.
        double offsetRad = Math.toRadians(headingOffset);
        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double fieldForward =   x * Math.cos(offsetRad) + y * Math.sin(offsetRad);
        double fieldStrafe  = -(-x * Math.sin(offsetRad) + y * Math.cos(offsetRad));
        // Robot velocity (in/s) in the same field frame.
        double vx = pinpoint.getVelX(DistanceUnit.INCH);
        double vy = pinpoint.getVelY(DistanceUnit.INCH);
        double fieldVelForward =   vx * Math.cos(offsetRad) + vy * Math.sin(offsetRad);
        double fieldVelStrafe  = -(-vx * Math.sin(offsetRad) + vy * Math.cos(offsetRad));
        double speed = Math.hypot(vx, vy);

        // Intake: runs only while a trigger is held; both held cancel out to stopped.
        // Forward is locked while the storage is full; backward always works so pieces can be pushed out.
        storageCamera.update();
        boolean intakeLocked = storageCamera.isFull();
        double intakePower = 0.0;
        if (gamepad1.left_trigger  > INTAKE_TRIGGER_THRESHOLD && !intakeLocked) intakePower += INTAKE_POWER;
        if (gamepad1.right_trigger > INTAKE_TRIGGER_THRESHOLD) intakePower -= INTAKE_POWER;
        intake.setPower(intakePower);

        double turn = Math.copySign(shapeInput(Math.abs(gamepad1.right_stick_x)), gamepad1.right_stick_x);
        boolean driverTurning = turn != 0.0;

        // Left stick: speed comes from how far it's pushed, direction from its angle.
        double stickForward = -gamepad1.left_stick_y;
        double stickStrafe  =  gamepad1.left_stick_x;
        double driveSpeed   = shapeInput(Math.hypot(stickForward, stickStrafe));
        double forward = 0.0;
        double strafe  = 0.0;
        if (driveSpeed > 0.0) {
            // 0° = forward, 90° = right, -90° = left, ±180° = backward.
            double stickAngle = snapToDirection(Math.toDegrees(Math.atan2(stickStrafe, stickForward)));
            // Robot-centric: the stick is relative to the robot, so a new line starts whenever the driver turns,
            // and the line is locked in the field direction the robot was pointing that way when it started.
            // While heading is held, the held heading is used instead of the measured one, so a fraction of a
            // degree of wobble at that moment doesn't angle the whole line.
            if (!lineLocked || stickAngle != lineStickAngle || (!fieldCentric() && driverTurning)) {
                double robotHeading = headingHoldEnabled() && headingLocked ? targetHeading : heading;
                lineLocked = true;
                lineStickAngle = stickAngle;
                lineAngle = fieldCentric() ? stickAngle : AngleUnit.normalizeDegrees(stickAngle - robotHeading);
                lineStartForward = fieldForward;
                lineStartStrafe  = fieldStrafe;
                lineIntegral = 0.0;
            }
            // Field direction to drive (0° = field forward, 90° = field right).
            forward = driveSpeed * Math.cos(Math.toRadians(lineAngle));
            strafe  = driveSpeed * Math.sin(Math.toRadians(lineAngle));
        } else if (speed < LINE_RELEASE_SPEED) {
            // Stick released: keep the line while the robot is still rolling, drop it once it has stopped.
            lineLocked = false;
        }

        // Line hold: how far (in) the robot is (about to be) off the line, measured sideways to it so it never speeds
        // up or slows down. The push back is applied after the field-centric rotation, using the robot-frame gains.
        double offLine = 0.0;   // actual distance off the line (in), for telemetry
        double lineError = 0.0; // what line hold corrects
        double normalForward = 0.0, normalStrafe = 0.0;
        if (lineLocked) {
            normalForward = -Math.sin(Math.toRadians(lineAngle));
            normalStrafe  =  Math.cos(Math.toRadians(lineAngle));
            offLine = (fieldForward - lineStartForward) * normalForward
                    + (fieldStrafe  - lineStartStrafe)  * normalStrafe;
            // Only small, lasting offsets are added up while driving; a shove is handled by the normal correction.
            // Dropped once the stick is released, since the pull it cancels fades as the robot stops.
            if (driveSpeed == 0.0) {
                lineIntegral = 0.0;
            } else if (Math.abs(offLine) < LINE_MAX_INTEGRAL) {
                double maxIntegral = LINE_MAX_INTEGRAL * LINE_INTEGRAL_TIME;
                lineIntegral = Range.clip(lineIntegral + offLine * dt, -maxIntegral, maxIntegral);
            }
            double sideVel = fieldVelForward * normalForward + fieldVelStrafe * normalStrafe;
            if (driveSpeed == 0.0) {
                // Stopping: extra-damped pull back, so the slide is stopped without swinging side to side.
                lineError = offLine + sideVel * LINE_STOP_LOOKAHEAD;
            } else {
                lineError = offLine + sideVel * LINE_LOOKAHEAD + lineIntegral / LINE_INTEGRAL_TIME;
            }
        }

        // Spin damping: resist rotation the driver didn't ask for. Heading is CCW-positive; positive turn is clockwise.
        if (!driverTurning) {
            turn = Range.clip(yawRate * SPIN_DAMPING, -HEADING_MAX_TURN, HEADING_MAX_TURN);
        }

        // Heading hold
        if (driverTurning) {
            headingLocked = false;
            sinceTurn.reset();
        } else if (!headingLocked
                && (Math.abs(yawRate) < HEADING_LOCK_RATE || sinceTurn.seconds() > HEADING_LOCK_TIMEOUT)) {
            targetHeading = heading;
            double square = Math.round(heading / 90.0) * 90.0;
            if (Math.abs(heading - square) <= HEADING_SQUARE_SNAP_DEG) {
                targetHeading = AngleUnit.normalizeDegrees(square);
            }
            headingLocked = true;
            headingIntegral = 0.0;
            // Robot-centric: restart the line from the exact held heading if driving began while still settling.
            if (!fieldCentric() && headingHoldEnabled() && driveSpeed > 0.0) lineLocked = false;
        }
        if (headingHoldEnabled() && headingLocked) {
            // Heading is CCW-positive; positive turn power turns clockwise.
            double error = AngleUnit.normalizeDegrees(targetHeading - heading);
            // Only small, lasting errors are added up while driving, so turning onto a square angle or a shove
            // doesn't overshoot. Dropped once the left stick is released: the twist it cancels comes from driving,
            // so keeping it would twist the robot the other way as it stops.
            if (driveSpeed == 0.0) {
                headingIntegral = 0.0;
            } else if (Math.abs(error) < HEADING_MAX_INTEGRAL) {
                double maxIntegral = HEADING_MAX_INTEGRAL * HEADING_INTEGRAL_TIME;
                headingIntegral = Range.clip(headingIntegral + error * dt, -maxIntegral, maxIntegral);
            }
            double correction = -(error + headingIntegral / HEADING_INTEGRAL_TIME) * HEADING_KP + yawRate * HEADING_KD;
            double ksFade = Range.clip((Math.abs(error) - HEADING_TOLERANCE) / HEADING_KS_FADE, 0.0, 1.0);
            correction += Math.copySign(HEADING_KS * ksFade, -error);
            turn = Range.clip(correction, -HEADING_MAX_TURN, HEADING_MAX_TURN);
        }

        // Field-centric: rotate stick input by the robot's heading
        double headingRad = Math.toRadians(heading);
        double robotStrafe  = (strafe * Math.cos(-headingRad) - forward * Math.sin(-headingRad)) * STRAFE_MULTIPLIER;
        double robotForward =  strafe * Math.sin(-headingRad) + forward * Math.cos(-headingRad);

        // Line hold push back, rotated into the robot frame (strafe gain already covers strafing being weaker).
        if (lineError != 0.0) {
            double backForward = -lineError * normalForward;
            double backStrafe  = -lineError * normalStrafe;
            double backRobotStrafe  = backStrafe * Math.cos(-headingRad) - backForward * Math.sin(-headingRad);
            double backRobotForward = backStrafe * Math.sin(-headingRad) + backForward * Math.cos(-headingRad);
            robotForward += Range.clip(backRobotForward * LINE_KP_FORWARD, -LINE_MAX_CORRECTION, LINE_MAX_CORRECTION);
            robotStrafe  += Range.clip(backRobotStrafe  * LINE_KP_STRAFE,  -LINE_MAX_CORRECTION, LINE_MAX_CORRECTION);
        }

        // Scale down so no wheel exceeds full power while keeping the motion ratio.
        double denominator = Math.max(Math.abs(robotForward) + Math.abs(robotStrafe) + Math.abs(turn), 1.0);
        double k = maxPower / denominator;
        double fl = (robotForward + robotStrafe + turn) * k;
        double bl = (robotForward - robotStrafe + turn) * k;
        double fr = (robotForward - robotStrafe - turn) * k;
        double br = (robotForward + robotStrafe - turn) * k;

        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(fr);
        backRight.setPower(br);

        telemetry.addData("Intake", (intakePower > 0 ? "FORWARD" : intakePower < 0 ? "BACKWARD" : "off")
                + (intakeLocked ? "  (LOCKED: storage full)" : ""));
        telemetry.addData("Storage", "%d in view  (camera %s)", storageCamera.getCount(), storageCamera.getStatus());
        if (defense()) {
            telemetry.addLine("DEFENSE: driving and intake only");
        } else {
            updateFlywheels();
            if (ramp != null) {
                ramp.update(gamepad2.left_bumper, gamepad2.right_bumper, dt);
                telemetry.addData("Ramp", ramp.isCommanded()
                        ? String.format(Locale.US, "%.2f  (L1 up / R1 down)", ramp.getPosition()) : "not moved yet (L1 up / R1 down)");
            } else {
                telemetry.addData("Ramp", "no servos \"%s\" / \"%s\" in config", Ramp.NAME_1, Ramp.NAME_2);
            }
        }
        if (aim != null) updateAim(true);
        telemetry.addData("Heading", "%.1f°  (%.0f°/s)", heading, yawRate);
        telemetry.addData("Heading Hold", !headingHoldEnabled() ? "DISABLED" : headingLocked ? String.format(Locale.US, "ON (target %.1f°)", targetHeading) : "off");
        telemetry.addData("Odometry X / Y", "%.1f  %.1f in  (%s)", x, y, pinpoint.getDeviceStatus());
        telemetry.addData("Line Hold", lineLocked ? String.format(Locale.US, "ON (%.2f in off line)", offLine) : "off");
        telemetry.addData("FL / FR", "%.2f  %.2f", fl, fr);
        telemetry.addData("BL / BR", "%.2f  %.2f", bl, br);
        telemetry.update();
    }

    @Override
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        intake.setPower(0);
        storageCamera.close();
        if (flywheels != null) flywheels.stop();
        if (targeting != null) targeting.stop();
        if (turret != null) turret.release();
    }

    /**
     * Field pose + turret aim (+ Limelight drift fix with USE_LIMELIGHT), every loop (also
     * during INIT, where the turret doesn't move). Needs pinpoint.update() already called this loop. Adds its own
     * telemetry lines.
     */
    private void updateAim(boolean started) {
        double odoX = pinpoint.getPosX(DistanceUnit.INCH), odoY = pinpoint.getPosY(DistanceUnit.INCH);
        double odoHeading = pinpoint.getHeading(AngleUnit.RADIANS);


        // Corner reset: only after B (○ Circle on PS) is held CORNER_RESET_HOLD_S, once per hold.
        boolean resetDown = gamepad2.b && !defense();
        if (resetDown && !resetWasDown) {
            resetHeld.reset();
            cornerResetDone = false;
        }
        resetWasDown = resetDown;
        if (resetDown && !cornerResetDone && resetHeld.seconds() >= CORNER_RESET_HOLD_S) {
            cornerResetDone = true;
            Cell.Side corner = aim.resetToNearestCorner(odoX, odoY, odoHeading);
            if (started) {
                // Facing the other alliance in the corner = facing away from the drivers: field-centric forward.
                headingOffset = pinpoint.getHeading(AngleUnit.DEGREES);
                targetHeading = 0.0;
                headingIntegral = 0.0;
                lineLocked = false;
            }
            gamepad2.rumbleBlips(corner == Cell.Side.FAR ? 2 : 1);
        }
        if (resetDown && !cornerResetDone) telemetry.addLine("Corner reset: keep holding Circle...");

        // Pose (and turret angle) first, so the tracker can look up the turret angle for each picture.
        aim.update(System.currentTimeMillis(), odoX, odoY, odoHeading, turret == null ? 0.0 : turret.getAngleRad());

        TargetData target = null;
        if (targeting != null) {
            // Only track the CELL being aimed at (by field half), so the Limelight never locks onto the HIVE's other,
            // tipped-down CELL. The drift fix uses every tag in the picture either way.
            targeting.setCell(aim.getCell());
            targeting.update();
            target = targeting.getTarget();
            aim.correct(targeting.getVision().getTags());
        }
        // No auto-aim: after START the turret always holds straight forward (it floats during INIT).
        if (turret != null && started) turret.home();

        String turretState = defense() ? "not used (defense)"
                : turret == null ? "no motor \"" + Turret.NAME + "\" in config"
                : !started ? "holds forward after START"
                : String.format(Locale.US, "holding forward: %+.1f° off (%d ticks)%s", turret.getAngleDeg() - Turret.START_DEG,
                        turret.getTicks(), turret.isOnTarget() ? "" : "  PUSHED OFF, correcting");
        telemetry.addData("Turret", turretState);
        // Raw encoder count, for measuring Turret.TICKS_PER_DEG and the limits by turning the turret by hand.
        if (turret != null) telemetry.addData("Turret ticks", turret.getTicks());
        telemetry.addData("Aim", "%s  %.1f°  %.0f in", aim.getCell(), aim.getTurretDeg(), aim.getDistanceIn());
        telemetry.addData("Field pose", "%.1f, %.1f in  %.1f°", aim.getX(), aim.getY(), aim.getHeadingDeg());
        if (targeting != null && target != null) {
            if (!CameraMount.MEASURED) telemetry.addLine("!! CameraMount not measured: Limelight aim fix is off !!");
            telemetry.addData("Limelight", "%s, %d tags, target %s %s", targeting.getVision().getStatus(),
                    targeting.getVision().getTags().size(), target.status, target.cell == null ? "" : target.cell);
            telemetry.addData("Limelight aim fix", "%s  (used %d, ignored %d)", aim.getLastNote(), aim.getAccepted(),
                    aim.getRejected());
            telemetry.addData("Aim correction", "%+.1f, %+.1f in", aim.getOffsetX(), aim.getOffsetY());
        }
    }

    /** Gamepad 1: Y toggles the flywheels, D-pad up / down changes their speed. Adds its own telemetry line. */
    private void updateFlywheels() {
        if (flywheels == null) {
            telemetry.addData("Flywheels", "no \"%s\" / \"%s\" in config", Flywheels.NAME_1, Flywheels.NAME_2);
            return;
        }
        if (gamepad1.y && !lastFlywheelButton) {
            flywheels.setOn(!flywheels.isOn());
            flywheelsOnFor.reset();
        }
        // Turned on by the button: off again by itself after FLYWHEEL_AUTO_OFF_S.
        if (flywheels.isOn() && flywheelsOnFor.seconds() > FLYWHEEL_AUTO_OFF_S) flywheels.setOn(false);
        if (gamepad1.dpad_up && !lastRpmUp) flywheels.setTargetRpm(flywheels.getTargetRpm() + Flywheels.RPM_STEP);
        if (gamepad1.dpad_down && !lastRpmDown) flywheels.setTargetRpm(flywheels.getTargetRpm() - Flywheels.RPM_STEP);
        lastFlywheelButton = gamepad1.y;
        lastRpmUp = gamepad1.dpad_up;
        lastRpmDown = gamepad1.dpad_down;
        flywheels.update();

        telemetry.addData("Flywheels", "%s  target %.0f RPM  |  1: %.0f  2: %.0f  power %.0f%% (I %+.0f%%)%s",
                flywheels.isOn() ? String.format(Locale.US, "ON (off in %.0f s)",
                        Math.max(0.0, FLYWHEEL_AUTO_OFF_S - flywheelsOnFor.seconds())) : "off (Y)", flywheels.getTargetRpm(), flywheels.getRpm1(),
                flywheels.getRpm2(), flywheels.getPower() * 100, flywheels.getIntegral() * 100,
                flywheels.isAtSpeed() ? "  READY" : "");
        telemetry.addData("Battery", "%.2f V  (shooter tuned at %.2f V)", flywheels.getBatteryVoltage(),
                Flywheels.TUNED_VOLTAGE);
    }

    /**
     * Alliance whose HIVE the turret aims at (and whose tags the Limelight tracks with USE_LIMELIGHT). null = no aiming.
     * {@link RedDriveTeleOp} and {@link BlueDriveTeleOp} set it.
     */
    protected Cell.Alliance targetAlliance() {
        return null;
    }

    /**
     * True: defense bot, only driving (left stick, right stick, R3) and the intake (L2 / R2); no shooter, ramp,
     * turret, Limelight or corner reset.
     */
    protected boolean defense() {
        return false;
    }

    /** Highest drive motor power. The defense TeleOps return more. Must be a constant (used during construction). */
    protected double maxPower() {
        return MAX_POWER;
    }

    /**
     * How far the auto before this TeleOp drives (in); used for the start spot only when there's no auto handoff.
     * The defense TeleOps follow the defense autos, which drive further.
     */
    protected double autoDriveIn() {
        return FieldPoses.DRIVE_IN;
    }

    /** Whether heading hold corrects unwanted rotation. {@link DriveTeleOpNoHeading} turns it off. */
    protected boolean headingHoldEnabled() {
        return true;
    }

    /**
     * Whether the left stick is relative to the field (true) or to the robot's front (false).
     * {@link RobotCentricDriveTeleOp} turns it off.
     */
    protected boolean fieldCentric() {
        return true;
    }

    /**
     * Gain of a Pedro proportional controller from Constants: its output for an error of 1 (a piecewise one gives its
     * small-error gain, since 1 is below its switch point).
     */
    private static double pedroGain(Controller controller) {
        return controller.calculate(0.0, 1.0);
    }

    /**
     * Turns a stick push (0 to 1) into a speed (0 to 1). Pushes inside the deadzone give 0, and the
     * rest of the travel is stretched to start smoothly from 0 instead of jumping to the deadzone value.
     */
    private static double shapeInput(double push) {
        push = Math.min(push, 1.0);
        if (push < DEADZONE) return 0.0;
        double rescaled = (push - DEADZONE) / (1.0 - DEADZONE);
        return Math.pow(rescaled, INPUT_EXPONENT);
    }

    /**
     * Snaps a stick angle to straight forward/back/left/right when within STRAIGHT_SNAP_DEG of it,
     * otherwise to the 45° diagonal between the two neighbouring straight directions.
     */
    private static double snapToDirection(double angleDeg) {
        double nearestStraight = Math.round(angleDeg / 90.0) * 90.0;
        if (Math.abs(angleDeg - nearestStraight) <= STRAIGHT_SNAP_DEG) return nearestStraight;
        return Math.floor(angleDeg / 90.0) * 90.0 + 45.0;
    }
}
