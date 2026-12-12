package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;


@TeleOp
@Configurable
public class Teleop1 extends LinearOpMode {

    public DcMotor frontLeft, frontRight, backLeft, backRight;
    public Servo gateopener;
    public Servo turret1, turret2;          // turret1 = "leftS", turret2 = "rightS" in the hardware config
    public DcMotorEx transferMotor, transferMotor1;

    public Shooter1 shooter;
    public counteroller counteroller1;

    public static double shooterPower = 1;
    public static double intakePower = 0.8;
    public static double transferPower = 1;
    //13/27
    public static double shooterVelocity = 980;
    public static double counteroller = 1200;
    public static double gateclose = 0.7;
    public static double gateopen = 0.05;
    public static double angle = 0.4;

    // ===================== GOALS (Pedro coordinates, inches) =====================
    // x = 0 is the red wall, x = 144 the blue wall; y = 0 the audience wall, y = 144 the far wall.
    // (The third number is heading; goals don't use it.)
    static Pose RightBlueGoalPose = new Pose(83, 84, 0);
    static Pose LeftBlueGoalPose = new Pose(83, 51, 0);
    static Pose RightRedGoalPose = new Pose(57, 51, 0);
    static Pose LeftRedGoalPose = new Pose(57, 84, 0);

    // ===================== START POSE =====================
    // Blue garden corner: back against the far wall, side against the blue wall, intake facing the audience.
    public static double START_X = 135;            // 144 minus half the robot's width
    public static double START_Y = 135;// 144 minus half the robot's length

    public static double Turret_Offset = -5;
    public static double START_HEADING_DEG = 270+Turret_Offset;  // -90 = intake facing the audience wall

    // ===================== TURRET =====================
    // TURRET_MID is ADDED to 0.5. Your turret's middle is servo position 0.5, so this stays 0.
    // (At angle 0: turret1 = 0.5 + TURRET_MID, turret2 = 0.5 - TURRET_MID.)
    public static double TURRET_MID = 0;
    // Servo units per degree of turret turn. Axon at 1:1 is about 0.003 (exactly 1/355 = 0.00282 on a 355 deg Axon).
    // If the turret turns away from the goal instead of toward it, make this negative.
    public static double TURRET_MULTIPLIER = 0.003;
    public static double TURRET_OFFSET_FORWARD = 0; // inches the turret pivot sits ahead of robot center (negative = behind)
    // If the turret's middle (0.5) faces the BACK of the robot instead of the front, set this to 180.
    public static double TURRET_FRONT_OFFSET_DEG = 0;

    // Alliance side: left of the midline = red goals, right of it = blue goals.
    public static double MIDLINE_X = 72;
    public static double SIDE_SWITCH_BAND = 4;     // inches past the midline before switching sides
    public static double GOAL_SWITCH_BAND = 3;     // the other goal must be this many inches closer before switching

    // Used only when auto-aim is OFF (press Y): turret holds this angle. Set 90 to check the multiplier.
    public static double TEST_ANGLE = 0;

    private Follower follower;

    private boolean onBlueSide = true;
    private Pose currentGoal = null;
    private boolean autoAim = true;
    private boolean lastY = false;
    private boolean lastBack = false;

    private double robotX, robotY, robotHeading;    // inches, inches, radians
    private double turretAngleDeg = 0;
    private double goalDistance = 0;
    private boolean turretAtLimit = false;

    private double logAngelDeg;

    //temp log of angel deg and offset delete later

    private double logAngleOffet;


    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        follower = Constants.create(hardwareMap);

        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        transferMotor1 = hardwareMap.get(DcMotorEx.class, "transfermotor1");
        //transferMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turret1 = hardwareMap.get(Servo.class, "leftS");
        turret2 = hardwareMap.get(Servo.class, "rightS");
        gateopener = hardwareMap.get(Servo.class, "gate");
        counteroller1 = new counteroller(hardwareMap);
        shooter = new Shooter1(hardwareMap);

        onBlueSide = START_X > MIDLINE_X;

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Start pose", "x %.1f  y %.1f  heading %.0f", START_X, START_Y, START_HEADING_DEG);
        telemetry.update();

        waitForStart();

        // Tell Pedro the robot is sitting in the start corner
        follower.setPose(startPose());
        follower.update();

        while (opModeIsActive()) {
            shooter.setTargetVelocity(0);
            counteroller1.setTargetVelocity(counteroller);
            transferMotor1.setPower(intakePower);
            transferMotor.setPower(intakePower);

            if (gamepad1.a) {
                gateopener.setPosition(gateclose);
            } else {
                gateopener.setPosition(gateopen);
            }

            // Y toggles auto-aim on/off
            if (gamepad1.y && !lastY) {
                autoAim = !autoAim;
            }
            lastY = gamepad1.y;

            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;
            follower.manual(forward, lateral, turn);
            follower.update();          // update odometry first so the turret uses this loop's position

            // BACK (Share on PS controllers) resets position: push the robot into the start corner, then press it
            if (gamepad1.back && !lastBack) {
                follower.setPose(startPose());
            }
            lastBack = gamepad1.back;

            // Robot position and heading from Pedro (heading in radians)
            Pose pose = follower.pose();
            robotX = pose.x();
            robotY = pose.y();
            robotHeading = pose.heading();

            if (autoAim) {
                aimAtGoal();
            } else {
                turretAngleDeg = TEST_ANGLE;
                aimTurretatAngle(TEST_ANGLE);
            }

            counteroller1.update();
            shooter.update();

            telemetry.addData("X", robotX);
            telemetry.addData("Y", robotY);
            telemetry.addData("Heading", Math.toDegrees(robotHeading));
            telemetry.addData("Side", onBlueSide ? "BLUE" : "RED");
            telemetry.addData("Target goal", goalName(currentGoal));
            telemetry.addData("Auto aim (Y)", autoAim ? "ON" : "OFF");
            telemetry.addData("Turret angle", turretAngleDeg);
            telemetry.addData("Turret at limit", turretAtLimit);
            telemetry.addData("Goal distance", goalDistance);
            telemetry.addData("Transfer 1", transferMotor.getPower());
            telemetry.addData("ShooterVelo", shooter.getCurrentVelocity());
            telemetry.addData("Transfermotor1", transferMotor1.getPower());
            telemetry.addData("Counteroller", counteroller1.getCurrentVelocity());
            telemetry.addData("turret1 pos", turret1.getPosition());
            telemetry.addData("turret2 pos", turret2.getPosition());
            telemetry.addData("logangleDeg",logAngelDeg);
            telemetry.addData("logangelOffset", logAngleOffet);
            telemetry.update();
        }
    }

    private Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    /**
     * Turns the turret to an angle relative to the front of the robot.
     * 0 = straight ahead, positive = counter-clockwise (left), negative = clockwise (right).
     */
    public void aimTurretatAngle(double angleDeg) {
        double offset = TURRET_MID + TURRET_MULTIPLIER * (angleDeg - Turret_Offset);

        // Keep both servos inside 0..1; if the angle is out of reach, the turret holds its nearest limit
        turretAtLimit = offset < -0.5 || offset > 0.5;
        offset = Math.max(-0.5, Math.min(0.5, offset));
        //log offset delete later
        //log angel temp delete later
        logAngelDeg= angleDeg;
        logAngleOffet = offset;
        turret1.setPosition(0.5 - offset);   // the two servos always move opposite ways
        turret2.setPosition(0.5 - offset);
    }

    /**
     * The same direction can be reached as angle, angle + 360 or angle - 360.
     * Use the one the servos can reach that is closest to where the turret is now,
     * so the turret never swings the long way around.
     */
    private double reachableAngle(double angleDeg) {
        double best = angleDeg;
        boolean found = false;
        for (double a : new double[]{angleDeg, angleDeg + 360, angleDeg - 360}) {
            double offset = TURRET_MID + TURRET_MULTIPLIER * a;
            boolean reachable = offset >= -0.5 && offset <= 0.5;
            if (reachable && (!found || Math.abs(a - turretAngleDeg) < Math.abs(best - turretAngleDeg))) {
                best = a;
                found = true;
            }
        }
        return best;   // if none is reachable, aimTurretatAngle clamps it to the nearest limit
    }

    /** Picks the goal and points the turret at it, using the robot's position and heading. */
    private void aimAtGoal() {
        // Where the turret pivot is on the field
        double turretX = robotX + TURRET_OFFSET_FORWARD * Math.cos(robotHeading);
        double turretY = robotY + TURRET_OFFSET_FORWARD * Math.sin(robotHeading);

        Pose goal = chooseGoal(turretX, turretY);

        double dx = goal.x() - turretX;
        double dy = goal.y() - turretY;
        goalDistance = Math.hypot(dx, dy);

        // Direction to the goal on the field, minus the way the robot is facing = turret angle on the robot
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        double wantedDeg = wrapDeg(fieldAngleDeg - Math.toDegrees(robotHeading) - TURRET_FRONT_OFFSET_DEG);
        turretAngleDeg = reachableAngle(wantedDeg);

        aimTurretatAngle(turretAngleDeg);
    }

    /** Uses the two goals on the robot's current alliance side and returns the closer one. */
    private Pose chooseGoal(double turretX, double turretY) {
        // Which alliance side is the robot on? Dead band stops flicker on the midline.
        if (onBlueSide && turretX < MIDLINE_X - SIDE_SWITCH_BAND) {
            onBlueSide = false;
        } else if (!onBlueSide && turretX > MIDLINE_X + SIDE_SWITCH_BAND) {
            onBlueSide = true;
        }

        Pose right = onBlueSide ? RightBlueGoalPose : RightRedGoalPose;
        Pose left = onBlueSide ? LeftBlueGoalPose : LeftRedGoalPose;
        double rightDist = Math.hypot(right.x() - turretX, right.y() - turretY);
        double leftDist = Math.hypot(left.x() - turretX, left.y() - turretY);

        if (currentGoal != right && currentGoal != left) {
            // Just started or just changed sides: take the closer goal
            currentGoal = (rightDist <= leftDist) ? right : left;
        } else if (currentGoal == right && leftDist < rightDist - GOAL_SWITCH_BAND) {
            currentGoal = left;
        } else if (currentGoal == left && rightDist < leftDist - GOAL_SWITCH_BAND) {
            currentGoal = right;
        }
        return currentGoal;
    }

    private String goalName(Pose goal) {
        if (goal == RightBlueGoalPose) return "Right Blue";
        if (goal == LeftBlueGoalPose) return "Left Blue";
        if (goal == RightRedGoalPose) return "Right Red";
        if (goal == LeftRedGoalPose) return "Left Red";
        return "none";
    }

    /** Wraps any angle into -180..180 degrees so the turret always takes the short way. */
    private static double wrapDeg(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }
}
