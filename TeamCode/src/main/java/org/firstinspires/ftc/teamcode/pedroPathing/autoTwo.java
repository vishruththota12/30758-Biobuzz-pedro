package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.api.Paths.curve;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.Shooter1;
import org.firstinspires.ftc.teamcode.pedroPathing.counteroller;

@Autonomous(name = "autoTwo", preselectTeleOp = "Teleop1")
@Configurable
public class autoTwo extends LinearOpMode {

    public DcMotor frontLeft, frontRight, backLeft, backRight;
    public Servo gateopener;
    public Servo turret1, turret2;
    public DcMotorEx transferMotor, transferMotor1;

    public Shooter1 shooter;
    public counteroller counteroller1;

    public static double shooterPower = 1;
    public static double intakePower = 0.8;
    public static double transferPower = 1;
    public static double shooterVelocity = 980;
    public static double counteroller = 1200;
    public static double gateclose = 0.7;
    public static double gateopen = 0.05;
    public static double angle = 0.4;

    public static double shooterTolerance = 40;
    public static double counterTolerance = 60;
    public static double readyHoldTime = 0.2;
    public static double spinUpTimeout = 4.0;

    public static boolean waitBetweenShots = true;
    public static double recoverDrop = 80;
    public static double fireTime = 2.5;
    public static double maxFireTime = 7.0;

    public static double TURRET_MID = 0;
    public static double TURRET_MULTIPLIER = 0.003;
    public static double Turret_Offset = -5;
    public static double TURRET_OFFSET_FORWARD = 0;
    public static double TURRET_FRONT_OFFSET_DEG = 0;

    public static double secondTurretAngle = 90;
    public static double secondFireTime = 3.4;
    public static double turretSettleTime = 0.4;

    static Pose RightBlueGoalPose = new Pose(83, 84, 0);
    static Pose LeftBlueGoalPose = new Pose(83, 51, 0);
    static Pose RightRedGoalPose = new Pose(57, 51, 0);
    static Pose LeftRedGoalPose = new Pose(57, 84, 0);

    private Pose startPose = new Pose(83, 135, Math.toRadians(270));
    private Pose arcControlPose = new Pose(130, 115, Math.toRadians(270));
    private Pose parkingPose = new Pose(128, 40, Math.toRadians(270));
    private Pose cornerPose = new Pose(136, 136, Math.toRadians(0));
    private Pose shootControlPose = new Pose(140, 60, Math.toRadians(0));
    private Pose shootPose = new Pose(80, 12, Math.toRadians(0));

    private boolean isAllianceBlue = true;

    private enum State { SPIN_UP, FIRE, DRIVE_TO_CORNER, DRIVE_TO_SHOOT, SPIN_UP_2, FIRE_2, DRIVE_TO_PARK, PARKED }

    private Follower follower;
    private Path cornerPath;
    private Path shootPath;
    private Path parkPath;
    private State state = State.SPIN_UP;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double turretAngleDeg = 0;

    private boolean feeding = false;
    private boolean forceFire = false;
    private double feedSeconds = 0;

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        follower = Constants.create(hardwareMap);

        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        transferMotor1 = hardwareMap.get(DcMotorEx.class, "transfermotor1");
        transferMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        turret1 = hardwareMap.get(Servo.class, "leftS");
        turret2 = hardwareMap.get(Servo.class, "rightS");
        gateopener = hardwareMap.get(Servo.class, "gate");
        counteroller1 = new counteroller(hardwareMap);
        shooter = new Shooter1(hardwareMap);

        while (opModeInInit()) {
            if (gamepad1.a) {
                isAllianceBlue = false;
            }
            if (gamepad1.b) {
                isAllianceBlue = true;
            }
            telemetry.addData("Alliance is blue", isAllianceBlue);
            telemetry.addData("Position", follower.pose());
            follower.update();
            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) return;

        if (!isAllianceBlue) {
            double redShift = 144 - 2 * startPose.x();
            startPose = new Pose(144 - startPose.x(), startPose.y(), Math.toRadians(180 - Math.toDegrees(startPose.heading())));
            arcControlPose = new Pose(arcControlPose.x() + redShift, arcControlPose.y(), Math.toRadians(180 - Math.toDegrees(arcControlPose.heading())));
            parkingPose = new Pose(parkingPose.x() + redShift, parkingPose.y(), Math.toRadians(180 - Math.toDegrees(parkingPose.heading())));
            cornerPose = new Pose(cornerPose.x() + redShift, cornerPose.y(), cornerPose.heading());
            shootControlPose = new Pose(shootControlPose.x() + redShift, shootControlPose.y(), shootControlPose.heading());
            shootPose = new Pose(shootPose.x() + redShift, shootPose.y(), shootPose.heading());
        }
        follower.setPose(startPose);
        follower.update();

        double turnedHeading = startPose.heading() + Math.toRadians(90);
        cornerPose = new Pose(cornerPose.x(), cornerPose.y(), turnedHeading);
        shootControlPose = new Pose(shootControlPose.x(), shootControlPose.y(), turnedHeading);
        shootPose = new Pose(shootPose.x(), shootPose.y(), turnedHeading);
        Pose endPose = new Pose(parkingPose.x(), parkingPose.y(), turnedHeading);

        cornerPath = curve(startPose, midpoint(startPose, cornerPose), cornerPose).linear(startPose, cornerPose);
        shootPath = curve(cornerPose, shootControlPose, shootPose).linear(cornerPose, shootPose);
        parkPath = curve(shootPose, midpoint(shootPose, endPose), endPose).linear(shootPose, endPose);

        setState(State.SPIN_UP);
        readyTimer.reset();
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            shooter.setTargetVelocity(shooterVelocity);
            counteroller1.setTargetVelocity(counteroller);
            transferMotor1.setPower(intakePower);
            transferMotor.setPower(intakePower);

            follower.update();
            Pose pose = follower.pose();

            double shooterVel = Math.abs(shooter.getCurrentVelocity());
            double counterVel = Math.abs(counteroller1.getCurrentVelocity());
            boolean atSpeed = Math.abs(shooterVelocity - shooterVel) <= shooterTolerance
                    && Math.abs(counteroller - counterVel) <= counterTolerance;
            if (!atSpeed) {
                readyTimer.reset();
            }
            boolean ready = atSpeed && readyTimer.seconds() >= readyHoldTime;
            boolean dragged = (shooterVelocity - shooterVel) > recoverDrop
                    || (counteroller - counterVel) > recoverDrop;

            switch (state) {
                case SPIN_UP:
                    aimAtGoal(pose);
                    feeding = false;
                    if (ready) {
                        startFiring(false);
                    } else if (stateTimer.seconds() > spinUpTimeout) {
                        startFiring(true);
                    }
                    break;

                case FIRE:
                    aimAtGoal(pose);
                    if (forceFire || !waitBetweenShots) {
                        feeding = true;
                    } else if (feeding && dragged) {
                        feeding = false;
                    } else if (!feeding && ready) {
                        feeding = true;
                    }
                    if (feeding) {
                        feedSeconds += dt;
                    }

                    if (feedSeconds >= fireTime || stateTimer.seconds() > maxFireTime) {
                        feeding = false;
                        turretAngleDeg = 0;
                        aimTurretAtAngle(turretAngleDeg);
                        follower.follow(cornerPath);
                        setState(State.DRIVE_TO_CORNER);
                    }
                    break;

                case DRIVE_TO_CORNER:
                    feeding = false;
                    if (!follower.isBusy()) {
                        follower.follow(shootPath);
                        setState(State.DRIVE_TO_SHOOT);
                    }
                    break;

                case DRIVE_TO_SHOOT:
                    feeding = false;
                    if (!follower.isBusy()) {
                        turretAngleDeg = secondTurretAngle;
                        aimTurretAtAngle(turretAngleDeg);
                        setState(State.SPIN_UP_2);
                    }
                    break;

                case SPIN_UP_2:
                    feeding = false;
                    aimTurretAtAngle(turretAngleDeg);
                    if (stateTimer.seconds() >= turretSettleTime && ready) {
                        startSecondVolley(false);
                    } else if (stateTimer.seconds() > spinUpTimeout) {
                        startSecondVolley(true);
                    }
                    break;

                case FIRE_2:
                    aimTurretAtAngle(turretAngleDeg);
                    if (forceFire || !waitBetweenShots) {
                        feeding = true;
                    } else if (feeding && dragged) {
                        feeding = false;
                    } else if (!feeding && ready) {
                        feeding = true;
                    }
                    if (feeding) {
                        feedSeconds += dt;
                    }

                    if (feedSeconds >= secondFireTime || stateTimer.seconds() > maxFireTime) {
                        feeding = false;
                        turretAngleDeg = 0;
                        aimTurretAtAngle(turretAngleDeg);
                        follower.follow(parkPath);
                        setState(State.DRIVE_TO_PARK);
                    }
                    break;

                case DRIVE_TO_PARK:
                    feeding = false;
                    if (!follower.isBusy()) {
                        setState(State.PARKED);
                    }
                    break;

                case PARKED:
                    feeding = false;
                    break;
            }

            gateopener.setPosition(feeding ? gateclose : gateopen);

            counteroller1.update();
            shooter.update();

            telemetry.addData("Alliance is blue", isAllianceBlue);
            telemetry.addData("State", state);
            telemetry.addData("Shooter target / actual", String.format("%.0f / %.0f", shooterVelocity, shooterVel));
            telemetry.addData("Counter target / actual", String.format("%.0f / %.0f", counteroller, counterVel));
            telemetry.addData("Flywheels ready", ready);
            telemetry.addData("Gate feeding", feeding);
            telemetry.addData("Feed time", String.format("%.2f / %.2f", feedSeconds, state == State.FIRE_2 ? secondFireTime : fireTime));
            if (forceFire) {
                telemetry.addLine("WARNING: flywheels never reached speed, fired on timeout");
            }
            telemetry.addData("X", pose.x());
            telemetry.addData("Y", pose.y());
            telemetry.addData("Heading", Math.toDegrees(pose.heading()));
            telemetry.addData("Turret angle", turretAngleDeg);
            telemetry.addData("Follower busy", follower.isBusy());
            telemetry.addData("Transfer 1", transferMotor.getPower());
            telemetry.addData("Transfermotor1", transferMotor1.getPower());
            telemetry.addData("turret1 pos", turret1.getPosition());
            telemetry.addData("turret2 pos", turret2.getPosition());
            telemetry.update();
        }
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
    }

    private void startFiring(boolean force) {
        forceFire = force;
        feeding = true;
        feedSeconds = 0;
        setState(State.FIRE);
    }

    private void startSecondVolley(boolean force) {
        forceFire = force;
        feeding = true;
        feedSeconds = 0;
        setState(State.FIRE_2);
    }

    private static Pose midpoint(Pose a, Pose b) {
        return new Pose((a.x() + b.x()) / 2, (a.y() + b.y()) / 2, b.heading());
    }

    private void aimAtGoal(Pose pose) {
        double heading = pose.heading();
        double turretX = pose.x() + TURRET_OFFSET_FORWARD * Math.cos(heading);
        double turretY = pose.y() + TURRET_OFFSET_FORWARD * Math.sin(heading);

        Pose right = isAllianceBlue ? RightBlueGoalPose : RightRedGoalPose;
        Pose left = isAllianceBlue ? LeftBlueGoalPose : LeftRedGoalPose;
        double rightDist = Math.hypot(right.x() - turretX, right.y() - turretY);
        double leftDist = Math.hypot(left.x() - turretX, left.y() - turretY);
        Pose goal = rightDist <= leftDist ? right : left;

        double fieldAngleDeg = Math.toDegrees(Math.atan2(goal.y() - turretY, goal.x() - turretX));
        turretAngleDeg = wrapDeg(fieldAngleDeg - Math.toDegrees(heading) - TURRET_FRONT_OFFSET_DEG);
        aimTurretAtAngle(turretAngleDeg);
    }

    private void aimTurretAtAngle(double angleDeg) {
        double offset = TURRET_MID + TURRET_MULTIPLIER * (angleDeg - Turret_Offset);
        offset = Math.max(-0.5, Math.min(0.5, offset));
        turret1.setPosition(0.5 - offset);
        turret2.setPosition(0.5 - offset);
    }

    private static double wrapDeg(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }
}