package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.sfdev.assembly.state.StateMachine;
import com.sfdev.assembly.state.StateMachineBuilder;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;

//import the packages




@TeleOp
@Configurable
public class Teleop1 extends LinearOpMode {


    public DcMotor frontLeft, frontRight, backLeft, backRight;
    public Servo gateopener, leftServo, rightServo;
    public DcMotorEx transferMotor, transferMotor1;

    public Shooter1 shooter;

    public counteroller counteroller1;

    public static double shooterPower = 1;

    public static double servoPosTotalTurretForward = -0.1;



    public static double intakePower = 0.8;
    public static double transferPower = 1;
    //13/27

    public static double shooterVelocity = 1000;

    public static double counteroller = 1200;

    public static double gateclose = 0.7;

    public static double gateopen = 0.05;

    public static double angle = 0.4;

    private Follower follower;


    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        follower = Constants.create(hardwareMap);


        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        transferMotor1 = hardwareMap.get(DcMotorEx.class, "transfermotor1");
        transferMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        //transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftServo = hardwareMap.get(Servo.class, "leftS");
        rightServo = hardwareMap.get(Servo.class, "rightS");
        gateopener = hardwareMap.get(Servo.class, "gate");
        counteroller1 = new counteroller(hardwareMap);
        shooter = new Shooter1(hardwareMap);


        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        while (opModeIsActive()) {
            leftServo.setPosition(servoPosTotalTurretForward+0.5);
            rightServo.setPosition(0.5-servoPosTotalTurretForward);
            shooter.setTargetVelocity(shooterVelocity);
            counteroller1.setTargetVelocity(counteroller);
            transferMotor1.setPower(intakePower);
            transferMotor.setPower(intakePower);


            //if (gamepad1.b) {
            //transferMotor.setPower(-intakePower);
            //}else{
            //transferMotor.setPower(intakePower);
            //}

            if (gamepad1.a) {
                gateopener.setPosition(gateclose);
            } else {
                gateopener.setPosition(gateopen);
            }


            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;
            follower.manual(forward, lateral, turn);
            follower.update();
            counteroller1.update();
            shooter.update();


            telemetry.addData("Transfer 1", transferMotor.getPower());
            telemetry.addData("ShooterVelo", shooter.getCurrentVelocity());
            telemetry.addData("Transfermotor1", transferMotor1.getPower());
            telemetry.addData("Counteroller", counteroller1.getCurrentVelocity());
            telemetry.addData("servoleftpos",leftServo.getPosition());
            telemetry.addData("servorightpos",rightServo.getPosition());
            telemetry.update();
        }
    }
}
