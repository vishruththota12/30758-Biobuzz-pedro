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
public class servoTest extends LinearOpMode {


    public DcMotor frontLeft, frontRight, backLeft, backRight;
    public Servo gateopener, leftServo, rightServo;


    private Follower follower;


    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        follower = Constants.create(hardwareMap);


        leftServo = hardwareMap.get(Servo.class, "leftS");
        rightServo = hardwareMap.get(Servo.class, "rightS");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        while (opModeIsActive()) {
            leftServo.setPosition(0.5);
            rightServo.setPosition(0.5);
            telemetry.addData("servoleftpos",leftServo.getPosition());
            telemetry.addData("servorightpos",rightServo.getPosition());
            telemetry.update();
        }
    }
}
