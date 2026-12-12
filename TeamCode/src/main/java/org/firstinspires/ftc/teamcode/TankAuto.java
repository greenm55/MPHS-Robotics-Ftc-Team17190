package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Helpers.Flywheel_PID;
import org.firstinspires.ftc.teamcode.Helpers.Odometry;
import org.firstinspires.ftc.teamcode.Helpers.RobotDrive;
import org.firstinspires.ftc.teamcode.Helpers.TurretController;
import org.firstinspires.ftc.teamcode.Helpers.Turret_PID;

@Autonomous (name = "Basic Auto")
public class TankAuto extends LinearOpMode {


    @Override
    public void runOpMode(){
        DcMotor frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        DcMotor frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        DcMotor backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        DcMotor backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        DcMotor turret = hardwareMap.get(DcMotor.class, "turret");
        DcMotor flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        DcMotor loader = hardwareMap.get(DcMotor.class, "loaderMotor");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        Servo  hood = hardwareMap.get(Servo.class, "hoodServo");
        Servo wheelAdjust = hardwareMap.get(Servo.class,"wheelAdjust");

        Flywheel_PID flywheelPID = new Flywheel_PID(flywheel);


        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

       double right;
       double left;
       float trigger;
       int fly = 4000;
       double hoodPos=.5;
       double wheelMax = .4;
       double wheelMin = .8;

        waitForStart();

        while(opModeIsActive()) {

            // driver 1
            right = (-gamepad1.right_stick_y);
            left = (-gamepad1.left_stick_y);
            trigger = gamepad1.right_trigger-gamepad1.left_trigger;

            frontRightDrive.setPower(right - trigger);
            frontLeftDrive.setPower(left + trigger);
            backLeftDrive.setPower(left - trigger);
            backRightDrive.setPower(right + trigger);

            // drive 2
            if (gamepad2.dpad_down){
                intake.setPower(1);
            } else if (gamepad2.dpad_up) {
                intake.setPower(-1);
            } else{
                intake.setPower(0);
            }

            turret.setPower(gamepad2.right_stick_x);

            if(gamepad2.b){
                flywheelPID.update(fly);
            } else if (gamepad2.x) {
                flywheelPID.update(0);
            }

            if(gamepad2.yWasPressed()){
                fly += 50;
            } else if (gamepad2.aWasPressed()) {
                fly -= 50;
            }

            loader.setPower(gamepad2.left_stick_y);

            if (gamepad2.rightBumperWasPressed()){
                hoodPos +=.05;
                hoodPos = Math.min(hoodPos, .75);
            } else if (gamepad2.leftBumperWasPressed()) {
                hoodPos -= .05;
                hoodPos = Math.max(hoodPos, 0.1);
            }
            hood.setPosition(hoodPos);

            if (gamepad2.right_stick_button){
                wheelAdjust.setPosition(wheelMax);
            } else if (gamepad2.left_stick_button) {
                wheelAdjust.setPosition(wheelMin);
            }
            telemetry.addData("posTar", hoodPos);
            telemetry.update();
        }
    }

}
