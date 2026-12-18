package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveLimiter;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class MecanumDrive implements Subsystem {
    private final DcMotor frontLeft, frontRight, backLeft, backRight;

    private final DriveLimiter limiter = new DriveLimiter();
    private double forward, strafe, turn;
    private double frontLeftPower, frontRightPower, backLeftPower, backRightPower;

    public MecanumDrive(HardwareMap hardwareMap) {
        frontLeft  = hardwareMap.get(DcMotor.class, HardwareNames.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, HardwareNames.FRONT_RIGHT);
        backLeft   = hardwareMap.get(DcMotor.class, HardwareNames.BACK_LEFT);
        backRight  = hardwareMap.get(DcMotor.class, HardwareNames.BACK_RIGHT);

        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void drive(double forward, double strafe, double turn) {
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
    }

    @Override
    public void update() {
        limiter.limit(forward, strafe, turn, Constants.Drive.ACCEL, Constants.Drive.DECEL);
        double f = limiter.forward(), s = limiter.strafe(), t = limiter.turn();

        frontLeftPower  = f + s + t;
        frontRightPower = f - s - t;
        backLeftPower   = f - s + t;
        backRightPower  = f + s - t;

        double max = 1.0;
        max = Math.max(max, Math.abs(frontLeftPower));
        max = Math.max(max, Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        frontLeftPower  /= max;
        frontRightPower /= max;
        backLeftPower   /= max;
        backRightPower  /= max;

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    @Override
    public void stop() {
        drive(0, 0, 0);
        limiter.reset(); // cut power now: Robot.stop() only updates once
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Drive", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, turn);
        telemetry.addData("  Wheel power", "FL %.2f  FR %.2f  BL %.2f  BR %.2f",
                frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}
