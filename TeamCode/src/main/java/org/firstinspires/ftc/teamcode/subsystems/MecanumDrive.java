package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class MecanumDrive implements Subsystem {
    private final DcMotor frontLeft, frontRight, backLeft, backRight;

    private double forward, strafe, turn;

    /** When true, the wheel powers below are used as-is instead of being mixed from forward/strafe/turn. */
    private boolean rawWheelMode = false;
    private double frontLeftPower, frontRightPower, backLeftPower, backRightPower;

    public MecanumDrive(HardwareMap hardwareMap) {
        frontLeft  = hardwareMap.get(DcMotor.class, HardwareNames.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, HardwareNames.FRONT_RIGHT);
        backLeft   = hardwareMap.get(DcMotor.class, HardwareNames.BACK_LEFT);
        backRight  = hardwareMap.get(DcMotor.class, HardwareNames.BACK_RIGHT);

        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /** Set the robot-relative drive command. Values are roughly in [-1, 1]. */
    public void drive(double forward, double strafe, double turn) {
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
        rawWheelMode = false;
    }

    /**
     * Testing only: set each wheel's power directly, skipping the mecanum mixing.
     * Stays in effect until {@link #drive} is called.
     */
    public void setWheelPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
        frontLeftPower = frontLeft;
        frontRightPower = frontRight;
        backLeftPower = backLeft;
        backRightPower = backRight;
        rawWheelMode = true;
    }

    /** Encoder positions in ticks: front left, front right, back left, back right. */
    public int[] getWheelPositions() {
        return new int[] {
                frontLeft.getCurrentPosition(), frontRight.getCurrentPosition(),
                backLeft.getCurrentPosition(), backRight.getCurrentPosition()
        };
    }

    @Override
    public void update() {
        if (!rawWheelMode) {
            frontLeftPower  = forward + strafe + turn;
            frontRightPower = forward - strafe - turn;
            backLeftPower   = forward - strafe + turn;
            backRightPower  = forward + strafe - turn;

            double max = 1.0;
            max = Math.max(max, Math.abs(frontLeftPower));
            max = Math.max(max, Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    @Override
    public void stop() {
        drive(0, 0, 0);
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (rawWheelMode) {
            telemetry.addData("Drive", "raw wheel powers");
        } else {
            telemetry.addData("Drive", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, turn);
        }
        telemetry.addData("  Wheel power", "FL %.2f  FR %.2f  BL %.2f  BR %.2f",
                frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}
