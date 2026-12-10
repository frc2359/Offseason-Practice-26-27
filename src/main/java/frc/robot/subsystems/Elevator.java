package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Subsystem;

import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import com.revrobotics.spark.*;

public class Elevator implements Subsystem {
    public static final SparkFlex leftMotor = new SparkFlex(60, SparkLowLevel.MotorType.kBrushless);
    public static final SparkFlex rightMotor = new SparkFlex(61, SparkLowLevel.MotorType.kBrushless);

    public static double motorSpeed = 10.0;

    public static void intake() {
        leftMotor.set(motorSpeed);
        rightMotor.set(-motorSpeed);
    }

    public static void outtake() {
        leftMotor.set(-motorSpeed);
        rightMotor.set(motorSpeed);
    }

    public static void stop() {
        leftMotor.set(0);
        rightMotor.set(0);
    }

}
