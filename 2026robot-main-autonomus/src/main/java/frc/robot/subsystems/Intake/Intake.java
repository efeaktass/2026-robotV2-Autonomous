package frc.robot.subsystems.Intake;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {

  private final SparkMax roller;
  private final SparkMax pivotLeader;
  private final SparkMax pivotFollower;

  private final RelativeEncoder encoder;
  private final SparkClosedLoopController pivotController;

  private static Intake instance;

  public static Intake getInstance() {
    if (instance == null) {
      instance = new Intake();
    }
    return instance;
  }

  private Intake() {
    roller = new SparkMax(IntakeConstants.kRollerPort, MotorType.kBrushless);
    pivotLeader = new SparkMax(IntakeConstants.kPivotLeadPort, MotorType.kBrushless);
    pivotFollower = new SparkMax(IntakeConstants.kPivotFollowerPort, MotorType.kBrushless);

    SparkMaxConfig leaderConfig = new SparkMaxConfig();
    leaderConfig
        .idleMode(IdleMode.kBrake)
        .inverted(false)
        .closedLoop
          .p(IntakeConstants.kP)
          .i(IntakeConstants.kI)
          .d(IntakeConstants.kD);

    pivotLeader.configure(
        leaderConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters
    );

    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig
        .idleMode(IdleMode.kBrake)
        .follow(IntakeConstants.kPivotLeadPort, true);

    pivotFollower.configure(
        followerConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters
    );

    SparkMaxConfig rollerConfig = new SparkMaxConfig();
    rollerConfig.idleMode(IdleMode.kBrake);

    roller.configure(
        rollerConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters
    );

    pivotController = pivotLeader.getClosedLoopController();
    encoder = pivotLeader.getEncoder();

    encoder.setPosition(0);
  }

  public void moveTo(double angle) {
    pivotController.setSetpoint(angle, ControlType.kPosition);
  }

  public void roller(boolean on) {
    roller.set(on ? IntakeConstants.rollerSpeed : 0.0);
  }

  public double getAngle() {
    return encoder.getPosition();
  }

  public void disable() {
    pivotLeader.stopMotor();
    roller.stopMotor();
  }
}
