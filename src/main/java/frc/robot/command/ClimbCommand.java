// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.command;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubSystem.ClimbSub;

public class ClimbCommand extends Command {
  private ClimbSub climb;
  private PIDController climbPID = new PIDController(0.001, 0, 0.0001); // Exemplo de valores de ganho (Ajustar)
  private ElevatorFeedforward ClimbFF = new ElevatorFeedforward(0.21, 0.81, 2.15,0); // Exemplo de valores de FF (Ajustar)
  private final double target;

  public ClimbCommand(ClimbSub climb, double target) {
    this.target = target;
    this.climb = climb;
    climbPID.reset();
    climbPID.setTolerance(0.09);
    addRequirements(climb);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    climbPID.reset();
  }

  @Override
  public void execute() {
    double output = climbPID.calculate(climb.getPosition(), target);

    double ffOutput = ClimbFF.calculate(climb.getVelocity());

    output += ffOutput;

    if ((output > 0 && climb.atUpperLimit()) ||
    (output < 0 && climb.atLowerLimit())) {
    output = 0;
    }

    climb.setMotor(MathUtil.clamp(output, -0.5, 0.5)); 
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    climb.STOP();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return climbPID.atSetpoint();
  }
}
