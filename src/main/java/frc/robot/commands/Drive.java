package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drivetrain;

public class Drive {

  private final Drivetrain drivetrain;

  private final PIDController xController = new PIDController(2.0, 0.0, 0.0);

  private final PIDController yController = new PIDController(2.0, 0.0, 0.0);

  private final PIDController rotationController = new PIDController(4.0, 0.0, 0.0);

  private final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric();

  public Drive(Drivetrain drivetrain) {

    this.drivetrain = drivetrain;

    rotationController.enableContinuousInput(-Math.PI, Math.PI);

    xController.setTolerance(0.05);
    yController.setTolerance(0.05);
    rotationController.setTolerance(Math.toRadians(2));
  }

  public Command toPose(Pose2d target) {

    return drivetrain.runOnce(() -> {
      xController.reset();
      yController.reset();
      rotationController.reset();
    })
        .andThen(

            drivetrain.applyRequest(() -> {

              Pose2d current = drivetrain.getState().Pose;

              double xSpeed = xController.calculate(current.getX(), target.getX());

              double ySpeed = yController.calculate(current.getY(), target.getY());

              double rotationSpeed = rotationController
                  .calculate(current.getRotation().getRadians(), target.getRotation().getRadians());

              // Limit maximum speeds
              xSpeed = MathUtil.clamp(xSpeed, -2.0, 2.0);
              ySpeed = MathUtil.clamp(ySpeed, -2.0, 2.0);
              rotationSpeed = MathUtil.clamp(rotationSpeed, -3.0, 3.0);

              return driveRequest.withVelocityX(xSpeed).withVelocityY(ySpeed).withRotationalRate(rotationSpeed);
            })

        )
        .until(() -> xController.atSetpoint() && yController.atSetpoint() && rotationController.atSetpoint())
        .finallyDo(interrupted -> drivetrain.setControl(new SwerveRequest.Idle()));
  }
}
