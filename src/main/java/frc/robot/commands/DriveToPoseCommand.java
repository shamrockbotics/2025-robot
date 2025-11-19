package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;

public class DriveToPoseCommand extends Command {
  private final Drive drive;
  private final Pose2d targetPose;
  private final Pose3d targetPose3d;

  public DriveToPoseCommand(Drive drive, Pose3d targetPose) {
    this.drive = drive;
    this.targetPose = targetPose.toPose2d();
    this.targetPose3d = targetPose;
    addRequirements(drive);
  }

  @Override
  public void execute() {
    drive.driveToPose(targetPose3d);
  }

  @Override
  public boolean isFinished() {
    return drive.getPose().getTranslation().getDistance(targetPose.getTranslation()) < 0.1;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }
}
