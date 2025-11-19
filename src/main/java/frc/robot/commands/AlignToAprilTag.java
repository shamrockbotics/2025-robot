package frc.robot.commands;

import static frc.robot.subsystems.vision.VisionConstants.robotToCamera0;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import java.util.function.Supplier;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

public class AlignToAprilTag extends Command {
  public PhotonCamera photonCamera;
  private static int TAG_TO_CHASE;
  private static final Transform3d TAG_TO_GOAL =
      new Transform3d(new Translation3d(0.0, 1.0, 0.0), new Rotation3d(0.0, 0.0, 180.0));
  public final Drive driveSubsystem;
  private final Supplier<Pose2d> poseSupplier;
  private PhotonTrackedTarget lastTarget;

  public AlignToAprilTag(
      Drive drive, PhotonCamera pCamera, Supplier<Pose2d> poseSupply, int tagToChase) {
    this.driveSubsystem = drive;
    this.photonCamera = pCamera;
    this.poseSupplier = poseSupply;
    this.TAG_TO_CHASE = tagToChase;
  }

  public void initialize() {
    lastTarget = null;
    var robotPose = poseSupplier.get();
  }

  public void execute() {
    var robotPose2d = poseSupplier.get();
    var robotPose =
        new Pose3d(
            robotPose2d.getX(),
            robotPose2d.getY(),
            0.0,
            new Rotation3d(0.0, 0.0, robotPose2d.getRotation().getRadians()));
    var photonRes = photonCamera.getLatestResult();
    if (photonRes.hasTargets()) {
      var targetOpt =
          photonRes.getTargets().stream()
              .filter(t -> t.getFiducialId() == TAG_TO_CHASE)
              .filter(t -> !t.equals(lastTarget) && t.getPoseAmbiguity() <= .2)
              .findFirst();
      if (targetOpt.isPresent()) {
        var target = targetOpt.get();
        lastTarget = target;
        var cameraPose = robotPose.transformBy(robotToCamera0);
      }
    }
  }
}
