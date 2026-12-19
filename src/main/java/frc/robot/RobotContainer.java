package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.*;
import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.roller.*;

/**
 * 第三课：在 Disabled 时选择实验，再在模拟 GUI 点击 Autonomous。
 */
public class RobotContainer {
    private final DriveSubsystem drive;
    private final CommandXboxController driver = new CommandXboxController(Constants.DRIVER_PORT);
    private final RollerSubsystem intake;
    private final RollerSubsystem shooterLeft;
    private final RollerSubsystem shooterRight;
    private final RollerSubsystem feeder;
    private final SendableChooser<Command> chooser = new SendableChooser<>();

    public RobotContainer() {
        if (RobotBase.isReal()) validateRealRollerCanIds();
        drive = new DriveSubsystem(RobotBase.isReal() ? new DriveIOReal() : new DriveIOSim());
        intake = new RollerSubsystem("Intake", createTalonFxRollerIO(Constants.INTAKE_ID, Constants.INTAKE_INVERTED));
        shooterLeft = new RollerSubsystem("Shooter Left",
                createTalonFxRollerIO(Constants.SHOOTER_LEFT_ID, Constants.SHOOTER_LEFT_INVERTED));
        shooterRight = new RollerSubsystem("Shooter Right",
                createTalonFxRollerIO(Constants.SHOOTER_RIGHT_ID, Constants.SHOOTER_RIGHT_INVERTED));
        feeder = new RollerSubsystem("Feeder", createVictorSpxRollerIO(Constants.FEEDER_ID, Constants.FEEDER_INVERTED));
        // Teleop: left stick Y drives and right stick X turns; left bumper is intake only.
        drive.setDefaultCommand(drive.runEnd(() -> {
            if (DriverStation.isTeleopEnabled() && driver.getHID().isConnected()) {
                double forward = MathUtil.applyDeadband(-driver.getLeftY(), Constants.DEADBAND);
                double turn = MathUtil.applyDeadband(driver.getRightX(), Constants.DEADBAND);
                drive.arcade(forward, turn);
            } else {
                drive.stop();
            }
        }, drive::stop));
        driver.leftBumper().and(DriverStation::isTeleopEnabled)
                .whileTrue(intake.runAt(Constants.ROLLER_LIMIT));
        
        driver.a().and(DriverStation::isTeleopEnabled)
                .whileTrue(shooterLeft.runAt(Constants.ROLLER_LIMIT).alongWith(shooterRight.runAt(Constants.ROLLER_LIMIT)).alongWith(feeder.runAt(Constants.ROLLER_LIMIT)));
        
        // Hold X to temporarily stop the drivetrain; releasing it restores manual drive.
        driver.x().and(DriverStation::isTeleopEnabled)
                .whileTrue(drive.run(drive::stop).finallyDo(interrupted -> drive.stop()));
        chooser.setDefaultOption("0 Stop", Commands.none());
        chooser.addOption("1 Open loop 0.15",
                drive.runEnd(() -> drive.setOutputs(0.15, 0.15), drive::stop).withTimeout(6));
        chooser.addOption("2 Arcade forward and turn",
                drive.runEnd(() -> drive.arcade(0.5, 0.2), drive::stop).withTimeout(6));
        if (RobotBase.isSimulation()) chooser.addOption("3 Closed loop 12 motor RPS",
                Commands.runOnce(drive::resetPID, drive)
                        .andThen(drive.runEnd(() -> drive.velocity(12, 12), drive::stop).withTimeout(6)));
        chooser.addOption("4 Left only 0.06",
                drive.runEnd(() -> drive.setOutputs(0.06, 0), drive::stop).withTimeout(1));
        chooser.addOption("5 Right only 0.06",
                drive.runEnd(() -> drive.setOutputs(0, 0.06), drive::stop).withTimeout(1));
        SmartDashboard.putData("AutoChooser", chooser);
    }

    private RollerIO createTalonFxRollerIO(int canId, boolean inverted) {
        if (RobotBase.isReal()) return new RollerIOTalonFX(canId, inverted);
        return new RollerIOSim();
    }

    private RollerIO createVictorSpxRollerIO(int canId, boolean inverted) {
        if (RobotBase.isReal()) return new RollerIOVictorSPX(canId, inverted);
        return new RollerIOSim();
    }

    private static void validateRealRollerCanIds() {
        int[] ids = { Constants.INTAKE_ID, Constants.SHOOTER_LEFT_ID,
                Constants.SHOOTER_RIGHT_ID, Constants.FEEDER_ID };
        String[] names = { "Intake TalonFX", "Shooter Left TalonFX",
                "Shooter Right TalonFX", "Feeder VictorSPX" };

        for (int i = 0; i < ids.length; i++) {
            if (ids[i] < 0 || ids[i] > 62) {
                throw new IllegalStateException(names[i] + " CAN ID is not configured: " + ids[i]);
            }
            for (int j = i + 1; j < ids.length; j++) {
                if (ids[i] == ids[j]) {
                    throw new IllegalStateException(names[i] + " and " + names[j]
                            + " use the same CAN ID: " + ids[i]);
                }
            }
            if (ids[i] == Constants.LEFT_LEADER || ids[i] == Constants.RIGHT_LEADER) {
                throw new IllegalStateException(names[i] + " CAN ID conflicts with a drivetrain leader: " + ids[i]);
            }
        }
    }

    public Command getAutonomousCommand() {
        return chooser.getSelected();
    }

    public void stopAll() {
        drive.stop();
        intake.stop();
        shooterLeft.stop();
        shooterRight.stop();
        feeder.stop();
    }
}
