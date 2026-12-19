package frc.robot.subsystems.roller;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * 一个通用滚轮 subsystem 类；Intake、Shooter 两侧和 Feeder 各自创建实例。
 */
public class RollerSubsystem extends SubsystemBase {
    private final String label;
    private final RollerIO io;
    private final RollerIO.Inputs inputs = new RollerIO.Inputs();

    public RollerSubsystem(String label, RollerIO io) {
        this.label = label;
        this.io = io;
        setName(label);
    }

    public void stop() {
        io.setOutput(0);
    }

    public Command runAt(double output) {
        // runEnd 自动要求当前 Subsystem；结束或被打断时归零。
        return runEnd(() -> io.setOutput(MathUtil.clamp(output, -Constants.ROLLER_LIMIT, Constants.ROLLER_LIMIT)), this::stop);
    }

    @Override
    public void periodic() {
        if (!DriverStation.isEnabled()) stop();
        io.updateInputs(inputs);
        SmartDashboard.putNumber(label + "/Output", inputs.output);
        SmartDashboard.putBoolean(label + "/HasMotorRps", inputs.hasMotorRps);
        if (inputs.hasMotorRps) SmartDashboard.putNumber(label + "/MotorRps", inputs.motorRps);
    }
}
