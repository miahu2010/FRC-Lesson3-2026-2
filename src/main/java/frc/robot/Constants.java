package frc.robot;

/**
 * 集中保存端口和教学参数。示例 CAN ID 不代表你们当前实车接线。
 */
public final class Constants {
    private Constants() {
    }

    public static final int DRIVER_PORT = 0; // DS USB Devices 的第 0 槽
    public static final double DEADBAND = 0.08;
    public static final double DRIVE_LIMIT = 0.75;
    public static final double ROLLER_LIMIT = 0.75;
    public static final double LOOP_SECONDS = 0.02;
    public static final double DRIVE_VELOCITY_KP = 0.04;
    public static final double DRIVE_VELOCITY_KI = 0.0;
    public static final double DRIVE_VELOCITY_KD  = 0.0;
    public static final int LEFT_LEADER = 3, LEFT_FOLLOWER = 2;
    public static final int RIGHT_LEADER = 1, RIGHT_FOLLOWER = 0;
    // 原来的 ID 4 和 7 暂保留；请在确认 Tuner X 设备清单后核对并替换。
    public static final int INTAKE_ID = 4;
    public static final int SHOOTER_LEFT_ID = 7;
    public static final int SHOOTER_RIGHT_ID = 15; // TODO: 填右侧 TalonFX 的实际 CAN ID
    public static final int FEEDER_ID = 5; // TODO: 填 Feeder VictorSPX 的实际 CAN ID
    // 暂用默认方向，架空逐个验证后再改。
    public static final boolean INTAKE_INVERTED = true;
    public static final boolean SHOOTER_LEFT_INVERTED = true;
    public static final boolean SHOOTER_RIGHT_INVERTED = true;
    public static final boolean FEEDER_INVERTED = true;
    public static final double STATOR_LIMIT_AMPS = 30.0; // 教学起始值，需按机构评审
}
