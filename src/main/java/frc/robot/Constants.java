package frc.robot;

import java.util.List;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.techhounds.houndutil.houndlib.leds.BaseLEDSection;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.subsystems.LEDs.LEDState;

public class Constants {

    public static final double LOOP_TIME = 0.020; // 20ms

    public static final class Vision {
        // 카메라가 바닥에서 얼마나 높이 있는지 (미터)
        public static final double CAMERA_HEIGHT_METERS = 0.44;

        // AprilTag의 높이 (Reefscape 매뉴얼 기준, 약 0.4~0.5m 추정)
        public static final double TARGET_HEIGHT_METERS = 0.17;

        // 카메라가 위/아래로 꺾인 각도 (라디안)
        public static final double CAMERA_PITCH_RADIANS = Math.toRadians(-5);

        // 태그 중앙에서 파이프까지의 거리 (미터)
        // 예: 태그 중심에서 왼쪽 파이프까지 17cm라면 0.17
        public static final double BRANCH_OFFSET_METERS_R = 0.83;
        public static final double BRANCH_OFFSET_METERS_L = -0.13;

    }

    // ... (Drivetrain 클래스는 변경 없음) ...
    public static final class Drivetrain {
        public static final int LEFT_PRIMARY_MOTOR_ID = 3;
        public static final int LEFT_SECONDARY_MOTOR_ID = 4;
        public static final int RIGHT_PRIMARY_MOTOR_ID = 1;
        public static final int RIGHT_SECONDARY_MOTOR_ID = 2;
        public static final boolean LEFT_DRIVE_MOTORS_INVERTED = false;
        public static final boolean RIGHT_DRIVE_MOTORS_INVERTED = true;
        public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(22);
        public static final double GEARING = 8.45;
        public static final double WHEEL_RADIUS_METERS = Units.inchesToMeters(3) / 0.9788265228;
        public static final double WHEEL_CIRCUMFERENCE = 2 * Math.PI * WHEEL_RADIUS_METERS;
        public static final double ENCODER_ROTATIONS_TO_METERS = WHEEL_CIRCUMFERENCE / GEARING;
        public static final int CURRENT_LIMIT = 60;
        public static final DCMotor GEARBOX_REPR = DCMotor.getNEO(2);
        public static final double MOI = 2;
        public static final double MASS_KG = 32;
        public static final double WHEEL_COF = 1.0;

        public static final double VELOCITY_kP = RobotBase.isReal() ? 1.5 : 1.4078;
        public static final double VELOCITY_kI = 0.0;
        public static final double VELOCITY_kD = 0.0;
        public static final double kS = RobotBase.isReal() ? 0.29971 : 0.057644;
        public static final double kV_LINEAR = RobotBase.isReal() ? 2.4 : 2.159;
        public static final double kA_LINEAR = RobotBase.isReal() ? 0.56555 : 0.24174;
        public static final double kV_ANGULAR = RobotBase.isReal() ? 1.2427 : 2.1403;
        public static final double kA_ANGULAR = RobotBase.isReal() ? 0.0859 : 0.42056;

        public static final double POSITION_kP = 1.5;
        public static final double POSITION_kI = 0.0;
        public static final double POSITION_kD = 0.0;
        public static final double ROTATION_kP = 2.0;
        public static final double ROTATION_kI = 0.0;
        public static final double ROTATION_kD = 0.0;

        public static final double RAMSETE_B = 3;
        public static final double RAMSETE_ZETA = 0.7;

        public static final double MAX_DRIVING_VELOCITY_METERS_PER_SECOND = 5.0;
        public static final double MAX_DRIVING_ACCELERATION_METERS_PER_SECOND_SQUARED = 8;
        public static final double MAX_ANGULAR_VELOCITY_RADIANS_PER_SECOND = 20;
        public static final double MAX_ANGULAR_ACCELERATION_RADIANS_PER_SECOND_SQUARED = 40;

        public static final TrapezoidProfile.Constraints MOVEMENT_CONSTRAINTS = new TrapezoidProfile.Constraints(
                MAX_DRIVING_VELOCITY_METERS_PER_SECOND,
                MAX_DRIVING_ACCELERATION_METERS_PER_SECOND_SQUARED);
        public static final TrapezoidProfile.Constraints ROTATION_CONSTRAINTS = new TrapezoidProfile.Constraints(
                MAX_ANGULAR_VELOCITY_RADIANS_PER_SECOND,
                MAX_ANGULAR_ACCELERATION_RADIANS_PER_SECOND_SQUARED);
        public static final DifferentialDriveKinematics KINEMATICS = new DifferentialDriveKinematics(
                TRACK_WIDTH_METERS);
        public static final RobotConfig ROBOT_CONFIG = new RobotConfig(
                MASS_KG, MOI,
                new ModuleConfig(
                        WHEEL_RADIUS_METERS,
                        MAX_DRIVING_VELOCITY_METERS_PER_SECOND,
                        WHEEL_COF, GEARBOX_REPR, CURRENT_LIMIT, 2),
                TRACK_WIDTH_METERS);
    }

    // -------------------------------------------------------------------------
    // ⏫ Elevator (리미트 스위치 포트 추가됨)
    // -------------------------------------------------------------------------
    public static final class Elevator {

        public static enum ElevatorPosition {
            BOTTOM(0.0698), INTAKE_PREP(0.55), INTAKE(0.355), ALGAE_L2(0.884), ALGAE_L3(1.234),
            L1(0.323), L2(0.31), L3(0.70), L4(1.27), TOP(1.57);

            public final double value;

            private ElevatorPosition(double value) {
                this.value = value;
            }

            public static final double TIME_TO_L1 = 0.40;
            public static final double TIME_TO_L2 = 0.60;
            public static final double TIME_TO_L3 = 1.00;
            public static final double TIME_TO_L4 = 2.00;
            public static final double TIME_TO_TOP = 2.50;
            public static final double TIME_TO_INTAKE_PREP = 0.80;

            public static final double TIME_TO_L1_BT = 0.40;
            public static final double TIME_TO_L2_BT = 0.60;
            public static final double TIME_TO_L3_BT = 1.00;
            public static final double TIME_TO_L4_BT = 2.00;
            public static final double TIME_TO_TOP_BT = 2.50;
        }

        public static final int SWITCH_BOTTOM_PORT = 0; // 하단(Home) 스위치
        public static final int SWITCH_L1_PORT = 1; // L1 스위치
        public static final int SWITCH_L2_PORT = 2; // L2 스위치
        public static final int SWITCH_L3_PORT = 3; // L3 스위치
        public static final int SWITCH_L4_PORT = 4; // L4 스위치
        // public static final int SWITCH_TOP_PORT = 5;

        public static final double MOTION_LIMIT = 0.3;
        public static final double SCORING_MOVEMENT = -0.25;
        public static final int MOTOR_ID = 5;
        public static final boolean MOTOR_INVERTED = false;

        public static final double ENCODER_PULSES_TO_METERS = 0.0001;

        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getVex775Pro(1);
        public static final double GEARING = 64.0;
        public static final double MASS_KG = Units.lbsToKilograms(20);
        public static final double DRUM_RADIUS_METERS = Units.inchesToMeters(1.32) / 2.0;
        public static final double DRUM_CIRCUMFERENCE = 2.0 * Math.PI * DRUM_RADIUS_METERS;
        public static final double ENCODER_ROTATIONS_TO_METERS = DRUM_CIRCUMFERENCE / GEARING;
        public static final double MIN_HEIGHT_METERS = 0.005;
        public static final double MAX_HEIGHT_METERS = 1.57;
        public static final int CURRENT_LIMIT = 60;

        public static final double kP = 50;
        public static final double kI = 0;
        public static final double kD = 5;
        public static final double kS = 0.095388;
        public static final double kG = 0.54402;
        public static final double kV = 7.43;
        public static final double kA = 1.0;
        public static final double TOLERANCE = 0.02;

        public static final double MAX_VELOCITY_METERS_PER_SECOND = 1.3;
        public static final double MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 3;
        public static final TrapezoidProfile.Constraints MOVEMENT_CONSTRAINTS = new TrapezoidProfile.Constraints(
                MAX_VELOCITY_METERS_PER_SECOND, MAX_ACCELERATION_METERS_PER_SECOND_SQUARED);
    }

    public static final class Arm {
        public static enum ArmPosition {
            BOTTOM(-Math.PI / 2.0 + Units.degreesToRadians(5)),
            HORIZONTAL(0),
            L1(0),
            L2(Units.degreesToRadians(55)),
            L3(Units.degreesToRadians(55)),
            L4(1.033),
            TOP(Math.PI / 2.0);

            public final double value;

            private ArmPosition(double value) {
                this.value = value;
            }
        }

        // [중요] 오프셋 -90도 (바닥 기준)
        public static final double kOffset = Math.toRadians(90.0);

        public static final double MOTION_LIMIT = -0.7;

        // [수정] 스코어링 때 살짝 내리는 각도 (너무 크면 위험하므로 -15도로 설정)
        // 기존 -0.8은 약 -45도라서 너무 큽니다.
        public static final double SCORING_MOVEMENT = Units.degreesToRadians(-15.0);

        public static final int MOTOR_ID = 6;
        public static final int ENCODER_PORT_A = 8;
        public static final int ENCODER_PORT_B = 9;

        // [중요] 모터 방향 반전 (PID 방향 맞춤)
        public static final boolean MOTOR_INVERTED = false;

        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getNEO(1);
        public static final double GEARING = 26.9;
        public static final double MASS_KG = Units.lbsToKilograms(10);
        public static final double COM_DISTANCE_METERS = Units.inchesToMeters(6);
        public static final double MOI = SingleJointedArmSim.estimateMOI(COM_DISTANCE_METERS, MASS_KG);

        // [중요] 엔코더 스케일 400 (100 PPR)
        public static final double ENCODER_ROTATIONS_TO_METERS = (2 * Math.PI) / 400.0;

        public static final double MIN_ANGLE_RADIANS = -Math.PI / 2.0;
        public static final double MAX_ANGLE_RADIANS = Math.PI / 2.0;

        // 전류 제한 넉넉하게
        public static final int CURRENT_LIMIT = 60;

        // =================================================================
        // ⚡ PID 및 피드포워드 수정 (여기가 핵심!) ⚡
        // =================================================================

        // [수정] kP가 0이면 모터가 힘을 아예 안 씁니다! 8.0으로 설정.
        public static final double kP = 2.73;
        public static final double kI = 0.03;
        public static final double kD = 1.72;
        public static final double kS = 0.0;

        // [수정] kG (중력 보상): 3.0은 조금 셀 수 있어 1.5로 시작 (떨리면 올리세요)
        public static final double kG = 2.995;// 가벼울 시 2.8

        // kV (속도 보상): 3.0 유지
        public static final double kV = 0.0;
        public static final double kA = 0.0; // 가속도 보조 살짝 추가

        public static final double TOLERANCE = 0.02;

        // [수정] 속도 제한 해제 (빠르게 이동)
        public static final double MAX_VELOCITY_METERS_PER_SECOND = 6.0;
        public static final double MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 6.0;

        public static final TrapezoidProfile.Constraints MOVEMENT_CONSTRAINTS = new TrapezoidProfile.Constraints(
                MAX_VELOCITY_METERS_PER_SECOND, MAX_ACCELERATION_METERS_PER_SECOND_SQUARED);
    }

    public static final class Intake {
        public static final int MOTOR_ID = 13;
        public static final boolean MOTOR_INVERTED = true;
        public static final int CURRENT_LIMIT = 60;
    }

    public static final class Climber {
        public static final int MOTOR_ID = 12;
        public static final boolean MOTOR_INVERTED = false;
        public static final int CURRENT_LIMIT = 60;
        public static final double MIN_POSITION_METERS = 0.0;
        public static final double MAX_POSITION_METERS = 1.0;
        public static final double GEARING = 64.0;
        public static final double MASS_KG = Units.lbsToKilograms(80);
        public static final double SPOOL_RADIUS_METERS = Units.inchesToMeters(0.5);
        public static final double SPOOL_CIRCUMFERENCE = 2.0 * Math.PI * SPOOL_RADIUS_METERS;
        public static final double ENCODER_ROTATIONS_TO_METERS = SPOOL_CIRCUMFERENCE * GEARING;
        public static final double HOLD_VOLTAGE = 0.25;

    }

    public static final class LEDs {
        public static enum LEDSection implements BaseLEDSection {
            ELEVATOR_LEFT(5, 59, false), ELEVATOR_TOP(60, 89, true), ELEVATOR_TOP_LEFT(60, 74, false),
            ELEVATOR_TOP_RIGHT(75, 89, true), ELEVATOR_RIGHT(90, 146, true), MIDDLE(147, 167, false),
            HOPPER_RIGHT(166, 198, true), HOPPER_RIGHT_FULL(166, 218, true), HOPPER_TOP(199, 238),
            HOPPER_LEFT(239, 273), HOPPER_LEFT_FULL(219, 273), HOPPER_ARCH(274, 298),
            HOPPER_ARCH_LEFT(274, 289), HOPPER_ARCH_RIGHT(290, 305, true), ALL(0, 305, true);

            private final int startIdx;
            private final int endIdx;
            private final boolean inverted;

            private LEDSection(int startIdx, int endIdx, boolean inverted) {
                this.startIdx = startIdx;
                this.endIdx = endIdx;
                this.inverted = inverted;
            }

            private LEDSection(int startIdx, int endIdx) {
                this(startIdx, endIdx, false);
            }

            @Override
            public int start() {
                return startIdx;
            }

            @Override
            public int end() {
                return endIdx;
            }

            @Override
            public boolean inverted() {
                return inverted;
            }

            @Override
            public int length() {
                return endIdx - startIdx + 1;
            }
        }

        public static final int PORT = 99;
        public static final int LENGTH = 333;
        public static final List<LEDState> DEFAULT_STATES = List.of();
    }

    public static final class Controls {
        public static final double JOYSTICK_INPUT_RATE_LIMIT = 15.0;
        public static final double JOYSTICK_INPUT_DEADBAND = 0.1;
        public static final double JOYSTICK_CURVE_EXP = 2;
        public static final double JOYSTICK_ROT_CURVE_EXP = 3;
        public static final double JOYSTICK_ROT_LIMIT = 0.8;
    }

    public static Object ElevatorPosition;
}