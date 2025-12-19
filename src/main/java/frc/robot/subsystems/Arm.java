package frc.robot.subsystems;

import java.util.function.Supplier;
import java.util.Map;

// 2025 REVLib Imports
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.techhounds.houndutil.houndlib.subsystems.BaseSingleJointedArm;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.MutAngle;
import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.CounterBase.EncodingType;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

// ★ Shuffleboard 관련 라이브러리 추가
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;

import frc.robot.Constants;
import frc.robot.PositionTracker;
import frc.robot.Constants.Arm.ArmPosition;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.Arm.*;

import edu.wpi.first.networktables.GenericEntry;

@LoggedObject
public class Arm extends SubsystemBase implements BaseSingleJointedArm<ArmPosition> {

    // ---------------------- ✨ 하드웨어 객체 ✨ ----------------------
    @Log
    private final SparkMax motor;
    private SparkMaxConfig motorConfig;

    @Log
    private final Encoder encoder;
    // ----------------------------------------------------------------

    @Log(groups = "control")
    private final ProfiledPIDController pidController = new ProfiledPIDController(kP, kI, kD, MOVEMENT_CONSTRAINTS);

    @Log(groups = "control")
    private final ArmFeedforward feedforwardController = new ArmFeedforward(kS, kG, kV, kA);

    private double simVelocity = 0.0;

    private final SingleJointedArmSim armSim = new SingleJointedArmSim(
            MOTOR_GEARBOX_REPR, GEARING, MOI, COM_DISTANCE_METERS, MIN_ANGLE_RADIANS, MAX_ANGLE_RADIANS, true,
            ArmPosition.TOP.value);

    @Log(groups = "control")
    private double feedbackVoltage = 0;
    @Log(groups = "control")
    private double feedforwardVoltage = 0;

    private final MutVoltage sysidAppliedVoltageMeasure = Volts.mutable(0);
    private final MutAngle sysidPositionMeasure = Radians.mutable(0);
    private final MutAngularVelocity sysidVelocityMeasure = RadiansPerSecond.mutable(0);

    private final SysIdRoutine sysIdRoutine;
    private final PositionTracker positionTracker;
    private final MechanismLigament2d ligament;
    private final Supplier<Pose3d> carriagePoseSupplier;
    private GenericEntry testAngleEntry;

    @Log
    private boolean initialized;

    public Arm(PositionTracker positionTracker, MechanismLigament2d ligament, Supplier<Pose3d> carriagePoseSupplier) {

        // 1. 모터 설정
        motorConfig = new SparkMaxConfig();
        motorConfig.inverted(MOTOR_INVERTED)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(CURRENT_LIMIT);
        motorConfig.encoder
                .positionConversionFactor(ENCODER_ROTATIONS_TO_METERS)
                .velocityConversionFactor(ENCODER_ROTATIONS_TO_METERS / 60);

        motor = new SparkMax(MOTOR_ID, MotorType.kBrushed);
        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // 2. 엔코더 설정
        encoder = new Encoder(ENCODER_PORT_A, ENCODER_PORT_B, false, EncodingType.k4X);
        encoder.setDistancePerPulse(ENCODER_ROTATIONS_TO_METERS);
        encoder.reset();

        this.positionTracker = positionTracker;
        this.ligament = ligament;
        this.carriagePoseSupplier = carriagePoseSupplier;

        positionTracker.setArmAngleSupplier(this::getPosition);

        setDefaultCommand(moveToCurrentGoalCommand());

        // SysId 설정
        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(4), null, null),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts.magnitude()),
                        log -> {
                            log.motor("arm-motor")
                                    .voltage(sysidAppliedVoltageMeasure.mut_replace(motor.getAppliedOutput() * 12.0,
                                            Volts))
                                    .angularPosition(sysidPositionMeasure.mut_replace(getPosition(), Radians))
                                    .angularVelocity(sysidVelocityMeasure.mut_replace(getVelocity(), RadiansPerSecond));
                        },
                        this));

        // =================================================================
        // 🌟 SHUFFLEBOARD 자동 설정 코드 (여기가 핵심입니다!) 🌟
        // =================================================================

        // 1. "Arm Tuner"라는 탭을 만듭니다.
        ShuffleboardTab tab = Shuffleboard.getTab("Arm Tuner");

        // 2. 엔코더 Raw 값 (가장 중요한 값)
        tab.addNumber("Encoder Raw", () -> (double) encoder.getRaw())
                .withPosition(0, 0)
                .withSize(2, 2)
                .withWidget(BuiltInWidgets.kGraph); // 그래프로 보여줌

        // 3. 현재 각도 (도, Degree)
        tab.addNumber("Angle (Deg)", () -> Math.toDegrees(getPosition()))
                .withPosition(2, 0)
                .withSize(2, 2)
                .withWidget(BuiltInWidgets.kTextView); // 큰 숫자로 보여줌

        // 4. 모터 전압 (내가 얼마나 힘을 주고 있는지)
        tab.addNumber("Applied Volts", () -> motor.getAppliedOutput() * 12.0)
                .withPosition(4, 0)
                .withSize(2, 1)
                .withWidget(BuiltInWidgets.kNumberBar) // 게이지 바
                .withProperties(Map.of("min", -12, "max", 12));

        // 5. 모터 전류 (부하량)
        tab.addNumber("Current (Amps)", () -> motor.getOutputCurrent())
                .withPosition(4, 1)
                .withSize(2, 1);

        // 6. PID 목표 각도
        tab.addNumber("Target Angle", () -> Math.toDegrees(pidController.getGoal().position))
                .withPosition(6, 0)
                .withSize(2, 1);

        testAngleEntry = tab.add("Test Input Angle", 0.0)
                .withWidget(BuiltInWidgets.kTextView) // 텍스트 입력창
                .withPosition(0, 2) // 위치 (원하는 곳으로 조정)
                .withSize(2, 1)
                .getEntry();
    }

    // ... (기존 메서드들은 그대로 유지) ...

    @Override
    public void periodic() {
        // Shuffleboard는 생성자에서 람다식(->)으로 연결했으므로,
        // 여기서 따로 업데이트 코드를 적지 않아도 자동으로 값이 바뀝니다!
    }

    @Override
    public void simulationPeriodic() {
        armSim.setInput(motor.getAppliedOutput() * 12.0);
        armSim.update(0.020);
        simVelocity = armSim.getVelocityRadPerSec();
        ligament.setAngle(Units.radiansToDegrees(getPosition()) + 270);
    }

    public boolean getInitialized() {
        return initialized;
    }

    @Log(groups = "components")
    public Pose3d getArmComponentPose() {
        return carriagePoseSupplier.get()
                .plus(new Transform3d(0.083, 0, 0, new Rotation3d()))
                .plus(new Transform3d(0, 0, 0, new Rotation3d(0, -getPosition(), 0)));
    }

    @Log(groups = "components")
    public Pose3d getClawComponentPose() {
        return getArmComponentPose().plus(new Transform3d(0.2585, 0, 0, new Rotation3d()));
    }

    @Log
    @Override
    public double getPosition() {
        // 1. Constants 파일에 있는 kOffset 값을 가져오도록 복구
        double offset = Constants.Arm.kOffset;

        // 2. 시뮬레이션/실제 로봇 분기
        if (RobotBase.isReal()) {
            return encoder.getDistance() + offset;
        } else {
            return armSim.getAngleRads();
        }
    }

    @Log
    public double getVelocity() {
        if (RobotBase.isReal())
            return encoder.getRate();
        else
            return armSim.getVelocityRadPerSec();
    }

    @Override
    public void resetPosition() {
        encoder.reset();
        initialized = true;
    }

    @Override
    public void setVoltage(double voltage) {
        voltage = MathUtil.clamp(voltage, -12, 12);
        motor.setVoltage(voltage);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            feedbackVoltage = pidController.calculate(getPosition());
            feedforwardVoltage = feedforwardController.calculate(getPosition(), pidController.getSetpoint().velocity);
            setVoltage(feedbackVoltage + feedforwardVoltage);
        }).withName("arm.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<ArmPosition> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(() -> pidController.reset(getPosition())),
                runOnce(() -> pidController.setGoal(goalPositionSupplier.get().value)),
                moveToCurrentGoalCommand().until(() -> pidController.atGoal()))
                .withTimeout(3).withName("arm.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(() -> pidController.reset(getPosition())),
                runOnce(() -> pidController.setGoal(goalPositionSupplier.get())),
                moveToCurrentGoalCommand().until(this::atGoal)).withName("arm.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta) {
        return moveToArbitraryPositionCommand(() -> pidController.getGoal().position + delta.get())
                .withName("arm.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> pidController.setGoal(getPosition())).andThen(moveToCurrentGoalCommand())
                .withName("arm.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            // 1. 하드웨어 엔코더를 0으로 리셋
            encoder.reset();

            // 2. 리셋된 현재 각도(-90도)를 다시 읽어옴
            double newAngle = getPosition();

            // 3. PID 컨트롤러에게 "여기가 목표야!"라고 알려줌 (중요!)
            // 이걸 안 하면 로봇이 옛날 목표(-105)로 다시 가려고 합니다.
            pidController.reset(newAngle);
            pidController.setGoal(newAngle);

            // 4. 로그 출력 (성공 확인용)
            System.out.println("✅ Arm Reset Complete! Angle: " + Math.toDegrees(newAngle));

        }).withName("arm.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(12.0 * speed.get()), () -> setVoltage(0)).withName("arm.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(motor::stopMotor).finallyDo((d) -> pidController.reset(getPosition()))
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("arm.coastMotorsCommand");
    }

    public Command resetControllersCommand() {
        return Commands.runOnce(() -> pidController.reset(getPosition()))
                .andThen(Commands.runOnce(() -> pidController.setGoal(getPosition())));
    }

    public boolean atGoal() {
        return pidController.atGoal();
    }

    public Command runManualCommand(double speed) {
        return run(() -> {
            // 1. 수동으로 전압 줘서 움직임
            setVoltage(speed * 12.0);

            // 2. [핵심 수정] 현재 위치를 '새로운 목표'로 계속 업데이트!
            // 이 줄이 없으면 로봇은 옛날 목표(-90)만 기억합니다.
            double currentPos = getPosition();
            pidController.reset(currentPos);
            pidController.setGoal(currentPos); // <--- ★★★ 이거 추가하세요!!! ★★★

        }).withName("arm.runManual");
    }

    public Command holdManualCommand() {
        return run(() -> {
            double pidOutput = pidController.calculate(getPosition());
            double ffOutput = feedforwardController.calculate(getPosition(), 0);
            setVoltage(pidOutput + ffOutput);
        }).withName("arm.holdManual");
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("Arm-Quasistatic");
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("Arm-Dynamic");
    }

    public double getTestAngleInput() {
        // 기본값 0.0 (값이 없으면 0 리턴)
        return testAngleEntry.getDouble(0.0);
    }

    public Command autoHomeTopCommand() {
        // 1. 위로 올라가는 전압 (3.0V) - 방향이 반대면 -3.0V로 바꾸세요
        double homingVoltage = 5.0;

        return Commands.sequence(
                // 단계 1: 0.5초 동안은 무조건 밀어서 움직임을 만듦 (Stop 방지)
                run(() -> setVoltage(homingVoltage)).withTimeout(0.5),

                // 단계 2: 계속 밀면서 '속도'가 0에 가까워지는지 감시
                run(() -> setVoltage(homingVoltage))
                        .until(() -> Math.abs(getVelocity()) < 0.1) // 속도가 거의 0이면 (멈추면) 끝냄
                        .withTimeout(3.0), // (안전장치) 3초가 지나도 안 멈추면 강제 종료

                // 단계 3: 멈췄으니 0점 세팅
                runOnce(() -> {
                    setVoltage(0);
                    encoder.reset(); // 엔코더 하드웨어 값을 0으로

                    // 오프셋이 +90도이므로, 이제 현재 위치는 +90도가 됨
                    double resetAngle = getPosition();
                    pidController.reset(resetAngle); // PID에게 "여기 90도야"라고 알림
                    pidController.setGoal(resetAngle);

                    System.out.println("✅ Homing Complete: Stuck at Top (+90 deg)");
                })

        ).withName("Arm.AutoHomeTop");
    }
}