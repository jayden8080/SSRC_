package frc.robot.subsystems;

import java.util.function.Supplier;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.PositionTracker;
import frc.robot.Constants;
import frc.robot.Constants.Elevator.ElevatorPosition;

import static frc.robot.Constants.Elevator.*;

@LoggedObject
public class Elevator extends SubsystemBase implements BaseLinearMechanism<ElevatorPosition> {

    @Log
    private final SparkMax motor;
    private final SparkMaxConfig motorConfig;

    private final DigitalInput bottomSwitch;
    private final DigitalInput l1Switch;
    private final DigitalInput l2Switch;
    private final DigitalInput l3Switch;
    private final DigitalInput l4Switch;

    @Log
    private int lastKnownLevel = 0;

    private final double MOVE_SPEED = 1;

    @Log
    private boolean initialized = false;

    private final PositionTracker positionTracker;
    private final MechanismLigament2d ligament;

    public Elevator(PositionTracker positionTracker, MechanismLigament2d ligament) {
        bottomSwitch = new DigitalInput(Constants.Elevator.SWITCH_BOTTOM_PORT);
        l1Switch = new DigitalInput(Constants.Elevator.SWITCH_L1_PORT);
        l2Switch = new DigitalInput(Constants.Elevator.SWITCH_L2_PORT);
        l3Switch = new DigitalInput(Constants.Elevator.SWITCH_L3_PORT);
        l4Switch = new DigitalInput(Constants.Elevator.SWITCH_L4_PORT);

        motorConfig = new SparkMaxConfig();
        motorConfig.inverted(MOTOR_INVERTED)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(CURRENT_LIMIT)
                .openLoopRampRate(0.0)
                .closedLoopRampRate(0.25);

        motorConfig.encoder
                .positionConversionFactor(1.0)
                .velocityConversionFactor(1.0);

        motor = new SparkMax(MOTOR_ID, MotorType.kBrushed);
        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        this.positionTracker = positionTracker;
        this.ligament = ligament;
        positionTracker.setElevatorPositionSupplier(this::getPosition);

        setDefaultCommand(run(() -> setVoltage(0)));
    }

    @Override
    public void periodic() {
        // 현재 어떤 스위치가 눌렸는지 기억
        if (isBottomLimitPressed()) {
            lastKnownLevel = 0;
            initialized = true;
        } else if (isL1LimitPressed())
            lastKnownLevel = 1;
        else if (isL2LimitPressed())
            lastKnownLevel = 2;
        else if (isL3LimitPressed())
            lastKnownLevel = 3;
        else if (isL4LimitPressed())
            lastKnownLevel = 4;

        SmartDashboard.putNumber("Elevator/CurrentLevel(Memory)", lastKnownLevel);
        SmartDashboard.putBoolean("Elevator/SW_L2", isL2LimitPressed());
        SmartDashboard.putBoolean("Elevator/SW_L3", isL3LimitPressed());

        ligament.setLength(getPosition());
    }

    public boolean isBottomLimitPressed() {
        return !bottomSwitch.get();
    }

    public boolean isL1LimitPressed() {
        return !l1Switch.get();
    }

    public boolean isL2LimitPressed() {
        return !l2Switch.get();
    }

    public boolean isL3LimitPressed() {
        return !l3Switch.get();
    }

    public boolean isL4LimitPressed() {
        return !l4Switch.get();
    }

    public boolean getInitialized() {
        return initialized;
    }

    @Log(groups = "components")
    public Pose3d getFrameComponentPose() {
        return new Pose3d(0.14, 0, 0.13, new Rotation3d());
    }

    @Log(groups = "components")
    public Pose3d getStageComponentPose() {
        double approximateHeight = lastKnownLevel * 0.3;
        Transform3d transform = new Transform3d();
        if (approximateHeight > 0.706) {
            transform = new Transform3d(0, 0, approximateHeight - 0.706, new Rotation3d());
        }
        return new Pose3d(0.14, 0, 0.169, new Rotation3d()).plus(transform);
    }

    @Log(groups = "components")
    public Pose3d getCarriageComponentPose() {
        return new Pose3d(0.14, 0, 0.247 + getPosition(), new Rotation3d());
    }

    @Override
    public double getPosition() {
        return (double) lastKnownLevel;
    }

    @Override
    public void resetPosition() {
        lastKnownLevel = 0;
        initialized = true;
    }

    @Override
    public void setVoltage(double voltage) {
        if (voltage < 0 && isBottomLimitPressed())
            voltage = 0;
        if (voltage > 0 && isL4LimitPressed())
            voltage = 0;
        motor.setVoltage(voltage);
    }

    // --- 이동 로직 수정 ---
    @Override
    public Command moveToPositionCommand(Supplier<ElevatorPosition> goalPositionSupplier) {
        return Commands.defer(() -> {
            int targetLevel = mapEnumToLevel(goalPositionSupplier.get());

            return run(() -> {
                // 현재 기억 lastKnownLevel과 목표 targetLevel 비교
                if (targetLevel > lastKnownLevel) {
                    setVoltage(-12.0); // 위로
                } else if (targetLevel < lastKnownLevel) {
                    setVoltage(12.0); // 아래로
                } else {
                    if (!isLevelSwitchPressed(targetLevel)) {

                        setVoltage(0);
                    } else {
                        setVoltage(0);
                    }
                }
            })
                    .until(() -> isLevelSwitchPressed(targetLevel))
                    .finallyDo(() -> setVoltage(0));

        }, java.util.Set.of(this)).withName("elevator.moveToLevel");
    }

    private int mapEnumToLevel(ElevatorPosition pos) {
        if (pos == ElevatorPosition.BOTTOM)
            return 0;
        if (pos == ElevatorPosition.L1)
            return 1;
        if (pos == ElevatorPosition.L2)
            return 2;
        if (pos == ElevatorPosition.L3)
            return 3;
        if (pos == ElevatorPosition.L4)
            return 4;
        return 0;
    }

    private boolean isLevelSwitchPressed(int level) {
        switch (level) {
            case 0:
                return isBottomLimitPressed();
            case 1:
                return isL1LimitPressed();
            case 2:
                return isL2LimitPressed();
            case 3:
                return isL3LimitPressed();
            case 4:
                return isL4LimitPressed();
            default:
                return false;
        }
    }

    // ... (나머지 호환성 메서드는 이전과 동일하게 유지) ...
    @Override
    public Command moveToCurrentGoalCommand() {
        return runOnce(() -> {
        }).withName("elevator.NoOp");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        return runOnce(() -> {
        }).withName("elevator.NoOp");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta) {
        return runOnce(() -> {
        }).withName("elevator.NoOp");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return run(() -> setVoltage(0)).withName("elevator.hold");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("elevator.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(12.0 * speed.get()), () -> setVoltage(0));
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(motor::stopMotor);
    } // 간략화

    public Command resetControllersCommand() {
        return runOnce(this::resetPosition);
    }

    public Command stopCommand() {
        return runOnce(() -> setVoltage(0));
    }

    public Command autoHomingCommand() {
        return run(() -> setVoltage(5.0)) // 천천히 내려갑니다 (전압 -5V)_수정_엘리베이터 줄 감는 방향 바꿈
                .until(this::isBottomLimitPressed) // 바닥 스위치가 눌릴 때까지 계속함
                .andThen(runOnce(this::resetPosition)) // 눌리면 0층 기억
                .andThen(stopCommand()) // 4. 모터 정지
                .withName("Elevator.AutoHoming");
    }
}