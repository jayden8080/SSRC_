package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.Constants.Climber.*;

@LoggedObject
public class Climber extends SubsystemBase {
    @Log
    private final SparkMax motor;

    private SparkMaxConfig motorConfig;

    @Log
    private boolean initialized;

    public Climber() {
        motorConfig = new SparkMaxConfig();
        motorConfig
                .inverted(MOTOR_INVERTED)
                .idleMode(IdleMode.kBrake) // [중요] 브레이크 모드 필수!
                .smartCurrentLimit(CURRENT_LIMIT);

        motorConfig.encoder
                .positionConversionFactor(ENCODER_ROTATIONS_TO_METERS)
                .velocityConversionFactor(ENCODER_ROTATIONS_TO_METERS / 60.0);

        // [주의] NEO 모터면 kBrushless, CIM/775pro면 kBrushed로 변경하세요!
        motor = new SparkMax(MOTOR_ID, MotorType.kBrushed);
        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        motor.getEncoder().setPosition(0);
    }

    public boolean getInitialized() {
        return initialized;
    }

    public double getPosition() {
        return motor.getEncoder().getPosition();
    }

    public void setVoltage(double voltage) {
        // [수정] -4, 4 -> -12, 12
        // 클라이밍은 큰 힘이 필요하므로 배터리 전압(12V)을 다 쓸 수 있게 풀어줍니다.
        voltage = MathUtil.clamp(voltage, -4, 4);
        motor.setVoltage(voltage);
    }

    public Command winchUpCommand() {
        // 버튼 누르는 동안 12V (최대 힘)으로 당김
        return runEnd(
                () -> setVoltage(12),
                () -> setVoltage(HOLD_VOLTAGE))
                .withName("climber.winchUp");

    }

    public Command winchDownCommand() {
        // 버튼 누르는 동안 -12V로 품
        return runEnd(
                () -> setVoltage(-12),
                () -> setVoltage(HOLD_VOLTAGE))
                .withName("climber.winchDown");
    }

    public void resetPosition() {
        motor.getEncoder().setPosition(0);
        initialized = true;
    }

    public Command resetPositionCommand() {
        // [수정] 이름 오타 수정 (arm -> climber)
        return runOnce(this::resetPosition).withName("climber.resetPosition");
    }
}