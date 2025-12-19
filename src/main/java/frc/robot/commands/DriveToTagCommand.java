package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Vision;

public class DriveToTagCommand extends Command {

    private final Drivetrain drivetrain;
    private final Vision vision;

    // PID 튜닝 값 (로봇 상황에 맞춰 조절 필요)
    private final PIDController turnController = new PIDController(0.02, 0, 0); // 회전 (P값 조절)
    private final PIDController forwardController = new PIDController(0.1, 0, 0); // 전진 (P값 조절)

    // 목표: 태그가 화면 영역의 3.0% 크기가 될 때까지 접근 (멈출 거리 설정)
    private final double TARGET_AREA = 3.0;

    public DriveToTagCommand(Drivetrain drivetrain, Vision vision) {
        this.drivetrain = drivetrain;
        this.vision = vision;
        addRequirements(drivetrain, vision); // 두 서브시스템을 독점 사용
    }

    @Override
    public void execute() {
        var result = vision.getLatestResult();

        if (result.hasTargets()) {
            var target = result.getBestTarget();

            // 1. 회전 제어 (Yaw 오차를 0으로 맞춤)
            // 타겟이 오른쪽에 있으면(Yaw > 0) 오른쪽으로 회전해야 함
            double rotationSpeed = -turnController.calculate(target.getYaw(), 0);

            // 2. 전진 제어 (Area 오차를 줄임)
            // 타겟이 작으면(멀면) 전진
            double forwardSpeed = 0;
            if (target.getArea() < TARGET_AREA) {
                forwardSpeed = forwardController.calculate(target.getArea(), TARGET_AREA);

                // 안전을 위해 전진 속도 제한 (최대 40%)
                if (forwardSpeed > 0.4)
                    forwardSpeed = 0.4;
            }

            // 3. 로봇 구동
            drivetrain.arcadeDrive(forwardSpeed, rotationSpeed);

        } else {
            // 태그가 안 보이면 정지
            drivetrain.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop(); // 버튼 떼면 정지
    }
}