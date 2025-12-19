package frc.robot;

import java.util.Map;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.Arm.ArmPosition;
import frc.robot.Constants.Elevator.ElevatorPosition;
import frc.robot.CoralSim.CoralSimLocation;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Elevator;

public class RobotCommands {

        // 마지막으로 설정된 목표 층수 (Scoring 때 사용)
        public static ScoreLevel lastScore = ScoreLevel.None;

        /**
         * [준비] 엘리베이터와 팔을 해당 레벨에 맞게 이동 (Teleop용)
         * - 팔 먼저 움직이고, 0.5초 뒤에 엘리베이터 이동 (충돌 방지)
         */
        public static Command prepareCoralScoreCommand(ScoreLevel level, Elevator elevator, Arm arm,
                        CoralSim coralSim) {
                ElevatorPosition elevatorPosition;
                ArmPosition armPosition;

                switch (level) {
                        case L1 -> {
                                elevatorPosition = ElevatorPosition.L1;
                                armPosition = ArmPosition.L1;
                        }
                        case L2 -> {
                                elevatorPosition = ElevatorPosition.L2;
                                armPosition = ArmPosition.L2;
                        }
                        case L3 -> {
                                elevatorPosition = ElevatorPosition.L3;
                                armPosition = ArmPosition.L3;
                        }
                        case L4 -> {
                                elevatorPosition = ElevatorPosition.L4;
                                armPosition = ArmPosition.L4;
                        }
                        default -> throw new IllegalArgumentException("Invalid ScoreLevel");
                }

                return Commands.runOnce(() -> lastScore = level)
                                .andThen(Commands.parallel(
                                                arm.moveToPositionCommand(() -> armPosition).asProxy(),
                                                // 안전을 위해 0.5초 대기 후 엘리베이터 상승
                                                Commands.waitSeconds(0.5)
                                                                .andThen(elevator
                                                                                .moveToPositionCommand(
                                                                                                () -> elevatorPosition)
                                                                                .asProxy())));
        }

        /**
         * [자율주행용 준비] 딜레이 없이 최대한 빠르게 이동
         * - Auto 모드에서는 시간 절약이 중요하므로 동시에 움직입니다.
         */
        public static Command autoPrepareCoralScoreCommand(ScoreLevel level, Elevator elevator, Arm arm,
                        CoralSim coralSim) {
                ElevatorPosition elevatorPosition;
                ArmPosition armPosition;

                switch (level) {
                        case L1 -> {
                                elevatorPosition = ElevatorPosition.L1;
                                armPosition = ArmPosition.L1;
                        }
                        case L2 -> {
                                elevatorPosition = ElevatorPosition.L2;
                                armPosition = ArmPosition.L2;
                        }
                        case L3 -> {
                                elevatorPosition = ElevatorPosition.L3;
                                armPosition = ArmPosition.L3;
                        }
                        case L4 -> {
                                elevatorPosition = ElevatorPosition.L4;
                                armPosition = ArmPosition.L4;
                        }
                        default -> throw new IllegalArgumentException("Invalid ScoreLevel");
                }

                return Commands.runOnce(() -> lastScore = level)
                                .andThen(Commands.parallel(
                                                arm.moveToPositionCommand(() -> armPosition).asProxy(),
                                                elevator.moveToPositionCommand(() -> elevatorPosition).asProxy()));
        }

        /**
         * [점수 넣기 (Scoring)]
         * - 스위치 방식 엘리베이터는 미세 조정이 어려우므로 로봇 후진이나 팔 동작으로 대체합니다.
         */
        public static Command scoreCoralCommand(Drivetrain drivetrain, Elevator elevator, Arm arm, CoralSim coralSim) {
                Map<ScoreLevel, Command> commandMap = Map.ofEntries(
                                // L1: 바닥에 내려놓기 -> 로봇이 살짝 후진하면서 팔을 내림
                                Map.entry(ScoreLevel.L1,
                                                Commands.parallel(
                                                                drivetrain.moveVoltageTimeCommand(-4, 0.5), // 후진 (0.5초)
                                                                arm.moveToPositionCommand(() -> ArmPosition.BOTTOM)
                                                                                .asProxy())),
                                // L2~L4: 팔을 살짝 움직여서(Scoring Move) 툭 쳐서 떨어뜨리기
                                // (상수 SCORING_MOVEMENT가 Arm에 정의되어 있다고 가정)
                                Map.entry(ScoreLevel.L2,
                                                arm.movePositionDeltaCommand(() -> Constants.Arm.SCORING_MOVEMENT)
                                                                .asProxy()),
                                Map.entry(ScoreLevel.L3,
                                                arm.movePositionDeltaCommand(() -> Constants.Arm.SCORING_MOVEMENT)
                                                                .asProxy()),
                                Map.entry(ScoreLevel.L4,
                                                arm.movePositionDeltaCommand(() -> Constants.Arm.SCORING_MOVEMENT)
                                                                .asProxy()),

                                Map.entry(ScoreLevel.None, Commands.none()));

                return Commands.select(commandMap, () -> lastScore);
        }

        // ========================================================================
        // Intake (줍기) 관련 커맨드
        // ========================================================================

        public static Command prepareIntakeCoralCommand(Elevator elevator, Arm arm, CoralSim coralSim) {
                return Commands.sequence(
                                // Intake 준비 자세: 엘리베이터는 L1 정도 높이, 팔은 바닥
                                Commands.parallel(
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.L1).asProxy(),
                                                arm.moveToPositionCommand(() -> ArmPosition.BOTTOM).asProxy()));
        }

        public static Command intakeCoralCommand(Elevator elevator, Arm arm, CoralSim coralSim) {
                return Commands.sequence(
                                prepareIntakeCoralCommand(elevator, arm, coralSim),
                                Commands.parallel(
                                                // 바닥까지 쾅 내려서 잡기
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.BOTTOM).asProxy(),
                                                arm.moveToPositionCommand(() -> ArmPosition.BOTTOM).asProxy()),
                                // 시뮬레이션상 잡은 것으로 처리
                                Commands.waitSeconds(0.2).andThen(coralSim.setLocationCommand(CoralSimLocation.CLAW)),

                                // 잡고 나서 살짝 들어올리기 (L1으로 복귀)
                                Commands.parallel(
                                                Commands.waitSeconds(0.5)
                                                                .andThen(elevator.moveToPositionCommand(
                                                                                () -> ElevatorPosition.L1).asProxy()),
                                                arm.moveToPositionCommand(() -> ArmPosition.TOP).asProxy()));
        }

        /**
         * [자율주행 전용 Intake]
         * - 산호를 줍자마자 지체 없이 바로 목표 높이(ScoreLevel)로 이동을 시작합니다.
         * - Autos.java에서 사용됩니다.
         */
        public static Command intakeIntoScoreCommand(ScoreLevel level, Elevator elevator, Arm arm, CoralSim coralSim) {
                return Commands.sequence(
                                // 1. 바닥으로 내려서 줍기
                                Commands.parallel(
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.BOTTOM).asProxy(),
                                                arm.moveToPositionCommand(() -> ArmPosition.BOTTOM).asProxy()),
                                // 2. (0.1초 후) 잡았다 치고, 바로 상승 시작!
                                // 여기서 autoPrepareCoralScoreCommand를 호출하여 이동 중 상승을 구현
                                autoPrepareCoralScoreCommand(level, elevator, arm, coralSim)
                                                .alongWith(Commands.waitSeconds(0.1).andThen(
                                                                coralSim.setLocationCommand(CoralSimLocation.CLAW))));
        }

        /**
         * [Vision 정렬] 왼쪽 파이프(Branch) 조준
         * Controls.java의 button(5) 동작과 동일
         */
        public static Command alignLeftBranch(Drivetrain drivetrain) {
                // Constants.Vision.BRANCH_OFFSET_METERS_L 값을 사용
                return drivetrain.driveToReefCommand(Constants.Vision.BRANCH_OFFSET_METERS_L)
                                .withTimeout(1.0); // 최대 1초 시도 후 종료 (안전장치)
        }

        /**
         * [Vision 정렬] 오른쪽 파이프(Branch) 조준
         * Controls.java의 button(6) 동작과 동일
         */
        public static Command alignRightBranch(Drivetrain drivetrain) {
                // Constants.Vision.BRANCH_OFFSET_METERS_R 값을 사용
                return drivetrain.driveToReefCommand(Constants.Vision.BRANCH_OFFSET_METERS_R)
                                .withTimeout(1.0);
        }

        // ========================================================================
        // Algae (이끼) 제거 커맨드 (필요시 사용)
        // ========================================================================

        public static Command prepareAlgaeL2RemoveCommand(Elevator elevator, Arm arm) {
                return Commands.sequence(
                                Commands.parallel(
                                                // Algae 제거 위치가 별도로 없다면 L2, L3 활용
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.L2).asProxy(),
                                                arm.moveToPositionCommand(() -> ArmPosition.HORIZONTAL).asProxy()));
        }

        public static Command prepareAlgaeL3RemoveCommand(Elevator elevator, Arm arm) {
                return Commands.sequence(
                                Commands.parallel(
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.L3).asProxy(),
                                                arm.moveToPositionCommand(() -> ArmPosition.HORIZONTAL).asProxy()));
        }

        public static Command algaeRemoveCommand(Drivetrain drivetrain, Elevator elevator, Arm arm) {
                return Commands.sequence(
                                Commands.parallel(
                                                drivetrain.moveVoltageTimeCommand(-2, 0.5), // 후진하면서 뜯어내기
                                                Commands.none()));
        }
}