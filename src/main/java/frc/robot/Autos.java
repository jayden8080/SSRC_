package frc.robot;

import java.io.IOException;
import java.util.List;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.Arm.ArmPosition; // ArmPosition 임포트
import frc.robot.Constants.Elevator.ElevatorPosition; // ElevatorPosition 임포트
import frc.robot.Constants.Vision;
import frc.robot.CoralSim.CoralSimLocation;
import frc.robot.CoralSim.CoralSimScoreLocation;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Elevator;

public class Autos {

        /**
         * [테스트용] 경로 파일 하나만 실행하는 루틴
         */
        public static AutoRoutine testPath(Drivetrain drivetrain) throws IOException, ParseException {
                PathPlannerPath path = PathPlannerPath.fromPathFile("testPath");
                Command command = drivetrain.followPathCommand(path);
                return new AutoRoutine("testPath", command, List.of(path), path.getStartingDifferentialPose());
        }

        /**
         * [시각화용] 시뮬레이션 화면 업데이트
         */
        public static Command simulateCoral(CoralSimScoreLocation scoreLocation, CoralSim coralSim) {
                return Commands.sequence(
                                coralSim.setLocationCommand(CoralSimLocation.HIDDEN),
                                coralSim.addScoringLocationCommand(scoreLocation));
        }

        /**
         * [메인 자율주행] GDC 루틴
         * * [수정 사항]
         * 1. Arm 동작 단순화: ScoreLevel(L1~L4)에 따라 Arm이 변하지 않고,
         * 무조건 'SCORING_READY' (고정 각도) 자세를 취하도록 변경했습니다.
         * 2. Elevator 동작: 엘리베이터는 여전히 L4 (최고 높이)를 목표로 움직입니다.
         * 3. Vision & Deadlock 방지: 이전과 동일하게 적용되어 있습니다.
         */
        public static AutoRoutine GDC(Drivetrain drivetrain, Elevator elevator, Arm arm, CoralSim coralSim)
                        throws IOException, ParseException {

                // 1. PathPlanner 경로 파일 로드
                PathPlannerPath Start_GPath = PathPlannerPath.fromPathFile("Start-G");
                PathPlannerPath G_PickupPath = PathPlannerPath.fromPathFile("G-Pickup");
                PathPlannerPath Pickup_DPath = PathPlannerPath.fromPathFile("Pickup-D");
                PathPlannerPath D_PickupPath = PathPlannerPath.fromPathFile("D-Pickup");
                PathPlannerPath Pickup_CPath = PathPlannerPath.fromPathFile("Pickup-C");

                // Vision 오프셋 (Controls 6번 버튼과 동일하게 오른쪽 파이프 조준)
                double alignOffset = Vision.BRANCH_OFFSET_METERS_R;

                // [중요] Arm은 이제 층수 상관없이 이 각도로만 움직입니다.
                // Constants.Arm.ArmPosition에 SCORING_READY가 없다면 기존의 적절한 값(예: TOP, HORIZONTAL)으로
                // 바꾸세요.
                ArmPosition armScorePose = ArmPosition.TOP; // 또는 ArmPosition.SCORING_READY

                Command command = Commands.sequence(

                                // =================================================================================
                                // [1단계] 시작 -> G 지점 이동 (Elevator L4 + Arm 고정 각도)
                                // =================================================================================
                                Commands.deadline(
                                                // [주인] 주행이 끝나면 그룹 강제 종료 (멈춤 방지)
                                                Commands.sequence(
                                                                Commands.waitSeconds(0.5),
                                                                drivetrain.followPathCommand(Start_GPath)),
                                                // [하인] 이동 중 준비 동작
                                                Commands.parallel(
                                                                // 1. Arm은 고정된 각도로 듭니다. (L1, L4 구분 안 함)
                                                                arm.moveToPositionCommand(() -> armScorePose),
                                                                // 2. 엘리베이터는 L4(최고 높이)를 향해 올라갑니다.
                                                                Commands.waitSeconds(0.5) // Arm 충돌 방지 딜레이
                                                                                .andThen(elevator.moveToPositionCommand(
                                                                                                () -> ElevatorPosition.L4)))),

                                // [Vision 정렬 & 엘리베이터 마무리]
                                // 도착 후 0.8초간 정렬하며, 아까 못 올라간 높이를 마저 채웁니다.
                                Commands.deadline(
                                                drivetrain.driveToReefCommand(alignOffset).withTimeout(0.8), // 주인
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.L4) // 하인
                                ),

                                // [Score] 산호 넣기 (팔을 살짝 움직이거나 로봇이 움직여서)
                                Commands.parallel(
                                                RobotCommands.scoreCoralCommand(drivetrain, elevator, arm, coralSim),
                                                Commands.sequence(
                                                                Commands.waitSeconds(0.1),
                                                                simulateCoral(CoralSimScoreLocation.G_L4, coralSim))),

                                // =================================================================================
                                // [2단계] G -> Pickup 지점으로 이동 (Intake 준비)
                                // =================================================================================
                                Commands.deadline(
                                                // [주인] 주행
                                                drivetrain.followPathCommand(G_PickupPath),
                                                // [하인] Intake 준비 (엘리베이터 바닥, 팔 바닥)
                                                Commands.parallel(
                                                                elevator.moveToPositionCommand(
                                                                                () -> ElevatorPosition.BOTTOM),
                                                                arm.moveToPositionCommand(() -> ArmPosition.BOTTOM))),

                                // =================================================================================
                                // [3단계] Pickup -> D 지점 이동 (이동하며 Intake & Lift Up)
                                // =================================================================================
                                coralSim.setLocationCommand(CoralSimLocation.INTAKE), // 시각화용

                                Commands.deadline(
                                                // [주인] 주행
                                                drivetrain.followPathCommand(Pickup_DPath),
                                                // [하인] 0.1초 뒤부터 산호 먹고 -> 바로 상승 자세(Arm 고정, Elevator L4)
                                                Commands.sequence(
                                                                Commands.waitSeconds(0.1),
                                                                // 1. 바닥에서 줍기 자세 유지 (이미 되어있겠지만 확실하게)
                                                                Commands.parallel(
                                                                                elevator.moveToPositionCommand(
                                                                                                () -> ElevatorPosition.BOTTOM),
                                                                                arm.moveToPositionCommand(
                                                                                                () -> ArmPosition.BOTTOM))
                                                                                .withTimeout(0.2), // 0.2초간 흡입

                                                                // 2. [수정됨] 잡았으면 바로 상승! (Arm 고정각 + Elevator L4)
                                                                Commands.parallel(
                                                                                arm.moveToPositionCommand(
                                                                                                () -> armScorePose), // 고정
                                                                                                                     // 각도
                                                                                elevator.moveToPositionCommand(
                                                                                                () -> ElevatorPosition.L4)))),

                                // [Vision 정렬 & 엘리베이터 마무리]
                                Commands.deadline(
                                                drivetrain.driveToReefCommand(alignOffset).withTimeout(0.8),
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.L4)),

                                // [Score] D 지점
                                Commands.parallel(
                                                RobotCommands.scoreCoralCommand(drivetrain, elevator, arm, coralSim),
                                                Commands.sequence(
                                                                Commands.waitSeconds(0.0),
                                                                simulateCoral(CoralSimScoreLocation.D_L4, coralSim))),

                                // =================================================================================
                                // [4단계] D -> Pickup 지점으로 이동
                                // =================================================================================
                                Commands.deadline(
                                                drivetrain.followPathCommand(D_PickupPath),
                                                // Intake 준비
                                                Commands.parallel(
                                                                elevator.moveToPositionCommand(
                                                                                () -> ElevatorPosition.BOTTOM),
                                                                arm.moveToPositionCommand(() -> ArmPosition.BOTTOM))),

                                // =================================================================================
                                // [5단계] Pickup -> C 지점 이동
                                // =================================================================================
                                coralSim.setLocationCommand(CoralSimLocation.INTAKE),

                                Commands.deadline(
                                                drivetrain.followPathCommand(Pickup_CPath),
                                                Commands.sequence(
                                                                Commands.waitSeconds(0.0),
                                                                // 1. 줍기
                                                                Commands.parallel(
                                                                                elevator.moveToPositionCommand(
                                                                                                () -> ElevatorPosition.BOTTOM),
                                                                                arm.moveToPositionCommand(
                                                                                                () -> ArmPosition.BOTTOM))
                                                                                .withTimeout(0.2),
                                                                // 2. 상승 (Arm 고정 + Elevator L4)
                                                                Commands.parallel(
                                                                                arm.moveToPositionCommand(
                                                                                                () -> armScorePose),
                                                                                elevator.moveToPositionCommand(
                                                                                                () -> ElevatorPosition.L4)))),

                                // [Vision 정렬 & 엘리베이터 마무리]
                                Commands.deadline(
                                                drivetrain.driveToReefCommand(alignOffset).withTimeout(0.8),
                                                elevator.moveToPositionCommand(() -> ElevatorPosition.L4)),

                                // [Score] C 지점
                                Commands.parallel(
                                                RobotCommands.scoreCoralCommand(drivetrain, elevator, arm, coralSim),
                                                Commands.sequence(
                                                                Commands.waitSeconds(0.1),
                                                                simulateCoral(CoralSimScoreLocation.C_L4, coralSim))));

                return new AutoRoutine("GDC", command,
                                List.of(Start_GPath, G_PickupPath, Pickup_DPath, D_PickupPath, Pickup_CPath),
                                Start_GPath.getStartingDifferentialPose());
        }
}