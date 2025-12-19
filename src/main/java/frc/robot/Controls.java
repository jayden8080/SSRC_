package frc.robot;

import com.techhounds.houndutil.houndlib.oi.VirpilJoystick.Button;
import com.techhounds.houndutil.houndlib.subsystems.BaseDifferentialDrive.DifferentialDriveMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import frc.robot.Constants.Arm.ArmPosition;
import frc.robot.Constants.Elevator.ElevatorPosition;
import frc.robot.commands.DriveToTagCommand;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drivetrain;
// import frc.robot.commands.DriveToTagCommand; // 커맨드 임포트 확인
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LEDs;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.Vision; // Vision 임포트 확인
import frc.robot.subsystems.*;

public class Controls {

        // [수정됨] 맨 끝에 'Vision vision'을 추가했습니다!
        public static void configureControls(int port, Drivetrain drivetrain, Elevator elevator, Arm arm, Intake intake,
                        Climber climber, CoralSim coralSim, Vision vision) {

                CommandGenericHID controller = new CommandGenericHID(port);

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -controller.getRawAxis(1), // 왼쪽 스틱 y축 전진/후진
                                                () -> -controller.getRawAxis(5), // 사용 안 함
                                                () -> controller.getRawAxis(2), // 오른쪽 스틱 X축 회전
                                                () -> controller.button(1).getAsBoolean(), // 버튼 번호 직접 지정
                                                () -> DifferentialDriveMode.ARCADE));

                arm.setDefaultCommand(arm.holdManualCommand());

                // arm 수동 제어
                controller.pov(0).whileTrue( // arm 상승
                                arm.runManualCommand(0.9));// 가벼울 시 0.6

                controller.pov(180).whileTrue(// arm 하강
                                arm.runManualCommand(-0.3));

                controller.button(14).onTrue(arm.autoHomeTopCommand());

                // 엘리베이터 수동 제어
                controller.button(8).whileTrue(// 상승
                                elevator.setOverridenSpeedCommand(() -> -0.5));

                controller.button(7).whileTrue(// 하강
                                elevator.setOverridenSpeedCommand(() -> 0.5));

                // 엘리베이터 스위치 기반 제어

                // BT
                // controller.button(6).onTrue(
                // elevator.moveToPositionCommand(() -> ElevatorPosition.BOTTOM) // 속도 배수
                // );

                // L1
                controller.button(1).onTrue(
                                elevator.moveToPositionCommand(() -> ElevatorPosition.BOTTOM));

                // L2
                controller.button(3).onTrue(
                                elevator.moveToPositionCommand(() -> ElevatorPosition.L1));
                // L3
                controller.button(4).onTrue(
                                elevator.moveToPositionCommand(() -> ElevatorPosition.L2));

                // L4
                controller.button(2).onTrue(
                                elevator.moveToPositionCommand(() -> ElevatorPosition.L3));

                // apriltag 왼쪽 aim
                controller.button(5).whileTrue(
                                // 마이너스(-) 값을 넣음 -> "왼쪽 파이프로 가라"
                                drivetrain.driveToReefCommand(Constants.Vision.BRANCH_OFFSET_METERS_L));

                // apriltag 오른쪽 aim
                controller.button(6).whileTrue(
                                // 플러스(+) 값을 넣음 -> "오른 파이프로 가라"
                                drivetrain.driveToReefCommand(Constants.Vision.BRANCH_OFFSET_METERS_R));

                controller.pov(90).whileTrue(
                                intake.runRollersCommand());

                controller.pov(270).whileTrue(
                                intake.reverseRollersCommand());

                controller.button(11).whileTrue((arm.resetPositionCommand()));
                // 15번
                // apriltag test
                // controller.button(6).whileTrue(new DriveToTagCommand(drivetrain, vision));
        }

        public static void configureTestingControls(int port, Drivetrain drivetrain, Elevator elevator, Arm arm,
                        Intake intake,
                        Climber climber, LEDs leds) {

                CommandXboxController controller = new CommandXboxController(port);
                controller.b().toggleOnTrue(leds.requestStateCommand(LEDState.DEMO_RED));///
                controller.y().toggleOnTrue(leds.requestStateCommand(LEDState.DEMO_GOLD));
        }
}