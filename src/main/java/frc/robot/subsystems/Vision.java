package frc.robot.subsystems;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard; // [추가] 디버깅용
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Vision extends SubsystemBase {

    // [중요 Check!] PhotonVision 웹 대시보드의 'Settings' 탭에 있는
    // 'Camera Name'과 토씨 하나 틀리지 않고 똑같아야 합니다.
    // (대소문자, 띄어쓰기 주의: "FULL_HD_webcam")
    private final PhotonCamera camera = new PhotonCamera("FULL_HD_webcam");

    public Vision() {

        // 생성자
    }

    // 주기적으로 실행되는 함수 (디버깅 정보를 대시보드에 띄워줍니다)
    @Override
    public void periodic() {
        PhotonPipelineResult result = getLatestResult();

        // 스마트 대시보드에 현재 상태 출력
        SmartDashboard.putBoolean("Vision/HasTarget", result.hasTargets());

        if (result.hasTargets()) {
            // 타겟이 보이면 가장 좋은 타겟의 ID와 각도(Yaw)를 띄움
            SmartDashboard.putNumber("Vision/TargetID", result.getBestTarget().getFiducialId());
            SmartDashboard.putNumber("Vision/Yaw", result.getBestTarget().getYaw());

        }
    }

    /**
     * 카메라의 최신 분석 결과(Result)를 통째로 가져옵니다.
     * DriveToTagCommand에서 이 메서드를 호출해서 데이터를 꺼내 씁니다.
     */
    public PhotonPipelineResult getLatestResult() {
        return camera.getLatestResult();
    }

    /**
     * 태그가 하나라도 보이는지 확인하는 헬퍼 메서드
     */
    public boolean hasTarget() {
        return getLatestResult().hasTargets();
    }
}