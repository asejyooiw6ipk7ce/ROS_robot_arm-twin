using System;

namespace RobotTwin.Core
{
    // 외부(ROS2 또는 Mock)와 Unity 사이의 유일한 경계.
    // 구현체는 Adapters/ 에 둔다.
    public interface IDataSource
    {
        event Action<JointMsg> OnJoints;
        event Action<PieceObs[]> OnPieces;
        event Action<MarkerObs[]> OnMarkers;
        event Action<RobotStatusMsg> OnRobotStatus;

        // 배치 명령을 외부(로봇 제어팀)로 전송
        void SendPlaceCommand(PlaceCommand cmd);
    }
}
