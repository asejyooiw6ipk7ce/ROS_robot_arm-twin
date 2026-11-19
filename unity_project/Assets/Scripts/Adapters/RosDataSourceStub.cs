using System;
using RobotTwin.Core;

namespace RobotTwin.Adapters
{
    // 실제 통신(ROS2 또는 소켓) 구현 자리. 통신 방식은 팀 합의 후 구현.
    // 이 클래스만 구현하면 나머지 코드는 그대로 동작하도록 설계.
    public class RosDataSourceStub : IDataSource
    {
        public event Action<JointMsg> OnJoints;
        public event Action<PieceObs[]> OnPieces;
        public event Action<MarkerObs[]> OnMarkers;
        public event Action<RobotStatusMsg> OnRobotStatus;

        public void SendPlaceCommand(PlaceCommand cmd)
        {
            // TODO: 통신 방식 합의 후 구현 (TODO)
        }
    }
}
