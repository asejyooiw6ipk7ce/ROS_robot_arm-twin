using System;
using RobotTwin.Core;
using RosMessageTypes.Fairino;
using Unity.Robotics.ROSTCPConnector;

namespace RobotTwin.Adapters
{
    // ROS2 통신 구현. 관절값은 /nonrt_state_data 토픽에서 받아 OnJoints로 전달.
    public class RosDataSourceStub : IDataSource
    {
        public event Action<JointMsg> OnJoints;
        public event Action<PieceObs[]> OnPieces;
        public event Action<MarkerObs[]> OnMarkers;
        public event Action<RobotStatusMsg> OnRobotStatus;

        public void Connect(){
            ROSConnection.GetOrCreateInstance().Subscribe<RobotNonrtStateMsg>("/nonrt_state_data", OnRobotState);
        }

        private void OnRobotState(RobotNonrtStateMsg msg){
            var joints = new JointMsg
            {
                J1 = msg.j1_cur_pos,
                J2 = msg.j2_cur_pos,
                J3 = msg.j3_cur_pos,
                J4 = msg.j4_cur_pos,
                J5 = msg.j5_cur_pos,
                J6 = msg.j6_cur_pos,
            };
            OnJoints?.Invoke(joints);
        }

        public void SendPlaceCommand(PlaceCommand cmd)
        {
            // TODO: 통신 방식 합의 후 구현 (TODO)
        }
    }
}
