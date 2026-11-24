using System;
using UnityEngine;  //Debug.Log
using RobotTwin.Core;
using RosMessageTypes.Fairino;
using Unity.Robotics.ROSTCPConnector;
using System.Globalization;
using RobotTwin.Infra;

namespace RobotTwin.Adapters
{
    // ROS2 통신 구현. 관절값은 /nonrt_state_data 토픽에서 받아 OnJoints로 전달.
    public class RosDataSourceStub : IDataSource
    {

        public bool DryRun = true; 

        JointMsg _lastJoints;
        bool _hasJoints;
        SavedPoint _pending;   // 응답이 성공으로 오면 파일에 기록할 점

        public event Action<JointMsg> OnJoints;
        public event Action<PieceObs[]> OnPieces;
        public event Action<MarkerObs[]> OnMarkers;
        public event Action<RobotStatusMsg> OnRobotStatus;

        public void Connect(){
            var ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<RobotNonrtStateMsg>("/nonrt_state_data", OnRobotState);
            ros.RegisterRosService<RemoteCmdInterfaceRequest, RemoteCmdInterfaceResponse>("fairino_remote_command_service");
        }

        private void OnRobotState(RobotNonrtStateMsg msg){    // 최신 관절값 보관

            var joints = new JointMsg
            {
                J1 = msg.j1_cur_pos,
                J2 = msg.j2_cur_pos,
                J3 = msg.j3_cur_pos,
                J4 = msg.j4_cur_pos,
                J5 = msg.j5_cur_pos,
                J6 = msg.j6_cur_pos,
            };

            _lastJoints = joints;
            _hasJoints = true;
            OnJoints?.Invoke(joints);

        }

        public void SendPlaceCommand(PlaceCommand cmd)
        {
            if (DryRun){
                Debug.Log($"[DRYRUN] PlaceCommand #{cmd.CommandId} color={cmd.Color} marker={cmd.MarkerId} (전송 안 함)");
                return;
            }

            // TODO: 제어팀과 프로토콜 합의 후 ROS 전송 구현
        }

        // 지금 받은 관절값으로 JNTPoint() 한개 만듦
        public void SaveCurrentJointPointTest(int pointNo)
        {
            if (!_hasJoints) { Debug.LogWarning("[ROS] 아직 관절값을 받지 못했습니다"); return;}

            var j = _lastJoints;
            // string cmd = string.Format("JNTPoint({0},{1},{2},{3},{4},{5},{6})", pointNo, j.J1, j.J2, j.J3, j.J4, j.J5, j.J6);
            // SendRemoteCommandTest(cmd);
            _pending = new SavedPoint { No = pointNo, J1 = j.J1, J2 = j.J2, J3 = j.J3, J4 = j.J4, J5 = j.J5, J6 = j.J6 };
            SendRemoteCommandTest(BuildJntPointCmd(_pending));

        }

        // 파일에 저장된 점들으루 하나씩 꺼내 JNTPoint() 한개 만듦 (드라이버 재시작 후 복원용)
        public void RestoreSavedPointsTest()
        {
            _pending = null;
            var points = PointStore.Load();
            if (points.Count == 0) { Debug.LogWarning("[ROS] 저장된 점이 없습니다."); return; }
            foreach (var p in points) SendRemoteCommandTest(BuildJntPointCmd(p));
        }

        // SavedPoint 하나로 JNTPoint(번호, j1..j6) 문자열을 만듦
        static string BuildJntPointCmd(SavedPoint p) =>
            string.Format(CultureInfo.InvariantCulture, "JNTPoint({0},{1},{2},{3},{4},{5},{6})",
                p.No, p.J1, p.J2, p.J3, p.J4, p.J5, p.J6);

        // 점 저장 테스트 전용 (ServiceTester에서 호출). DryRun과 무관하게 전송되므로 모션 명령은 막아둠.
        public void SendRemoteCommandTest(string cmdStr)
        {
            if(string.IsNullOrWhiteSpace(cmdStr)) { Debug.LogWarning("[ROS] 명령 문자열이 비어 있습니다."); return;}
            if (cmdStr.ToLower().Contains("move")) { Debug.LogWarning("[ROS] 모션 명령은 이 테스트로 보낼 수 없습니다."); return; }

            Debug.Log($"[ROS] 서비스 호출: {cmdStr}");
            var req = new RemoteCmdInterfaceRequest { cmd_str = cmdStr };
            ROSConnection.GetOrCreateInstance().SendServiceMessage<RemoteCmdInterfaceResponse>("fairino_remote_command_service", req, OnRemoteResponse);
        }

        void OnRemoteResponse(RemoteCmdInterfaceResponse res)
        {
            Debug.Log($"[ROS] 응답 cmd_res={res.cmd_res} (0=성공, -1=실패)");
            if (_pending != null && res.cmd_res.Trim() == "0")
            {
                PointStore.Upsert(_pending);
                Debug.Log($"[ROS] 점 {_pending.No}번을 points.json에 기록했습니다.");
            }
            _pending = null;
        }
    }
}
