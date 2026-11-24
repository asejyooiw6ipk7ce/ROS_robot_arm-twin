using UnityEngine;
using RobotTwin.Adapters;
using RobotTwin.Core;
using RobotTwin.World;

namespace RobotTwin.Control
{
    // IDataSource 수신 데이터를 받아 RobotSync, PieceManager, TargetManager 에 배분하고 자동 로그를 기록.
    public class TwinController : MonoBehaviour
    {
        [SerializeField] RobotSync robotSync; 

        [Header("데이터 소스 (체크 = ROS / 해제 = Mock)")]
        [SerializeField] bool useRos = false;

        [Header ("ROS일 때만 적용 (true = 로봇 전송 안하고 로그만 / false = 로봇에게 명령 전송)")]
        [SerializeField] public bool dryRun = true; 
        
        IDataSource _source;
        public IDataSource Source => _source;   // 테스트용 접근

        void Start()
        {
            // Debug.Log("[Twin] Connect 호출");
            if(useRos){
                var ros = new RosDataSourceStub {DryRun = dryRun};
                ros.Connect();
                _source = ros;
            }
            else{
                _source = new MockDataSource();
            }

            _source.OnJoints += OnJoints;
            GetComponent<CommandController>()?.Bind(_source);
        }
        void OnDestroy(){
            if(_source != null) _source.OnJoints -= OnJoints;
        }
        void OnJoints(JointMsg joints){
            // Debug.Log($"[Twin] OnJoints 수신 robotSync={(robotSync == null ? "없음" : "연결됨")}");
            if(robotSync != null) robotSync.Apply(joints);
        }
    }
}
