using RobotTwin.Core;
using UnityEngine;
using System.Collections.Generic;

namespace RobotTwin.World
{
    // 수신한 조인트 값을 FR5 모델에 적용하고, TCP 위치(mm)를 제공.
    public class RobotSync : MonoBehaviour
    {
        // 임시값. 제어팀 합의 후 확정 (부호, 오프셋 단위: 도)
        [SerializeField] float[] sign = { 1, 1, 1, 1, 1, 1 };
        [SerializeField] float[] offsetDeg = { 0, 0, 0, 0, 0, 0 };

        ArticulationBody[] _joints;   // a. J1~J6 회전 관절 목록\
        
        void Awake(){
            var list = new List<ArticulationBody>();
            foreach(var ab in GetComponentsInChildren<ArticulationBody>(true)){
                if(ab.jointType == ArticulationJointType.RevoluteJoint)
                    list.Add(ab);
            }

            _joints = list.ToArray();
            if(_joints.Length != 6)
                Debug.LogWarning($"[RobotSync] 회전 관절이 {_joints.Length}개입니다 (6개여야 합니다)");
        
            foreach(var ab in _joints){
                var drive = ab.xDrive;
                drive.stiffness = 10000f; //끌어당기는 힘
                drive.damping = 1000f; //흔들림 줄이는 값
                drive.forceLimit = 1000f; //최대 힘
                ab.xDrive = drive;
            }
            //Debug.Log($"[RobotSync] 관절 {_joints.Length}개, 첫 번째: {(_joints.Length > 0 ? _joints[0].name : "없음")}");
        }

        // void Start()
        // {
        //     Debug.Log($"[RobotSync] Start 시점 stiffness = {_joints[0].xDrive.stiffness}");
        // }

        public void Apply(JointMsg joints)
        {
            // Debug.Log($"[RobotSync] Apply 호출 J1={joints.J1:F1} J2={joints.J2:F1}");
            if(_joints == null || _joints.Length < 6) return;
            float[] values = { (float)joints.J1, (float)joints.J2, (float)joints.J3,
                               (float)joints.J4, (float)joints.J5, (float)joints.J6 };
            
            for(int i=0; i<6; i++)
            {
                float target = values[i] * sign[i] + offsetDeg[i];
                var drive = _joints[i].xDrive;
                drive.stiffness = 10000f;     // 매번 다시 설정 (실행 중 0으로 돌아가는 문제 방지)
                drive.damping = 1000f;
                drive.forceLimit = 1000f;
                drive.target = target;
                _joints[i].xDrive = drive;

                if (i == 0)
                    Debug.Log($"[RobotSync] stiffness={_joints[0].xDrive.stiffness} " +
                            $"target={_joints[0].xDrive.target:F1} " +
                            $"현재각={_joints[0].jointPosition[0] * Mathf.Rad2Deg:F1}");
            }
        }

        public Vector3 TcpMm()
        {
            // TODO: 현재 TCP 위치를 mm 단위로 반환
            return Vector3.zero;
        }
    }
}
