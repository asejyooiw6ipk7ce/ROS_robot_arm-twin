using RobotTwin.Core;
using UnityEngine;

namespace RobotTwin.World
{
    // 수신한 조인트 값을 FR5 모델에 적용하고, TCP 위치(mm)를 제공.
    public class RobotSync : MonoBehaviour
    {
        public void Apply(JointMsg joints)
        {
            // TODO: 조인트 → 모델 회전 적용 (부호·영점·단위는 합의 후)
        }

        public Vector3 TcpMm()
        {
            // TODO: 현재 TCP 위치를 mm 단위로 반환
            return Vector3.zero;
        }
    }
}
