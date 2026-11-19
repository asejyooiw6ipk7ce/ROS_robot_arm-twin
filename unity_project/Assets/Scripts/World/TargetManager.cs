using RobotTwin.Core;
using UnityEngine;

namespace RobotTwin.World
{
    // ArUco 마커(목표 위치)를 저장하고, 명령 진행 중 잠금(Lock)으로 중복 사용을 막음.
    public class TargetManager : MonoBehaviour
    {
        public void OnMarkers(MarkerObs[] markers)
        {
            // TODO: 마커 목록 갱신
        }

        public bool TryGet(int markerId, out MarkerObs marker)
        {
            // TODO: 마커 ID로 조회
            marker = default;
            return false;
        }

        public void Lock(int markerId)
        {
            // TODO: 해당 마커 잠금
        }

        public void Unlock(int markerId)
        {
            // TODO: 해당 마커 잠금 해제
        }
    }
}
