using RobotTwin.Core;
using RobotTwin.World;
using UnityEngine;

namespace RobotTwin.Control
{
    // 명령 흐름: 큐 → 사전검증 → 마커 잠금 → 전송 → 완료 후 배치 오차 판정.
    public class CommandController : MonoBehaviour
    {
        // 색 조각을 마커 위치에 놓도록 요청
        public void Request(string color, int markerId)
        {
            // TODO: 큐 적재 → 검증 → 잠금 → IDataSource.SendPlaceCommand
        }
    }
}
