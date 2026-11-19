using RobotTwin.Core;
using UnityEngine;

namespace RobotTwin.World
{
    // 카메라 관측 기반으로 나무조각 오브젝트를 생성·갱신.
    public class PieceManager : MonoBehaviour
    {
        public void OnPieces(PieceObs[] pieces)
        {
            // TODO: 조각 생성·갱신 (ID 체계는 합의 후)
        }

        public bool TryGetLast(string color, out PieceObs piece)
        {
            // TODO: 색 기준으로 마지막 관측 조각 조회
            piece = default;
            return false;
        }
    }
}
