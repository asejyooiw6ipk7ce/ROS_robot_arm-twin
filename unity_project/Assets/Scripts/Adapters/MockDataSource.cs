using System;
using RobotTwin.Core;
using UnityEngine;

namespace RobotTwin.Adapters
{
    // 가짜 조각·마커·조인트를 발행하고, 명령을 받으면 이동 시늉만 하는 테스트용 데이터 소스.
    public class MockDataSource : IDataSource
    {
        public event Action<JointMsg> OnJoints;
        public event Action<PieceObs[]> OnPieces;
        public event Action<MarkerObs[]> OnMarkers;
        public event Action<RobotStatusMsg> OnRobotStatus;

        public void SendPlaceCommand(PlaceCommand cmd)
        {
            Debug.Log($"[Mock] PlaceCommand #{cmd.CommandId} color={cmd.Color} marker={cmd.MarkerId}");
        }
    }
}
