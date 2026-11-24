namespace RobotTwin.Core
{
    // 관절각 메시지 (FR5 J1~J6). 필드는 docs/interface.md 합의 후 확정.
    public struct JointMsg {
        public double J1;
        public double J2;
        public double J3;
        public double J4;
        public double J5;
        public double J6;
     }

    // 조각 관측 (카메라 → Unity). 필드는 합의 후 확정 (id, 색, 위치, 각도 등).
    public struct PieceObs { }

    // ArUco 마커 관측 (목표 위치/각도). 필드는 합의 후 확정.
    public struct MarkerObs { }

    // 로봇 상태 (제어팀 → Unity). 완료/오류 신호 포함 예정.
    public struct RobotStatusMsg { }

    // Unity → 로봇 배치 명령 (색 조각, 목표 마커 ID 등). 필드는 합의 후 확정.
    public struct PlaceCommand {
        public int CommandId; // 명령 식별자
        public string Color; //조각 색
        public int MarkerId; // 목표 마커 ID
    }
}
