using RobotTwin.Core;
using UnityEngine;

namespace RobotTwin.Control
{
    // 명령 흐름: 생성 → 사전검증 → 전송(IDataSource). 큐, 잠금, 완료 판정은 나중에 추가.
    public class CommandController : MonoBehaviour
    {
        IDataSource _source;
        readonly IPreValidator _validator = new BasicReachValidator();
        int _nextId = 1;

        // TwinController가 데이터 소스를 넘겨준다
        public void Bind(IDataSource source)
        {
            _source = source;
        }

        // 색 조각을 마커 위치에 놓도록 요청
        public void Request(string color, int markerId)
        {
            if (_source == null)
            {
                Debug.LogWarning("[Command] 데이터 소스가 연결되지 않았습니다.");
                return;
            }
            var cmd = new PlaceCommand { CommandId = _nextId++, Color = color, MarkerId = markerId };

            if (!_validator.Validate(cmd, out var reason))
            {
                Debug.LogWarning($"[Command] 검증 실패: {reason}");
                return;
            }

            _source.SendPlaceCommand(cmd);
        }

        // Play 중 인스펙터 우클릭 메뉴로 테스트
        [ContextMenu("Test Request (red, marker 1)")]
        void TestRequest() => Request("RED", 1);
    }

}

