using RobotTwin.Core;

namespace RobotTwin.Control
{
    // 실행 전 사전검증 인터페이스 (도달 가능 → 관절 한계 → 충돌 순서로 확장).
    // 반환 형식은 제안안이며 구현 단계에서 확정.
    public interface IPreValidator
    {
        bool Validate(PlaceCommand cmd, out string reason);
    }
}
