using RobotTwin.Core;

namespace RobotTwin.Control
{
    // 작업 반경(도달 가능 여부) 검사. 이후 관절 한계, IK 검증 추가 예정.
    public class BasicReachValidator : IPreValidator
    {
        public bool Validate(PlaceCommand cmd, out string reason)
        {
            // TODO: FR5 작업 반경 검사
            reason = null;
            return true;
        }
    }
}
