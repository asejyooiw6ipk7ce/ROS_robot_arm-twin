using System;

/// hmi/system/status 한 번 수신한 값.
public readonly struct SystemUpdate
{
    public readonly double Time;
    public readonly string State;       // IDLE, RUNNING, HOMING, E_STOP, ERROR
    public readonly string LastEvent;   // MISSION_DONE 등 (없으면 빈 문자열)
    public readonly string ErrorCode;   // LINK_LOST 등 (없으면 빈 문자열)
    public readonly uint MissionId;

    public SystemUpdate(double time, string state, string lastEvent, string errorCode, uint missionId)
    {
        Time = time;
        State = state;
        LastEvent = lastEvent ?? "";
        ErrorCode = errorCode ?? "";
        MissionId = missionId;
    }
}

/// 대시보드 입력 경로. ROS 구현과 Mock 구현이 이 인터페이스를 따른다.
public interface IDashboardSource
{
    event Action<SystemUpdate> OnSystem;
    event Action<TaskUpdate> OnTask;
    event Action<double, double[]> OnJointError;   // (시각, 관절 6개 오차 deg)
    event Action<double, double> OnTcpZ;           // (시각, TCP 높이 mm)
}
