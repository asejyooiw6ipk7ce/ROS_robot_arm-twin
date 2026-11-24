using UnityEngine;
using System;
// using RobotTwin.Dashboard;
using RosMessageTypes.Fairino;
using RosMessageTypes.Ros2runInterfaces;
using Unity.Robotics.ROSTCPConnector;

/// hmi/system/status, task/status를 구독해서 IDashboardSource 이벤트로 바꾼다.
public sealed class RosDashboardSource : IDashboardSource
{
    public event Action<SystemUpdate> OnSystem;
    public event Action<TaskUpdate> OnTask;
    public event Action<double, double[]> OnJointError;  // 명령 각도 중계 전까지 발생하지 않음
    public event Action<double, double> OnTcpZ;          // 아직 연결하지 않음

    public void Connect()
    {
        var ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<SystemStatusMsg>("/fr5/system/status", OnSystemMsg);
        ros.Subscribe<TaskStatusMsg>("/fr5/task/status", OnTaskMsg);
        ros.Subscribe<RobotNonrtStateMsg>("/nonrt_state_data", OnRobotStateMsg);
    }

    private void OnSystemMsg(SystemStatusMsg m)
    {
        double t = Time.realtimeSinceStartupAsDouble;
        OnSystem?.Invoke(new SystemUpdate(t, StateName(m.state), m.last_event, m.error_code, m.mission_id));
    }

    private void OnTaskMsg(TaskStatusMsg m)
    {
        double t = Time.realtimeSinceStartupAsDouble;
        OnTask?.Invoke(new TaskUpdate(t, m.mission_id, m.mission_type, m.step,
            (TaskEventKind)m.@event, m.reason, m.placed_count, m.total));
    }

    private void OnRobotStateMsg(RobotNonrtStateMsg m)
    {
        double t = Time.realtimeSinceStartupAsDouble;
        // cart_z_cur_pos 단위(mm 예상)와 기준 좌표계는 확인 후 사용한다.
        OnTcpZ?.Invoke(t, m.cart_z_cur_pos);
    }

    private static string StateName(byte s)
    {
        switch (s)
        {
            case SystemStatusMsg.IDLE: return "IDLE";
            case SystemStatusMsg.RUNNING: return "RUNNING";
            case SystemStatusMsg.HOMING: return "HOMING";
            case SystemStatusMsg.E_STOP: return "E_STOP";
            case SystemStatusMsg.ERROR: return "ERROR";
            default: return "UNKNOWN";
        }
    }
}
