using System.Collections.Generic;

// ros2run_interfaces/msg/TaskStatus의 EV_* 값과 같은 순서.
public enum TaskEventKind
{
    Progress = 0,
    Done = 1,
    Failed = 2,
    Stopped = 3,
    Error = 4
}

public enum MissionResult
{
    Running,
    Done,
    Failed,
    Stopped,
    Error
}

// 미션 하나의 기록.
 public sealed class MissionRecord
{
    public uint Id;
    public int Type;                       // MissionTypes 참고
    public double StartTime;
    public double EndTime = double.NaN;
    public MissionResult Result = MissionResult.Running;
    public string Reason = "";
    public int PlacedCount;
    public int Total;

    public bool IsTerminal => Result != MissionResult.Running;
    public double DurationSeconds => IsTerminal ? EndTime - StartTime : double.NaN;
}

// TaskStatus 메시지 한 개를 Unity 쪽 값으로 옮긴 것.
public readonly struct TaskUpdate
{
    public readonly double Time;
    public readonly uint MissionId;
    public readonly int MissionType;
    public readonly int Step;
    public readonly TaskEventKind Event;
    public readonly string Reason;
    public readonly int PlacedCount;
    public readonly int Total;

    public TaskUpdate(double time, uint missionId, int missionType, int step,
                        TaskEventKind evt, string reason, int placedCount, int total)
    {
        Time = time;
        MissionId = missionId;
        MissionType = missionType;
        Step = step;
        Event = evt;
        Reason = reason;
        PlacedCount = placedCount;
        Total = total;
    }
}

// TaskStatus를 미션 단위 기록으로 조립한다.
// 종료 이벤트는 미션당 한 번만 반영한다 (state_manager와 같은 규칙).
public sealed class MissionTracker
{
    private readonly List<MissionRecord> _missions = new List<MissionRecord>();
    private readonly int _maxMissions;

    public MissionTracker(int maxMissions = 200)
    {
        _maxMissions = maxMissions;
    }

    public IReadOnlyList<MissionRecord> Missions => _missions;

    public MissionRecord Find(uint missionId)
    {
        foreach (var m in _missions)
        {
            if (m.Id == missionId) return m;
        }
        return null;
    }

    /// 이번 업데이트로 새로 끝난 미션이면 그 기록을, 아니면 null을 돌려준다.
    public MissionRecord Apply(TaskUpdate u)
    {
        var rec = Find(u.MissionId);
        if (rec == null)
        {
            rec = new MissionRecord { Id = u.MissionId, Type = u.MissionType, StartTime = u.Time };
            _missions.Add(rec);
            while (_missions.Count > _maxMissions) _missions.RemoveAt(0);
        }

        rec.PlacedCount = u.PlacedCount;
        rec.Total = u.Total;

        if (u.Event == TaskEventKind.Progress) return null;
        if (rec.IsTerminal) return null;

        rec.EndTime = u.Time;
        rec.Reason = u.Reason ?? "";
        rec.Result = Map(u.Event);
        return rec;
    }

    private static MissionResult Map(TaskEventKind evt)
    {
        switch (evt)
        {
            case TaskEventKind.Done: return MissionResult.Done;
            case TaskEventKind.Failed: return MissionResult.Failed;
            case TaskEventKind.Stopped: return MissionResult.Stopped;
            default: return MissionResult.Error;
        }
    }
}

/// 미션 종류 값 (ros2run_interfaces/msg/TaskStatus와 같음).
public static class MissionTypes
{
    public const int Palletizing = 1;
    public const int Home = 2;
    public const int Manual = 3;
    public const int PlaceOne = 4;
}