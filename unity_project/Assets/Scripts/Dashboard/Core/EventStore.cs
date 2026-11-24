using System.Collections.Generic;

public enum Severity
{
    Info,
    Ok,
    Warn,
    Error
}

// 로그 패널에 보이는 이벤트 하나.
public sealed class DashboardEvent
{
    public double Time;
    public string Kind;        // 예: MISSION_DONE, COMMAND_REJECTED, LINK_LOST
    public uint MissionId;     // 관련 미션이 없으면 0
    public string Message;
    public Severity Severity;
}

// 최근 이벤트를 보관한다. 기본 500개를 넘으면 오래된 것부터 버린다.
public sealed class EventStore
{
    private readonly RingBuffer<DashboardEvent> _events;

    public EventStore(int capacity = 500)
    {
        _events = new RingBuffer<DashboardEvent>(capacity);
    }

    public int Count => _events.Count;

    public void Add(double time, string kind, uint missionId, string message, Severity severity)
    {
        _events.Add(new DashboardEvent
        {
            Time = time,
            Kind = kind,
            MissionId = missionId,
            Message = message,
            Severity = severity
        });
    }

    // 최신 것부터 최대 n개를 돌려준다. 로그 패널은 이 순서로 그린다.
    public List<DashboardEvent> Newest(int n)
    {
        var all = new List<DashboardEvent>(_events.Enumerate());
        all.Reverse();
        if (all.Count > n) all.RemoveRange(n, all.Count - n);
        return all;
    }
}