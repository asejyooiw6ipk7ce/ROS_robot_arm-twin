using System;

// 대시보드 데이터 계층의 진입점. 화면은 이 객체만 구독한다.
public sealed class DashboardStore
{
    public const int JointCount = 6;

    public readonly TimeSeries[] JointError = new TimeSeries[JointCount];
    public readonly TimeSeries TcpZ = new TimeSeries(6000);
    public readonly StateTimeline States = new StateTimeline();
    public readonly EventStore Events = new EventStore();
    public readonly MissionTracker Missions = new MissionTracker();

    public string LastEvent { get; private set; } = "";
    public string ErrorCode { get; private set; } = "";
    public TaskUpdate LastTask { get; private set; }

    // 상태·미션·이벤트가 바뀌었을 때만 알린다. 관절·TCP 샘플은 화면이 주기적으로 읽는다.
    public event Action Changed;

    public DashboardStore()
    {
        for (int i = 0; i < JointCount; i++) JointError[i] = new TimeSeries();
    }

    public string SystemState => States.Current ?? "UNKNOWN";

    public void ApplySystem(SystemUpdate u)
    {
        States.Set(u.Time, u.State);

        if (!string.IsNullOrEmpty(u.LastEvent) && u.LastEvent != LastEvent)
        {
            LastEvent = u.LastEvent;
            Events.Add(u.Time, u.LastEvent, u.MissionId, u.LastEvent, SeverityOf(u.LastEvent));
        }

        if (u.ErrorCode != ErrorCode)
        {
            ErrorCode = u.ErrorCode;
            if (!string.IsNullOrEmpty(ErrorCode))
            {
                Events.Add(u.Time, ErrorCode, u.MissionId, ErrorCode, Severity.Error);
            }
        }

        Changed?.Invoke();
    }

    public void ApplyTask(TaskUpdate u)
    {
        LastTask = u;
        var finished = Missions.Apply(u);
        if (finished != null)
        {
            string kind = "MISSION_" + finished.Result.ToString().ToUpperInvariant();
            string msg = "미션 #" + finished.Id + " " + finished.Result
                            + (string.IsNullOrEmpty(finished.Reason) ? "" : " (" + finished.Reason + ")");
            Events.Add(u.Time, kind, finished.Id, msg, SeverityOfResult(finished.Result));
        }
        Changed?.Invoke();
    }

    public void ApplyJointError(double time, double[] errors)
    {
        if (errors == null || errors.Length < JointCount) return;
        for (int i = 0; i < JointCount; i++) JointError[i].Add(time, errors[i]);
    }

    public void ApplyTcpZ(double time, double z)
    {
        TcpZ.Add(time, z);
    }

    public KpiSnapshot Kpi() => KpiCalculator.Compute(Missions.Missions);

    private static Severity SeverityOf(string lastEvent)
    {
        switch (lastEvent)
        {
            case "MISSION_DONE": return Severity.Ok;
            case "MISSION_FAILED": return Severity.Error;
            case "MISSION_STOPPED": return Severity.Warn;
            case "COMMAND_REJECTED": return Severity.Warn;
            default: return Severity.Info;
        }
    }

    private static Severity SeverityOfResult(MissionResult r)
    {
        switch (r)
        {
            case MissionResult.Done: return Severity.Ok;
            case MissionResult.Stopped: return Severity.Warn;
            default: return Severity.Error;
        }
    }
}
