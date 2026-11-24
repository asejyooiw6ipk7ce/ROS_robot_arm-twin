using System;
using System.Collections.Generic;

/// ROS 없이 대시보드를 시험하는 입력. Tick(t)를 호출하면 가짜 데이터를 발행한다.
/// 10초마다 PLACE_ONE 미션 하나가 시작되고, 8초 지점에서 끝난다.
/// 4번 중 1번(cycle % 4 == 2)은 실패로 끝난다.
public sealed class MockDashboardSource : IDashboardSource
{
    public event Action<SystemUpdate> OnSystem;
    public event Action<TaskUpdate> OnTask;
    public event Action<double, double[]> OnJointError;
    public event Action<double, double> OnTcpZ;

    private static readonly string[] FailReasons = { "DETECT_FAILED", "GRIPPER_HOLDING" };

    private readonly HashSet<int> _started = new HashSet<int>();
    private readonly HashSet<int> _finished = new HashSet<int>();
    private double _lastSystemSent = double.NegativeInfinity;

    public void Tick(double t)
    {
        double phase = t % 10.0;
        int cycle = (int)(t / 10.0);

        // 이동 구간(2~5초)에서 관절 오차와 TCP 높이를 바꾼다.
        double move = (phase > 2.0 && phase < 5.0) ? Math.Sin((phase - 2.0) / 3.0 * Math.PI) : 0.0;

        var err = new double[DashboardStore.JointCount];
        for (int j = 0; j < err.Length; j++)
        {
            double sign = (j % 2 == 1) ? 1.0 : -1.0;
            err[j] = Math.Sin(t * 0.8 + j) * 0.08 + move * (0.35 + j * 0.07) * sign;
        }
        OnJointError?.Invoke(t, err);
        OnTcpZ?.Invoke(t, move > 0 ? 100.0 - 84.0 * move : 100.0);

        if (t - _lastSystemSent >= 1.0)
        {
            _lastSystemSent = t;
            OnSystem?.Invoke(new SystemUpdate(t, "RUNNING", "", "", 0));
        }

        uint id = (uint)(100 + cycle);

        if (_started.Add(cycle))
        {
            OnTask?.Invoke(new TaskUpdate(t, id, MissionTypes.PlaceOne, 1,
                TaskEventKind.Progress, "", 0, 1));
        }

        if (phase >= 8.0 && _finished.Add(cycle))
        {
            if (cycle % 4 == 2)
            {
                string reason = FailReasons[(cycle / 4) % FailReasons.Length];
                OnTask?.Invoke(new TaskUpdate(t, id, MissionTypes.PlaceOne, 2,
                    TaskEventKind.Failed, reason, 0, 1));
            }
            else
            {
                OnTask?.Invoke(new TaskUpdate(t, id, MissionTypes.PlaceOne, 9,
                    TaskEventKind.Done, "", 1, 1));
            }
        }
    }
}