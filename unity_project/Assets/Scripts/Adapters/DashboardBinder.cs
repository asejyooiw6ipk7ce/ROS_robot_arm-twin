using UnityEngine;
//using RobotTwin.Dashboard;
//using RobotTwin.Dashboard.Adapters;

/// 입력 소스(ROS 또는 Mock)를 DashboardStore에 연결한다.
public class DashboardBinder : MonoBehaviour
{
    [SerializeField] bool useRos = true;   // 끄면 Mock 데이터로 동작

    public DashboardStore Store { get; private set; }

    private RosDashboardSource _ros;
    private MockDashboardSource _mock;
    private float _nextLog;

    void Awake()
    {
        Store = new DashboardStore();

        IDashboardSource source;
        if (useRos)
        {
            _ros = new RosDashboardSource();
            source = _ros;
        }
        else
        {
            _mock = new MockDashboardSource();
            source = _mock;
        }

        source.OnSystem += Store.ApplySystem;
        source.OnTask += Store.ApplyTask;
        source.OnJointError += Store.ApplyJointError;
        source.OnTcpZ += Store.ApplyTcpZ;
    }

    void Start()
    {
        if (_ros != null) _ros.Connect();
    }

    void Update()
    {
        if (_mock != null) _mock.Tick(Time.realtimeSinceStartupAsDouble);

        // 확인용: 1초마다 최근 TCP 높이를 콘솔에 출력
        if (Time.time >= _nextLog)
        {
            _nextLog = Time.time + 1f;
            if (Store.TcpZ.TryGetLatest(out var s))
                Debug.Log($"[Dashboard] TCP Z = {s.Value:F2} mm");
        }
    }
}