using System.Collections.Generic;
using System.Text;
using UnityEngine;
using UnityEngine.UIElements;
//using RobotTwin.Dashboard;

/// 대시보드 전체 화면. 가운데는 비워 두어 뒤의 3D 로봇 씬이 보이게 한다.
[RequireComponent(typeof(UIDocument))]
public class DashboardView : MonoBehaviour
{
    [SerializeField] DashboardBinder binder;

    static readonly string[] Steps =
    {
        "OBSERVE", "DETECT", "APPROACH", "GRASP", "RETREAT",
        "PLACE", "VERIFY", "SAFE_FINISH", "RETURN_HOME"
    };

    static readonly Color Muted = new Color(0.6f, 0.65f, 0.63f);
    static readonly Color Accent = new Color(0.2f, 0.9f, 0.7f);
    static readonly Color Done = new Color(0.35f, 0.85f, 0.55f);

    Label _state, _lastEvent, _mission, _kpi, _kpiAvg, _kpiPlaced, _kpiFail;
    Label _reasons, _events, _history, _tracking, _camera;
    readonly List<Label> _stepLabels = new List<Label>();
    TcpHeightGraph _graph;
    float _nextUi;

    void Start()
    {
        var root = GetComponent<UIDocument>().rootVisualElement;
        root.style.width = Length.Percent(100);
        root.style.height = Length.Percent(100);
        root.style.flexDirection = FlexDirection.Column;
        root.style.backgroundColor = Color.clear;   // 뒤의 3D 씬이 보이도록

        root.Add(BuildTopBar());

        var middle = Row();
        middle.style.flexGrow = 1;
        middle.Add(BuildLeft());
        var center = new VisualElement();          // 가운데 빈 공간: 3D 로봇
        center.style.flexGrow = 1;
        middle.Add(center);
        middle.Add(BuildRight());
        root.Add(middle);

        root.Add(BuildBottom());
    }

    void Update()
    {
        if (binder == null || binder.Store == null) return;
        _graph?.Refresh();          // TCP 그래프는 매 프레임 다시 그린다
        if (Time.time < _nextUi) return;
        _nextUi = Time.time + 0.2f; // 글자 정보는 0.2초마다 갱신
        Refresh();
    }

    // ---------- 레이아웃 ----------

    VisualElement BuildTopBar()
    {
        var bar = Row();
        bar.style.height = 44;
        bar.style.paddingLeft = 280;
        bar.style.alignItems = Align.Center;
        bar.style.backgroundColor = new Color(0f, 0f, 0f, 0.6f);

        bar.Add(Text("FR5 디지털트윈", 16));
        _state = Text("—", 13);
        _state.style.marginLeft = 20;
        bar.Add(_state);
        _lastEvent = Text("", 12, Muted);
        _lastEvent.style.marginLeft = 20;
        bar.Add(_lastEvent);
        return bar;
    }

    VisualElement BuildLeft()
    {
        var col = Column(340);

        var graphCard = Card("TCP 높이 (최근 60초, mm)");
        _graph = new TcpHeightGraph(binder.Store);
        _graph.style.position = Position.Relative;   // 카드 안에 넣기 위해 절대 위치 해제
        _graph.style.left = StyleKeyword.Auto;
        _graph.style.bottom = StyleKeyword.Auto;
        _graph.style.width = Length.Percent(100);
        _graph.style.height = 180;
        graphCard.Add(_graph);
        col.Add(graphCard);

        var histCard = Card("상태 변화");
        _history = Text("", 12);
        histCard.Add(_history);
        col.Add(histCard);

        var trackCard = Card("추종 오차 (관절별)");
        _tracking = Text("명령 각도 중계 대기 중 (hmi_bridge 작업 후 표시)", 12, Muted);
        trackCard.Add(_tracking);
        col.Add(trackCard);

        return col;
    }

    VisualElement BuildRight()
    {
        var col = Column(360);

        var progress = Card("진행 단계");
        _mission = Text("—", 12);
        progress.Add(_mission);
        foreach (var name in Steps)
        {
            var l = Text(name, 12, Muted);
            _stepLabels.Add(l);
            progress.Add(l);
        }
        col.Add(progress);

        var kpi = Card("성과 (실데이터 기준)");
        _kpi = Text("", 13);
        _kpiAvg = Text("", 12);
        _kpiPlaced = Text("", 12);
        _kpiFail = Text("", 12);
        _reasons = Text("", 12, Muted);
        kpi.Add(_kpi);
        kpi.Add(_kpiAvg);
        kpi.Add(_kpiPlaced);
        kpi.Add(_kpiFail);
        kpi.Add(_reasons);
        col.Add(kpi);

        var log = Card("이벤트 로그");
        _events = Text("", 12);
        log.Add(_events);
        col.Add(log);

        return col;
    }

    VisualElement BuildBottom()
    {
        var row = Row();
        row.style.paddingLeft = 16;
        row.style.paddingRight = 16;
        row.style.paddingBottom = 16;

        var controls = Card("제어 (로그만, 전송 안 함)");
        controls.style.width = 360;
        var btnRow = Row();
        foreach (var name in new[] { "START", "STOP", "HOME", "RESET" })
        {
            var label = name;
            var b = new Button(() => Debug.Log($"[Dashboard] {label} 요청 (로그만, 실제 전송 안 함)"))
            {
                text = name
            };
            b.style.marginRight = 6;
            btnRow.Add(b);
        }
        controls.Add(btnRow);
        row.Add(controls);

        var cam = Card("카메라");
        cam.style.width = 360;
        cam.style.marginLeft = 10;
        _camera = Text("영상은 perception 구현 후 연결됩니다.", 12, Muted);
        cam.Add(_camera);
        row.Add(cam);

        return row;
    }

    // ---------- 값 갱신 ----------

    void Refresh()
    {
        var st = binder.Store;

        string s = st.SystemState;
        _state.text = $"상태 {s}";
        _state.style.color = StateColor(s);
        _lastEvent.text = string.IsNullOrEmpty(st.LastEvent) ? "" : $"마지막 이벤트: {st.LastEvent}";

        var t = st.LastTask;
        if (t.MissionId == 0)
        {
            _mission.text = "미션 없음";
        }
        else
        {
            _mission.text = $"미션 #{t.MissionId}  ·  {t.Event}  ·  블록 {t.PlacedCount}/{t.Total}";
        }
        int current = t.Step - 1;   // Step 1 = OBSERVE (index 0)
        for (int i = 0; i < _stepLabels.Count; i++)
        {
            if (t.MissionId == 0) _stepLabels[i].style.color = Muted;
            else if (i < current) _stepLabels[i].style.color = Done;
            else if (i == current) _stepLabels[i].style.color = Accent;
            else _stepLabels[i].style.color = Muted;
        }

        var k = st.Kpi();
        _kpi.text = $"완료 {k.Done}/{k.Total}  ({k.DoneRate:P0})";
        _kpiAvg.text = double.IsNaN(k.AvgPlaceOneSeconds)
            ? "PLACE_ONE 평균: -"
            : $"PLACE_ONE 평균: {k.AvgPlaceOneSeconds:F1}s";
        _kpiPlaced.text = $"놓은 블록: {k.PlacedBlocks}";
        _kpiFail.text = $"실패 {k.Failed} · 중단 {k.Stopped} · 오류 {k.Errors}";

        var rs = new StringBuilder();
        foreach (var kv in k.FailureReasons) rs.AppendLine($"{kv.Key} ×{kv.Value}");
        _reasons.text = rs.Length == 0 ? "실패 사유 없음" : rs.ToString();

        var ev = new StringBuilder();
        foreach (var e in st.Events.Newest(8)) ev.AppendLine($"{e.Time:F1}s  {e.Message}");
        _events.text = ev.Length == 0 ? "이벤트 없음" : ev.ToString();

        var changes = new List<StateChange>(st.States.Changes);
        var hs = new StringBuilder();
        for (int i = Mathf.Max(0, changes.Count - 5); i < changes.Count; i++)
            hs.AppendLine($"{changes[i].Time:F1}s  {changes[i].State}");
        _history.text = hs.Length == 0 ? "기록 없음" : hs.ToString();
    }

    static Color StateColor(string s)
    {
        switch (s)
        {
            case "RUNNING": return Done;
            case "E_STOP":
            case "ERROR": return new Color(0.94f, 0.42f, 0.36f);
            case "HOMING": return new Color(0.88f, 0.66f, 0.29f);
            default: return Muted;
        }
    }

    // ---------- 작은 도우미 ----------

    static VisualElement Row()
    {
        var v = new VisualElement();
        v.style.flexDirection = FlexDirection.Row;
        return v;
    }

    static VisualElement Column(float width)
    {
        var v = new VisualElement();
        v.style.flexDirection = FlexDirection.Column;
        v.style.width = width;
        v.style.paddingLeft = 16;
        v.style.paddingTop = 0;
        return v;
    }

    static VisualElement Card(string title, float width = 0)
    {
        var card = new VisualElement();
        card.style.backgroundColor = new Color(0.08f, 0.1f, 0.1f, 0.85f);
        card.style.paddingLeft = 10;
        card.style.paddingRight = 10;
        card.style.paddingTop = 8;
        card.style.paddingBottom = 8;
        card.style.marginBottom = 10;
        if (width > 0) card.style.width = width;
        card.style.paddingLeft = 10;
        card.style.paddingRight = 10;
        card.style.paddingTop = 8;
        card.style.paddingBottom = 8;
        card.style.marginBottom = 10;
        if (width > 0) card.style.width = width;
        card.Add(Text(title, 12, Muted));
        return card;
    }

    static Label Text(string t, int size = 13, Color? color = null)
    {
        var l = new Label(t);
        l.style.fontSize = size;
        l.style.color = color ?? Color.white;
        l.style.whiteSpace = WhiteSpace.Normal;
        return l;
    }
}