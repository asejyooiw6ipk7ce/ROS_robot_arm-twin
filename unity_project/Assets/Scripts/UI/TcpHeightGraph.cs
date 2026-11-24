using UnityEngine;
using UnityEngine.UIElements;
//using RobotTwin.Dashboard;

/// 최근 60초 TCP 높이를 그리는 패널. z_min, travel_z 기준선을 함께 그린다.
public class TcpHeightGraph : VisualElement
{
    const double WindowSec = 60.0;
    const float ZMin = -15f;      // 안전 하한 (safety.yaml)
    const float TravelZ = 100f;   // 이동 높이 (task.yaml)
    const float YMin = -40f;      // 그래프 세로 범위 (mm)
    const float YMax = 260f;

    readonly DashboardStore _store;

    public TcpHeightGraph(DashboardStore store)
    {
        _store = store;

        style.position = Position.Absolute;
        style.left = 20;
        style.bottom = 20;
        style.width = 480;
        style.height = 200;
        style.backgroundColor = new Color(0f, 0f, 0f, 0.5f);

        generateVisualContent += Draw;
    }

    public void Refresh() => MarkDirtyRepaint();

    void Draw(MeshGenerationContext mgc)
    {
        var p = mgc.painter2D;
        float w = contentRect.width;
        float h = contentRect.height;
        if (w <= 0f || h <= 0f) return;

        float Yof(double v) => (float)(h - (v - YMin) / (YMax - YMin) * h);

        // 기준선: z_min (주황), travel_z (파랑)
        DrawLine(p, new Vector2(0, Yof(ZMin)), new Vector2(w, Yof(ZMin)), new Color(1f, 0.7f, 0.2f), 1f);
        DrawLine(p, new Vector2(0, Yof(TravelZ)), new Vector2(w, Yof(TravelZ)), new Color(0.4f, 0.65f, 1f), 1f);

        if (!_store.TcpZ.TryGetLatest(out var last)) return;

        double now = last.Time;
        double start = now - WindowSec;

        p.strokeColor = new Color(0.2f, 0.9f, 0.7f);   // TCP 높이 (민트)
        p.lineWidth = 2f;
        p.BeginPath();
        bool first = true;
        foreach (var s in _store.TcpZ.Window(now, WindowSec))
        {
            var pt = new Vector2((float)((s.Time - start) / WindowSec * w), Yof(s.Value));
            if (first) { p.MoveTo(pt); first = false; }
            else p.LineTo(pt);
        }
        p.Stroke();
    }

    static void DrawLine(Painter2D p, Vector2 a, Vector2 b, Color color, float width)
    {
        p.strokeColor = color;
        p.lineWidth = width;
        p.BeginPath();
        p.MoveTo(a);
        p.LineTo(b);
        p.Stroke();
    }
}