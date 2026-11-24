using System.Collections.Generic;
using System.Linq;

// 성과 패널에 보이는 값 묶음.
public sealed class KpiSnapshot
{
    public int Total;                 // 종료된 미션 수
    public int Done;
    public int Failed;
    public int Stopped;
    public int Errors;
    public double DoneRate;           // Done / Total (미션이 없으면 0)
    public double AvgPlaceOneSeconds; // PLACE_ONE 완료 미션의 평균 소요 시간 (없으면 NaN)
    public int PlacedBlocks;          // 모든 미션에서 놓은 블록 수 합계
    public List<KeyValuePair<string, int>> FailureReasons = new List<KeyValuePair<string, int>>();
}

 public static class KpiCalculator
{
    public static KpiSnapshot Compute(IEnumerable<MissionRecord> missions)
    {
        var snap = new KpiSnapshot();
        var placeOneDurations = new List<double>();
        var reasonCounts = new Dictionary<string, int>();

        foreach (var m in missions)
        {
            snap.PlacedBlocks += m.PlacedCount;
            if (!m.IsTerminal) continue;

            snap.Total++;
            switch (m.Result)
            {
                case MissionResult.Done:
                    snap.Done++;
                    if (m.Type == MissionTypes.PlaceOne) placeOneDurations.Add(m.DurationSeconds);
                    break;
                case MissionResult.Failed:
                    snap.Failed++;
                    Count(reasonCounts, string.IsNullOrEmpty(m.Reason) ? "UNKNOWN" : m.Reason);
                    break;
                case MissionResult.Stopped:
                    snap.Stopped++;
                    Count(reasonCounts, string.IsNullOrEmpty(m.Reason) ? "STOPPED" : m.Reason);
                    break;
                case MissionResult.Error:
                    snap.Errors++;
                    Count(reasonCounts, string.IsNullOrEmpty(m.Reason) ? "ERROR" : m.Reason);
                    break;
            }
        }

        snap.DoneRate = snap.Total == 0 ? 0.0 : (double)snap.Done / snap.Total;
        snap.AvgPlaceOneSeconds = placeOneDurations.Count == 0 ? double.NaN : placeOneDurations.Average();
        snap.FailureReasons = reasonCounts
            .OrderByDescending(kv => kv.Value)
            .ThenBy(kv => kv.Key)
            .ToList();
        return snap;
    }

    private static void Count(Dictionary<string, int> counts, string key)
    {
        counts.TryGetValue(key, out int n);
        counts[key] = n + 1;
    }
}