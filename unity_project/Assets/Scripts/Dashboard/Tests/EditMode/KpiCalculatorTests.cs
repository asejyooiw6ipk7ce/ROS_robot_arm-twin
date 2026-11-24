using System.Collections.Generic;
using NUnit.Framework;

public sealed class KpiCalculatorTests
{
    // 샘플 CSV(twin_stage1_missions.csv)와 같은 8건으로 검증한다.
    private static List<MissionRecord> SampleMissions()
    {
        return new List<MissionRecord>
        {
            Make(101, MissionTypes.PlaceOne, 0, 48.2, MissionResult.Done, "", 1),
            Make(102, MissionTypes.PlaceOne, 0, 51.7, MissionResult.Done, "", 1),
            Make(103, MissionTypes.PlaceOne, 0, 22.4, MissionResult.Failed, "DETECT_FAILED", 0),
            Make(104, MissionTypes.PlaceOne, 0, 47.9, MissionResult.Done, "", 1),
            Make(105, MissionTypes.Palletizing, 0, 96.3, MissionResult.Stopped, "", 2),
            Make(106, MissionTypes.PlaceOne, 0, 31.0, MissionResult.Failed, "GRIPPER_HOLDING", 0),
            Make(107, MissionTypes.PlaceOne, 0, 49.5, MissionResult.Done, "", 1),
            Make(108, MissionTypes.Home, 0, 18.6, MissionResult.Done, "", 0),
        };
    }

    private static MissionRecord Make(uint id, int type, double start, double duration,
                                          MissionResult result, string reason, int placed)
    {
        return new MissionRecord
        {
            Id = id,
            Type = type,
            StartTime = start,
            EndTime = start + duration,
            Result = result,
            Reason = reason,
            PlacedCount = placed,
            Total = 1
        };
    }

    [Test]
    public void CountsMatchSample()
    {
        var snap = KpiCalculator.Compute(SampleMissions());

        Assert.AreEqual(8, snap.Total);
        Assert.AreEqual(5, snap.Done);
        Assert.AreEqual(2, snap.Failed);
        Assert.AreEqual(1, snap.Stopped);
        Assert.AreEqual(6, snap.PlacedBlocks);
    }

    [Test]
    public void DoneRateIsDoneOverTotal()
    {
        var snap = KpiCalculator.Compute(SampleMissions());
        Assert.AreEqual(0.625, snap.DoneRate, 1e-9);
    }

    [Test]
    public void AveragesOnlyPlaceOneDoneMissions()
    {
        // PLACE_ONE 완료: 48.2, 51.7, 47.9, 49.5 -> 평균 49.325
        var snap = KpiCalculator.Compute(SampleMissions());
        Assert.AreEqual(49.325, snap.AvgPlaceOneSeconds, 1e-3);
    }

    [Test]
    public void FailureReasonsIncludeStoppedAndFailed()
    {
        var snap = KpiCalculator.Compute(SampleMissions());
        Assert.AreEqual(3, snap.FailureReasons.Count);
    }

    [Test]
    public void EmptyInputGivesZeroRateAndNaNAverage()
    {
        var snap = KpiCalculator.Compute(new List<MissionRecord>());
        Assert.AreEqual(0.0, snap.DoneRate);
        Assert.IsTrue(double.IsNaN(snap.AvgPlaceOneSeconds));
    }
}