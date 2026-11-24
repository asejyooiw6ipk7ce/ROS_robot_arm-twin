using NUnit.Framework;

public sealed class MissionTrackerTests
{
    [Test]
    public void ProgressDoesNotFinishMission()
    {
        var tracker = new MissionTracker();
        var result = tracker.Apply(new TaskUpdate(1.0, 7, MissionTypes.PlaceOne, 1,
            TaskEventKind.Progress, "", 0, 1));

        Assert.IsNull(result);
        Assert.AreEqual(MissionResult.Running, tracker.Find(7).Result);
    }

    [Test]
    public void TerminalEventCountsOnce()
    {
        var tracker = new MissionTracker();
        var done = new TaskUpdate(10.0, 7, MissionTypes.PlaceOne, 9,
            TaskEventKind.Done, "", 1, 1);

        Assert.IsNotNull(tracker.Apply(done));
        Assert.IsNull(tracker.Apply(done));   // 같은 종료 이벤트 반복은 무시
        Assert.AreEqual(MissionResult.Done, tracker.Find(7).Result);
    }

    [Test]
    public void FailureKeepsReason()
    {
        var tracker = new MissionTracker();
        tracker.Apply(new TaskUpdate(5.0, 8, MissionTypes.PlaceOne, 2,
            TaskEventKind.Failed, "DETECT_FAILED", 0, 1));

        var rec = tracker.Find(8);
        Assert.AreEqual(MissionResult.Failed, rec.Result);
        Assert.AreEqual("DETECT_FAILED", rec.Reason);
    }
}