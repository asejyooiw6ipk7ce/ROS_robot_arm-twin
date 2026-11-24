using NUnit.Framework;

public sealed class RingBufferTests
{
    [Test]
    public void KeepsOnlyNewestWhenFull()
    {
        var rb = new RingBuffer<int>(3);
        for (int i = 1; i <= 5; i++) rb.Add(i);

        Assert.AreEqual(3, rb.Count);
        Assert.AreEqual(3, rb[0]);   // 가장 오래된 값
        Assert.AreEqual(5, rb[2]);   // 가장 최근 값
    }

    [Test]
    public void TryGetLatestReturnsFalseWhenEmpty()
    {
        var rb = new RingBuffer<int>(2);
        Assert.IsFalse(rb.TryGetLatest(out _));
    }

    [Test]
    public void ClearResetsCount()
    {
        var rb = new RingBuffer<int>(2);
        rb.Add(1);
        rb.Clear();
        Assert.AreEqual(0, rb.Count);
    }
}