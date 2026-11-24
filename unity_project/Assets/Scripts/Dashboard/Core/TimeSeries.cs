using System.Collections.Generic;

//시각이 붙은 값 하나
public readonly struct Sample
{
    public readonly double Time;
        public readonly double Value;

        public Sample(double time, double value)
        {
            Time = time;
            Value = value;
        }
}

// 시각이 붙은 값의 시계열. 기본 용량은 60초 x 10Hz = 600 샘플.
 public sealed class TimeSeries
{
    private readonly RingBuffer<Sample> _buffer;

    public TimeSeries(int capacity = 600)
    {
        _buffer = new RingBuffer<Sample>(capacity);
    }

    public int Count => _buffer.Count;

    public void Add(double time, double value)
    {
        _buffer.Add(new Sample(time, value));
    }

    public bool TryGetLatest(out Sample sample)
    {
        return _buffer.TryGetLatest(out sample);
    }

    // now 기준 최근 seconds초 안의 샘플을 오래된 순서로 돌려준다.
    public IEnumerable<Sample> Window(double now, double seconds)
    {
        foreach (var s in _buffer.Enumerate())
        {
            if (s.Time >= now - seconds) yield return s;
        }
    }
}