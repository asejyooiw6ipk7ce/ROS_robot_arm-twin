using System.Collections.Generic;

/// 상태가 바뀐 시점 하나 (예: IDLE -> RUNNING).
public readonly struct StateChange
{
    public readonly double Time;
    public readonly string State;

    public StateChange(double time, string state)
    {
        Time = time;
        State = state;
    }
}

/// 시스템 상태 변화 기록. 같은 상태가 반복되면 기록하지 않는다.
public sealed class StateTimeline
{
    private readonly RingBuffer<StateChange> _changes = new RingBuffer<StateChange>(2000);
    private string _current;

    public string Current => _current;

    public void Set(double time, string state)
    {
        if (state == _current) return;
        _current = state;
        _changes.Add(new StateChange(time, state));
    }

    public IEnumerable<StateChange> Changes => _changes.Enumerate();
}