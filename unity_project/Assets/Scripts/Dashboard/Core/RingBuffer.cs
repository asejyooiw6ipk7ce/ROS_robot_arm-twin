using System;
using System.Collections.Generic;

/// 고정 크기 원형 버퍼. 가득 차면 가장 오래된 항목을 덮어쓴다.
public sealed class RingBuffer<T>
{
    private readonly T[] _items;
    private int _head;   // 다음에 쓸 위치
    private int _count;

    public RingBuffer(int capacity)
    {
        if (capacity <= 0) throw new ArgumentOutOfRangeException(nameof(capacity));
        _items = new T[capacity];
    }

    public int Capacity => _items.Length;
    public int Count => _count;

    public void Add(T item)
    {
        _items[_head] = item;
        _head = (_head + 1) % _items.Length;
        if (_count < _items.Length) _count++;
    }

    // index 0 = 가장 오래된 항목, Count - 1 = 가장 최근 항목
    public T this[int index]
    {
        get
        {
            if ((uint)index >= (uint)_count) throw new ArgumentOutOfRangeException(nameof(index));
            int start = (_head - _count + _items.Length) % _items.Length;
            return _items[(start + index) % _items.Length];
        }
    }

    public bool TryGetLatest(out T item)
    {
        if (_count == 0) { item = default; return false; }
        item = this[_count - 1];
        return true;
    }

    // 오래된 것부터 순서대로 열거한다.
    public IEnumerable<T> Enumerate()
    {
        for (int i = 0; i < _count; i++) yield return this[i];
    }

    public void Clear()
    {
        _head = 0;
        _count = 0;
        Array.Clear(_items, 0, _items.Length);
    }
}
