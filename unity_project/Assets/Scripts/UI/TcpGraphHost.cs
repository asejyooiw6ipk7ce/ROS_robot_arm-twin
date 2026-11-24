using UnityEngine;
using UnityEngine.UIElements;

[RequireComponent(typeof(UIDocument))]
public class TcpGraphHost : MonoBehaviour
{
    [SerializeField] DashboardBinder binder;

    TcpHeightGraph _graph;

    void Start()
    {
        var root = GetComponent<UIDocument>().rootVisualElement;
        _graph = new TcpHeightGraph(binder.Store);
        root.Add(_graph);
    }

    void Update()
    {
        _graph?.Refresh();
    }
}