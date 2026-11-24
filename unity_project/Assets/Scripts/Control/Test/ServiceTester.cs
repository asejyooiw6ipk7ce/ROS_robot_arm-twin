using UnityEngine;
using RobotTwin.Adapters;
using RobotTwin.Control;  //twin

// 점 저장 서비스 호출 확인 테스트
public class ServiceTester : MonoBehaviour
{
    [SerializeField] TwinController twin;
    [SerializeField] int pointNo = 1;

    [ContextMenu("Test Save Point (실제 전송)")]
    void TestSavePoint()
    {
        if (twin != null && twin.Source is RosDataSourceStub ros)
            ros.SaveCurrentJointPointTest(pointNo);
        else
            Debug.LogWarning("[ServiceTester] ROS 모드(Use Ros)가 아니거나 Twin이 연결되지 않았습니다");
    }

    [ContextMenu("Restore Saved Points (실제 전송)")]
    void RestorePoints()
    {
        if (twin != null && twin.Source is RosDataSourceStub ros) ros.RestoreSavedPointsTest();
        else Debug.LogWarning("[ServiceTester] ROS 모드(Use Ros)가 아니거나 Twin이 연결되지 않았습니다");
    }
}
