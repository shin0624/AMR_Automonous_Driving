using UnityEngine;

public class ObstacleIdentity : MonoBehaviour
{
    // 센서가 탐지한 오브젝트의 종류를 명시하는 클래스.
    //Tag 이름에 의존하지 않으므로 , 씬의 기존 태그를 바꿀 필요 없음

    public enum ObstacleKind
    {
        Unknown,
        Equipment,
        Object,
        Worker,
        Robot
    }

    [SerializeField] private ObstacleKind kind = ObstacleKind.Unknown;

    public ObstacleKind Kind => kind; // Virtual Sensor 스크립트가 인스펙터에서 선택한 Kind값을 읽을 것. 
}
