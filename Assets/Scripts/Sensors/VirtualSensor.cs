using System.Collections.Generic;
using UnityEngine;
using UnityEngine.AI;

    public readonly struct ObstacleInfo // 가상 센서가 한 번의 스캔에서 수집한 객체 정보 구조체. 
    {
        public readonly int ObjectId;
        public readonly ObstacleIdentity.ObstacleKind Kind;
        public readonly Vector3 WorldPosition;
        public readonly Vector3 ClosestPoint;
        public readonly float Distance; // SensorOrigin에서 콜라이더의 가장 가까운 표면까지의 거리.
        public readonly bool IsInTravelCorridor; // 진행구간(AMR이 지금 향하는 방향 앞쪽에 잡아 둔 가상의 띠 모양 영역)
        public readonly float Timestamp;
        public readonly bool CanReplanAround; // 해당 객체에 활성화된 Carving NavMeshObstacle이 있는지 기록하는 변수(감지된 객체가 실제로 Carving 가능한 장애물인지 기록하기 위함)

        public ObstacleInfo(
            int objectId,
            ObstacleIdentity.ObstacleKind kind,
            Vector3 worldPosition,
            Vector3 closestPoint,
            float distance,
            bool isInTravelCorridor,
            bool canReplanAround,
            float timestamp
            
        )
        {
            ObjectId = objectId;
            Kind = kind;
            WorldPosition = worldPosition;
            ClosestPoint = closestPoint;
            Distance = distance;
            IsInTravelCorridor = isInTravelCorridor;
            CanReplanAround = canReplanAround;
            Timestamp = timestamp;
        }
        
    }

[RequireComponent(typeof(NavMeshAgent))]
public class VirtualSensor : MonoBehaviour
{
    // 가상 센서 스크립트.
    [SerializeField] private Transform sensorOrigin;//센서가 달린 위치(원점)
    [SerializeField] private LayerMask detectionLayers;
    [SerializeField, Min(0.1f)] private float sensorRange = 3.0f; // 센서 탐지거리
    [SerializeField, Min(0.01f)] private float scanInterval = 0.05f; // 센서 스캔 간격
    [SerializeField, Min(0.01f)] private float corridorHalfWidth = 0.75f; // AMR 이동 시 진행영역 좌우 0.75M 안에 장애물이 있으면 IsInTravelCorridor = true

    [SerializeField] private int detectedCount; // 인스펙터에서 현재 탐지된 객체 수를 확인할 수 있게 직렬화

    // 매번 배열을 새로 만들지 않도록 Collider 저장 공간을 재사용.
    private readonly Collider[] hitBuffer = new Collider[64]; //콜라이더 저장 배열
    private readonly List<ObstacleInfo> detections = new List<ObstacleInfo>(); // 탐지된 장애물들 리스트
    private readonly HashSet<int> currentIds = new HashSet<int>(); // 현재 탐지된 객체들 아이디
    private readonly HashSet<int> previousIds = new HashSet<int>(); // 이전에 탐지된 객체들 아이디
    private readonly Dictionary<int, string> objectNames = new Dictionary<int, string>(); // 객체들 이름

    private NavMeshAgent agent;
    private float nextScanTime;
    private bool bufferFullWarningShown; // 버퍼 가득 찼는지 플래그

    public IReadOnlyList<ObstacleInfo> Detections => detections; // 다른 컴포넌트가 최신 스캔 결과를 읽을 수 있되, 원본 리스트에는 접근하지 않고 외부 읽기 전용 리스트에만 접근할 수 있게 선언
    public int DetectedCount => detectedCount;
    public float LastScanTime {get;private set;} = float.NegativeInfinity; // 마지막으로 센서 스캔을 완료한 시간. amr 상태 제어 시 오래된 감지 결과를 다루지 않고 최신 상태만 다루도록 하기 위해 사용

    void Awake()
    {
        agent = GetComponent<NavMeshAgent>();
        if(detectionLayers.value == 0)
        {
            Debug.LogWarning("VirtualSensor의 Detection Layers가 비어 있습니다.", this);
        }
    }

    void Update()
    {
        // 센서 스캔을 매 프레임 수행하지는 않고, 지정한 간격으로 제한
        if(Time.time < nextScanTime)
        {
            return;
        }
        nextScanTime = Time.time + scanInterval;
        Scan();

        
    }

    public void Scan()
    {
        Vector3 origin = sensorOrigin != null ? sensorOrigin.position : transform.position;

        Vector3 direction = GetTravelDirection();

        detections.Clear();
        currentIds.Clear(); // 해쉬셋 초기화

        //Play 시 인스펙터나 씬 뷰에서 직접 옮긴 콜라이더 위치를 다음번 물리 프레임을 기다리지 않고 쿼리에 반영(Physics API 사용)
        Physics.SyncTransforms();

        // 정해진 레이어의 콜라이더만 검색하고, 트리거는 제외한다. NonAlloc 방식으로 매 스캔의 배열 할당을 피한다.
        int hitCount = Physics.OverlapSphereNonAlloc(origin, sensorRange, hitBuffer, detectionLayers, QueryTriggerInteraction.Ignore);
        // Physics.OverlapSphereNonAlloc : 구체 내부 또는 접점의 콜라이더를 미리 할당한 배열에 채워넣고 감지된 개수만 반환. Physics.OverlapSphere()와 달리 매번 호출마다 새 배열을 만들지 않아서 ,GC 부담을 줄일 수 있다.

        if(hitCount == hitBuffer.Length && !bufferFullWarningShown)
        {
            bufferFullWarningShown = true;
            Debug.LogWarning("센서 콜라이더 버퍼가 가득 찼습니다. 일부 객체가 누락될 수 있습니다.", this);
        }

        for(int i=0; i< hitCount; i++)
        {
            Collider hit = hitBuffer[i];

            if(hit == null)
            {
                continue;
            }

            if(hit.transform.IsChildOf(transform))
            {
                // AMR의 Body 오브젝트처럼 자신이나 자신의 자식에 있는 콜라이더는 제외. 
                // Robot 레이어를 감지 대상에 넣어도 자기 자신은 탐지되지 않는다.
                continue;
            }

            ObstacleIdentity identity = hit.GetComponentInParent<ObstacleIdentity>(); // 식별 컴포넌트가 있으면 여러 자식 콜라이더를 하나의 객체로 묶도록 한다.

            GameObject owner = identity != null ? identity.gameObject : hit.gameObject;

            int objectId = owner.GetInstanceID();

            if(!currentIds.Add(objectId))
            {
                continue;
            }

            ObstacleIdentity.ObstacleKind kind = identity != null ? identity.Kind : ObstacleIdentity.ObstacleKind.Unknown;

            Vector3 closestPoint = hit.ClosestPoint(origin); // 오브젝트 중심이 아니라, 콜라이더 표면의 가장 가까운 점으로 센서와 장애물 사이 거리를 측정.

            float distance = Vector3.Distance(origin, closestPoint);

            bool inCorridor = IsInTravelCorridor(origin, closestPoint, direction);

            NavMeshObstacle navObstacle = owner.GetComponent<NavMeshObstacle>(); // Collider만 있는 객체는 SetDestination()을 다시 호출해도 장애물 회피가 가능한 새로운 NavMesh 경로로 바뀐다고 보장할 수 없기에, Carving을 활성화한 NavMeshObstacle을 장애물로 사용

            bool canReplanAround = navObstacle != null && navObstacle.isActiveAndEnabled && navObstacle.carving;

            detections.Add(new ObstacleInfo(
                objectId,
                kind,
                owner.transform.position,
                closestPoint,
                distance,
                inCorridor,
                canReplanAround,
                Time.time
                
            ));

            objectNames[objectId] = owner.name;

            // 처음 감지된 순간에만 기록하여 로그 콘솔 출력이 쌓이지 않게
            if(!previousIds.Contains(objectId))
            {
                Debug.Log($"감지 시작 : {owner.name}, 종류 : {kind}, 거리 : {distance:F2}M, 진행구간 : {inCorridor} ", this);
            }
        }

        foreach(int oldId in previousIds)
        {
            // 이전 스캔에는 있었지만 이번 스캔에는 없는 경우 (객체의 이탈)을 기록
            if(!currentIds.Contains(oldId))
            {
                string oldName = objectNames[oldId];

                Debug.Log($"감지 종료 : {oldName}", this);

                objectNames.Remove(oldId);
            }
        }

        previousIds.Clear();

        foreach(int id in currentIds)
        {
            previousIds.Add(id);//현재 스캔된 객체들을 실시간으로 과거 객체 배열에 넣는다.
        }

        detectedCount = detections.Count;

        LastScanTime = Time.time; // 객체가 하나도 스캔되지 않았을 때에도 스캔이라는 액션은 정상적으로  완료된 것으로 간주.
    
    }

    private Vector3 GetTravelDirection() // AMR의 방향을 구하는 메서드. AMR 센서에 객체가 탐지되어 정지했을 때, 현재 경로의 다음 조향 목표를 우선하도록 한다. -> 작업자나 로봇이 비켜난 후 새로 향할 방향을 기준으로 위험을 다시 판단해야 하기 때문. 
    {
        /*
        // AMR이 주행 중이면 실제 이동방향을 우선한다.
        Vector3 direction = agent.velocity; 
        direction.y = 0.0f;

        if(direction.sqrMagnitude < 0.01f && agent.enabled && agent.isOnNavMesh && agent.hasPath)// 방향벡터의 길이가 0.01 이하(즉, 멈춰있는 상태)이고, 경로가 있으면 다음 조향 목표를 향한다.
        {
            //sqrMagnitude(제곱크기) : 벡터의 실제 길이(magnitude)를 구할 때 사용하는 제곱근(Mathf.Sqrt) 계산을 생략한 값(x² + y² + z²). 거리의 제곱 값을 직접 비교하여 연산 성능을 최적화하기 위해 자주 사용
            // 0.01f는 루트 씌우면 0.1로 나오니, 거의 0을 의미.

            direction = agent.steeringTarget - transform.position; // steeringTarget이란, 계산된 경로를 따라 에이전트가 지금 당장 향해야 하는 다음 목표 좌표(읽기 전용 Vector3)
            direction.y = 0.0f;
        }

        //경로가 없을 때에는 AMR 차체의 정면 방향을 사용    
        if(direction.sqrMagnitude < 0.01f)
        {
            direction = transform.forward;
            direction.y = 0.0f;
        }

        return direction.normalized;
        */

        Vector3 direction = Vector3.zero;

        if(agent.enabled && agent.isOnNavMesh && agent.hasPath && !agent.pathPending) // 목적지까지 가는 완전한 경로가 존재한다면 다음 목표로 향하는 방향을 우선한다. 정지 중에도 앞으로 이동할 방향을 기준으로 장애물을 평가할 수 있다., 
        {
            direction = agent.steeringTarget - transform.position; // 다음 목표로 향하는 방향 계산(현재 조향목표 위치값 - amr 자신 위치값의 방향벡터)
            direction.y = 0.0f;
            
        }

        if(direction.sqrMagnitude < 0.01f) // 조향 목표가 현재 위치와 거의 같으면
        {
            // direction = agent.velocity; // 실제 이동방향을 사용. (네비메시에이전트의 velocity는 속력과 이동방향을 모두 갖는 벡터 값. ) <-> NavMeshAgent.speed는 flaot 형 최대 이동속력이고, 방향 정보가 없으며 실제 현재 속도가 아닌 목표 한계치를 의미.
            //                             // -> 월드좌표계 기준 에이전트의 현재 이동방향과 초당 이동거리(m/s)를 나타낸다.
            //                             // velocity.magnitude : 방향을 제외한 순수 스칼라값 이동속력 값
            //                             // velocity.normalized : 벡터 정규화를 거친 크기가 1인 단위벡터 형태의 순수 이동방향 값
            // direction.y = 0.0f;
            
            direction = transform.forward;
            direction.y = 0.0f;
        }


        return direction.normalized;

    }

    private bool IsInTravelCorridor(Vector3 origin, Vector3 point, Vector3 direction)// 현재 적절한 진행방향인지를 반환하는 메서드.
    {
        Vector3 offset = point - origin;
        offset.y = 0.0f;

        float forward = Vector3.Dot(offset, direction); // 전방 거리
        float sideways = (offset - direction * forward).magnitude; // 옆 방향 거리
        //전방 거리와 옆 방향 거리를 분리해 계산하여, 센서와 가까운 옆 통로 객체를 구분.

        return forward >= 0.0f && forward <= sensorRange && sideways <=corridorHalfWidth; // 전방거리가 유효하고, 센서 감지범위내에 있으며, 옆 방향 거리가 진행영역 좌우 0.75m 이상 확보된 경우 true
    }

    private void OnDrawGizmosSelected()
    {
        Vector3 origin = sensorOrigin != null ? sensorOrigin.position : transform.position; // 센서 오리진이 null이 아니면 센서 오리진 위치에 그린다.

        Gizmos.color = Color.cyan; // 씬 뷰에서 선택된 AMR의 센서범위 표시
        Gizmos.DrawWireSphere(origin, sensorRange);

        if(!Application.isPlaying)
        {
            return; // play상태 아니면 안그림
        }

        Vector3 direction = GetTravelDirection();

        Gizmos.DrawLine(origin, origin + direction * sensorRange);

        foreach(ObstacleInfo info in detections)
        {
            Gizmos.color = info.IsInTravelCorridor ? Color.red : Color.yellow; // 빨간색은 진행구간 내에 있는 객체, 노란색은 감지 되었으나 진행구간 밖에 있는 객체.
            Gizmos.DrawSphere(info.ClosestPoint, 0.08f);
        }

        
    }
}
