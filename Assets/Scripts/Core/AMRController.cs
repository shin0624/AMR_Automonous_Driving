using System;
using Unity.VisualScripting;
using UnityEngine;
using UnityEngine.AI;

[RequireComponent(typeof(NavMeshAgent), typeof(VirtualSensor), typeof(MotionController))]   
public class AMRController : MonoBehaviour
{
    // AMR 현재 주행 단계 관리 스크립트
    // 경로 탐색, 이동, 실패를 우선 다룬다.

    public enum DriveState
    {
        Idle,
        Planning,
        Moving, 
        Slowing,
        Stopped,
        Replanning,
        Arrived,
        Blocked
    }

    [SerializeField] private Transform destination; // 목적지 트랜스폼
    [SerializeField] private bool autoStart = true;
    [SerializeField, Min(0.01f)] private float targetSampleRadius = 0.25f; // 목표를 Navmesh 위로 투영할 때 허용하는 최대 거리. 값이 크면 벽 너머나 다른 위치로 잘못 투영될 수 있음
    [SerializeField, Min(0.01f)] private float arrivalTolerance = 0.2f; // 남은 경로 거리와 실제 목표 거리가 모두 이 값 이하여야 도착으로 간주

    [SerializeField, Min(0.01f)] private float cautionDistance = 2.0f; // 객체와의 거리가 이 값에 다다를 경우 감속 
    [SerializeField, Min(0.01f)] private float stopDistance = 1.0f; // 객체와의 거리가 이 값에 다다를 경우 정지
    [SerializeField, Min(0.0f)] private float clearStabilityTime = 0.4f; // 정지 위험이 사라져도 이 시간동안 안전한 상태가 유지되어야 AMR의 다음 행동 재개가 가능함.
    [SerializeField, Min(0.01f)] private float maxSensorAge = 0.2f; // 센서 갱신 지연 허용 한계값(마지막 스캔 이후 0.2초가 넘었다면 새 장애물이 amr 앞에 있을 수 있음)

    [SerializeField, Min(0.1f)] private float persistentBlockageTime = 2.0f; // Carving이 경로 재계산에 반영될 시간을 주고, 같은 경로를 매 프레임 요청하지 않도록 임계를 설정
    [SerializeField, Min(0.1f)] private float replanInterval = 1.0f;


    public DriveState State {get; private set;} =DriveState.Idle;
    public RiskLevel CurrentRisk {get;private set;} = RiskLevel.Clear;

    public bool SensorDataStale {get; private set;}// 센서 갱신 오류 (장애물 경로 차단에 의한 경로 재계산과  실제 장애물 위험과 별도로 표시하기 위한 변수)
    public int ReplanCount {get; private set;} //경로 재계산 횟수

    public event Action DestinationReached; // 도착 시 외부 시스템이 구독할 수 있는 이벤트
    public event Action<DriveState> StateChanged; // AMR 상태 변경 시 외부 시스템이 구독할 수 있는 이벤트

    private NavMeshAgent agent; // AMR
    private VirtualSensor sensor; // 가상센서
    private MotionController motion; // 모션 컨트롤러

    private Vector3 goal; //목적지 좌표
    private bool missionActive; /// 임무 달성 여부
    private bool pathFailureLogged;
    private float clearSince = -1.0f;

    private float persistentBlockSince = -1.0f; 
    private float lastPathRequestTime = float.NegativeInfinity; // 목적지 경로 계산 요청 시간

    private void Awake()
    {
        agent = GetComponent<NavMeshAgent>();
        sensor = GetComponent<VirtualSensor>();
        motion = GetComponent<MotionController>(); 
    }

    void Start()
    {
        if(autoStart)
        {
            AssignDestination(destination); // 인스펙터에서 자동 시작을 체크했을 때에만 지정된 목적지로 출발.
        }
    }

    void Update()
    {
        if(!missionActive)
        {
            return;
        }

        if(!agent.enabled || !agent.isOnNavMesh)
        {
            StopWithError("AMR left the active NavMesh.");
            return;
        }

        if(!sensor.isActiveAndEnabled)
        {
            SensorDataStale = true;
            clearSince = -1.0f;
            motion.Stop();
            SetState(DriveState.Stopped);
            
            return;
        }

        if(State == DriveState.Blocked) // 대체경로가 없을 경우
        {
            motion.Stop();
            TryReplan(); // 제자리에 머물면서 인터벌에 맞추어 경로 재탐색 시도

            return;
        }

        if(agent.pathPending)
        {
            motion.Stop();
            return;
        }

        if(State == DriveState.Planning || State == DriveState.Replanning)
        {
            if(agent.pathStatus != NavMeshPathStatus.PathComplete || !agent.hasPath)
            {
                EnterBlocked($"Path is not completed : {agent.pathStatus}");
                return;
            }

            bool wasReplanning = State == DriveState.Replanning;
            pathFailureLogged = false;

            sensor.Scan(); // 새 경로의 조향 방향 재감지 및 다음 출발 여부 판단

            if(wasReplanning)
            {
                clearSince = -1.0f;
                SetState(DriveState.Stopped); // 대체경로가 생겨도 센서 확인과 안정화 단계 이전에는 출발 
            }
        }
        else if(agent.pathStatus != NavMeshPathStatus.PathComplete || !agent.hasPath) // 이동 중 기존 경로가 무효가 될 경우, 정지 후 재요청.
        {
            motion.Stop();
            SetState(DriveState.Stopped);
            TryReplan();

            return;
        }

        if(Time.time - sensor.LastScanTime > maxSensorAge)
        {
            // 실제 장애물을 찾아서 내려진 Stop명령과 센서 데이터 오류로 인한 명령을 구분
            SensorDataStale = true;
            clearSince = -1.0f;
            motion.Stop();
            SetState(DriveState.Stopped);

            return;
        }

        SensorDataStale = false;
        CurrentRisk = LocalPlanner.EvaluateRisk(sensor.Detections, cautionDistance, stopDistance);

        if(CurrentRisk == RiskLevel.Stop)
        {
            clearSince = -1.0f;
            motion.Stop();
            SetState(DriveState.Stopped);

            if(LocalPlanner.HasCarvingBlocker(sensor.Detections, stopDistance)) // carving 가능한 장애물들이 계속 경로를 막을 때에만 재탐색
            {
                if(persistentBlockSince < 0.0f)
                {
                    persistentBlockSince = Time.time;
                }
                if(Time.time - persistentBlockSince >= persistentBlockageTime) // 2초 이상 같은 위치에 장애물이 있다면 재탐색 시도
                {
                    TryReplan();
                }
            }
            else
            {
                persistentBlockSince = 1.0f; // 일시적으로 횡단하는 작업자 등은 양보하고 기다릴 수있게 한다.
            }

            return;
        }

        persistentBlockSince = -1.0f;

        if(State == DriveState.Stopped) // 정지 위험이 해소된 상태가 일정 시간 유지되어야 출발할 수 있음.
        {
            if(clearSince < 0.0f)
            {
                clearSince = Time.time;
            }
            if(Time.time - clearSince < clearStabilityTime)
            {
                motion.Stop();
                return;
            }
            clearSince = -1.0f;
        }

        float remaining = agent.remainingDistance;
        bool finiteDistance = !float.IsInfinity(remaining) && !float.IsNaN(remaining);

        bool nearGoal = Vector3.Distance(transform.position, goal) <= arrivalTolerance;

        if(finiteDistance && remaining <= arrivalTolerance && nearGoal)
        {
            CompleteMission();
            return;
        }

        if(CurrentRisk == RiskLevel.Caution)
        {
            clearSince = -1.0f;
            motion.ResumeSlow();
            SetState(DriveState.Slowing);

            return;
        }

        if(State == DriveState.Slowing)
        {
            if(clearSince < 0.0f)
            {
                clearSince = Time.time;
            }
            if(Time.time - clearSince < clearStabilityTime)
            {
                motion.ResumeSlow();
                return;
            }
        }

        clearSince = -1.0f;
        motion.ResumeNormal();
        SetState(DriveState.Moving);

    }

    public bool AssignDestination(Transform target)
    {
        if(target == null) // 목적지가 없다면 false 리턴
        {
            CancelMission();
            Block("Destination Transform is missing.");
            return false;
        }
        return AssignDestination(target.position); //목적지가 null이 아니라면 해당 목적지의 포지션을 목적지로 할당 후 리턴
    }

    public bool AssignDestination(Vector3 requestedPosition)//목적지의 3차원 좌표값을 AMR의 타겟으로 지정하는 메서드
    {
        CancelMission();//새 임무 시작 전에 이전 경로와 상태를 정리한다,

        ReplanCount = 0;

        pathFailureLogged = false;

        lastPathRequestTime = float.NegativeInfinity;
        

        if(!agent.enabled || !agent.isOnNavMesh) // AMR 오브젝트 비활성화 또는 네비메시 위에 없으면
        {
            StopWithError("AMR is not on an active NavMesh");
            return false;
        }

        if(!NavMesh.SamplePosition(requestedPosition, out NavMeshHit hit, targetSampleRadius, agent.areaMask)) // 목적지가 NavMesh 바로 위에 있지 않아도 작은 범위 안에서 유효 위치를 찾는다.
        {
            StopWithError("Destination is outside the allowed NavMesh sample range.");//만약 유효 위치가 아닌 경우, false 반환.
            return false;
        }

        goal = hit.position;
        missionActive = true;

        if(Vector3.Distance(transform.position, goal) <= arrivalTolerance) // 시작점이 이미 목적지와 가깝다면(0.2이하 거리)불필요한 경로 요청 없이 완료 처리
        {
            CompleteMission();
            return true;
        }

        return RequestPath(false);


    }

    public void CancelMission() // 임무 취소 또는 교체 시 호출하는 메서드.
    {
        missionActive = false;

        CurrentRisk = RiskLevel.Clear;

        SensorDataStale = false;
        
        persistentBlockageTime = -1.0f;

        clearSince = -1.0f;

        motion.Stop();

        if(agent != null && agent.enabled && agent.isOnNavMesh)
        {
            agent.ResetPath(); // 임무 취소 또는 교체 때에만 기존 경로를 리셋한다.
        }

        SetState(DriveState.Idle);
    }

    private void CompleteMission()
    {
        missionActive = false; // 먼저 임무를 비활성화 하여 도착 이벤트가 다음 프레임에 반복되지 않게 한다.

        motion.Stop();
        SetState(DriveState.Arrived);

        Debug.LogWarning("AMR arrived.", this);
        DestinationReached?.Invoke(); // 도착 이벤트 호출(이벤트 구독자가 있을 때에만 호출)
    }

    private void Block(string reason) // AMR 이동이 막혔을 때
    {
        missionActive = false;// 플래그 FALSE 표시로 변경
        motion.Stop();
        SetState(DriveState.Blocked);

        Debug.LogWarning($"AMR Blocked : {reason}", this);
    }


    private void SetState(DriveState nextState)
    {
        if(State == nextState)
        {
            return; // 같은 상태를 매 프레임 재기록하거나 이벤트로 보내지 않는다.
        }

        State = nextState;
        Debug.Log($"AMR state : {State}", this);
        StateChanged?.Invoke(State);
    }

    private bool RequestPath(bool isReplan) //AMR의 현재 목적지 경로 재탐색을 요청하고, 해당 요청이 접수되었는지 확인하는 메서드
    {
        motion.Stop();
        lastPathRequestTime = Time.time; // 요청 시각기록 

        if(isReplan) // 해당 요청이 재탐색 요청일 경우  (첫 경로 요청은 재탐색 횟수에 포함하지 않는다)
        {
            ReplanCount++;
        }

        if(!agent.SetDestination(goal)) // 경로 재탐색 요청이 FALSE일 경우
        {
            EnterBlocked("NavMeshAgent rejected the path request.");
            return false;
        }

        clearSince = -1.0f;
        SetState(isReplan ? DriveState.Replanning : DriveState.Planning); // 경로 재탐색 요청이 TRUE인 경우 해당 상태로 전환

        Debug.Log(isReplan ? $"AMR Replan requrested ({ReplanCount}) : {goal}" : $"AMR path requrested : {goal}", this);

        return true;
    }

    private void TryReplan() // 경로 재탐색 요청을 전달하는 메서드
    {
        if(Time.time - lastPathRequestTime < replanInterval)//간격 안지나서 계속 호출할 경우 리턴
        {
            return;
        }

        RequestPath(true);
    }

    private void EnterBlocked(string reason)
    {
        motion.Stop();
        SetState(DriveState.Blocked);
        clearSince = -1.0f;

        if(!pathFailureLogged)
        {
            Debug.LogWarning($"AMR blocked : {reason}, this");
            pathFailureLogged = true;
        }
    }

    private void StopWithError(string reason) // NavMesh 이탈 또는 잘못된 목적지 등 재시도 불가한 요청일 경우 이유와 함께 종료를 반환
    {
        missionActive = false;
        motion.Stop();
        SetState(DriveState.Blocked);
        Debug.LogWarning($"AMR error {reason}", this);

    }

    private void OnValidate() {
        //감속 거리와 정지 거리의 순서를 인스펙터에서도 보장.
        if(cautionDistance  <= stopDistance)
        {
            cautionDistance = stopDistance + 0.1f;
        }
    }
}
