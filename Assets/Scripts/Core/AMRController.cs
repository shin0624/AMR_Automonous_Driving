using System;
using Unity.Collections;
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

    public DriveState State {get; private set;} =DriveState.Idle;
    public RiskLevel CurrentRisk {get;private set;} = RiskLevel.Clear;

    public event Action DestinationReached; // 도착 시 외부 시스템이 구독할 수 있는 이벤트
    public event Action<DriveState> StateChanged; // AMR 상태 변경 시 외부 시스템이 구독할 수 있는 이벤트

    private NavMeshAgent agent; // AMR
    private VirtualSensor sensor; // 가상센서
    private MotionController motion; // 모션 컨트롤러

    private Vector3 goal; //목적지 좌표
    private bool missionActive; /// 임무 달성 여부
    private float clearSince = -1.0f;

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

        if(!agent.enabled || !agent.isOnNavMesh) // Agent가 NavMesh를 벗어난다면 이동 명령을 더이상 보내지 않는다.
        {
            Block("AMR left the active NavMesh");
            return;
        }

        if(!sensor.isActiveAndEnabled) // 센서 비활성화 상태일 때
        {
            motion.Stop();
            SetState(DriveState.Stopped);
            return;
        }

        if(agent.pathPending) // 경로 계산이 진행 중일 때에는 결과를 판정하지 않고 그냥 리턴하여 업데이트문이 재귀할 수 있도록 한다.
        {
            motion.Stop();
            return;
        }

        if(agent.pathStatus != NavMeshPathStatus.PathComplete) // Agents에 설정된 경로가 목적지까지 완전히 이어지지 않은 경우에는 주행에 사용하지 않음.
        {
            Block($"Path is not complete : {agent.pathStatus}");
            return;
        }

        if(State == DriveState.Planning) // 경로 계산 진행 중이고
        {
            if(!agent.hasPath) // 아직 계산완료된 경로가 없다면
            {
                Block("Path calculation finished without a path");
                return; //리턴한번 하고 hasPath == true일 때 아래 진행
            }

            // agent.isStopped = false;
            // State = DriveState.Moving;
            // Debug.Log("AMR Moving.", this);

            // 경로 계산 결과 새 경로가 나왔다면, 그 직후 해당 진행방향으로 센서 재감지 시작
            // 이전 프레임의 forward 기준 결과로 바로 출발하지 않도록 한다.
            sensor.Scan(); 
        }

        if(Time.time - sensor.LastScanTime > maxSensorAge)// 가상 센서의 인터벌은 0.05초이며, 직전 스캔 이후 0.2초 이상이 경과했다면 AMR 앞에 다른 장애물이 있는지 알 수 없으므로, 이전의 Clear 판정으로 계속 주행하지 않도록 한다.
        {
            CurrentRisk = RiskLevel.Stop; // Stop은 센서 데이터 갱신이 오래되었을 때, 또는 장애물이 있을 때를 같이 취급
            clearSince = -1.0f;
            motion.Stop();
            SetState(DriveState.Stopped);
            return;
        }

        CurrentRisk = LocalPlanner.EvaluateRisk(sensor.Detections, cautionDistance, stopDistance); 

        if(CurrentRisk == RiskLevel.Stop)
        {
            clearSince = -1.0f;
            motion.Stop();
            SetState(DriveState.Stopped);
            return;
        }

        if(State == DriveState.Stopped) // 정지상태에서 위험이 사라진 뒤 일정 시간 안전해야 다시 활동을 재개
        {
            if(clearSince < 0.0f)
            {
                clearSince =Time.time;

            }

            if(Time.time - clearSince < clearStabilityTime)
            {
                motion.Stop();
                return;
            }
            clearSince = -1.0f;
        }


        float remaining = agent.remainingDistance; //Agent의 현재 경로에서 현위치와 목적지 간 거리를 저장
        bool finiteDistance = !float.IsInfinity(remaining) && !float.IsNaN(remaining); //거리는 유한하고 NaN이 아니어야 함

        bool nearGoal = Vector3.Distance(transform.position, goal) <= arrivalTolerance; // 경로 상 남은 거리와 실제 목표까지의 거리를 함께 확인.
        // 하나만 확인하면 미완성 경로나 목표 근처의 다른 위치를 도착으로 오인할 수 있음

        if(finiteDistance && remaining <= arrivalTolerance && nearGoal)
        {
            CompleteMission(); //SetDestination()의 반환값만으로 경로 성공을 판단하지 않고, 계산 대기가 끝난 후 PathComplete를 확인
            //도착도 남은 경로 거리와 실제 목표 근접 조건을 모두 확인
            return;
        }

        if(CurrentRisk == RiskLevel.Caution)
        {
            clearSince = -1f;
            motion.ResumeSlow();
            SetState(DriveState.Slowing);
            return;
        }
        
        // 감속 상태에서 정상 속도로 돌아갈 때도 경계값 진동을 줄인다.
        if (State == DriveState.Slowing)
        {
            if (clearSince < 0f)
            {
                clearSince = Time.time;
            }

            if (Time.time - clearSince < clearStabilityTime)
            {
                motion.ResumeSlow();
                return;
            }
        }

        clearSince = -1f;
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

        if(!agent.enabled || !agent.isOnNavMesh) // AMR 오브젝트 비활성화 또는 네비메시 위에 없으면
        {
            Block("AMR is not on an active NavMesh");
            return false;
        }

        if(!NavMesh.SamplePosition(requestedPosition, out NavMeshHit hit, targetSampleRadius, agent.areaMask)) // 목적지가 NavMesh 바로 위에 있지 않아도 작은 범위 안에서 유효 위치를 찾는다.
        {
            Block("Destination is outside the allowed NavMesh sample range.");//만약 유효 위치가 아닌 경우, false 반환.
            return false;
        }

        goal = hit.position;

        if(Vector3.Distance(transform.position, goal) <= arrivalTolerance) // 시작점이 이미 목적지와 가깝다면(0.2이하 거리)불필요한 경로 요청 없이 완료 처리
        {
            missionActive = true;
            CompleteMission();
            return true;
        }

        //agent.isStopped = true; // 경로 계산 중에는 AMR을 멈춘 상태로 둔다.

        motion.Stop();

        if(!agent.SetDestination(goal)) // 설정한 목적지 좌표를 Destination으로 설정할 수 없다면 false (agnet.SetDestination(goal)이 true이면 요청 접수를 의미하며, 이 요청이 완전한 경로인지는 업데이트문에서 확인할 것.)
        {
            Block("NavMeshAgent rejected the path requrest.");
            return false;
        }

        missionActive = true;
        SetState(DriveState.Planning);
        Debug.Log($"AMR Path requested : {goal}", this);
        return true;


    }

    public void CancelMission() // 임무 취소 또는 교체 시 호출하는 메서드.
    {
        missionActive = false;

        CurrentRisk = RiskLevel.Clear;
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

    private void OnValidate() {
        //감속 거리와 정지 거리의 순서를 인스펙터에서도 보장.
        if(cautionDistance  <= stopDistance)
        {
            cautionDistance = stopDistance + 0.1f;
        }
    }
}
