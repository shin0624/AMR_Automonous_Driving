using System;

using UnityEngine;
using UnityEngine.AI;

[RequireComponent(typeof(NavMeshAgent))]
public class AMRController : MonoBehaviour
{
    // AMR 현재 주행 단계 관리 스크립트
    // 경로 탐색, 이동, 실패를 우선 다룬다.

    public enum DriveState
    {
        Idle,
        Planning,
        Moving, 
        Arrived,
        Blocked
    }

    [SerializeField] private Transform destination; // 목적지 트랜스폼
    [SerializeField] private bool autoStart = true;
    [SerializeField, Min(0.01f)] private float targetSampleRadius = 0.25f; // 목표를 Navmesh 위로 투영할 때 허용하는 최대 거리. 값이 크면 벽 너머나 다른 위치로 잘못 투영될 수 있음
    [SerializeField, Min(0.01f)] private float arrivalTolerance = 0.2f; // 남은 경로 거리와 실제 목표 거리가 모두 이 값 이하여야 도착으로 간주

    public DriveState State {get; private set;} =DriveState.Idle;
    public event Action DestinationReached; // 도착 시 외부 시스템이 구독할 수 있는 이벤트

    private NavMeshAgent agent; // AMR
    private Vector3 goal; //목적지 좌표
    private bool missionActive; /// 임무 달성 여부

    private void Awake()
    {
        agent = GetComponent<NavMeshAgent>();    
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

        if(agent.pathPending) // 경로 계산이 진행 중일 때에는 결과를 판정하지 않고 그냥 리턴하여 업데이트문이 재귀할 수 있도록 한다.
        {
            return;
        }

        if(agent.pathStatus != NavMeshPathStatus.PathComplete) // Agents에 설정된 경로가 목적지까지 완전히 이어지지 않은 경우에는 주행에 사용하지 않음.
        {
            Block($"Path is not complete : {agent.pathStatus}");
            return;
        }

        if(State == DriveState.Planning) // 경로 계산 진행 중이고ㅓ
        {
            if(!agent.hasPath) // 아직 계산완료된 경로가 없다면
            {
                Block("Path calculation finished without a path");
                return; //리턴한번 하고 hasPath == true일 때 아래 진행
            }

            agent.isStopped = false;
            State = DriveState.Moving;
            Debug.Log("AMR Moving.", this);
        }

        float remaining = agent.remainingDistance; //Agent의 현재 경로에서 현위치와 목적지 간 거리를 저장
        bool finiteDistance = !float.IsInfinity(remaining) && !float.IsNaN(remaining); //거리는 유한하고 NaN이 아니어야 함

        bool nearGoal = Vector3.Distance(transform.position, goal) <= arrivalTolerance; // 경로 상 남은 거리와 실제 목표까지의 거리를 함께 확인.
        // 하나만 확인하면 미완성 경로나 목표 근처의 다른 위치를 도착으로 오인할 수 있음

        if(finiteDistance && remaining <= arrivalTolerance && nearGoal)
        {
            CompleteMission(); //SetDestination()의 반환값만으로 경로 성공을 판단하지 않고, 계산 대기가 끝난 후 PathComplete를 확인
            //도착도 남은 경로 거리와 실제 목표 근접 조건을 모두 확인
        }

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

        agent.isStopped = true; // 경로 계산 중에는 AMR을 멈춘 상태로 둔다.

        if(!agent.SetDestination(goal)) // 설정한 목적지 좌표를 Destination으로 설정할 수 없다면 false (agnet.SetDestination(goal)이 true이면 요청 접수를 의미하며, 이 요청이 완전한 경로인지는 업데이트문에서 확인할 것.)
        {
            Block("NavMeshAgent rejected the path requrest.");
            return false;
        }

        missionActive = true;
        State = DriveState.Planning;
        Debug.Log($"AMR Path requested : {goal}", this);
        return true;


    }

    public void CancelMission() // 임무 취소 또는 교체 시 호출하는 메서드.
    {
        missionActive = false;

        if(agent != null && agent.enabled && agent.isOnNavMesh)
        {
            agent.isStopped = true;
            agent.ResetPath(); // 임무 취소 또는 교체 때에만 기존 경로를 리셋한다.
        }

        State = DriveState.Idle;
    }

    private void CompleteMission()
    {
        missionActive = false; // 먼저 임무를 비활성화 하여 도착 이벤트가 다음 프레임에 반복되지 않게 한다.

        agent.isStopped = true;

        State = DriveState.Arrived;

        Debug.LogWarning("AMR arrived.", this);
        DestinationReached?.Invoke(); // 도착 이벤트 호출(이벤트 구독자가 있을 때에만 호출)
    }

    private void Block(string reason) // AMR 이동이 막혔을 때
    {
        missionActive = false;// 플래그 FALSE 표시로 변경

        if(agent != null && agent.enabled && agent.isOnNavMesh)
        {
            agent.isStopped = true; // 스톱 플래그 TRUE로 변경
        }

        State = DriveState.Blocked;
        Debug.LogWarning($"AMR Blocked : {reason}", this);
    }
}
