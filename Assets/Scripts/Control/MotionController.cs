using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.AI;

[RequireComponent(typeof(NavMeshAgent))]
public class MotionController : MonoBehaviour 
{
    // NavMeshAgent의 위치, 회전을 제어하는 스크립트.

    [SerializeField, Min(0.01f)] private float normalSpeed = 1.2f; // 기본 속도
    [SerializeField, Min(0.01f)] private float slowSpeed = 0.4f; // 감속 속도
    [SerializeField, Min(0.01f)] private float acceleration = 0.8f; // 가속 시 속도

    private NavMeshAgent agent;

    private void Awake() 
    {
        agent = GetComponent<NavMeshAgent>();
    }

    public void Stop() // 에이전트가 네비메시 위에 있을 때에만 정지 명령을 적용하는 메서드.
    {
        if(agent.enabled && agent.isOnNavMesh)
        {
            agent.isStopped = true;
        }
    }

    public void ResumeNormal()// 이동 명령의 외부로출점
    {
        ResumeAtSpeed(normalSpeed);
    }

    public void ResumeSlow() //  감속 명령의 외부호출점
    {
        ResumeAtSpeed(slowSpeed);
    }

    private void ResumeAtSpeed(float targetSpeed)
    {
        if(!agent.enabled || !agent.isOnNavMesh)
        {
            return;
        }

        // 속도 변경과 이동 재개를 한 곳에서 처리하여 서로 다른 스크립트가 에이전트를 중복 제어하지 않도록 한다,.
        agent.acceleration = acceleration; // 에이전트의 가속 변수에 값 할당
        agent.speed = targetSpeed;
        agent.isStopped = false;
    }

    private void OnValidate()  // 인스펙터에서 감속 속도를 정상 속도보다 크게 넣지 않도록 제한하는 유니티 내장 메서드
    {
        if(slowSpeed > normalSpeed)
        {
            slowSpeed = normalSpeed;
        }
    }


}