using System.Collections.Generic;
using UnityEngine;

public enum RiskLevel
{
    // 위험 수준 열거
    Clear,
    Caution,
    Stop
}

public static class LocalPlanner 
{
    // AMR 경로 상 위험 수준을 결정하는 스크립트. 실제 속도 변경은 MotionController에서 수행
    public static RiskLevel EvaluateRisk(IReadOnlyList<ObstacleInfo> detections, float cautionDistance, float stopDistance)
    {
        RiskLevel result = RiskLevel.Clear;

        foreach(ObstacleInfo obstacle in detections)
        {
            
            if(!obstacle.IsInTravelCorridor)// 장애물이 센싱 범위 내에 있어도 현재 TravelCorridor 바깥에 위치한다면 AMR의 감속/정지 대상으로 삼지 않는다.
            {
                continue;
            } 

            if(obstacle.Distance <= stopDistance)
            {
                // 객체가 하나라도 정지 거리 내에 있으면 즉시 정지
                return RiskLevel.Stop;
            }

            if(obstacle.Distance <= cautionDistance)
            {
                // 감속 거리 내에 객체가 있다면 감속
                result = RiskLevel.Caution;
            }
        }

        return result;
    }

    public static bool HasCarvingBlocker(IReadOnlyList<ObstacleInfo> detections, float stopDistance) // 현재 진행 경로 상 carving 가능한 장애물 객체가 있는지 여부를 반환하는 메서드
    {
        foreach(ObstacleInfo obstacle in detections)
        {
            if(obstacle.IsInTravelCorridor && obstacle.Distance <= stopDistance && obstacle.CanReplanAround)
            {
                return true;
            }
        }
        return false;
    }
        
}
