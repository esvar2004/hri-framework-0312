using UnityEngine;
using UnityEngine.AI;

[RequireComponent(typeof(NavMeshAgent))]
public class RobotNavigator : MonoBehaviour
{
    private NavMeshAgent agent;

    void Start()
    {
        agent = GetComponent<NavMeshAgent>();
        agent.speed = 1.5f;
        agent.angularSpeed = 120f;
    }

    public void WalkToSemanticTarget(float x, float y, float z)
    {
        agent.updateRotation = true;
        _lookTarget = null;
        Vector3 targetCoordinate = new Vector3(x, y, z);
        Debug.Log($"Command Received: Routing robot to {targetCoordinate}");
        agent.SetDestination(targetCoordinate);
    }

    // Smooth look-at rotation
    private Vector3? _lookTarget = null;

    public void LookAtTarget(float x, float y, float z)
    {
        agent.ResetPath();
        agent.updateRotation = false;
        _lookTarget = new Vector3(x, y, z);
    }

    void Update()
    {
        if (_lookTarget.HasValue)
        {
            Vector3 dir = _lookTarget.Value - transform.position;
            dir.y = 0; // keep upright
            if (dir.sqrMagnitude > 0.001f)
            {
                Quaternion target = Quaternion.LookRotation(dir);
                transform.rotation = Quaternion.Slerp(transform.rotation, target, Time.deltaTime * 5f);
                if (Quaternion.Angle(transform.rotation, target) < 1f)
                    _lookTarget = null;
            }
            else
            {
                _lookTarget = null;
            }
        }
    }

    public bool HasArrived()
    {
        if (!agent.hasPath) return false;
        if (agent.pathPending) return false;
        return agent.remainingDistance <= agent.stoppingDistance + 0.1f;
    }
}
