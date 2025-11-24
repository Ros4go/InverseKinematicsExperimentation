using UnityEngine;

public class IKChain : MonoBehaviour
{
    [System.Serializable]
    public struct JointLimits
    {
        public bool useLimits;
        public bool limitX;
        public float minX, maxX;
        public bool limitY;
        public float minY, maxY;
        public bool limitZ;
        public float minZ, maxZ;
    }

    public Transform[] joints;
    public JointLimits[] limits; // Doit avoir la même longueur que joints
    public Transform target;
    public Transform effector;
    public int maxIterations = 10;
    public float tolerance = 0.01f;

    void LateUpdate()
    {
        if (joints == null || joints.Length == 0 || target == null || effector == null) return;

        for (int iteration = 0; iteration < maxIterations; iteration++)
        {
            if ((effector.position - target.position).sqrMagnitude < tolerance * tolerance) break;

            for (int i = joints.Length - 1; i >= 0; i--)
            {
                Vector3 toEffector = effector.position - joints[i].position;
                Vector3 toTarget = target.position - joints[i].position;
                if (toEffector.sqrMagnitude < 1e-6f || toTarget.sqrMagnitude < 1e-6f) continue;

                // Étape CCD classique : oriente le joint vers la cible
                Quaternion rotWorld = Quaternion.FromToRotation(toEffector, toTarget);
                joints[i].rotation = rotWorld * joints[i].rotation;

                // Étape supplémentaire minimale : applique les contraintes locales
                if (limits != null && i < limits.Length && limits[i].useLimits)
                {
                    joints[i].localRotation = ConstrainLocalEuler(joints[i].localRotation, limits[i]);
                }
            }
        }
    }

    static Quaternion ConstrainLocalEuler(Quaternion localRot, JointLimits l)
    {
        // On passe par les eulers locaux puis on pince par axe avec DeltaAngle pour éviter les surprises 0..360
        Vector3 e = localRot.eulerAngles;

        if (l.limitX)
        {
            float ax = Mathf.DeltaAngle(0f, e.x);
            ax = Mathf.Clamp(ax, l.minX, l.maxX);
            e.x = ax;
        }
        if (l.limitY)
        {
            float ay = Mathf.DeltaAngle(0f, e.y);
            ay = Mathf.Clamp(ay, l.minY, l.maxY);
            e.y = ay;
        }
        if (l.limitZ)
        {
            float az = Mathf.DeltaAngle(0f, e.z);
            az = Mathf.Clamp(az, l.minZ, l.maxZ);
            e.z = az;
        }

        return Quaternion.Euler(e);
    }
}
