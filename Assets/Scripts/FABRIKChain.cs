using UnityEngine;

public class FABRIKChain : MonoBehaviour
{
    [System.Serializable]
    public struct JointLimits
    {
        public bool useLimits;
        public bool limitX; public float minX, maxX;
        public bool limitY; public float minY, maxY;
        public bool limitZ; public float minZ, maxZ;
    }

    public Transform[] joints;
    public Transform target;
    public Transform pole;

    public JointLimits[] limits;

    public int maxIterations = 20;
    public float tolerance = 0.001f;
    public float minImprovement = 1e-5f;
    public float relaxation = 0.7f;

    float[] lengths;
    float totalLength;
    Vector3[] positions;
    Quaternion[] bindLocalRot;
    Vector3[] bindLocalChildDir;
    bool initialized;

    void Awake() => Init();
    void OnValidate() { if (joints != null && joints.Length >= 2) Init(); }

    void Init()
    {
        initialized = false;
        if (joints == null || joints.Length < 2) return;

        int n = joints.Length;
        lengths = new float[n - 1];
        totalLength = 0f;

        for (int i = 0; i < n - 1; i++)
        {
            float len = Vector3.Distance(joints[i].position, joints[i + 1].position);
            len = Mathf.Max(1e-6f, len);
            lengths[i] = len;
            totalLength += len;
        }

        positions = new Vector3[n];
        bindLocalRot = new Quaternion[n];
        bindLocalChildDir = new Vector3[n - 1];

        for (int i = 0; i < n; i++)
            bindLocalRot[i] = joints[i].localRotation;

        for (int i = 0; i < n - 1; i++)
            bindLocalChildDir[i] = joints[i].InverseTransformPoint(joints[i + 1].position).normalized;

        initialized = true;
    }

    void LateUpdate()
    {
        if (!initialized || target == null) return;

        int n = joints.Length;
        for (int i = 0; i < n; i++) positions[i] = joints[i].position;

        Vector3 rootPos = positions[0];
        Vector3 targetPos = target.position;

        if ((targetPos - rootPos).sqrMagnitude >= totalLength * totalLength)
        {
            Vector3 dir = (targetPos - rootPos).normalized;
            for (int i = 0; i < n - 1; i++)
                positions[i + 1] = positions[i] + dir * lengths[i];
        }
        else
        {
            float prevError = float.MaxValue;

            for (int iter = 0; iter < maxIterations; iter++)
            {
                positions[n - 1] = Vector3.Lerp(positions[n - 1], targetPos, relaxation);

                for (int i = n - 2; i >= 0; i--)
                {
                    Vector3 dir = (positions[i] - positions[i + 1]);
                    float d = dir.magnitude;
                    if (d < 1e-9f) continue;
                    Vector3 p = positions[i + 1] + dir / d * lengths[i];
                    positions[i] = Vector3.Lerp(positions[i], p, relaxation);
                }

                positions[0] = rootPos;

                for (int i = 0; i < n - 1; i++)
                {
                    Vector3 dir = (positions[i + 1] - positions[i]);
                    float d = dir.magnitude;
                    if (d < 1e-9f) continue;
                    Vector3 p = positions[i] + dir / d * lengths[i];
                    positions[i + 1] = Vector3.Lerp(positions[i + 1], p, relaxation);

                    if (pole != null && i < n - 1 && i > 0)
                    {
                        Vector3 a = positions[i];
                        Vector3 fwd = (positions[i + 1] - a);
                        float fd = fwd.magnitude;
                        if (fd > 1e-9f)
                        {
                            fwd /= fd;
                            Vector3 poleUp = Vector3.ProjectOnPlane(pole.position - a, fwd);
                            Vector3 curUp = Vector3.ProjectOnPlane(positions[i] - positions[i - 1], fwd);
                            if (poleUp.sqrMagnitude > 1e-12f && curUp.sqrMagnitude > 1e-12f)
                            {
                                poleUp.Normalize();
                                curUp.Normalize();
                                float ang = Vector3.SignedAngle(curUp, poleUp, fwd);
                                Quaternion q = Quaternion.AngleAxis(ang * relaxation, fwd);
                                Vector3 rel = positions[i] - a;
                                positions[i] = a + q * rel;
                            }
                        }
                    }
                }

                float error = (positions[n - 1] - targetPos).magnitude;
                if (error <= tolerance) break;
                if (Mathf.Abs(prevError - error) < minImprovement) break;
                prevError = error;
            }
        }

        for (int i = 0; i < n; i++) joints[i].position = positions[i];

        for (int i = 0; i < n - 1; i++)
        {
            Transform t = joints[i];
            Transform parent = t.parent;
            Quaternion parentWorld = parent ? parent.rotation : Quaternion.identity;

            Vector3 desiredDirW = (positions[i + 1] - positions[i]);
            if (desiredDirW.sqrMagnitude < 1e-12f) continue;
            desiredDirW.Normalize();

            Vector3 bindDirW = parentWorld * (bindLocalRot[i] * bindLocalChildDir[i]);
            Quaternion aimDelta = Quaternion.FromToRotation(bindDirW, desiredDirW);
            t.rotation = aimDelta * (parentWorld * bindLocalRot[i]);

            if (limits != null && i < limits.Length && limits[i].useLimits)
                t.localRotation = ConstrainLocalEuler(t.localRotation, limits[i]);

            Vector3 childLocal = bindLocalChildDir[i] * lengths[i];
            Vector3 childWorld = t.TransformPoint(childLocal);
            joints[i + 1].position = childWorld;
            positions[i + 1] = childWorld;
        }

        int last = n - 1;
        if (limits != null && last < limits.Length && limits[last].useLimits)
            joints[last].localRotation = ConstrainLocalEuler(joints[last].localRotation, limits[last]);
    }

    static Quaternion ConstrainLocalEuler(Quaternion localRot, JointLimits l)
    {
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
