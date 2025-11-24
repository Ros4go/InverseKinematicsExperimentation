using UnityEngine;

public class DragAndDrop : MonoBehaviour
{
    [Header("Orbit")]
    public Transform orbitCenter;

    public Vector3 centerOffset = Vector3.zero;

    public float radius = 0f;

    public Vector3 orbitAxis = Vector3.up;

    public float angularSpeed = 90f;

    [Header("Drag & Drop")]
    public Camera dragCamera;

    private bool _isDragging;
    private float _screenDepth;
    private Vector3 _grabOffset;

    void Awake()
    {
        if (dragCamera == null)
            dragCamera = Camera.main;

        if (orbitAxis.sqrMagnitude < 1e-8f)
            orbitAxis = Vector3.up;
        else
            orbitAxis = orbitAxis.normalized;

        float r = GetCurrentRadius();
        if (radius <= 0f && r > 1e-6f)
            radius = r;
        else if (radius <= 0f)
            radius = 1f;
    }

    void Update()
    {
        if (!_isDragging)
            OrbitStep(Time.deltaTime);
    }

    void OnMouseDown()
    {
        if (dragCamera == null) dragCamera = Camera.main;

        _isDragging = true;
        _screenDepth = dragCamera.WorldToScreenPoint(transform.position).z;

        Vector3 mouseWorld = dragCamera.ScreenToWorldPoint(
            new Vector3(Input.mousePosition.x, Input.mousePosition.y, _screenDepth)
        );
        _grabOffset = transform.position - mouseWorld;
    }

    void OnMouseDrag()
    {
        if (dragCamera == null) return;

        Vector3 mouseWorld = dragCamera.ScreenToWorldPoint(
            new Vector3(Input.mousePosition.x, Input.mousePosition.y, _screenDepth)
        );
        transform.position = mouseWorld + _grabOffset;
    }

    void OnMouseUp()
    {
        _isDragging = false;

        float r = GetCurrentRadius();
        if (r > 1e-6f) radius = r;
    }

    private void OrbitStep(float dt)
    {
        Vector3 c = GetCenter();
        Vector3 fromCenter = transform.position - c;

        if (fromCenter.sqrMagnitude < 1e-10f)
        {
            fromCenter = Vector3.Cross(orbitAxis, Vector3.forward);
            if (fromCenter.sqrMagnitude < 1e-10f)
                fromCenter = Vector3.right;

            fromCenter = fromCenter.normalized * Mathf.Max(1e-3f, radius);
        }
        else
        {
            fromCenter = fromCenter.normalized * Mathf.Max(1e-3f, radius);
        }

        Quaternion q = Quaternion.AngleAxis(angularSpeed * dt, orbitAxis);
        Vector3 nextFromCenter = q * fromCenter;

        transform.position = c + nextFromCenter;
    }

    private Vector3 GetCenter()
    {
        return (orbitCenter != null ? orbitCenter.position : Vector3.zero) + centerOffset;
    }

    private float GetCurrentRadius()
    {
        return (transform.position - GetCenter()).magnitude;
    }
}