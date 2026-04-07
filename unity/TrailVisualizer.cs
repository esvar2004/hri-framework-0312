using UnityEngine;

/// <summary>
/// Draws the camera trajectory as a persistent line using LineRenderer.
/// Attach to the same GameObject as PoseReceiver (the object that moves with SLAM poses).
/// Disabled by default — set enabled = true in inspector or code to activate.
/// </summary>
[RequireComponent(typeof(LineRenderer))]
public class TrailVisualizer : MonoBehaviour
{
    [Tooltip("Enable/disable trail drawing")]
    public bool drawTrail = false;

    [Tooltip("Minimum distance (m) between recorded positions to avoid clutter")]
    public float minSegmentLength = 0.005f;

    [Tooltip("Line width")]
    public float lineWidth = 0.02f;

    [Tooltip("Color at the start of the trajectory")]
    public Color startColor = new Color(0.2f, 0.9f, 0.3f); // green

    [Tooltip("Color at the end of the trajectory")]
    public Color endColor = new Color(0.2f, 0.4f, 1.0f); // blue

    private LineRenderer _line;
    private Vector3 _lastRecorded;
    private bool _hasFirst = false;

    void Start()
    {
        _line = GetComponent<LineRenderer>();
        _line.positionCount = 0;
        _line.startWidth = lineWidth;
        _line.endWidth = lineWidth;
        _line.useWorldSpace = true;

        // Gradient from start to end color
        Gradient grad = new Gradient();
        grad.SetKeys(
            new GradientColorKey[] {
                new GradientColorKey(startColor, 0f),
                new GradientColorKey(endColor, 1f)
            },
            new GradientAlphaKey[] {
                new GradientAlphaKey(1f, 0f),
                new GradientAlphaKey(1f, 1f)
            }
        );
        _line.colorGradient = grad;

        // Use a simple unlit material if none assigned
        if (_line.sharedMaterial == null)
        {
            _line.material = new Material(Shader.Find("Unlit/Color"));
            _line.material.color = startColor;
        }
    }

    void LateUpdate()
    {
        if (!drawTrail) return;

        Vector3 pos = transform.position;

        if (!_hasFirst)
        {
            _line.positionCount = 1;
            _line.SetPosition(0, pos);
            _lastRecorded = pos;
            _hasFirst = true;
            return;
        }

        if (Vector3.Distance(pos, _lastRecorded) >= minSegmentLength)
        {
            _line.positionCount++;
            _line.SetPosition(_line.positionCount - 1, pos);
            _lastRecorded = pos;
        }
    }
}
