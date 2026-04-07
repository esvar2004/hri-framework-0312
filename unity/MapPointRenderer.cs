using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

/// <summary>
/// Receives 3D map points via TCP and renders them as merged meshes.
/// Protocol: [4-byte big-endian length][JSON payload] (same as WebcamOverlay).
/// Each JSON message is a batch: {type, batch_idx, total_batches, is_last, points: [[x,y,z], ...]}.
/// Python side runs a TCP server; this script connects as a client.
/// </summary>
public class MapPointRenderer : MonoBehaviour
{
    [Header("Network")]
    public string serverIP = "127.0.0.1";
    public int tcpPort = 9998;
    public float reconnectInterval = 2f;

    [Header("Rendering")]
    public float pointSize = 0.05f;

    public Color colorLow = new Color(0.3f, 0.4f, 1.0f);
    public Color colorMid = new Color(0.3f, 0.9f, 0.3f);
    public Color colorHigh = new Color(1.0f, 0.3f, 0.2f);
    public Vector2 heightRange = new Vector2(-1.0f, 2.5f);

    [Header("Performance")]
    public int maxPoints = 50000;

    // TCP
    private TcpClient _tcpClient;
    private Thread _receiveThread;
    private readonly Queue<string> _messageQueue = new Queue<string>();
    private readonly object _queueLock = new object();
    private bool _isRunning = false;

    // Point data
    private List<Vector3> _allPoints = new List<Vector3>();
    private int _lastBuiltCount = 0;
    private float _lastBuildTime = 0f;
    private bool _dirty = false;
    private readonly object _pointsLock = new object();

    // Rendered mesh chunks
    private List<GameObject> _chunkObjects = new List<GameObject>();
    private Material _material;

    // Cube template (8 verts, 12 tris)
    private static readonly Vector3[] _cubeVerts = {
        new Vector3(-0.5f, -0.5f, -0.5f), new Vector3( 0.5f, -0.5f, -0.5f),
        new Vector3( 0.5f,  0.5f, -0.5f), new Vector3(-0.5f,  0.5f, -0.5f),
        new Vector3(-0.5f, -0.5f,  0.5f), new Vector3( 0.5f, -0.5f,  0.5f),
        new Vector3( 0.5f,  0.5f,  0.5f), new Vector3(-0.5f,  0.5f,  0.5f)
    };
    private static readonly int[] _cubeTris = {
        0,2,1, 0,3,2,  // front
        5,6,4, 4,6,7,  // back
        4,3,0, 4,7,3,  // left
        1,2,5, 5,2,6,  // right
        3,7,6, 3,6,2,  // top
        4,0,1, 4,1,5   // bottom
    };

    void Start()
    {
        _material = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
        if (_material.shader == null || _material.shader.name == "Hidden/InternalErrorShader")
        {
            _material = new Material(Shader.Find("Unlit/Color"));
            Debug.LogWarning("[MapPointRenderer] URP not found, using Unlit/Color fallback");
        }

        _isRunning = true;
        _receiveThread = new Thread(ReceiveLoop) { IsBackground = true };
        _receiveThread.Start();
        Debug.Log($"[MapPointRenderer] Will connect to TCP {serverIP}:{tcpPort}");
    }

    void Update()
    {
        // Drain queue
        int processed = 0;
        while (processed < 200)
        {
            string json;
            lock (_queueLock)
            {
                if (_messageQueue.Count == 0) break;
                json = _messageQueue.Dequeue();
            }
            ProcessMessage(json);
            processed++;
        }

        // Rebuild meshes when new points arrive, throttled to every 0.5 seconds
        if (_dirty)
        {
            int currentCount;
            lock (_pointsLock) currentCount = _allPoints.Count;

            bool countChanged = currentCount != _lastBuiltCount;
            bool enoughTimePassed = Time.time - _lastBuildTime > 0.5f;

            if (countChanged && enoughTimePassed)
            {
                List<Vector3> pts;
                lock (_pointsLock) pts = new List<Vector3>(_allPoints);
                RebuildMeshes(pts);
                _lastBuiltCount = pts.Count;
                _lastBuildTime = Time.time;
                _dirty = false;
            }
        }
    }

    void OnDestroy()
    {
        StopReceiver();
    }

    void OnApplicationQuit()
    {
        StopReceiver();
    }

    void StopReceiver()
    {
        _isRunning = false;

        if (_tcpClient != null)
        {
            _tcpClient.Close();
            _tcpClient = null;
        }

        if (_receiveThread != null && _receiveThread.IsAlive)
        {
            _receiveThread.Abort();
        }

        Debug.Log("[MapPointRenderer] Stopped");
    }

    // ── TCP ──────────────────────────────────────────────────────────────────

    void ReceiveLoop()
    {
        byte[] headerBuf = new byte[4];

        while (_isRunning)
        {
            try
            {
                _tcpClient = new TcpClient();
                _tcpClient.Connect(serverIP, tcpPort);
                _tcpClient.NoDelay = true;

                Debug.Log($"[MapPointRenderer] Connected to map point server at {serverIP}:{tcpPort}");

                NetworkStream stream = _tcpClient.GetStream();

                while (_isRunning)
                {
                    // Read 4-byte big-endian length header
                    ReadExact(stream, headerBuf, 4);
                    int length = (headerBuf[0] << 24) | (headerBuf[1] << 16) |
                                 (headerBuf[2] << 8) | headerBuf[3];

                    if (length <= 0 || length > 10_000_000)
                    {
                        Debug.LogWarning($"[MapPointRenderer] Invalid message length {length}, reconnecting...");
                        break;
                    }

                    // Read JSON payload
                    byte[] payload = new byte[length];
                    ReadExact(stream, payload, length);

                    string json = Encoding.UTF8.GetString(payload);
                    lock (_queueLock)
                        _messageQueue.Enqueue(json);
                }
            }
            catch (Exception)
            {
                // Connection failed or lost — will retry
            }
            finally
            {
                if (_tcpClient != null)
                {
                    _tcpClient.Close();
                    _tcpClient = null;
                }
            }

            if (_isRunning)
            {
                Thread.Sleep((int)(reconnectInterval * 1000));
            }
        }
    }

    void ReadExact(NetworkStream stream, byte[] buffer, int count)
    {
        int offset = 0;
        while (offset < count)
        {
            int read = stream.Read(buffer, offset, count - offset);
            if (read == 0)
                throw new Exception("Connection closed");
            offset += read;
        }
    }

    // ── Message handling ─────────────────────────────────────────────────────

    void ProcessMessage(string json)
    {
        try
        {
            MapPointMessage msg = JsonUtility.FromJson<MapPointMessage>(json);
            if (msg == null || msg.type != "mappoints") return;

            List<Vector3> batchPoints = ParsePoints(json);

            lock (_pointsLock)
            {
                _allPoints.AddRange(batchPoints);
                if (_allPoints.Count > maxPoints)
                    _allPoints.RemoveRange(0, _allPoints.Count - maxPoints);
            }
            _dirty = true;

            if (msg.is_last)
            {
                int total;
                lock (_pointsLock) total = _allPoints.Count;
                Debug.Log($"[MapPointRenderer] All batches received — {total} points total");
            }
        }
        catch (Exception e)
        {
            Debug.LogWarning($"[MapPointRenderer] Parse error: {e.Message}");
        }
    }

    // ── Mesh building ────────────────────────────────────────────────────────

    void RebuildMeshes(List<Vector3> points)
    {
        // Clean up old chunks
        foreach (var go in _chunkObjects)
            if (go != null) Destroy(go);
        _chunkObjects.Clear();

        int count = Mathf.Min(points.Count, maxPoints);
        // 8 verts per cube, 65535 vert limit per mesh → 8191 cubes per chunk
        int cubesPerChunk = 8000;
        int totalChunks = (count + cubesPerChunk - 1) / cubesPerChunk;

        Debug.Log($"[MapPointRenderer] Building {count} points across {totalChunks} mesh chunks...");

        for (int chunk = 0; chunk < totalChunks; chunk++)
        {
            int startIdx = chunk * cubesPerChunk;
            int endIdx = Mathf.Min(startIdx + cubesPerChunk, count);
            int numCubes = endIdx - startIdx;

            Vector3[] verts = new Vector3[numCubes * 8];
            int[] tris = new int[numCubes * 36];
            Color[] colors = new Color[numCubes * 8];

            for (int c = 0; c < numCubes; c++)
            {
                Vector3 pos = points[startIdx + c];
                Color col = HeightColor(pos.y);
                int vOffset = c * 8;
                int tOffset = c * 36;

                // Add 8 verts for this cube
                for (int v = 0; v < 8; v++)
                {
                    verts[vOffset + v] = pos + _cubeVerts[v] * pointSize;
                    colors[vOffset + v] = col;
                }

                // Add 36 tri indices for this cube
                for (int t = 0; t < 36; t++)
                {
                    tris[tOffset + t] = vOffset + _cubeTris[t];
                }
            }

            Mesh mesh = new Mesh();
            mesh.vertices = verts;
            mesh.triangles = tris;
            mesh.colors = colors;
            mesh.RecalculateNormals();

            GameObject go = new GameObject($"MapPointChunk_{chunk}");
            go.transform.parent = transform;
            go.transform.localPosition = Vector3.zero;
            go.AddComponent<MeshFilter>().mesh = mesh;
            Material chunkMat = new Material(_material);
            chunkMat.color = colorMid;
            go.AddComponent<MeshRenderer>().material = chunkMat;

            _chunkObjects.Add(go);
        }

        Debug.Log($"[MapPointRenderer] Done — {count} points visible");
    }

    Color HeightColor(float y)
    {
        float t = Mathf.InverseLerp(heightRange.x, heightRange.y, y);
        if (t < 0.5f)
            return Color.Lerp(colorLow, colorMid, t * 2f);
        else
            return Color.Lerp(colorMid, colorHigh, (t - 0.5f) * 2f);
    }

    // ── JSON parsing ─────────────────────────────────────────────────────────

    List<Vector3> ParsePoints(string json)
    {
        List<Vector3> result = new List<Vector3>();
        int start = json.IndexOf("\"points\":");
        if (start < 0) return result;

        start = json.IndexOf('[', start + 9);
        int depth = 0;
        int i = start;
        List<float> nums = new List<float>(3);

        while (i < json.Length)
        {
            char c = json[i];
            if (c == '[') { depth++; nums.Clear(); }
            else if (c == ']')
            {
                depth--;
                if (depth == 1 && nums.Count == 3)
                    // SLAM world (OpenCV RH): X=right, Y=down, Z=forward
                    // Unity (LH): X=right, Y=up, Z=forward → negate Y only
                    result.Add(new Vector3(nums[0], -nums[1], nums[2]));
                if (depth == 0) break;
            }
            else if ((c >= '0' && c <= '9') || c == '-' || c == '.')
            {
                int numStart = i;
                while (i < json.Length && (json[i] != ',' && json[i] != ']'))
                    i++;
                if (float.TryParse(json.Substring(numStart, i - numStart),
                    System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture, out float val))
                    nums.Add(val);
                continue;
            }
            i++;
        }
        return result;
    }

    [Serializable]
    private class MapPointMessage
    {
        public string type;
        public int batch_idx;
        public int total_batches;
        public int total_points;
        public bool is_last;
    }
}
