using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

/// <summary>
/// Receives semantic object labels with 3D positions from slam_to_unity.py
/// and renders them as labelled markers in the scene.
///
/// Each object gets a colored sphere with a floating text label above it.
/// Connects to TCP port 9997 and reads length-prefixed JSON messages.
///
/// Setup:
///   1. Create an empty GameObject "SemanticLabels" in the scene.
///   2. Attach this script to it.
///   3. Run slam_to_unity.py with --semantic-map flag.
/// </summary>
public class SemanticLabelRenderer : MonoBehaviour
{
    [Header("Network")]
    [Tooltip("IP of the machine running slam_to_unity.py")]
    public string serverIP = "192.168.64.1";
    public int tcpPort = 9997;
    [Tooltip("Seconds between reconnection attempts")]
    public float reconnectInterval = 3f;

    [Header("Rendering")]
    [Tooltip("Size of the marker sphere")]
    public float markerSize = 0.4f;

    [Tooltip("Height offset for the text label above the marker")]
    public float labelOffset = 0.8f;

    [Tooltip("Font size for labels")]
    public int fontSize = 48;

    // Label colors per object category
    private static readonly Dictionary<string, Color> CategoryColors = new Dictionary<string, Color>
    {
        {"laptop",       new Color(0.2f, 0.8f, 1.0f)},
        {"chair",        new Color(1.0f, 0.6f, 0.2f)},
        {"couch",        new Color(0.8f, 0.4f, 0.1f)},
        {"tv",           new Color(0.4f, 0.4f, 1.0f)},
        {"bottle",       new Color(0.3f, 1.0f, 0.3f)},
        {"clock",        new Color(1.0f, 1.0f, 0.3f)},
        {"keyboard",     new Color(0.7f, 0.7f, 0.7f)},
        {"mouse",        new Color(0.9f, 0.9f, 0.9f)},
        {"person",       new Color(1.0f, 0.3f, 0.3f)},
        {"book",         new Color(0.6f, 0.4f, 0.2f)},
        {"vase",         new Color(0.8f, 0.5f, 0.8f)},
        {"potted plant", new Color(0.2f, 0.7f, 0.2f)},
        {"backpack",     new Color(0.5f, 0.3f, 0.1f)},
        {"dining table", new Color(0.6f, 0.3f, 0.1f)},
        {"bed",          new Color(0.5f, 0.3f, 0.6f)},
        {"refrigerator", new Color(0.7f, 0.9f, 1.0f)},
        {"cup",          new Color(1.0f, 0.8f, 0.4f)},
        {"remote",       new Color(0.3f, 0.3f, 0.3f)},
        {"cell phone",   new Color(0.6f, 0.6f, 1.0f)},
        {"banana",       new Color(1.0f, 1.0f, 0.2f)},
        {"suitcase",     new Color(0.4f, 0.2f, 0.1f)},
        {"dog",          new Color(0.8f, 0.6f, 0.3f)},
    };

    private Thread _receiveThread;
    private volatile bool _running;
    private readonly Queue<string> _messageQueue = new Queue<string>();
    private readonly object _queueLock = new object();
    private readonly List<GameObject> _markers = new List<GameObject>();

    void Start()
    {
        _running = true;
        _receiveThread = new Thread(ConnectLoop) { IsBackground = true };
        _receiveThread.Start();
        Debug.Log($"[SemanticLabels] Will connect to TCP {serverIP}:{tcpPort}");
    }

    void Update()
    {
        lock (_queueLock)
        {
            while (_messageQueue.Count > 0)
            {
                string json = _messageQueue.Dequeue();
                ProcessMessage(json);
            }
        }
    }

    void OnDestroy()
    {
        _running = false;
        _receiveThread?.Join(1000);
        ClearMarkers();
    }

    void ConnectLoop()
    {
        while (_running)
        {
            TcpClient client = null;
            try
            {
                client = new TcpClient();
                client.Connect(serverIP, tcpPort);
                client.NoDelay = true;
                Debug.Log($"[SemanticLabels] Connected to {serverIP}:{tcpPort}");

                var stream = client.GetStream();

                // Read 4-byte big-endian length header
                byte[] header = new byte[4];
                int read = 0;
                while (read < 4)
                {
                    int n = stream.Read(header, read, 4 - read);
                    if (n == 0) throw new Exception("Connection closed reading header");
                    read += n;
                }

                int length = (header[0] << 24) | (header[1] << 16) | (header[2] << 8) | header[3];
                Debug.Log($"[SemanticLabels] Receiving {length} bytes");

                // Read payload
                byte[] payload = new byte[length];
                read = 0;
                while (read < length)
                {
                    int n = stream.Read(payload, read, length - read);
                    if (n == 0) throw new Exception("Connection closed reading payload");
                    read += n;
                }

                string json = Encoding.UTF8.GetString(payload);
                Debug.Log($"[SemanticLabels] Received {length} bytes");

                lock (_queueLock)
                    _messageQueue.Enqueue(json);

                client.Close();
            }
            catch (Exception e)
            {
                if (_running)
                    Debug.Log($"[SemanticLabels] Connection failed: {e.Message}, retrying in {reconnectInterval}s...");
                client?.Close();
            }

            // Wait before reconnecting (or exiting)
            float waited = 0f;
            while (_running && waited < reconnectInterval)
            {
                Thread.Sleep(100);
                waited += 0.1f;
            }
        }
    }

    void ProcessMessage(string json)
    {
        try
        {
            // Parse the semantic objects message
            SemanticMessage msg = JsonUtility.FromJson<SemanticMessage>(json);
            Debug.Log($"[SemanticLabels] Parsed type='{msg?.type}'");
            if (msg == null || msg.type != "semantic") return;

            // Parse objects array manually (JsonUtility can't handle nested arrays well)
            List<SemanticObject> objects = ParseObjects(json);
            Debug.Log($"[SemanticLabels] ParseObjects returned {objects.Count} items");

            if (objects.Count > 0)
            {
                ClearMarkers();
                foreach (var obj in objects)
                {
                    CreateMarker(obj);
                }
                Debug.Log($"[SemanticLabels] Rendered {objects.Count} semantic objects");
            }
        }
        catch (Exception e)
        {
            Debug.LogWarning($"[SemanticLabels] Parse error: {e.Message}");
        }
    }

    List<SemanticObject> ParseObjects(string json)
    {
        var result = new List<SemanticObject>();

        // Find "objects" array
        int start = json.IndexOf("\"objects\":");
        if (start < 0) return result;

        start = json.IndexOf('[', start);
        if (start < 0) return result;

        // Parse each object: {"label":"...","x":...,"y":...,"z":...,"confidence":...}
        int pos = start;
        while (pos < json.Length)
        {
            int objStart = json.IndexOf('{', pos);
            if (objStart < 0) break;
            int objEnd = json.IndexOf('}', objStart);
            if (objEnd < 0) break;

            string objStr = json.Substring(objStart, objEnd - objStart + 1);
            var obj = new SemanticObject();

            // Extract label (handle both "label":"val" and "label": "val")
            int labelStart = objStr.IndexOf("\"label\": \"");
            if (labelStart >= 0)
            {
                labelStart += 10;
                int labelEnd = objStr.IndexOf('"', labelStart);
                obj.label = objStr.Substring(labelStart, labelEnd - labelStart);
            }

            // Extract coordinates (handle "key": val with space)
            obj.x = ExtractFloat(objStr, "\"x\": ");
            obj.y = ExtractFloat(objStr, "\"y\": ");
            obj.z = ExtractFloat(objStr, "\"z\": ");
            obj.confidence = ExtractFloat(objStr, "\"confidence\": ");
            obj.count = ExtractInt(objStr, "\"count\": ");

            if (!string.IsNullOrEmpty(obj.label))
                result.Add(obj);

            pos = objEnd + 1;
        }

        return result;
    }

    float ExtractFloat(string json, string key)
    {
        int idx = json.IndexOf(key);
        if (idx < 0) return 0f;
        idx += key.Length;
        int end = idx;
        while (end < json.Length && (char.IsDigit(json[end]) || json[end] == '.' || json[end] == '-'))
            end++;
        if (float.TryParse(json.Substring(idx, end - idx),
            System.Globalization.NumberStyles.Float,
            System.Globalization.CultureInfo.InvariantCulture, out float val))
            return val;
        return 0f;
    }

    int ExtractInt(string json, string key)
    {
        int idx = json.IndexOf(key);
        if (idx < 0) return 0;
        idx += key.Length;
        int end = idx;
        while (end < json.Length && char.IsDigit(json[end]))
            end++;
        if (int.TryParse(json.Substring(idx, end - idx), out int val))
            return val;
        return 0;
    }

    void CreateMarker(SemanticObject obj)
    {
        // SLAM (OpenCV RH) → Unity (LH): X=right stays, Y=down→up negate, Z=forward stays
        Vector3 pos = new Vector3(obj.x, -obj.y, obj.z);
        Debug.Log($"[SemanticLabels] Creating '{obj.label}' at {pos}");

        // Create sphere marker
        GameObject marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        marker.name = $"Semantic_{obj.label}";
        marker.transform.position = pos;
        marker.transform.localScale = Vector3.one * markerSize;

        // Remove collider
        Destroy(marker.GetComponent<Collider>());

        // Get base label for color lookup (strip numeric suffix like "chair_1" → "chair")
        string baseLabel = obj.label;
        int underscoreIdx = obj.label.LastIndexOf('_');
        if (underscoreIdx > 0)
        {
            string suffix = obj.label.Substring(underscoreIdx + 1);
            if (int.TryParse(suffix, out _))
                baseLabel = obj.label.Substring(0, underscoreIdx);
        }

        // Set color
        Color color = CategoryColors.ContainsKey(baseLabel)
            ? CategoryColors[baseLabel]
            : new Color(0.8f, 0.8f, 0.8f);

        var renderer = marker.GetComponent<Renderer>();
        renderer.material = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
        renderer.material.color = color;

        // Create text label
        GameObject labelObj = new GameObject($"Label_{obj.label}");
        labelObj.transform.SetParent(marker.transform);
        labelObj.transform.localPosition = new Vector3(0, labelOffset / markerSize, 0);

        TextMesh textMesh = labelObj.AddComponent<TextMesh>();
        textMesh.text = obj.label.ToUpper();
        textMesh.fontSize = fontSize;
        textMesh.characterSize = 0.15f;
        textMesh.anchor = TextAnchor.LowerCenter;
        textMesh.alignment = TextAlignment.Center;
        textMesh.color = Color.white;
        textMesh.fontStyle = FontStyle.Bold;

        // Make label face camera each frame
        labelObj.AddComponent<FaceCamera>();

        _markers.Add(marker);
    }

    void ClearMarkers()
    {
        foreach (var m in _markers)
        {
            if (m != null) Destroy(m);
        }
        _markers.Clear();
    }

    [Serializable]
    private class SemanticMessage
    {
        public string type;
    }

    private class SemanticObject
    {
        public string label;
        public float x, y, z;
        public float confidence;
        public int count;
    }
}

/// <summary>
/// Simple billboard component — rotates the label to always face the main camera.
/// </summary>
public class FaceCamera : MonoBehaviour
{
    void LateUpdate()
    {
        Camera cam = Camera.main;
        if (cam != null)
        {
            transform.LookAt(transform.position + cam.transform.forward);
        }
    }
}
