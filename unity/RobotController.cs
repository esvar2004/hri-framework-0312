using System;
using System.Collections.Generic;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

/// <summary>
/// Receives robot commands from Python server via TCP (port 9995).
/// Moves a capsule on a flat floor plane. Same length-prefixed protocol
/// as MapPointRenderer / SemanticLabelRenderer.
/// </summary>
public class RobotController : MonoBehaviour
{
    [Header("Network")]
    public string serverIP = "192.168.64.2";
    public int tcpPort = 9995;
    public float reconnectInterval = 3f;

    [Header("Movement")]
    public float moveSpeed = 2f;
    public float rotateSpeed = 5f;
    public float arrivalThreshold = 0.15f;

    [Header("Robot Setup")]
    public Camera robotCamera;
    public float floorY = 0f;

    // TCP
    TcpClient _tcpClient;
    NetworkStream _stream;
    Thread _receiveThread;
    readonly Queue<string> _messageQueue = new Queue<string>();
    readonly object _queueLock = new object();
    bool _isRunning;

    // Movement
    Vector3? _targetPosition;
    Vector3? _lookTarget;
    string _currentLabel;
    bool _isMoving;

    // Floor plane
    GameObject _floorPlane;
    bool _spawned;

    void Start()
    {
        _isRunning = true;
        _receiveThread = new Thread(ReceiveLoop) { IsBackground = true };
        _receiveThread.Start();
    }

    void OnDestroy()
    {
        _isRunning = false;
        if (_tcpClient != null) _tcpClient.Close();
        if (_receiveThread != null) _receiveThread.Abort();
    }

    void Update()
    {
        // Process queued messages
        lock (_queueLock)
        {
            while (_messageQueue.Count > 0)
            {
                ProcessMessage(_messageQueue.Dequeue());
            }
        }

        // Movement
        if (_targetPosition.HasValue)
        {
            Vector3 target = _targetPosition.Value;
            float dist = Vector3.Distance(transform.position, target);

            if (dist > arrivalThreshold)
            {
                _isMoving = true;

                // Move toward target
                transform.position = Vector3.MoveTowards(
                    transform.position, target, moveSpeed * Time.deltaTime);

                // Face movement direction
                Vector3 dir = (target - transform.position).normalized;
                if (dir.sqrMagnitude > 0.001f)
                {
                    Quaternion targetRot = Quaternion.LookRotation(dir);
                    transform.rotation = Quaternion.Slerp(
                        transform.rotation, targetRot, rotateSpeed * Time.deltaTime);
                }
            }
            else
            {
                // Arrived
                transform.position = target;
                _targetPosition = null;
                _isMoving = false;
                SendStatus("arrived", _currentLabel);
                Debug.Log($"[Robot] Arrived at {_currentLabel ?? "target"}");
            }
        }

        // Look-at rotation (when not moving)
        if (!_isMoving && _lookTarget.HasValue)
        {
            Vector3 dir = (_lookTarget.Value - transform.position).normalized;
            if (dir.sqrMagnitude > 0.001f)
            {
                Quaternion targetRot = Quaternion.LookRotation(dir);
                transform.rotation = Quaternion.Slerp(
                    transform.rotation, targetRot, rotateSpeed * Time.deltaTime);

                if (Quaternion.Angle(transform.rotation, targetRot) < 2f)
                {
                    _lookTarget = null;
                    SendStatus("look_complete", null);
                }
            }
        }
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
                _stream = _tcpClient.GetStream();

                Debug.Log($"[Robot] Connected to command server at {serverIP}:{tcpPort}");

                while (_isRunning)
                {
                    ReadExact(_stream, headerBuf, 4);
                    int length = (headerBuf[0] << 24) | (headerBuf[1] << 16) |
                                 (headerBuf[2] << 8) | headerBuf[3];

                    if (length <= 0 || length > 1_000_000)
                    {
                        Debug.LogWarning($"[Robot] Invalid message length {length}");
                        break;
                    }

                    byte[] payload = new byte[length];
                    ReadExact(_stream, payload, length);

                    string json = Encoding.UTF8.GetString(payload);
                    lock (_queueLock)
                        _messageQueue.Enqueue(json);
                }
            }
            catch (Exception)
            {
                // Will retry
            }
            finally
            {
                if (_tcpClient != null)
                {
                    _tcpClient.Close();
                    _tcpClient = null;
                }
                _stream = null;
            }

            if (_isRunning)
                Thread.Sleep((int)(reconnectInterval * 1000));
        }
    }

    void ReadExact(NetworkStream stream, byte[] buffer, int count)
    {
        int offset = 0;
        while (offset < count)
        {
            int read = stream.Read(buffer, offset, count - offset);
            if (read == 0) throw new Exception("Connection closed");
            offset += read;
        }
    }

    void SendStatus(string status, string label)
    {
        if (_stream == null) return;

        try
        {
            var msg = new StatusMessage { type = "robot_status", status = status, label = label ?? "" };
            string json = JsonUtility.ToJson(msg);
            byte[] data = Encoding.UTF8.GetBytes(json);
            byte[] header = new byte[4];
            header[0] = (byte)((data.Length >> 24) & 0xFF);
            header[1] = (byte)((data.Length >> 16) & 0xFF);
            header[2] = (byte)((data.Length >> 8) & 0xFF);
            header[3] = (byte)(data.Length & 0xFF);
            _stream.Write(header, 0, 4);
            _stream.Write(data, 0, data.Length);
            _stream.Flush();
        }
        catch (Exception) { }
    }

    // ── Message processing ──────────────────────────────────────────────────

    void ProcessMessage(string json)
    {
        try
        {
            var msg = JsonUtility.FromJson<RobotCommand>(json);
            if (msg.type != "robot_command") return;

            switch (msg.command)
            {
                case "spawn":
                    DoSpawn(msg);
                    break;
                case "move_to":
                    DoMoveTo(msg);
                    break;
                case "look_at":
                    DoLookAt(msg);
                    break;
            }
        }
        catch (Exception e)
        {
            Debug.LogWarning($"[Robot] Failed to parse command: {e.Message}");
        }
    }

    void DoSpawn(RobotCommand msg)
    {
        // Convert from SLAM coords (Y=down) to Unity coords (Y=up)
        Vector3 pos = new Vector3(msg.x, -msg.y, msg.z);
        floorY = msg.floor_y;
        pos.y = floorY + 1f; // capsule center is 1 unit above floor

        transform.position = pos;
        _spawned = true;

        // Create floor plane if not already present
        if (_floorPlane == null)
        {
            _floorPlane = GameObject.CreatePrimitive(PrimitiveType.Plane);
            _floorPlane.name = "RobotFloor";
            // Make it large and semi-transparent
            _floorPlane.transform.localScale = new Vector3(5f, 1f, 5f);
            var renderer = _floorPlane.GetComponent<Renderer>();
            renderer.material = new Material(Shader.Find("Standard"));
            renderer.material.color = new Color(0.2f, 0.2f, 0.2f, 0.3f);
            // Enable transparency
            renderer.material.SetFloat("_Mode", 3); // Transparent
            renderer.material.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            renderer.material.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            renderer.material.SetInt("_ZWrite", 0);
            renderer.material.DisableKeyword("_ALPHATEST_ON");
            renderer.material.EnableKeyword("_ALPHABLEND_ON");
            renderer.material.DisableKeyword("_ALPHAPREMULTIPLY_ON");
            renderer.material.renderQueue = 3000;
        }
        _floorPlane.transform.position = new Vector3(pos.x, floorY, pos.z);

        Debug.Log($"[Robot] Spawned at {pos}, floor_y={floorY}");
        SendStatus("spawned", "");
    }

    void DoMoveTo(RobotCommand msg)
    {
        // Convert SLAM → Unity, clamp to floor
        Vector3 target = new Vector3(msg.x, -msg.y, msg.z);
        target.y = floorY + 1f; // capsule center above floor

        _targetPosition = target;
        _currentLabel = msg.label;
        _lookTarget = null;

        Debug.Log($"[Robot] Moving to {msg.label ?? "target"} at {target}");
    }

    void DoLookAt(RobotCommand msg)
    {
        Vector3 target = new Vector3(msg.x, -msg.y, msg.z);
        _lookTarget = target;

        Debug.Log($"[Robot] Looking at {target}");
    }

    // ── JSON types ──────────────────────────────────────────────────────────

    [Serializable]
    class RobotCommand
    {
        public string type;
        public string command;
        public float x;
        public float y;
        public float z;
        public float floor_y;
        public string label;
    }

    [Serializable]
    class StatusMessage
    {
        public string type;
        public string status;
        public string label;
    }
}
