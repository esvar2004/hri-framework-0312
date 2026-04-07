using UnityEngine;
using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

/// <summary>
/// Listens for robot commands from the Python server over TCP (port 9995).
/// Uses length-prefixed JSON protocol for bidirectional communication:
///   [4 bytes big-endian length] [UTF-8 JSON payload]
///
/// Incoming commands:
///   {"type": "robot_command", "command": "move_to", "x": 0.5, "y": 0.4, "z": 3.1, "label": "chair_1"}
///   {"type": "robot_command", "command": "look_at", "x": -0.04, "y": -0.1, "z": 3.7}
///
/// Outgoing status:
///   {"type": "robot_status", "status": "arrived", "label": "chair_1"}
///   {"type": "robot_status", "status": "moving", "progress": 0.45}
/// </summary>
[RequireComponent(typeof(RobotNavigator))]
public class RobotCommandListener : MonoBehaviour
{
    public int listenPort = 9995;

    private TcpListener _listener;
    private TcpClient _client;
    private NetworkStream _stream;
    private Thread _listenThread;
    private RobotNavigator _navigator;
    private bool _running = true;

    // Thread-safe command queue
    private readonly Queue<RobotCommand> _commandQueue = new Queue<RobotCommand>();
    private readonly object _queueLock = new object();

    // Navigation state
    private bool _isMoving;
    private string _currentLabel;
    private Vector3 _currentTarget;

    struct RobotCommand
    {
        public string command; // move_to, look_at
        public float x, y, z;
        public string label;
    }

    void Start()
    {
        _navigator = GetComponent<RobotNavigator>();

        _listenThread = new Thread(ListenLoop);
        _listenThread.IsBackground = true;
        _listenThread.Start();
        Debug.Log($"[RobotCommandListener] Listening on port {listenPort}");
    }

    void Update()
    {
        // Process queued commands on main thread
        lock (_queueLock)
        {
            while (_commandQueue.Count > 0)
            {
                var cmd = _commandQueue.Dequeue();
                ExecuteCommand(cmd);
            }
        }

        // Check if navigation completed
        if (_isMoving && _navigator != null)
        {
            if (_navigator.HasArrived())
            {
                _isMoving = false;
                Debug.Log($"[RobotCommandListener] Arrived at {_currentLabel}");
                SendStatus("arrived", _currentLabel);
            }
        }
    }

    void ExecuteCommand(RobotCommand cmd)
    {
        // Convert from SLAM coords to Unity: (x, -y, z)
        Vector3 unityPos = new Vector3(cmd.x, -cmd.y, cmd.z);

        if (cmd.command == "move_to")
        {
            _currentLabel = cmd.label ?? "";
            _currentTarget = unityPos;
            _isMoving = true;
            _navigator.WalkToSemanticTarget(unityPos.x, unityPos.y, unityPos.z);
            SendStatus("moving", _currentLabel);
            Debug.Log($"[RobotCommandListener] Moving to {_currentLabel} at {unityPos}");
        }
        else if (cmd.command == "look_at")
        {
            _navigator.LookAtTarget(unityPos.x, unityPos.y, unityPos.z);
            SendStatus("looking", cmd.label ?? "");
            Debug.Log($"[RobotCommandListener] Looking at {unityPos}");
        }
    }

    // --- TCP Communication ---

    void ListenLoop()
    {
        _listener = new TcpListener(IPAddress.Any, listenPort);
        _listener.Start();

        while (_running)
        {
            try
            {
                _client = _listener.AcceptTcpClient();
                _client.NoDelay = true;
                _stream = _client.GetStream();
                Debug.Log("[RobotCommandListener] Python server connected");

                while (_running && _client.Connected)
                {
                    // Read length-prefixed message
                    byte[] headerBuf = new byte[4];
                    if (!ReadExact(headerBuf, 4)) break;

                    int length = (headerBuf[0] << 24) | (headerBuf[1] << 16) |
                                 (headerBuf[2] << 8) | headerBuf[3];

                    if (length <= 0 || length > 1_000_000) break;

                    byte[] payload = new byte[length];
                    if (!ReadExact(payload, length)) break;

                    string json = Encoding.UTF8.GetString(payload);
                    ProcessMessage(json);
                }
            }
            catch (Exception e)
            {
                if (_running) Debug.Log($"[RobotCommandListener] Connection error: {e.Message}");
            }
            finally
            {
                _client?.Close();
                _client = null;
                _stream = null;
            }

            if (_running) Thread.Sleep(1000); // Wait before accepting next connection
        }
    }

    bool ReadExact(byte[] buffer, int count)
    {
        int offset = 0;
        while (offset < count)
        {
            int read = _stream.Read(buffer, offset, count - offset);
            if (read <= 0) return false;
            offset += read;
        }
        return true;
    }

    void ProcessMessage(string json)
    {
        try
        {
            var msg = JsonUtility.FromJson<IncomingMessage>(json);
            if (msg.type == "robot_command")
            {
                var cmd = new RobotCommand
                {
                    command = msg.command,
                    x = msg.x,
                    y = msg.y,
                    z = msg.z,
                    label = msg.label
                };
                lock (_queueLock)
                {
                    _commandQueue.Enqueue(cmd);
                }
            }
        }
        catch (Exception e)
        {
            Debug.LogWarning($"[RobotCommandListener] Failed to parse: {json} — {e.Message}");
        }
    }

    public void SendStatus(string status, string label = "")
    {
        if (_stream == null || !_client.Connected) return;

        try
        {
            var msg = new OutgoingStatus { type = "robot_status", status = status, label = label };
            string json = JsonUtility.ToJson(msg);
            byte[] data = Encoding.UTF8.GetBytes(json);
            byte[] header = new byte[4];
            header[0] = (byte)((data.Length >> 24) & 0xFF);
            header[1] = (byte)((data.Length >> 16) & 0xFF);
            header[2] = (byte)((data.Length >> 8) & 0xFF);
            header[3] = (byte)(data.Length & 0xFF);

            _stream.Write(header, 0, 4);
            _stream.Write(data, 0, data.Length);
        }
        catch (Exception e)
        {
            Debug.Log($"[RobotCommandListener] Failed to send status: {e.Message}");
        }
    }

    void OnDestroy()
    {
        _running = false;
        _listener?.Stop();
        _client?.Close();
    }

    // JSON serialization helpers
    [Serializable]
    private class IncomingMessage
    {
        public string type;
        public string command;
        public float x, y, z;
        public string label;
        public float floor_y;
    }

    [Serializable]
    private class OutgoingStatus
    {
        public string type;
        public string status;
        public string label;
    }
}
