using UnityEngine;
using System;
using System.Collections;
using System.Collections.Generic;
using System.Net.Sockets;
using System.Threading;

/// <summary>
/// Streams two camera feeds (Operator POV + Robot POV) to the Python server as JPEG frames.
/// Attach to any GameObject. Assign the two cameras in the inspector.
///
/// Protocol per frame (TCP port 9994):
///   [1 byte channel]  0 = operator, 1 = robot
///   [4 bytes big-endian length]
///   [JPEG payload]
///
/// The Python MJPEG server receives these and serves them as browser-native MJPEG streams.
/// </summary>
public class CameraStreamer : MonoBehaviour
{
    [Header("Cameras")]
    public Camera operatorCamera;   // Main camera (SLAM pose / 3DGS splat)
    public Camera robotCamera;      // Robot's camera

    [Header("Connection")]
    public string serverIP = "192.168.64.2";
    public int serverPort = 9994;

    [Header("Settings")]
    public int captureWidth = 640;
    public int captureHeight = 480;
    [Range(1, 60)]
    public int targetFPS = 15;
    [Range(10, 95)]
    public int jpegQuality = 70;

    private TcpClient _client;
    private NetworkStream _stream;
    private bool _connected;
    private bool _running = true;

    private RenderTexture _operatorRT;
    private RenderTexture _robotRT;
    private Texture2D _readTex;

    // Frame queue: channel + jpeg bytes
    private readonly Queue<(byte channel, byte[] jpeg)> _frameQueue = new Queue<(byte, byte[])>();
    private readonly object _queueLock = new object();

    private Thread _sendThread;
    private float _captureInterval;
    private float _lastCaptureTime;

    void Start()
    {
        Application.runInBackground = true;

        _captureInterval = 1f / targetFPS;

        _operatorRT = new RenderTexture(captureWidth, captureHeight, 24);
        _robotRT = new RenderTexture(captureWidth, captureHeight, 24);
        _readTex = new Texture2D(captureWidth, captureHeight, TextureFormat.RGB24, false);

        _sendThread = new Thread(SendLoop);
        _sendThread.IsBackground = true;
        _sendThread.Start();
    }

    void LateUpdate()
    {
        if (Time.time - _lastCaptureTime < _captureInterval) return;
        _lastCaptureTime = Time.time;

        // Capture operator camera
        if (operatorCamera != null)
        {
            byte[] jpeg = CaptureCamera(operatorCamera, _operatorRT);
            if (jpeg != null) Enqueue(0, jpeg);
        }

        // Capture robot camera
        if (robotCamera != null)
        {
            byte[] jpeg = CaptureCamera(robotCamera, _robotRT);
            if (jpeg != null) Enqueue(1, jpeg);
        }
    }

    byte[] CaptureCamera(Camera cam, RenderTexture rt)
    {
        var prevRT = cam.targetTexture;
        cam.targetTexture = rt;
        cam.Render();
        cam.targetTexture = prevRT;

        RenderTexture.active = rt;
        _readTex.ReadPixels(new Rect(0, 0, captureWidth, captureHeight), 0, 0);
        _readTex.Apply();
        RenderTexture.active = null;

        return _readTex.EncodeToJPG(jpegQuality);
    }

    void Enqueue(byte channel, byte[] jpeg)
    {
        lock (_queueLock)
        {
            // Drop old frames if backing up — only keep latest per channel
            var fresh = new Queue<(byte, byte[])>();
            bool replacedThis = false;
            while (_frameQueue.Count > 0)
            {
                var item = _frameQueue.Dequeue();
                if (item.channel == channel)
                {
                    if (!replacedThis)
                    {
                        fresh.Enqueue((channel, jpeg));
                        replacedThis = true;
                    }
                    // else drop older frame for this channel
                }
                else
                {
                    fresh.Enqueue(item);
                }
            }
            if (!replacedThis) fresh.Enqueue((channel, jpeg));

            while (fresh.Count > 0) _frameQueue.Enqueue(fresh.Dequeue());
        }
    }

    void SendLoop()
    {
        while (_running)
        {
            if (!_connected)
            {
                try
                {
                    _client = new TcpClient();
                    _client.NoDelay = true;
                    _client.Connect(serverIP, serverPort);
                    _stream = _client.GetStream();
                    _connected = true;
                    Debug.Log($"[CameraStreamer] Connected to {serverIP}:{serverPort}");
                }
                catch
                {
                    Thread.Sleep(2000);
                    continue;
                }
            }

            (byte channel, byte[] jpeg) frame;
            bool hasFrame = false;

            lock (_queueLock)
            {
                if (_frameQueue.Count > 0)
                {
                    frame = _frameQueue.Dequeue();
                    hasFrame = true;
                }
                else
                {
                    frame = (0, null);
                }
            }

            if (!hasFrame)
            {
                Thread.Sleep(5);
                continue;
            }

            try
            {
                // [1 byte channel] [4 bytes big-endian length] [JPEG data]
                byte[] header = new byte[5];
                header[0] = frame.channel;
                int len = frame.jpeg.Length;
                header[1] = (byte)((len >> 24) & 0xFF);
                header[2] = (byte)((len >> 16) & 0xFF);
                header[3] = (byte)((len >> 8) & 0xFF);
                header[4] = (byte)(len & 0xFF);

                _stream.Write(header, 0, 5);
                _stream.Write(frame.jpeg, 0, frame.jpeg.Length);
            }
            catch
            {
                Debug.Log("[CameraStreamer] Disconnected, reconnecting...");
                _connected = false;
                try { _client?.Close(); } catch { }
            }
        }
    }

    void OnDestroy()
    {
        _running = false;
        try { _client?.Close(); } catch { }
        if (_sendThread != null && _sendThread.IsAlive)
            _sendThread.Join(1000);

        if (_operatorRT) Destroy(_operatorRT);
        if (_robotRT) Destroy(_robotRT);
        if (_readTex) Destroy(_readTex);
    }
}
