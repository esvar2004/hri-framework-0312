using UnityEngine;
using UnityEngine.UI;
using System;
using System.Net.Sockets;
using System.Threading;

/// <summary>
/// Receives JPEG frames via TCP and displays them on a RawImage UI element.
/// Protocol: each frame is [4-byte big-endian length][JPEG bytes].
/// Setup: Canvas -> RawImage (anchor to corner, ~320x240), assign to webcamImage.
/// Pairs with webcam_streamer.py which runs a TCP server on port 9996.
/// </summary>
public class WebcamOverlay : MonoBehaviour
{
    [Header("Network Settings")]
    public string serverIP = "127.0.0.1";
    public int port = 9996;
    public float reconnectInterval = 2f;

    [Header("UI Target")]
    public RawImage webcamImage;

    [Header("Debug")]
    public bool showDebugLogs = false;

    private Thread receiveThread;
    private TcpClient tcpClient;
    private Texture2D texture;
    private byte[] pendingJpeg;
    private bool hasNewFrame = false;
    private bool isRunning = false;
    private int framesReceived = 0;

    void Start()
    {
        if (webcamImage == null)
        {
            Debug.LogError("WebcamOverlay: No RawImage assigned! Please assign in Inspector.");
            enabled = false;
            return;
        }

        texture = new Texture2D(2, 2);
        webcamImage.texture = texture;

        isRunning = true;
        receiveThread = new Thread(ReceiveLoop);
        receiveThread.IsBackground = true;
        receiveThread.Start();

        Debug.Log($"WebcamOverlay: Will connect to TCP {serverIP}:{port}");
    }

    void Update()
    {
        if (hasNewFrame)
        {
            byte[] jpeg;
            lock (this)
            {
                jpeg = pendingJpeg;
                hasNewFrame = false;
            }

            if (jpeg != null)
            {
                texture.LoadImage(jpeg);

                if (showDebugLogs && framesReceived % 60 == 0)
                {
                    Debug.Log($"WebcamOverlay: {framesReceived} frames ({texture.width}x{texture.height})");
                }
            }
        }
    }

    void ReceiveLoop()
    {
        byte[] headerBuf = new byte[4];

        while (isRunning)
        {
            // Connect (or reconnect)
            try
            {
                tcpClient = new TcpClient();
                tcpClient.Connect(serverIP, port);
                tcpClient.NoDelay = true;

                if (showDebugLogs)
                    Debug.Log("WebcamOverlay: Connected to webcam stream");

                NetworkStream stream = tcpClient.GetStream();

                // Read frames in a loop
                while (isRunning)
                {
                    // Read 4-byte length header
                    ReadExact(stream, headerBuf, 4);
                    int length = (headerBuf[0] << 24) | (headerBuf[1] << 16) |
                                 (headerBuf[2] << 8) | headerBuf[3];

                    if (length <= 0 || length > 5_000_000)
                    {
                        Debug.LogWarning($"WebcamOverlay: Invalid frame length {length}, reconnecting...");
                        break;
                    }

                    // Read JPEG payload
                    byte[] jpeg = new byte[length];
                    ReadExact(stream, jpeg, length);

                    lock (this)
                    {
                        pendingJpeg = jpeg;
                        hasNewFrame = true;
                    }

                    framesReceived++;
                }
            }
            catch (Exception)
            {
                // Connection failed or lost — will retry
            }
            finally
            {
                if (tcpClient != null)
                {
                    tcpClient.Close();
                    tcpClient = null;
                }
            }

            // Wait before reconnecting
            if (isRunning)
            {
                Thread.Sleep((int)(reconnectInterval * 1000));
            }
        }
    }

    /// <summary>Read exactly `count` bytes from the stream, blocking until complete.</summary>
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

    void OnApplicationQuit()
    {
        StopReceiver();
    }

    void OnDestroy()
    {
        StopReceiver();
    }

    void StopReceiver()
    {
        isRunning = false;

        if (tcpClient != null)
        {
            tcpClient.Close();
            tcpClient = null;
        }

        if (receiveThread != null && receiveThread.IsAlive)
        {
            receiveThread.Abort();
        }

        if (texture != null)
        {
            Destroy(texture);
        }

        Debug.Log($"WebcamOverlay: Stopped ({framesReceived} total frames)");
    }
}
