using UnityEngine;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Text;

public class PoseCreator : MonoBehaviour
{
    [Header("Network Settings")]
    public int port = 9999;

    [Header("Target")]
    public Transform targetTransform;

    [Header("Debug")]
    public bool showDebugLogs = true;

    private UdpClient udpClient;
    private Thread receiveThread;
    private Vector3 latestPosition;
    private Quaternion latestRotation;
    private bool hasNewData = false;
    private bool isRunning = false;

    void Start()
    {
        // Validate target
        if (targetTransform == null)
        {
            Debug.LogError("PoseCreator: No target transform assigned! Please assign in Inspector.");
            enabled = false;
            return;
        }

        // Start UDP listener
        try
        {
            udpClient = new UdpClient(port);
            isRunning = true;

            receiveThread = new Thread(ReceiveData);
            receiveThread.IsBackground = true;
            receiveThread.Start();

            Debug.Log($"✓ UDP Receiver started on port {port} [v2 - OpenCV convention]");
        }
        catch (System.Exception e)
        {
            Debug.LogError($"Failed to start UDP receiver: {e.Message}");
            enabled = false;
        }
    }

    void Update()
    {
        // Apply pose updates on main Unity thread (thread-safe)
        if (hasNewData)
        {
            targetTransform.position = latestPosition;
            targetTransform.rotation = latestRotation;
            hasNewData = false;

            if (showDebugLogs)
            {
                Debug.Log($"Updated pose - Pos: {latestPosition}, Rot: {latestRotation.eulerAngles}");
            }
        }
    }

    void ReceiveData()
    {
        IPEndPoint remoteEndPoint = new IPEndPoint(IPAddress.Any, 0);

        while (isRunning)
        {
            try
            {
                byte[] data = udpClient.Receive(ref remoteEndPoint);
                string message = Encoding.UTF8.GetString(data);
                ParsePoseMessage(message);
            }
            catch (System.Exception e)
            {
                if (isRunning) // Only log if we didn't intentionally stop
                {
                    Debug.LogError($"UDP receive error: {e.Message}");
                }
            }
        }
    }

    void ParsePoseMessage(string json)
    {
        try
        {
            PoseData pose = JsonUtility.FromJson<PoseData>(json);

            // ORB-SLAM3 stereo-inertial world frame (OpenCV): X=right, Y=down, Z=forward
            // Unity (left-handed): X=right, Y=up, Z=forward
            // Conversion: negate Y (flip up/down), negate Z (RH→LH)
            latestPosition = new Vector3(pose.x, -pose.y, pose.z);
            latestRotation = new Quaternion(-pose.qx, pose.qy, -pose.qz, pose.qw);

            hasNewData = true;
        }
        catch (System.Exception e)
        {
            Debug.LogError($"Failed to parse pose JSON: {e.Message}\nReceived: {json}");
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

        if (receiveThread != null && receiveThread.IsAlive)
        {
            receiveThread.Abort();
        }

        if (udpClient != null)
        {
            udpClient.Close();
        }

        Debug.Log("UDP Receiver stopped");
    }
}

