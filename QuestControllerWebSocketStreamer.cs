using System;
using System.Globalization;
using System.Threading.Tasks;
using UnityEngine;

/// <summary>
/// Streams Quest controller pose using the same pose/button protocol as VRControllerSender.
/// </summary>
[DisallowMultipleComponent]
public sealed class QuestControllerWebSocketStreamer : MonoBehaviour
{
    [Header("WebSocket")]
    [SerializeField] private string websocketUrl = "ws://192.168.0.246:8765";
    [SerializeField, Range(20, 120)] private int publishFrameRate = 100;

    [Header("Input")]
    [SerializeField, Range(0f, 1f)] private float triggerThreshold = 0.5f;

    [Header("Tracking")]
    [SerializeField] private Transform rightControllerAnchor;
    [SerializeField] private Transform trackingSpace;

    [Header("Pose Source")]
    [SerializeField] private bool useLocalControllerPose = true;

    private QuestWebSocketClient websocket;
    private Task connectTask;
    private bool isConnecting;
    private float targetInterval;
    private float nextSendTime;
    private float nextSendLogTime;
    private string pendingMessage;
    private bool isFlushingPendingMessage;
    private bool isTrackingTriggerHeld;
    private bool isGripperTriggerHeld;
    private bool isAButtonHeld;
    private bool isClosingWebSocket;
    private bool isMovementSendInFlight;
    private int sentMessageCount;
    private int failedSendCount;

    public bool VrOnline { get; private set; }
    public bool RobotOnline { get; private set; }

    [Serializable]
    private struct VrConnectedMessage
    {
        public bool vr_connected;
    }

    [Serializable]
    private struct VrRobotStatus
    {
        public string vr;
        public string robot;
    }

    public Transform RightControllerAnchor
    {
        get => rightControllerAnchor;
        set => rightControllerAnchor = value;
    }

    public Transform TrackingSpace
    {
        get => trackingSpace;
        set => trackingSpace = value;
    }

    private async void Start()
    {
        targetInterval = 1f / Mathf.Max(1, publishFrameRate);
        QuestDebug.Log($"Streamer Start url={websocketUrl} publishRate={publishFrameRate}Hz threshold={triggerThreshold} rightAnchor={(rightControllerAnchor != null ? rightControllerAnchor.name : "null")} trackingSpace={(trackingSpace != null ? trackingSpace.name : "null")}");

        if (OVRManager.display != null)
        {
            OVRManager.display.RecenteredPose += OnRecenteredPose;
        }

        await ConnectWebSocket();
    }

    private void Update()
    {
        HandleTrackingTrigger();
        HandleGripperTrigger();
        HandleHomeButton();

        if (Time.unscaledTime < nextSendTime)
        {
            return;
        }

        // Drift-free pacing: advance by the interval rather than re-anchoring to
        // "now", and resync only if we fell behind (frame hitch / blocked send).
        nextSendTime += targetInterval;
        if (nextSendTime < Time.unscaledTime)
        {
            nextSendTime = Time.unscaledTime;
        }

        TrySendLatestPoseMessage();
    }

    private void OnRecenteredPose()
    {
        // Recentering shifts the local tracking space, which would register as a
        // large pose delta on the robot. Force a pause so the operator has to
        // re-anchor with the tracking trigger before motion continues.
        QuestDebug.Warn("Tracking space recentered — pausing teleop, re-anchor required");
        isTrackingTriggerHeld = false;
        _ = SendTextSafe("{\"recentered\":true}\n");
    }

    private void HandleTrackingTrigger()
    {
        var triggerValue = GetRightIndexTrigger();
        var shouldHold = triggerValue > triggerThreshold;

        if (shouldHold && !isTrackingTriggerHeld)
        {
            isTrackingTriggerHeld = true;
            QuestDebug.Log($"Tracking button pressed trigger={triggerValue:F3}");
        }
        else if (!shouldHold && isTrackingTriggerHeld)
        {
            isTrackingTriggerHeld = false;
            QuestDebug.Log($"Tracking button released trigger={triggerValue:F3}");
        }
    }

    private void HandleGripperTrigger()
    {
        var triggerValue = GetLeftIndexTrigger();
        var shouldHold = triggerValue > triggerThreshold;

        if (shouldHold && !isGripperTriggerHeld)
        {
            isGripperTriggerHeld = true;
            QuestDebug.Log($"Gripper button pressed trigger={triggerValue:F3}");
        }
        else if (!shouldHold && isGripperTriggerHeld)
        {
            isGripperTriggerHeld = false;
            QuestDebug.Log($"Gripper button released trigger={triggerValue:F3}");
        }
    }

    private void HandleHomeButton()
    {
        var shouldHold = OVRInput.Get(OVRInput.Button.One, OVRInput.Controller.RTouch);

        if (shouldHold && !isAButtonHeld)
        {
            isAButtonHeld = true;
            QuestDebug.Log("Home button pressed");
        }
        else if (!shouldHold && isAButtonHeld)
        {
            isAButtonHeld = false;
            QuestDebug.Log("Home button released");
        }
    }

    private void TrySendLatestPoseMessage()
    {
        if (isMovementSendInFlight)
        {
            return;
        }

        isMovementSendInFlight = true;
        _ = SendLatestPoseMessage();
    }

    private async Task SendLatestPoseMessage()
    {
        try
        {
            await SendTextSafe(BuildPoseMessage());
        }
        finally
        {
            isMovementSendInFlight = false;
        }
    }

    private async Task ConnectWebSocket()
    {
        if (websocket?.IsOpen == true)
        {
            return;
        }

        if (connectTask != null && !connectTask.IsCompleted)
        {
            QuestDebug.Log($"WebSocket connect await existing isConnecting={isConnecting} state={(websocket != null ? websocket.State.ToString() : "null")}");
            await connectTask;
            return;
        }

        connectTask = ConnectWebSocketCore();
        await connectTask;
        connectTask = null;
    }

    private async Task ConnectWebSocketCore()
    {
        if (websocket?.IsOpen == true)
        {
            return;
        }

        if (isConnecting || websocket?.State == QuestWebSocketState.Connecting)
        {
            QuestDebug.Log($"WebSocket connect skip isConnecting={isConnecting} state={(websocket != null ? websocket.State.ToString() : "null")}");
            return;
        }

        isConnecting = true;
        QuestDebug.Log($"WebSocket connecting url={websocketUrl}");

        try
        {
            websocket = new QuestWebSocketClient();
            websocket.MessageReceived += OnWebSocketMessageReceived;
            await websocket.ConnectAsync(websocketUrl);
            QuestDebug.Log($"WebSocket connected url={websocketUrl} state={websocket.State}");
            await SendVrConnectedMessage();
            await FlushPendingMessage();
        }
        catch (Exception exception)
        {
            QuestDebug.Warn($"WebSocket connect failed url={websocketUrl} error={exception.GetType().Name}: {exception.Message}");
        }
        finally
        {
            isConnecting = false;
        }
    }

    private async Task SendVrConnectedMessage()
    {
        var message = JsonUtility.ToJson(new VrConnectedMessage { vr_connected = true });
        await SendOpenText(message);
    }

    private async Task SendTextSafe(string message)
    {
        if (websocket?.IsOpen != true)
        {
            pendingMessage = message;
            QuestDebug.Warn($"WebSocket not open; queue/reconnect state={(websocket != null ? websocket.State.ToString() : "null")} message={message}");
            await ConnectWebSocket();
            await FlushPendingMessage();
            return;
        }

        await SendOpenText(message);
    }

    private async Task FlushPendingMessage()
    {
        if (isFlushingPendingMessage || string.IsNullOrEmpty(pendingMessage) || websocket?.IsOpen != true)
        {
            return;
        }

        isFlushingPendingMessage = true;
        var message = pendingMessage;
        pendingMessage = null;

        try
        {
            await SendOpenText(message);
        }
        finally
        {
            isFlushingPendingMessage = false;
        }
    }

    private async Task SendOpenText(string message)
    {
        try
        {
            await websocket.SendTextAsync(message);
            sentMessageCount++;
            if (Time.unscaledTime >= nextSendLogTime)
            {
                nextSendLogTime = Time.unscaledTime + 1f;
                QuestDebug.Log($"WebSocket sent count={sentMessageCount} bytes={message.Length} state={websocket.State} payload={message}");
            }
        }
        catch (Exception exception)
        {
            failedSendCount++;
            QuestDebug.Warn($"WebSocket send failed count={failedSendCount} error={exception.GetType().Name}: {exception.Message} payload={message}");
        }
    }

    private string BuildPoseMessage()
    {
        GetRightControllerCodebasePose(out var position, out var rotation);

        // Buttons are sent as held state, not one-shot pulses: a dropped frame
        // cannot lose a press, and the server's rising-edge detection still
        // toggles exactly once per physical press.
        return string.Join(",",
            FormatFloat(position.x),
            FormatFloat(position.y),
            FormatFloat(position.z),
            FormatFloat(rotation.x),
            FormatFloat(rotation.y),
            FormatFloat(rotation.z),
            FormatFloat(rotation.w),
            isTrackingTriggerHeld ? "1" : "0",
            isGripperTriggerHeld ? "1" : "0",
            isAButtonHeld ? "1" : "0") + "\n";
    }

    private static string FormatFloat(float value)
    {
        // F5 keeps ~0.01 mm position resolution; F3 quantised to 1 mm and made
        // slow motion visibly stair-stepped on the robot.
        return value.ToString("F5", CultureInfo.InvariantCulture);
    }

    private static float GetRightIndexTrigger()
    {
        return OVRInput.Get(OVRInput.Axis1D.PrimaryIndexTrigger, OVRInput.Controller.RTouch);
    }

    private static float GetLeftIndexTrigger()
    {
        return OVRInput.Get(OVRInput.Axis1D.PrimaryIndexTrigger, OVRInput.Controller.LTouch);
    }

    private void GetRightControllerWorldPose(out Vector3 position, out Quaternion rotation)
    {
        if (rightControllerAnchor != null)
        {
            position = rightControllerAnchor.position;
            rotation = rightControllerAnchor.rotation;
            return;
        }

        var localPosition = OVRInput.GetLocalControllerPosition(OVRInput.Controller.RTouch);
        var localRotation = OVRInput.GetLocalControllerRotation(OVRInput.Controller.RTouch);

        if (trackingSpace != null)
        {
            position = trackingSpace.TransformPoint(localPosition);
            rotation = trackingSpace.rotation * localRotation;
            return;
        }

        position = localPosition;
        rotation = localRotation;
    }

    private void GetRightControllerCodebasePose(out Vector3 position, out Quaternion rotation)
    {
        if (useLocalControllerPose)
        {
            position = OVRInput.GetLocalControllerPosition(OVRInput.Controller.RTouch);
            rotation = OVRInput.GetLocalControllerRotation(OVRInput.Controller.RTouch);
        }
        else
        {
            GetRightControllerWorldPose(out position, out rotation);
        }

        position = new Vector3(position.z, -position.x, position.y);
        rotation = new Quaternion(rotation.z, -rotation.x, rotation.y, -rotation.w);
    }

    private void OnWebSocketMessageReceived(string message)
    {
        QuestDebug.Log($"WebSocket received payload={message}");

        foreach (var line in message.Split('\n'))
        {
            var trimmed = line.Trim();
            if (trimmed.Length == 0 || trimmed[0] != '{')
            {
                continue;
            }

            try
            {
                var status = JsonUtility.FromJson<VrRobotStatus>(trimmed);
                if (string.IsNullOrEmpty(status.vr) && string.IsNullOrEmpty(status.robot))
                {
                    continue;
                }

                VrOnline = status.vr == "on";
                RobotOnline = status.robot == "on";
                QuestDebug.Log($"WebSocket vr/robot status vr={status.vr} robot={status.robot}");
            }
            catch (Exception exception)
            {
                QuestDebug.Warn($"WebSocket vr/robot status parse failed error={exception.GetType().Name}: {exception.Message} payload={trimmed}");
            }
        }
    }

    private async void OnApplicationQuit()
    {
        await CloseWebSocket();
    }

    private async void OnDestroy()
    {
        if (OVRManager.display != null)
        {
            OVRManager.display.RecenteredPose -= OnRecenteredPose;
        }

        await CloseWebSocket();
    }

    private async Task CloseWebSocket()
    {
        if (isClosingWebSocket)
        {
            QuestDebug.Log("CloseWebSocket skip already closing");
            return;
        }

        if (websocket == null)
        {
            QuestDebug.Log("CloseWebSocket skip websocket=null");
            return;
        }

        isClosingWebSocket = true;

        try
        {
            if (websocket.State == QuestWebSocketState.Open || websocket.State == QuestWebSocketState.Connecting)
            {
                QuestDebug.Log($"CloseWebSocket closing state={websocket.State}");
                await websocket.CloseAsync();
            }

            websocket = null;
            QuestDebug.Log($"CloseWebSocket done sent={sentMessageCount} failed={failedSendCount}");
        }
        finally
        {
            isClosingWebSocket = false;
        }
    }
}
