using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;

// TEST: sends the position of the selected object (or of the surface ping) to ROS, so the robot arm can point at it.
// One target at a time: selecting an object clears the ping, a ping clears the object (YoloBoxVisualizer).
//
// - Select an object with the trigger (the menu still opens as before). Its center is sent to
//   /quest/selected_object (PointStamped, frame quest_world) 10 times a second while it stays selected.
// - Selecting empty space, or the object disappearing, stops sending.
// - The object keeps its last world position between YOLO results (the tracker anchors it in the world),
//   so slow scans do not stop the stream; only losing the object does.
//
// Not placed in any scene: it creates itself at start (see Create). Set Enabled = false to turn it off.
public class SelectedObjectPublisher : MonoBehaviour
{
    public static bool Enabled = true;
    const string Topic = "/quest/selected_object";
    const float RateHz = 10f;
    static readonly DateTime k_UnixEpoch = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);

    ROSConnection ros;
    ObjectCube selected;
    float timer;

    // The object being sent right now (null = none). Used by DebugHud.
    public static ObjectCube Selected { get; private set; }
    // The surface ping being sent right now (when there is no selected object).
    public static bool HasPing { get; private set; }
    public static Vector3 PingPoint { get; private set; }

    // The point being sent (object center or ping), in Unity world. False when nothing is sent.
    public static bool TryGetTarget(out Vector3 point)
    {
        if (Selected != null && !Selected.Dying)
        {
            point = Selected.center;
            return true;
        }
        point = PingPoint;
        return HasPing;
    }

    public static void SetPing(Vector3 point)
    {
        PingPoint = point;
        HasPing = true;
        if (s_Instance != null)
            s_Instance.timer = 1f; // send at once
        if (AppSettings.Current.logSelection)
            Debug.Log($"[steelarm] Surface ping at {point} (Unity world): sent to the robot");
    }

    public static void ClearPing()
    {
        if (HasPing && AppSettings.Current.logSelection)
            Debug.Log("[steelarm] Surface ping cleared: stopped sending");
        HasPing = false;
    }

    static SelectedObjectPublisher s_Instance;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Create()
    {
        if (!Enabled || FindAnyObjectByType<SelectedObjectPublisher>() != null) return;
        var go = new GameObject(nameof(SelectedObjectPublisher));
        DontDestroyOnLoad(go);
        go.AddComponent<SelectedObjectPublisher>();
    }

    void OnEnable()
    {
        s_Instance = this;
        YoloBoxVisualizer.ObjectSelected += OnSelected;
    }
    void OnDisable() => YoloBoxVisualizer.ObjectSelected -= OnSelected;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PointStampedMsg>(Topic);
    }

    void OnSelected(ObjectCube cube)
    {
        selected = Selected = cube;
        HasPing = false;        // any select click replaces the ping (a new ping is set right after, if any)
        timer = 1f; // send at once
        if (AppSettings.Current.logSelection)
            Debug.Log(cube != null
                ? $"[steelarm] Selected {cube.className} #{cube.serial} at {cube.center} (Unity world): sent to the robot"
                : "[steelarm] Selection cleared");
    }

    void Update()
    {
        if (ros == null) return;
        if (selected != null && selected.Dying)
        {
            if (AppSettings.Current.logSelection)
                Debug.Log($"[steelarm] Selected {selected.className} #{selected.serial} lost: stopped sending");
            selected = Selected = null;
        }
        if (!TryGetTarget(out Vector3 p)) return;
        timer += Time.deltaTime;
        if (timer < 1f / RateHz) return;
        timer = 0f;

        // Same conversion as the head pose (CameraImagePublisher.UnityWorldCameraToRos):
        // Unity world (right, up, forward) -> ROS quest_world (forward, left, up).
        long ticks = (DateTime.UtcNow - k_UnixEpoch).Ticks;
        ros.Publish(Topic, new PointStampedMsg
        {
            header = new HeaderMsg
            {
                stamp = new TimeMsg((int)(ticks / TimeSpan.TicksPerSecond), (uint)(ticks % TimeSpan.TicksPerSecond * 100)),
                frame_id = "quest_world"
            },
            point = new PointMsg(p.z, -p.x, p.y)
        });
    }
}
