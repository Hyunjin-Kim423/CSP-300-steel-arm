using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.XR.CoreUtils;
using RosMessageTypes.Yolo;
using UnityEngine.XR.Interaction.Toolkit.Interactors;

// Shows the objects YOLO finds in the passthrough camera image as silhouettes fixed in the world, and lets the user
// pick one with a controller (the trigger opens its menu).
//
//   Live mode   camera frames are sent continuously; the objects follow the real ones.
//   Scan mode   A / X sends one camera frame; its objects stay where they were found until the next scan.
// The mode is a setting (wrist menu > View > Scan mode, AppSettings.liveScan) and can be switched while running.
// Scan mode still streams camera frames until the PC dashboard reports LOCK: the AprilTag alignment needs them.
// Only the scan frame's YOLO result is used in scan mode, so the extra frames change nothing on screen.
//
// This component only connects the parts and holds the settings. The work is done in (Assets/Scripts/YoloVisualizer):
//   CameraImagePublisher   sends camera frames to YOLO and remembers the camera pose of each
//   ObjectTracker          YOLO results -> list of objects (matching, creating, removing)
//   DepthMeasurer          where a result is in the world (depth rays)
//   ObjectCube             one object: its box in the world, and how its silhouette is animated
//   ObjectSilhouette       draws one object's outline and fill
//   MaskGrid               averages an object's masks and traces the outline
//   MaskOutline            YOLO mask point list -> separate regions
//   Polygon2D              point-in-polygon, fill triangulation
//   ScanFrame              image position <-> world position for one camera frame
//   OneEuroFilter3         position smoothing
//   ControllerInput        buttons, aim ray, "is this hand on the UI?"
//   UserHandFilter         ignores "person" results that are the user's own hand / arm
//   PingMarker             the yellow surface ping (select an empty spot; wrist menu > Accessibility > Surface ping)
//   ScanWaveEffect         the wave played while scanning
//
// Values that rarely need changing are constants at the top of the class that uses them.
[RequireComponent(typeof(CameraImagePublisher))]
public class YoloBoxVisualizer : MonoBehaviour
{
    // ===================== Inspector =====================

    [Tooltip("Set from the settings (wrist menu > View > Scan mode) at start and whenever it changes. " +
             "On: camera frames are sent continuously and the objects follow the real ones. Off: A / X scans once.")]
    public bool liveMode = true;
    [Tooltip("YOLO results topic.")]
    public string topicName = "/yolo/detections";

    [Header("YOLO confidence")]
    [Tooltip("A NEW object needs a YOLO score of at least this. The YOLO node's own threshold must be at or below Keep Score.")]
    [Range(0f, 1f)] public float createScore = 0.5f;
    [Tooltip("An object already shown is kept by results down to this score, so it does not flicker when YOLO is unsure.")]
    [Range(0f, 1f)] public float keepScore = 0.3f;

    [Header("Tracking")]
    [Tooltip("Live: an object that is in view but not found in this many results in a row is removed.")]
    public int lostMisses = 4;
    [Tooltip("Measured moves smaller than this (meters) are ignored, so a resting object stays perfectly still.")]
    public float deadband = 0.02f;
    [Tooltip("Position smoothing while an object is nearly still (Hz). Lower = steadier, more lag.")]
    public float minCutoff = 0.5f;

    [Header("Silhouette")]
    [Tooltip("Seconds the outline takes to follow a change while the object rests. Higher = calmer, slower to adapt when you walk around it.")]
    public float shapeTimeConstant = 0.8f;
    [Tooltip("Rounds off the outline (0 = off). Higher values can erase thin parts such as chair legs.")]
    [Range(0, 4)] public int outlineBlur = 1;

    [Header("Look")]
    public Color outlineColor = Color.white;
    [Tooltip("Pointed object that is listed in yolo_dectection_list.json (it has robot actions).")]
    public Color boxColor = Color.green;
    [Tooltip("Pointed object that is NOT in yolo_dectection_list.json.")]
    public Color unregisteredColor = Color.red;
    [Tooltip("Outline width in meters.")]
    public float lineWidth = 0.004f;
    [Tooltip("Objects fade in when they appear and out when they are removed (seconds; 0 = off).")]
    public float fadeDuration = 0.2f;

    [Header("Debug")]
    [Tooltip("Log objects appearing / jumping / disappearing, and a summary every 5 s (results, depth rays).")]
    public bool debugLog = true;

    // ===================== Constants =====================

    const float FillAlpha = 0.2f;              // opacity of the pointed object's fill
    const float SoftLineWidthScale = 1.8f;     // soft-edged lines look thinner, so they are drawn this much wider
    const float ClearWhenSilent = 3f;          // live: all objects are removed after this long without YOLO results
    const float ScanCooldown = 0.4f;           // scan presses closer together than this are ignored
    const float WaveInterval = 1.2f;           // while a scan result is awaited, another wave every this long
    const float ScanResultTimeout = 5f;        // stop waiting for a scan result after this long
    const float StatsInterval = 5f;

    // ===================== State =====================

    public static YoloBoxVisualizer Instance { get; private set; }
    // Fired on every select click with the object under the ray (null = empty space). Used by SelectedObjectPublisher.
    public static event System.Action<ObjectCube> ObjectSelected;

    // Shown in the settings menu (Advanced): where the results come from, and the latest one.
    public string ResultSourceDescription
        => !subscribed ? Loc.T("status.notStarted") : Loc.F(liveMode ? "status.detectionTopic" : "status.scanTopic", topicName);
    public float LastResultTime => lastResultTime;   // Time.time of the latest YOLO result (< 0: none yet)
    public int LastResultCount { get; private set; }

    CameraImagePublisher publisher;
    DepthMeasurer depth;
    ObjectTracker tracker;
    XROrigin xrOrigin;
    ControllerInput[] controllers;
    UserHandFilter handFilter;
    PingMarker ping;
    PingReticle[] reticles;     // one per hand: where a ping would land
    Material registeredFill;
    Material unregisteredFill;
    ObjectCube hovered;
    bool subscribed;
    float lastResultTime = -1f;

    // Scan mode
    ScanWaveEffect wave;
    long handledScanTicks = -1;
    float lastScanPress = float.NegativeInfinity;
    float scanPendingSince = -1f;   // < 0: no scan result expected
    float lastWaveTime;

    // Stats log
    int resultCount;
    float statsSince;

    // ===================== Unity lifecycle =====================

    void Awake()
    {
        if (Instance == null)
            Instance = this;
        else
            Destroy(this);
    }

    void Start()
    {
        publisher = GetComponent<CameraImagePublisher>();
        xrOrigin = FindAnyObjectByType<XROrigin>();
        handFilter = new UserHandFilter();
        controllers = new[]
        {
            new ControllerInput("RightHand", InteractorHandedness.Right),
            new ControllerInput("LeftHand", InteractorHandedness.Left)
        };

        Shader shader = Shader.Find("Sprites/Default");
        var lineMaterial = new Material(shader) { mainTexture = CreateSoftLineTexture() };
        registeredFill = new Material(shader) { color = WithAlpha(boxColor, FillAlpha) };
        unregisteredFill = new Material(shader) { color = WithAlpha(unregisteredColor, FillAlpha) };

        depth = new DepthMeasurer(gameObject);
        tracker = new ObjectTracker(this, depth, lineMaterial);
        ping = new PingMarker(lineMaterial);
        reticles = new[] { new PingReticle(lineMaterial, "PingReticle R"), new PingReticle(lineMaterial, "PingReticle L") };

        statsSince = Time.time;
        ApplyScanMode(force: true);
        AppSettings.Changed += OnSettingsChanged;
    }

    void OnSettingsChanged() => ApplyScanMode(force: false);

    // Live <-> scan. The objects of the old mode are removed (scan objects don't follow, live ones would freeze).
    void ApplyScanMode(bool force)
    {
        bool live = AppSettings.Current.liveScan;
        if (!force && live == liveMode)
            return;
        liveMode = live;
        publisher.continuousPublish = live; // scan mode: frames are only sent on request
        if (!live && wave == null && !TryGetComponent(out wave))
            wave = gameObject.AddComponent<ScanWaveEffect>();
        scanPendingSince = -1f;
        if (!force)
        {
            if (ObjectMenuGenerator._instance != null)
                ObjectMenuGenerator._instance.CloseCurrent();
            hovered?.SetHighlight(false, outlineColor);
            hovered = null;
            tracker.RemoveAll();
        }
        Debug.Log("[steelarm] YOLO objects: " + (liveMode ? "live mode" : "scan mode (A / X)"));
    }

    void OnDestroy()
    {
        AppSettings.Changed -= OnSettingsChanged;
        handFilter?.Dispose();
        ping?.Destroy();
        if (reticles != null)
            foreach (var r in reticles)
                r.Destroy();
        if (controllers == null)
            return;
        foreach (var controller in controllers)
            controller.Dispose();
    }

    // True once the PC dashboard reports the AprilTag LOCK (from /steelarm/status; stays true if the status stops).
    static bool RobotLocked => DebugHud.Latest != null && DebugHud.Latest.lock_state == "OK";

    void Update()
    {
        handFilter.Record(xrOrigin);   // where the user's hands are now (to recognize them in later results)
        bool stream = liveMode || !RobotLocked;
        if (publisher.continuousPublish != stream)
        {
            publisher.continuousPublish = stream;
            if (!liveMode)
                Debug.Log(stream ? "[steelarm] Scan mode: camera frames keep streaming until LOCK (the AprilTag needs them)"
                                 : "[steelarm] Scan mode: LOCKED, camera frames are now sent only on A / X");
        }

        if (liveMode)
            ClearIfSilent();
        else
            UpdateScanInput();

        Camera cam = Camera.main;
        Vector3 head = cam != null ? cam.transform.position : Vector3.zero;
        tracker.Animate(Time.time, Time.deltaTime, head, outlineColor, lineWidth * SoftLineWidthScale, fadeDuration);
        if (!AppSettings.Current.surfacePing && ping.Visible)
        {
            ping.Hide();                            // ping turned off: stop sending; the arm goes back after
            SelectedObjectPublisher.ClearPing();    // return_after_s (2 s in the object modes)
        }
        ping.Animate(Time.time, head);

        UpdateHover();
        foreach (var controller in controllers)
        {
            if (controller.SelectPressed && !controller.IsPointingAtUI())
                Select(controller.AimRay(xrOrigin));
        }

        LogStats();
    }

    // ===================== YOLO results =====================

    // Called once at start (StartWithControllerButton, or the CoachingUI Start button). Extra calls are ignored.
    public void SubscribeROS()
    {
        if (subscribed)
            return;
        subscribed = true;
        ROSConnection.GetOrCreateInstance().Subscribe<DetectionArrayMsg>(topicName, OnDetections);
    }

    void OnDetections(DetectionArrayMsg msg)
    {
        if (tracker == null)
            return; // not started yet
        bool scan = !liveMode;
        if (scan)
        {
            // Only the result of the latest scan frame is used (other frames and duplicates are ignored).
            if (!publisher.IsScanFrame(msg.header.stamp, out long ticks) || ticks == handledScanTicks)
                return;
            handledScanTicks = ticks;
            scanPendingSince = -1f;
            // Each scan starts over: every earlier object is removed (fades out), only this scan's objects are drawn.
            // There is no "clear" button, so a wrong object from a scan would otherwise stay until it is in view again.
            tracker.RemoveAll();
        }
        lastResultTime = Time.time;
        LastResultCount = msg.detections.Length;
        resultCount++;

        // The camera pose of the image this result belongs to (not remembered any more if the result is very late).
        if (!publisher.CameraAccess.IsPlaying || !publisher.TryGetFrame(msg.header.stamp, out var info))
            return;
        var frame = new ScanFrame(publisher.CameraAccess, info.cameraPose, info.imageSize);
        long frameTicks = msg.header.stamp.sec * System.TimeSpan.TicksPerSecond + msg.header.stamp.nanosec / 100;
        DetectionMsg[] detections = handFilter.Filter(msg.detections, frame, frameTicks);
        tracker.Process(detections, frame, scan, info.angularSpeed, Time.time);

        if (scan)
            Debug.Log($"[steelarm] Scan: {detections.Length} result(s), {tracker.VisibleCount} object(s) shown");
    }

    // Live: results stopped coming (YOLO node down?), so the objects on screen are stale.
    void ClearIfSilent()
    {
        if (tracker.Count == 0 || lastResultTime < 0f || Time.time - lastResultTime < ClearWhenSilent)
            return;
        Debug.LogWarning($"[steelarm] No YOLO results for {ClearWhenSilent:0.#} s; removing all objects. Is the YOLO node running?");
        tracker.RemoveAll();
    }

    // ===================== Scan mode =====================

    void UpdateScanInput()
    {
        foreach (var controller in controllers)
        {
            if (controller.ScanPressed)
            {
                RequestScan();
                break;
            }
        }

        // The result is still on its way: another wave now and then shows that the scan is running.
        if (scanPendingSince < 0f)
            return;
        if (Time.time - scanPendingSince > ScanResultTimeout)
        {
            scanPendingSince = -1f;
            Debug.LogWarning("[steelarm] No scan result arrived. Is the YOLO node running?");
        }
        else if (Time.time - lastWaveTime > WaveInterval)
        {
            PlayWave();
        }
    }

    // "Clear objects" on the wrist menu (View tab): removes every scanned object (they fade out), closes the
    // object menu and lets go of the selected object. In live mode, objects still in view come back with the
    // next results.
    public void ClearAll()
    {
        if (ObjectMenuGenerator._instance != null)
            ObjectMenuGenerator._instance.CloseCurrent();
        hovered?.SetHighlight(false, outlineColor);
        hovered = null;
        ObjectSelected?.Invoke(null);
        tracker.RemoveAll();
        Debug.Log("[steelarm] Objects cleared from the wrist menu.");
    }

    // Scan button on the wrist menu (scan mode; with hand tracking there is no A / X).
    public void ScanFromMenu()
    {
        if (!liveMode)
            RequestScan();
    }

    void RequestScan()
    {
        if (Time.time - lastScanPress < ScanCooldown)
            return;
        lastScanPress = Time.time;

        // The open menu belongs to the old scan; its object may be replaced.
        if (ObjectMenuGenerator._instance != null)
            ObjectMenuGenerator._instance.CloseCurrent();

        if (!publisher.RequestScan())
        {
            Debug.LogWarning("[steelarm] Scan ignored: the passthrough camera is not running yet.");
            return;
        }
        Debug.Log("[steelarm] Scan requested");
        scanPendingSince = Time.time;
        PlayWave();
    }

    void PlayWave()
    {
        lastWaveTime = Time.time;
        Camera cam = Camera.main;
        if (wave != null && cam != null)
            wave.Play(cam.transform.position);
    }

    // ===================== Pointing and selecting =====================

    // Highlights the object either controller points at (nearest hit wins). A hand whose XRI ray is on the UI
    // (e.g. the object menu) is ignored, so the object behind the menu is not highlighted.
    void UpdateHover()
    {
        ObjectCube pointed = null;
        float nearest = float.MaxValue;
        bool pingOn = AppSettings.Current.surfacePing;
        for (int i = 0; i < controllers.Length; i++)
        {
            var controller = controllers[i];
            if (!controller.IsTracked || controller.IsPointingAtUI())
            {
                reticles[i].Hide();
                continue;
            }
            Ray ray = controller.AimRay(xrOrigin);
            ObjectCube hit = tracker.FindPointed(ray, out float distance);
            if (hit != null && distance < nearest)
            {
                pointed = hit;
                nearest = distance;
            }
            // Aiming dot on the empty surface this hand points at (where a ping would land).
            if (hit == null && pingOn && depth.RaycastSurface(ray, out Vector3 point, out Vector3 normal))
                reticles[i].Show(point, normal);
            else
                reticles[i].Hide();
        }
        if (pointed == hovered)
            return;
        hovered?.SetHighlight(false, outlineColor);
        hovered = pointed;
        hovered?.SetHighlight(true, ColorFor(hovered), hovered.registered ? registeredFill : unregisteredFill);
    }

    void Select(Ray ray)
    {
        ObjectCube pointed = tracker.FindPointed(ray, out _);
        ObjectSelected?.Invoke(pointed);
        if (pointed != null)
        {
            ping.Hide();       // one target at a time: the object replaces the ping
            if (ObjectMenuGenerator._instance != null)
                ObjectMenuGenerator._instance.Open(MenuTarget.From(pointed, ColorFor(pointed)));
            return;
        }
        // Empty spot: the selected object is let go (ObjectSelected(null) above), so its menu closes too;
        // with the surface ping on, a ping lands where the ray meets a real surface (depth).
        if (ObjectMenuGenerator._instance != null)
            ObjectMenuGenerator._instance.CloseCurrent();
        ping.Hide();
        if (AppSettings.Current.surfacePing && depth.RaycastSurface(ray, out Vector3 point, out Vector3 normal))
        {
            ping.Place(point, normal, Time.time);
            SelectedObjectPublisher.SetPing(point);   // the arm points at it, like at a selected object
        }
    }

    Color ColorFor(ObjectCube cube) => cube.registered ? boxColor : unregisteredColor;

    // ===================== Helpers =====================

    static Color WithAlpha(Color c, float a) => new Color(c.r, c.g, c.b, a);

    // White line texture whose edges (across the line) fade out: a solid core, then a smooth falloff.
    static Texture2D CreateSoftLineTexture()
    {
        const int height = 32;
        var texture = new Texture2D(2, height, TextureFormat.RGBA32, false)
        {
            wrapMode = TextureWrapMode.Clamp,
            filterMode = FilterMode.Bilinear,
            name = "SoftLine"
        };
        for (int y = 0; y < height; y++)
        {
            float across = Mathf.Abs((y + 0.5f) / height * 2f - 1f); // 0 at the center of the line, 1 at its edge
            var color = new Color(1f, 1f, 1f, 1f - Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(0.35f, 1f, across)));
            texture.SetPixel(0, y, color);
            texture.SetPixel(1, y, color);
        }
        texture.Apply();
        return texture;
    }

    // Every StatsInterval seconds: how many objects, results and depth rays (to check the cost).
    void LogStats()
    {
        float seconds = Time.time - statsSince;
        if (seconds < StatsInterval)
            return;
        if (debugLog)
        {
            int shown = tracker.VisibleCount;
            Debug.Log($"[steelarm] objects: {shown} shown, {tracker.Count - shown} tentative | last {seconds:0} s: {resultCount} results, " +
                      $"{depth.measurements} measurements, {depth.rays} depth rays ({depth.rays / seconds:0} rays/s), " +
                      $"{tracker.cutOffResults} cut off by the image border, {tracker.duplicatesSkipped} duplicates skipped, " +
                      $"{handFilter.dropped} user's hand(s) ignored");
        }
        resultCount = depth.measurements = depth.rays = tracker.cutOffResults = tracker.duplicatesSkipped = handFilter.dropped = 0;
        statsSince = Time.time;
    }
}
