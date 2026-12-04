using System;
using System.Collections.Generic;
using RosMessageTypes.Yolo;
using Unity.XR.CoreUtils;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.XR.Hands;

// Drops YOLO "person" results that are the user's own hand / arm (e.g. the hand held up for the wrist menu).
//
// Depth is unreliable that close, so this uses what the headset tracks exactly: the hand joints (hand tracking)
// and the controller positions. Every frame those points are recorded with the time. For a result, the points
// from the moment its camera image was taken are projected into that image; a "person" result whose mask
// (or box, without masks) contains one of them is the user's hand, and is ignored.
// Only "person" results are checked: a cup held in the hand, or seen behind it, stays.
public class UserHandFilter : IDisposable
{
    const string PersonClass = "person";
    const float MaxDistance = 1.5f;          // only points this close to the camera (meters) count as the user's hands
    const int Capacity = 200;                // ~2 s of samples at 90 Hz
    const int MaxPoints = 16;
    static readonly DateTime k_UnixEpoch = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);
    static readonly XRHandJointID[] k_Joints =
    {
        XRHandJointID.Wrist, XRHandJointID.Palm, XRHandJointID.ThumbTip, XRHandJointID.IndexTip,
        XRHandJointID.MiddleTip, XRHandJointID.RingTip, XRHandJointID.LittleTip
    };

    struct Sample
    {
        public long ticks;                   // same clock as the camera frame stamps (UTC ticks since 1970)
        public int count;
        public Vector3[] points;             // world space
    }

    readonly Sample[] samples = new Sample[Capacity];
    int next, filled;
    readonly InputAction leftPosition, rightPosition, leftTracked, rightTracked;
    readonly List<XRHandSubsystem> handSubsystems = new List<XRHandSubsystem>();
    readonly List<DetectionMsg> kept = new List<DetectionMsg>();

    public int dropped;                      // results dropped since the last stats log (YoloBoxVisualizer resets it)
    float lastLogTime = -10f;

    public UserHandFilter()
    {
        for (int i = 0; i < Capacity; i++)
            samples[i].points = new Vector3[MaxPoints];
        leftPosition = new InputAction(binding: "<XRController>{LeftHand}/devicePosition");
        rightPosition = new InputAction(binding: "<XRController>{RightHand}/devicePosition");
        leftTracked = new InputAction(binding: "<XRController>{LeftHand}/isTracked");
        rightTracked = new InputAction(binding: "<XRController>{RightHand}/isTracked");
        leftPosition.Enable();
        rightPosition.Enable();
        leftTracked.Enable();
        rightTracked.Enable();
    }

    // Call every frame: remembers where the hands / controllers are now.
    public void Record(XROrigin origin)
    {
        if (origin == null)
            return;
        Transform trackingSpace = origin.CameraFloorOffsetObject.transform;
        ref Sample s = ref samples[next];
        s.ticks = (DateTime.UtcNow - k_UnixEpoch).Ticks;
        s.count = 0;

        if (leftTracked.ReadValue<float>() > 0.5f)
            s.points[s.count++] = trackingSpace.TransformPoint(leftPosition.ReadValue<Vector3>());
        if (rightTracked.ReadValue<float>() > 0.5f)
            s.points[s.count++] = trackingSpace.TransformPoint(rightPosition.ReadValue<Vector3>());

        if (handSubsystems.Count == 0)
            SubsystemManager.GetSubsystems(handSubsystems);
        foreach (XRHandSubsystem subsystem in handSubsystems)
        {
            if (subsystem == null || !subsystem.running)
                continue;
            AddHand(ref s, subsystem.leftHand, trackingSpace);
            AddHand(ref s, subsystem.rightHand, trackingSpace);
            break;
        }

        next = (next + 1) % Capacity;
        filled = Mathf.Min(filled + 1, Capacity);
    }

    static void AddHand(ref Sample s, XRHand hand, Transform trackingSpace)
    {
        if (!hand.isTracked)
            return;
        foreach (XRHandJointID id in k_Joints)
        {
            if (s.count >= MaxPoints)
                return;
            if (hand.GetJoint(id).TryGetPose(out Pose pose))
                s.points[s.count++] = trackingSpace.TransformPoint(pose.position);
        }
    }

    // The results without the user's own hands. frameTicks: the camera image's stamp (UTC ticks since 1970).
    public DetectionMsg[] Filter(DetectionMsg[] detections, ScanFrame frame, long frameTicks)
    {
        if (filled == 0 || detections == null || detections.Length == 0)
            return detections;
        int best = NearestSample(frameTicks);
        if (best < 0 || samples[best].count == 0)
            return detections;

        kept.Clear();
        bool any = false;
        foreach (DetectionMsg det in detections)
        {
            if (det.class_name == PersonClass && ContainsUserHand(det, frame, samples[best]))
            {
                any = true;
                dropped++;
                continue;
            }
            kept.Add(det);
        }
        if (!any)
            return detections;
        if (AppSettings.Current.logScanStats && Time.time - lastLogTime > 3f)
        {
            lastLogTime = Time.time;
            Debug.Log("[steelarm] Ignored a \"person\" result: the user's own hand / controller is inside it");
        }
        return kept.ToArray();
    }

    int NearestSample(long ticks)
    {
        int best = -1;
        long bestDiff = long.MaxValue;
        for (int i = 0; i < filled; i++)
        {
            long diff = Math.Abs(samples[i].ticks - ticks);
            if (diff < bestDiff)
            {
                bestDiff = diff;
                best = i;
            }
        }
        // More than half a second apart: the hands may be elsewhere now; better not to guess.
        return bestDiff <= TimeSpan.TicksPerSecond / 2 ? best : -1;
    }

    static bool ContainsUserHand(DetectionMsg det, ScanFrame frame, Sample s)
    {
        IReadOnlyList<List<Vector2>> regions = frame.MaskRegions(det);
        Rect box = frame.BoxRect(det);
        for (int i = 0; i < s.count; i++)
        {
            Vector3 p = s.points[i];
            if ((p - frame.CameraPosition).sqrMagnitude > MaxDistance * MaxDistance)
                continue;
            if (!frame.WorldToViewport(p, out Vector2 viewport) || !box.Contains(viewport))
                continue;
            if (regions.Count == 0)
                return true;                 // no mask (not a -seg model): the box decides
            foreach (List<Vector2> region in regions)
            {
                if (Polygon2D.Contains(region, viewport))
                    return true;
            }
        }
        return false;
    }

    public void Dispose()
    {
        leftPosition.Dispose();
        rightPosition.Dispose();
        leftTracked.Dispose();
        rightTracked.Dispose();
    }
}
