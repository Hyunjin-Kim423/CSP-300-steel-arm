using System;
using UnityEngine;

// All user settings of the app, saved on the headset (PlayerPrefs) so they survive restarts.
//
//   AppSettings.Current         the values
//   AppSettings.NotifyChanged() call after changing a value: saves it and tells everyone (Changed event)
//   AppSettings.Changed         components that use a setting listen to this and apply the new value right away
[Serializable]
public class AppSettings
{
    public enum Language { Korean, English }
    public enum ColorScheme { GreenRed, BlueOrange }
    public enum ObjectStyle { Silhouette, Cube, Box }   // silhouette / 3D bounding cube / flat bounding box
    public enum OutlineWidth { Thin, Normal, Thick }

    // ----- Scan -----
    public bool silhouette = true;              // false = bounding boxes
    public bool replaceOnlyInView = true;       // a new scan replaces only what is in view
    public bool scanWave = true;
    public float waveIntensity = 0.8f;          // 0..1

    // ----- Menu -----
    public float menuYawAngle = 30f;            // degrees the object menu follows the gaze sideways
    public float menuPitchAngle = 15f;          // degrees up / down
    public float menuDistance = 0.55f;          // meters from the player (the thumbstick changes it too)
    public bool menuMirror = true;              // action buttons on the side away from the object

    // ----- Display -----
    public ColorScheme colorScheme = ColorScheme.GreenRed;
    public float fillAlpha = 0.35f;             // 0..1
    public OutlineWidth outlineWidth = OutlineWidth.Normal;
    public bool showLabel = false;              // "cup 0.87" label when a menu opens

    // ----- Language -----
    public Language language = Language.English;

    // ----- View (wrist menu) -----
    public bool liveScan = true;                // true: objects follow continuously, false: A / X scans once
    public ObjectStyle objectStyle = ObjectStyle.Silhouette;

    // ----- Accessibility (wrist menu) -----
    public bool debugHud = false;               // ".bat log console": the PC dashboard's status table in view
    public bool showLog = false;                // "YOLO log console": the app's [steelarm] log lines in view
    public bool gizmoRobotBase = false;         // gizmo: where the robot base is after LOCK
    public bool gizmoTarget = false;            // gizmo: the point sent to the robot for the selected object
                                                // (one "Gizmos" switch sets both)
    public bool surfacePing = true;             // selecting an empty spot drops a ping on the real surface there

    // ----- Action menu sizes (the separate "Action menu tuning" window; canvas units / degrees) -----
    public float amInner = 150f;                // inner radius of the ring
    public float amThickness = 100f;            // ring thickness (room for the labels)
    public float amBaseArc = 135f;              // arc of the actions for up to 3 of them
    public float amArcPerAction = 12f;          // + this for each action past 3 (never past the bottom vertical)
    public float amGap = 1.6f;                  // between actions (2 x between common and own actions)
    public float amCancelGap = 6f;              // between the cancel button and the first action
    public float amHoverHold = 2f;              // a hovered action's target is this much larger (no flicker at borders)
    public float amPop = 8f;                    // how far a hovered action pops out
    public float amTextSize = 18f;
    public float amScale = 1f;                  // whole menu size
    public float amBorder = 4.5f;               // segment border width
    public float amCorner = 12f;                // segment corner radius
    public float amDepth = 18f;                 // how far behind the segments their back plates are

    public static void ResetActionMenuSizes()
    {
        var d = new AppSettings();
        AppSettings s = Current;
        s.amInner = d.amInner; s.amThickness = d.amThickness; s.amBaseArc = d.amBaseArc; s.amArcPerAction = d.amArcPerAction;
        s.amGap = d.amGap; s.amCancelGap = d.amCancelGap; s.amHoverHold = d.amHoverHold; s.amPop = d.amPop;
        s.amTextSize = d.amTextSize; s.amScale = d.amScale;
        s.amBorder = d.amBorder; s.amCorner = d.amCorner; s.amDepth = d.amDepth;
        NotifyChanged();
    }

    // ----- Not in the menu (kept for the code that reads them) -----
    public bool useTracking = true;
    public bool logScanStats = true;            // console: YOLO object statistics every few seconds
    public bool logSelection = true;            // console: selected object sent to the robot

    // ---------- derived values ----------

    public Color RegisteredColor => colorScheme == ColorScheme.GreenRed ? Hex(0x4ADE80) : Hex(0x60A5FA);
    public Color UnregisteredColor => colorScheme == ColorScheme.GreenRed ? Hex(0xF87171) : Hex(0xFB923C);

    public float OutlineWidthMeters => outlineWidth == OutlineWidth.Thin ? 0.0025f
        : outlineWidth == OutlineWidth.Thick ? 0.006f : 0.004f;

    static Color Hex(int rgb) => new Color(((rgb >> 16) & 0xFF) / 255f, ((rgb >> 8) & 0xFF) / 255f, (rgb & 0xFF) / 255f, 1f);

    // ---------- storage ----------

    const string PrefsKey = "SteelArm.Settings";
    static AppSettings s_Current;

    public static event Action Changed;

    public static AppSettings Current
    {
        get
        {
            if (s_Current == null)
                Load();
            return s_Current;
        }
    }

    static void Load()
    {
        string json = PlayerPrefs.GetString(PrefsKey, "");
        s_Current = null;
        if (!string.IsNullOrEmpty(json))
        {
            try { s_Current = JsonUtility.FromJson<AppSettings>(json); }
            catch (Exception e) { Debug.LogWarning("[steelarm] Saved settings could not be read; using defaults. " + e.Message); }
        }
        if (s_Current == null)
            s_Current = new AppSettings();
    }

    public static void Save()
    {
        PlayerPrefs.SetString(PrefsKey, JsonUtility.ToJson(Current));
        PlayerPrefs.Save();
    }

    // Call after changing values. save = false while a slider is being dragged (Save() runs when the menu closes).
    public static void NotifyChanged(bool save = true)
    {
        if (save)
            Save();
        Changed?.Invoke();
    }

    public static void ResetToDefaults()
    {
        s_Current = new AppSettings();
        NotifyChanged();
    }
}
