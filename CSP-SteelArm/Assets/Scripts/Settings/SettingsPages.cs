using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

// What the settings menus show: the tabs and their rows, in one place.
// Both the wrist panel (WristSettingsPanel, the one in use) and the old floating panel (SettingsMenu) draw these.
//
// To add a row: one line in the tab's list below (Info / Toggle / Choice), plus its texts in Loc.cs.
// Info rows are read again twice a second while shown. Toggles and choices change AppSettings and call NotifyChanged.
public static class SettingsPages
{
    public enum Kind { Info, Toggle, Choice, Button, Slider }

    public class Row
    {
        public Kind kind;
        public string labelKey;
        public string descriptionKey;     // optional
        public Func<string> value;        // Info
        public bool wide;                 // Info on a compact page: a taller row with more room for the value
        public bool tagGauge;             // Info: the AprilTag LOCK text + radial gauge (TagLockGauge) instead of text
        public Func<bool> getBool;        // Toggle
        public Action<bool> setBool;
        public string[] optionKeys;       // Choice
        public Func<int> getIndex;
        public Action<int> setIndex;
        public bool optionIcons;          // Choice: icon buttons in one row (SteelArmUIAssets.styleIcons), the chosen
                                          // option's name in the line under the label
        public float min, max, step;      // Slider
        public Func<float> getFloat;
        public Action<float> setFloat;
        public Func<float, string> format;
        public Action run;                // Button
        public Action sideRun;            // Button: a square trash-icon button on its right (e.g. Scan now | clear)
        public Func<bool> visible;        // optional: the row is shown only while this is true
    }

    public static bool IsVisible(Row row) => row.visible == null || row.visible();

    public class Page
    {
        public string titleKey;
        public int icon;                  // index into SteelArmUIAssets.tabIcons
        public bool compact;              // Info rows in one short line (caption left, value right)
        public Row[] rows;
    }

    static AppSettings S => AppSettings.Current;

    // Tab order = this order. icon: SteelArmUIAssets.tabIcons is 0 connection, 1 debug, 2 accessibility, 3 view.
    public static readonly Page[] All =
    {
        new Page
        {
            titleKey = "tab.view", icon = 3, rows = new[]
            {
                Choice("view.scan", "view.scan.desc", new[] { "opt.live", "opt.button" },
                    () => S.liveScan ? 0 : 1, v => S.liveScan = v == 0),
                // Scan mode: "Scan now" with a small clear (trash) button beside it; live mode: a full "Clear objects".
                new Row { kind = Kind.Button, labelKey = "view.scanNow", run = () => YoloBoxVisualizer.Instance?.ScanFromMenu(),
                          sideRun = () => YoloBoxVisualizer.Instance?.ClearAll(), visible = () => !S.liveScan },
                Button("view.clear", () => YoloBoxVisualizer.Instance?.ClearAll(), visible: () => S.liveScan),
                IconChoice("view.style", new[] { "opt.silhouette", "opt.cube", "opt.box" },
                    () => (int)S.objectStyle, v => S.objectStyle = (AppSettings.ObjectStyle)v),
                // The object (radial) menu's distance; the open menu moves at once. The thumbstick changes it too.
                Slider("view.menuDistance", 0.3f, 1.2f, 0.05f, () => S.menuDistance, v => S.menuDistance = v,
                    v => $"{v:0.00} m"),
            }
        },
        new Page
        {
            titleKey = "tab.accessibility", icon = 2, rows = new[]
            {
                Toggle("acc.batLog", "acc.batLog.desc", () => S.debugHud, v => S.debugHud = v),
                Toggle("acc.yoloLog", "acc.yoloLog.desc", () => S.showLog, v => S.showLog = v),
                Toggle("acc.gizmo", "acc.gizmo.desc", () => S.gizmoRobotBase && S.gizmoTarget,
                    v => S.gizmoRobotBase = S.gizmoTarget = v),
                Toggle("acc.ping", "acc.ping.desc", () => S.surfacePing, v => S.surfacePing = v),
            }
        },
        new Page
        {
            titleKey = "tab.debug", icon = 1, rows = new[]
            {
                Info("dbg.selected", SelectedText),
                Info("dbg.joints", JointsText),
                // Opens the manual control panel (dashboard modes 5 / 6 move the arm with it).
                Button("dbg.manual", () => WristDebugMenu.OpenManual()),
                // A separate floating window with the object action menu's sizes.
                Button("dbg.menuTuning", ActionMenuTuningWindow.Toggle),
            }
        },
        new Page
        {
            titleKey = "tab.connection", icon = 0, compact = true, rows = new[]
            {
                Info("conn.ros", RosState),
                Info("conn.address", RosAddress),
                Info("conn.quest", () => FromDashboard(s => s.quest_serial)),
                Info("conn.arm", () => FromDashboard(s => s.arm_hwid)),
                new Row { kind = Kind.Info, labelKey = "dbg.tag", value = () => "", wide = true, tagGauge = true },
                Button("conn.rescan", () => SendDashboardCommand("rescan_tag")),
            }
        },
    };

    // The separate "Action menu tuning" window (ActionMenuTuningWindow): the object action menu's sizes.
    public static readonly Page[] MenuTuning =
    {
        new Page
        {
            titleKey = "tune.shape", icon = -1, rows = new[]
            {
                Slider("tune.inner", 100f, 220f, 5f, () => S.amInner, v => S.amInner = v, Units),
                Slider("tune.thickness", 60f, 140f, 5f, () => S.amThickness, v => S.amThickness = v, Units),
                Slider("tune.baseArc", 90f, 160f, 5f, () => S.amBaseArc, v => S.amBaseArc = v, Degrees),
                Slider("tune.perAction", 0f, 20f, 1f, () => S.amArcPerAction, v => S.amArcPerAction = v, Degrees),
            }
        },
        new Page
        {
            titleKey = "tune.feel", icon = -1, rows = new[]
            {
                Slider("tune.gap", 0f, 4f, 0.2f, () => S.amGap, v => S.amGap = v, v => v.ToString("0.0") + "°"),
                Slider("tune.cancelGap", 2f, 16f, 1f, () => S.amCancelGap, v => S.amCancelGap = v, Degrees),
                Slider("tune.hold", 0f, 6f, 0.5f, () => S.amHoverHold, v => S.amHoverHold = v, v => v.ToString("0.0") + "°"),
                Slider("tune.pop", 0f, 16f, 1f, () => S.amPop, v => S.amPop = v, Units),
            }
        },
        new Page
        {
            titleKey = "tune.style", icon = -1, rows = new[]
            {
                Slider("tune.border", 1f, 9f, 0.5f, () => S.amBorder, v => S.amBorder = v, v => v.ToString("0.0")),
                Slider("tune.corner", 0f, 30f, 1f, () => S.amCorner, v => S.amCorner = v, Units),
                Slider("tune.depth", 0f, 40f, 1f, () => S.amDepth, v => S.amDepth = v, Units),
            }
        },
        new Page
        {
            titleKey = "tune.size", icon = -1, rows = new[]
            {
                Slider("tune.text", 14f, 26f, 1f, () => S.amTextSize, v => S.amTextSize = v, v => v.ToString("0")),
                Slider("tune.scale", 0.6f, 1.6f, 0.05f, () => S.amScale, v => S.amScale = v, v => v.ToString("0.00") + "x"),
                Button("tune.reset", AppSettings.ResetActionMenuSizes),
                Button("tune.close", ActionMenuTuningWindow.Toggle),
            }
        },
    };

    static string Units(float v) => v.ToString("0");
    static string Degrees(float v) => v.ToString("0") + "°";

    static Row Info(string label, Func<string> value, bool wide = false)
        => new Row { kind = Kind.Info, labelKey = label, value = value, wide = wide };

    static Row Toggle(string label, string description, Func<bool> get, Action<bool> set)
        => new Row { kind = Kind.Toggle, labelKey = label, descriptionKey = description, getBool = get, setBool = set };

    static Row Button(string label, Action run, Func<bool> visible = null)
        => new Row { kind = Kind.Button, labelKey = label, run = run, visible = visible };

    static Row IconChoice(string label, string[] options, Func<int> get, Action<int> set)
        => new Row { kind = Kind.Choice, labelKey = label, optionKeys = options, getIndex = get, setIndex = set, optionIcons = true };

    static Row Slider(string label, float min, float max, float step, Func<float> get, Action<float> set, Func<float, string> format)
        => new Row { kind = Kind.Slider, labelKey = label, min = min, max = max, step = step, getFloat = get, setFloat = set, format = format };

    static Row Choice(string label, string description, string[] options, Func<int> get, Action<int> set)
        => new Row { kind = Kind.Choice, labelKey = label, descriptionKey = description, optionKeys = options, getIndex = get, setIndex = set };

    // The value of an Info row; never throws.
    public static string SafeValue(Row row)
    {
        try { return row.value(); }
        catch (Exception e)
        {
            Debug.LogWarning("[steelarm] Settings value failed: " + e.Message);
            return "?";
        }
    }

    // ---------- dashboard commands ----------

    // tools/steelarm/dashboard.py listens on this topic (std_msgs/String, JSON {"cmd": "..."}).
    // "rescan_tag": AprilTag LOCK again (after the app reloaded and the old alignment no longer fits).
    const string CommandTopic = "/steelarm/command";
    static bool s_CommandRegistered;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetCommandTopic() => s_CommandRegistered = false;   // a new play session has a new ROSConnection

    // Called when the panel is built, so the publisher exists before the first button press.
    public static void RegisterCommandTopic()
    {
        if (s_CommandRegistered)
            return;
        ROSConnection.GetOrCreateInstance().RegisterPublisher<StringMsg>(CommandTopic);
        s_CommandRegistered = true;
    }

    static void SendDashboardCommand(string cmd)
    {
        RegisterCommandTopic();
        ROSConnection.GetOrCreateInstance().Publish(CommandTopic, new StringMsg("{\"cmd\": \"" + cmd + "\"}"));
        Debug.Log("[steelarm] dashboard command: " + cmd);
    }

    // ---------- live values ----------

    static string RosState()
    {
        ROSConnection ros = ROSConnection.GetOrCreateInstance();
        return !ros.HasConnectionThread ? Loc.T("status.notStarted")
            : ros.HasConnectionError ? Loc.T("status.error") : Loc.T("status.connected");
    }

    static string RosAddress()
    {
        ROSConnection ros = ROSConnection.GetOrCreateInstance();
        return $"{ros.RosIPAddress}:{ros.RosPort}";
    }

    // A value from the dashboard status (/steelarm/status), marked when it is old (no status for a few seconds).
    static string FromDashboard(Func<DebugHud.Status, string> get)
    {
        DebugHud.Status s = DebugHud.Latest;
        if (s == null)
            return Loc.T("status.noDashboard");
        string value = get(s);
        if (string.IsNullOrEmpty(value))
            value = Loc.T("status.unknown");
        return DebugHud.LatestFresh ? value : value + "  " + Loc.T("status.old");
    }

    static string Xyz(float x, float y, float z) => $"({x:0.00}, {y:0.00}, {z:0.00})";

    // Robot axes in the same colors as the robot gizmo (DebugHud): red = +x (user side), green = +y (robot's left),
    // blue = +z (up).
    const string AxisX = "#F75454", AxisY = "#4ADE80", AxisZ = "#61A6FA", Gray = "#9CA3AF";

    static string SelectedText()
    {
        ObjectCube sel = SelectedObjectPublisher.Selected;
        if (!SelectedObjectPublisher.TryGetTarget(out Vector3 c))
            return Loc.T("status.none");
        string name = sel != null && !sel.Dying ? $"{sel.className} #{sel.serial}" : Loc.T("dbg.ping");
        string arm = ArmFrame(c, out Vector3 b)
            ? $"<color={AxisX}>x {b.x:+0.00;-0.00}</color>  <color={AxisY}>y {b.y:+0.00;-0.00}</color>  " +
              $"<color={AxisZ}>z {b.z:+0.00;-0.00}</color> m"
            : $"<color={Gray}>{Loc.T("dbg.armNoLock")}</color>";
        return $"{name}  {arm}\n<size=75%><color={Gray}>world pos {Xyz(c.x, c.y, c.z)}</color></size>";
    }

    // A Unity world point in the robot frame (base_link), from the robot pose after LOCK (dashboard status).
    // This is where the point really is (the object node mirrors desk-side points only for the arm).
    static bool ArmFrame(Vector3 world, out Vector3 robot)
    {
        robot = default;
        DebugHud.Status s = DebugHud.Latest;
        if (s == null || !s.has_robot || s.robot_p == null || s.robot_p.Length != 3 || s.robot_ax == null
            || s.robot_ax.Length != 3 || s.robot_az == null || s.robot_az.Length != 3)
            return false;
        // Unity world (right, up, forward) -> ROS quest_world (forward, left, up), like the head pose.
        var p = new Vector3(world.z, -world.x, world.y);
        var o = new Vector3(s.robot_p[0], s.robot_p[1], s.robot_p[2]);
        var ax = new Vector3(s.robot_ax[0], s.robot_ax[1], s.robot_ax[2]).normalized;
        var az = new Vector3(s.robot_az[0], s.robot_az[1], s.robot_az[2]).normalized;
        Vector3 ay = Vector3.Cross(az, ax);     // right-handed: y = z x x
        Vector3 d = p - o;
        robot = new Vector3(Vector3.Dot(d, ax), Vector3.Dot(d, ay), Vector3.Dot(d, az));
        return true;
    }

    static string JointsText()
    {
        DebugHud.Status s = DebugHud.Latest;
        if (s == null)
            return Loc.T("status.noDashboard");
        if (s.joints_deg == null || s.joint_names == null || s.joints_deg.Length == 0 || s.joints_age < 0f)
            return Loc.T("dbg.joints.none");
        var parts = new List<string>();
        for (int i = 0; i < s.joints_deg.Length && i < s.joint_names.Length; i++)
        {
            // shoulder_pan -> pan, elbow_flex -> elbow, wrist_roll -> roll, gripper -> gripper
            string[] words = s.joint_names[i].Split('_');
            string name = words.Length > 1 && words[words.Length - 1] == "flex" ? words[0] : words[words.Length - 1];
            parts.Add($"{name} {s.joints_deg[i]:0}°");
            if (i == 2)
                parts[parts.Count - 1] += "\n";   // two lines of three
        }
        string text = string.Join(" · ", parts).Replace("\n · ", "\n");
        return !DebugHud.LatestFresh || s.joints_age > 2f ? text + "  " + Loc.T("status.old") : text;
    }
}
