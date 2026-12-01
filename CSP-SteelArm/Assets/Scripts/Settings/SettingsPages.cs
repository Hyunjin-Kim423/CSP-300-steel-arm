using System;
using System.Collections.Generic;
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
        public Func<bool> visible;        // optional: the row is shown only while this is true
    }

    public static bool IsVisible(Row row) => row.visible == null || row.visible();

    public class Page
    {
        public string titleKey;
        public int icon;                  // index into SteelArmUIAssets.tabIcons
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
                Button("view.scanNow", () => YoloBoxVisualizer.Instance?.ScanFromMenu(), visible: () => !S.liveScan),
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
            }
        },
        new Page
        {
            titleKey = "tab.debug", icon = 1, rows = new[]
            {
                Info("dbg.selected", SelectedText),
                Info("dbg.joints", JointsText),
                Info("dbg.tag", TagText),
            }
        },
        new Page
        {
            titleKey = "tab.connection", icon = 0, rows = new[]
            {
                Info("conn.ros", RosState),
                Info("conn.address", RosAddress),
                Info("conn.quest", () => FromDashboard(s => s.quest_serial)),
                Info("conn.arm", () => FromDashboard(s => s.arm_hwid)),
            }
        },
    };

    static Row Info(string label, Func<string> value)
        => new Row { kind = Kind.Info, labelKey = label, value = value };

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

    static string SelectedText()
    {
        ObjectCube sel = SelectedObjectPublisher.Selected;
        if (sel == null || sel.Dying)
            return Loc.T("status.none");
        Vector3 c = sel.center;
        string text = $"{sel.className} #{sel.serial}\n{Loc.T("dbg.world")} {Xyz(c.x, c.y, c.z)}";
        DebugHud.Status s = DebugHud.Latest;
        if (DebugHud.LatestFresh && s.object_base != null && s.object_base.Length == 3)
            text += $"\n{Loc.T("dbg.arm")} {Xyz(s.object_base[0], s.object_base[1], s.object_base[2])} m";
        return text;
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

    static string TagText()
    {
        DebugHud.Status s = DebugHud.Latest;
        if (s == null)
            return Loc.T("status.noDashboard");
        string state = s.lock_state == "OK" ? "LOCKED" : string.IsNullOrEmpty(s.lock_note) ? "--" : s.lock_note;
        string text = state + "\n" + Loc.F("dbg.tag.count", s.tag_seen, s.tag_frames);
        return DebugHud.LatestFresh ? text : text + "  " + Loc.T("status.old");
    }
}
