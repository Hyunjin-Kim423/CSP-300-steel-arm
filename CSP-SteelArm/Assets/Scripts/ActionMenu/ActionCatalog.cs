using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

// The robot actions the object menu offers, from Assets/Resources/robot_actions.json:
//
//   "actions": every action once: id (sent to the robot), label (menu text), kind ("point", "motion", "grab")
//   "common":  action ids every object's menu shows first (orange)
//   "objects": per YOLO class, its own action ids (green), shown after the common ones
//
// A class listed under "objects" is "registered" (drawn in the registered color). The menu of any object is
// common + its own. Pressing an action sends it to the robot side:
//   /steelarm/action  (std_msgs/String, JSON)  {"action": "wave", "kind": "motion", "object": "cup"}
// For a "motion" action the arm node plays tools/steelarm/motions/<id>.json, so a new motion needs no app build:
// record it, save it under that name, add the id here.
public static class ActionCatalog
{
    public const string ActionTopic = "/steelarm/action";
    const string ResourceName = "robot_actions";

    [Serializable]
    public class Action
    {
        public string id;
        public string label;
        public string kind;
    }

    [Serializable]
    class ObjectActions
    {
        public string name;
        public string[] actions;
    }

    [Serializable]
    class Data
    {
        public string[] common;
        public Action[] actions;
        public ObjectActions[] objects;
    }

    // One menu entry.
    public struct Item
    {
        public Action action;
        public bool common;     // from "common" (top, orange); false = the object's own (green)
    }

    static bool s_Loaded;
    static readonly Dictionary<string, Action> s_Actions = new Dictionary<string, Action>();
    static readonly Dictionary<string, string[]> s_Objects = new Dictionary<string, string[]>();
    static string[] s_Common = new string[0];
    static bool s_Registered;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetStatics()
    {
        s_Loaded = false;
        s_Registered = false;
    }

    static void Load()
    {
        if (s_Loaded)
            return;
        s_Loaded = true;
        s_Actions.Clear();
        s_Objects.Clear();
        TextAsset file = Resources.Load<TextAsset>(ResourceName);
        if (file == null)
        {
            Debug.LogError($"[steelarm] Assets/Resources/{ResourceName}.json is missing: the object menu has no actions.");
            return;
        }
        Data data;
        try { data = JsonUtility.FromJson<Data>(file.text); }
        catch (Exception e)
        {
            Debug.LogError($"[steelarm] {ResourceName}.json: {e.Message}");
            return;
        }
        foreach (Action a in data.actions ?? new Action[0])
        {
            if (!string.IsNullOrEmpty(a.id))
                s_Actions[a.id] = a;
        }
        foreach (ObjectActions o in data.objects ?? new ObjectActions[0])
        {
            if (!string.IsNullOrEmpty(o.name))
                s_Objects[o.name] = o.actions ?? new string[0];
        }
        s_Common = data.common ?? new string[0];
        Debug.Log($"[steelarm] Actions: {s_Actions.Count} ({s_Common.Length} common), {s_Objects.Count} object classes.");
    }

    // The class has its own entry in the file.
    public static bool IsRegistered(string objectName)
    {
        Load();
        return objectName != null && s_Objects.ContainsKey(objectName);
    }

    // Menu entries for an object: the common actions first, then the object's own (no action twice).
    public static List<Item> MenuFor(string objectName)
    {
        Load();
        var items = new List<Item>();
        var seen = new HashSet<string>();
        foreach (string id in s_Common)
            AddItem(items, seen, id, true);
        if (objectName != null && s_Objects.TryGetValue(objectName, out string[] own))
        {
            foreach (string id in own)
                AddItem(items, seen, id, false);
        }
        return items;
    }

    static void AddItem(List<Item> items, HashSet<string> seen, string id, bool common)
    {
        if (id == null || !seen.Add(id))
            return;
        if (s_Actions.TryGetValue(id, out Action action))
            items.Add(new Item { action = action, common = common });
        else
            Debug.LogWarning($"[steelarm] {ResourceName}.json: action \"{id}\" is not in \"actions\".");
    }

    // Whether the robot side can do the action now. Every action for now; later from the arm node's list of motions.
    public static bool IsAvailable(Action action) => action != null;

    // Sends the action to the robot side.
    public static void Send(Action action, string objectName)
    {
        if (action == null)
            return;
        ROSConnection ros = ROSConnection.GetOrCreateInstance();
        if (!s_Registered)
        {
            ros.RegisterPublisher<StringMsg>(ActionTopic);
            s_Registered = true;
        }
        string json = JsonUtility.ToJson(new Sent { action = action.id, kind = action.kind, @object = objectName ?? "" });
        ros.Publish(ActionTopic, new StringMsg(json));
        Debug.Log($"[steelarm] action: {json}");
    }

    [Serializable]
    class Sent
    {
        public string action;
        public string kind;
        public string @object;
    }

    // Call early (e.g. when the menu is built) so the publisher exists before the first press.
    public static void RegisterTopic()
    {
        if (s_Registered)
            return;
        ROSConnection.GetOrCreateInstance().RegisterPublisher<StringMsg>(ActionTopic);
        s_Registered = true;
    }
}
