using System.Collections.Generic;
using System.Reflection;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

public static class RobotActionRegistry
{
    [System.Serializable]
    public class ActionData
    {
        public string name;
        public string[] actions;
    }

    [System.Serializable]
    public class ActionDatabase
    {
        public ActionData[] objects;
    }

    private static Dictionary<string, string[]> actionMap = new Dictionary<string, string[]>();

    public static string[] GetActions(string name) => actionMap.ContainsKey(name) ? actionMap[name] : null;

    public static void Initialize(string jsonText)
    {
        // JsonUtility를 이용해 파싱 (__comment__ 필드는 선언하지 않아도 에러 없이 자동 무시됨)
        var database = JsonUtility.FromJson<ActionDatabase>(jsonText);
        
        actionMap.Clear();
        foreach (var obj in database.objects)
        {
            if (!actionMap.ContainsKey(obj.name))
            {
                actionMap.Add(obj.name, obj.actions);
            }
        }
    }

    // Old menu (ObjectMenu) has no tracked object. Actions then get a null target.
    public static void ExecuteAction(string methodName) => ExecuteAction(methodName, null);

    // target: the object the menu was opened for. Every action method below takes it.
    public static void ExecuteAction(string methodName, MenuTarget target)
    {
        MethodInfo method = typeof(RobotActionRegistry).GetMethod(methodName);
        if (method == null)
        {
            Debug.LogError($"Method '{methodName}' not found in RobotActionRegistry.");
            return;
        }

        // Only the action methods below are allowed (one MenuTarget parameter). Other public methods must not run from a menu.
        var parameters = method.GetParameters();
        if (parameters.Length != 1 || parameters[0].ParameterType != typeof(MenuTarget))
        {
            Debug.LogError($"'{methodName}' is not a robot action (it must take one MenuTarget).");
            return;
        }

        method.Invoke(null, new object[] { target }); // 정적 메서드 실행
    }

    // ROS methods below

    public static void Point(MenuTarget target)
    {
        // send somewhat signal to ROS here
    }

    public static void Handshake(MenuTarget target)
    {

    }

    public static void Push(MenuTarget target)
    {

    }

    public static void Wave(MenuTarget target)
    {

    }

    // Sends the object's position to ROS. ROS only checks if the arm can reach it (it does not move yet).
    public static void Grab(MenuTarget target)
    {
        ObjectCube cube = target?.cube;
        if (cube == null)
        {
            Debug.LogWarning("[steelarm] Grab: no tracked object, nothing sent.");
            return;
        }
        // The object can fade out while the menu is open. Never send a position of an object that is gone.
        if (cube.Dying)
        {
            Debug.LogWarning($"[steelarm] Grab: the {cube.className} is gone, nothing sent.");
            return;
        }

        // The position is read now (not when the menu opened), so it is the latest one.
        Vector3 p = CameraImagePublisher.UnityWorldPointToRos(cube.center);
        SendCommand(new GrabCommandJson
        {
            action = "Grab",
            object_id = cube.serial,
            class_name = cube.className,
            frame = "quest_world",
            x = p.x,
            y = p.y,
            z = p.z,
            width = cube.size.x,
            height = cube.size.y
        });
    }

    public static void Click(MenuTarget target)
    {

    }

    public static void Pull(MenuTarget target) {}

    // ---------- ROS command ----------

    // JSON on /robot/command. The names must be the same as in ros2_ws/src/arm_pointer/arm_pointer/grab_logic.py.
    // Position is the center of the object box in quest_world (ROS axes), in meters.
    [System.Serializable]
    class GrabCommandJson
    {
        public string action;
        public int object_id;
        public string class_name;
        public string frame;
        public float x, y, z;
        public float width, height;
    }

    const string CommandTopic = "/robot/command";
    static bool commandPublisherRegistered;

    // Needed when "Enter Play Mode" has no domain reload: static values are not reset then.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetPublisherFlag() => commandPublisherRegistered = false;

    static void SendCommand(GrabCommandJson command)
    {
        string json = JsonUtility.ToJson(command);
        ROSConnection ros = ROSConnection.GetOrCreateInstance();
        if (!commandPublisherRegistered)
        {
            ros.RegisterPublisher<StringMsg>(CommandTopic);
            commandPublisherRegistered = true;
        }
        ros.Publish(CommandTopic, new StringMsg(json));
        Debug.Log($"[steelarm] sent to {CommandTopic}: {json}");
    }
}
