using UnityEngine;

// A separate floating window with the action menu's sizes (wrist menu > Debug > Action menu tuning).
// Same look as the wrist settings panel (WristSettingsPanel with SettingsPages.MenuTuning). Opens in front of the
// player, a little to the left, and stays where it is, so an object menu can be open beside it while tuning.
// The values are AppSettings am* (saved like every setting); the open menu applies them live.
public static class ActionMenuTuningWindow
{
    const float Scale = 0.00055f;           // meters per canvas unit (the panel is 360 x 640: about 20 x 35 cm)
    const float Distance = 0.6f, Left = 0.28f, Down = 0.08f;

    static GameObject s_Window;

    public static bool IsOpen => s_Window != null && s_Window.activeSelf;

    public static void Toggle()
    {
        if (IsOpen)
        {
            s_Window.SetActive(false);
            return;
        }
        if (s_Window == null)
            Create();
        Place();
        s_Window.SetActive(true);
    }

    static void Create()
    {
        s_Window = new GameObject("SteelArm Action Menu Tuning", typeof(RectTransform));
        var rect = (RectTransform)s_Window.transform;
        rect.sizeDelta = new Vector2(360f, 640f);
        rect.localScale = Vector3.one * Scale;
        s_Window.AddComponent<WristSettingsPanel>().Build(SteelArmUIAssets.Instance, SettingsPages.MenuTuning);
    }

    static void Place()
    {
        Transform head = Camera.main != null ? Camera.main.transform : null;
        if (head == null)
            return;
        Vector3 forward = new Vector3(head.forward.x, 0f, head.forward.z);
        forward = forward.sqrMagnitude > 1e-4f ? forward.normalized : Vector3.forward;
        Vector3 right = Vector3.Cross(Vector3.up, forward);
        Vector3 position = head.position + forward * Distance - right * Left - Vector3.up * Down;
        s_Window.transform.position = position;
        s_Window.transform.rotation = Quaternion.LookRotation(position - head.position, Vector3.up);
    }
}
