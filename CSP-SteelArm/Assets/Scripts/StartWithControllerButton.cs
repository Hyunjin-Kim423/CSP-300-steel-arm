using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UI;
using UnityEngine.XR.Templates.MR;

// Starts the app with a controller button (B / Y) as well as the CoachingUI "Start" button.
// The Start button stays clickable for hand tracking (poke it with a finger, or point at it and pinch).
// Both do the same as that button's OnClick:
//   GoalManager.CloseTooltipOnly()        closes the coaching UI and turns on passthrough
//   YoloBoxVisualizer.SubscribeROS()      starts receiving YOLO results
//
// It creates itself when the scene has none, so nothing has to be added to the scene.
// To change the button or the hint in the Inspector, add this component to any GameObject in the scene.
public class StartWithControllerButton : MonoBehaviour
{
    [Tooltip("Input System bindings that start the app. Default: B (right) / Y (left).")]
    public string[] bindings =
    {
        "<XRController>{RightHand}/{SecondaryButton}",
        "<XRController>{LeftHand}/{SecondaryButton}"
    };
    [Tooltip("Only the controller buttons start the app: the CoachingUI Start button is disabled " +
             "(then there is no way to start with hand tracking).")]
    public bool controllerOnly = false;

    InputAction startAction;
    GoalManager goalManager;
    TMPro.TMP_Text hintLabel;
    bool started;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void CreateIfMissing()
    {
        if (FindAnyObjectByType<StartWithControllerButton>() == null)
            new GameObject(nameof(StartWithControllerButton)).AddComponent<StartWithControllerButton>();
    }

    void Start()
    {
        startAction = new InputAction(type: InputActionType.Button);
        foreach (var binding in bindings)
            startAction.AddBinding(binding);
        startAction.Enable();

        goalManager = FindAnyObjectByType<GoalManager>();
        if (goalManager == null)
        {
            Debug.LogWarning("[steelarm] No GoalManager in the scene; the start button will only start the YOLO results.");
            return;
        }
        SetUpStartButton();
    }

    // The CoachingUI step button (GoalManager.m_StepButtonTextField is its label).
    void SetUpStartButton()
    {
        var label = goalManager.m_StepButtonTextField;
        Button button = label != null ? label.GetComponentInParent<Button>() : null;
        if (button == null)
            return;

        hintLabel = label;
        hintLabel.enableAutoSizing = true;   // the hint is longer than "Start"
        hintLabel.fontSizeMax = hintLabel.fontSize;
        hintLabel.fontSizeMin = Mathf.Min(10f, hintLabel.fontSize);
        ShowHint();
        AppSettings.Changed += ShowHint; // the language can be changed before starting

        if (controllerOnly)
        {
            button.interactable = false;
            return;
        }
        // Clicking runs the button's own OnClick (the start); here it only counts as started.
        button.onClick.AddListener(() =>
        {
            started = true;
            startAction.Disable();
            Debug.Log("[steelarm] Started with the Start button.");
        });
    }

    // Hint on the CoachingUI Start button: "B / Y 또는 누르기" / "B / Y or tap" ("B 또는 Y를 누르세요" if controller only).
    void ShowHint()
    {
        if (!started && hintLabel != null)
            Loc.Set(hintLabel, controllerOnly ? "start.hint" : "start.hintTap");
    }

    void Update()
    {
        if (!started && startAction.WasPressedThisFrame())
            Begin();
    }

    void Begin()
    {
        started = true;
        startAction.Disable();

        if (goalManager != null)
            goalManager.CloseTooltipOnly();
        if (YoloBoxVisualizer.Instance != null)
            YoloBoxVisualizer.Instance.SubscribeROS();
        else
            Debug.LogWarning("[steelarm] No YoloBoxVisualizer in the scene; YOLO results are not subscribed.");

        Debug.Log("[steelarm] Started with the controller button.");
    }

    void OnDestroy()
    {
        AppSettings.Changed -= ShowHint;
        startAction?.Dispose();
    }
}
