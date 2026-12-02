using System;
using System.Collections.Generic;
using Unity.XR.CoreUtils;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.XR.Interaction.Toolkit.Interactors;
using UnityEngine.XR.Interaction.Toolkit.UI;

// One hand as used by the YOLO visualizer, with a controller or with hand tracking:
//   trigger / pinch   -> select the pointed object (opens its menu). Pinch = thumb and index finger together.
//   primary (A / X)   -> scan (controller only; with hands: wrist menu > View > Scan now)
//   aim ray           -> what the controller / hand points at
//   IsPointingAtUI()  -> the hand's XRI ray is on a UI element (e.g. the object menu), so it should not pick objects
// Hands come from the Meta Hand Tracking Aim feature (OpenXR, enabled in the project): its aim pose and index pinch.
public class ControllerInput : IDisposable
{
    public readonly InteractorHandedness handedness;

    readonly InputAction trigger;
    readonly InputAction scanButton;
    readonly InputAction position;
    readonly InputAction rotation;
    readonly InputAction controllerTracked;
    readonly InputAction pinch;
    readonly InputAction handPosition;
    readonly InputAction handRotation;
    readonly InputAction handFlags;

    // MetaAimFlags (com.unity.xr.hands): the aim pose is valid / the hand is doing the system gesture (palm up + pinch).
    const int AimValid = 1 << 1;
    const int AimSystemGesture = 1 << 6;
    readonly List<XRBaseInteractor> uiInteractors = new List<XRBaseInteractor>();

    // hand: "RightHand" or "LeftHand" (Input System usage)
    public ControllerInput(string hand, InteractorHandedness handedness)
    {
        this.handedness = handedness;
        trigger = new InputAction(type: InputActionType.Button, binding: $"<XRController>{{{hand}}}/{{TriggerButton}}");
        scanButton = new InputAction(type: InputActionType.Button, binding: $"<XRController>{{{hand}}}/{{PrimaryButton}}");
        position = new InputAction(binding: $"<XRController>{{{hand}}}/pointerPosition");
        rotation = new InputAction(binding: $"<XRController>{{{hand}}}/pointerRotation");
        controllerTracked = new InputAction(binding: $"<XRController>{{{hand}}}/isTracked");
        pinch = new InputAction(type: InputActionType.Button, binding: $"<MetaAimHand>{{{hand}}}/indexPressed");
        handPosition = new InputAction(binding: $"<MetaAimHand>{{{hand}}}/devicePosition");
        handRotation = new InputAction(binding: $"<MetaAimHand>{{{hand}}}/deviceRotation");
        handFlags = new InputAction(binding: $"<MetaAimHand>{{{hand}}}/aimFlags");
        foreach (InputAction a in All)
            a.Enable();
        FindUIInteractors();
    }

    InputAction[] All => new[] { trigger, scanButton, position, rotation, controllerTracked, pinch, handPosition, handRotation, handFlags };

    // Hand tracking is in use for this hand: no tracked controller, and a valid hand aim (not the system gesture).
    public bool UsingHand
    {
        get
        {
            if (controllerTracked.ReadValue<float>() > 0.5f)
                return false;
            int flags = handFlags.ReadValue<int>();
            return (flags & AimValid) != 0 && (flags & AimSystemGesture) == 0;
        }
    }

    // The controller or the hand is tracked now (its aim ray means something).
    public bool IsTracked => controllerTracked.ReadValue<float>() > 0.5f || UsingHand;

    public bool SelectPressed => trigger.WasPressedThisFrame() || (pinch.WasPressedThisFrame() && UsingHand);
    public bool ScanPressed => scanButton.WasPressedThisFrame();

    public Ray AimRay(XROrigin origin)
    {
        // Controller and hand poses are reported in tracking space, relative to the XR Origin's camera offset.
        bool hand = UsingHand;
        Vector3 p = hand ? handPosition.ReadValue<Vector3>() : position.ReadValue<Vector3>();
        Quaternion r = hand ? handRotation.ReadValue<Quaternion>() : rotation.ReadValue<Quaternion>();
        Transform trackingSpace = origin.CameraFloorOffsetObject.transform;
        return new Ray(trackingSpace.TransformPoint(p), trackingSpace.rotation * r * Vector3.forward);
    }

    // True when an active XRI interactor of this hand currently has its ray on a UI element.
    public bool IsPointingAtUI()
    {
        foreach (var interactor in uiInteractors)
        {
            if (interactor == null || !interactor.isActiveAndEnabled)
                continue;
            if (((IUIInteractor)interactor).TryGetUIModel(out TrackedDeviceModel model) && model.currentRaycast.isValid)
                return true;
        }
        return false;
    }

    // The XRI interactors of this hand that can point at UI (Near-Far / Ray interactors on the controller and hand).
    void FindUIInteractors()
    {
        foreach (var interactor in UnityEngine.Object.FindObjectsByType<XRBaseInteractor>(FindObjectsInactive.Include, FindObjectsSortMode.None))
        {
            if (interactor is IUIInteractor && interactor.handedness == handedness)
                uiInteractors.Add(interactor);
        }
        if (uiInteractors.Count == 0)
            Debug.LogWarning($"[steelarm] No XRI UI interactor found for the {handedness} hand; menu clicks may also select objects behind the menu.");
    }

    public void Dispose()
    {
        foreach (InputAction a in All)
            a.Dispose();
    }
}
