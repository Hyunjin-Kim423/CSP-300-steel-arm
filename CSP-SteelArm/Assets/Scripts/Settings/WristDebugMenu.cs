using System.Collections;
using UnityEngine;
using UnityEngine.XR.Interaction.Toolkit.UI.BodyUI;

// Puts the SteelArm settings panel (WristSettingsPanel) on the hand (wrist) menu of the MR template: turn the left or
// right palm toward you (controller or hand). Creates itself; nothing needs to be added to the scene.
//
// The hand menu keeps doing what it does well (follow the hand, show / hide, poke and ray input). Our panel takes the
// exact place and size of the template's own panel (whose pages are hidden, not deleted), so it sits next to the palm
// the way the template's menu did and never needs to move by itself.
public class WristDebugMenu : MonoBehaviour
{
    // Size relative to the template's panel slot (1 = the same 13.5 x 24 cm). It stays centered in the slot.
    const float PanelScale = 0.8f;

    static GameObject s_Settings;
    static HandMenu s_HandMenu;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void CreateIfMissing()
    {
        if (FindAnyObjectByType<WristDebugMenu>() == null)
            new GameObject(nameof(WristDebugMenu)).AddComponent<WristDebugMenu>();
    }

    IEnumerator Start()
    {
        HandMenu handMenu = null;
        for (int i = 0; i < 60 && handMenu == null; i++)
        {
            handMenu = FindAnyObjectByType<HandMenu>(FindObjectsInactive.Include);
            if (handMenu == null)
                yield return null;
        }
        if (handMenu == null || handMenu.handMenuUIGameObject == null)
        {
            Debug.LogWarning("[steelarm] Hand menu not found in the scene: the wrist settings panel is not available.");
            yield break;
        }
        SteelArmUIAssets assets = SteelArmUIAssets.Instance;
        if (assets == null || assets.round == null || assets.tabIcons == null || assets.tabIcons.Length == 0)
            Debug.LogWarning("[steelarm] SteelArmUIAssets has no wrist panel sprites: plain shapes and tab names are used. " +
                             "Run SteelArm > Build Settings Menu Prefab to fill them.");
        s_HandMenu = handMenu;
        Build(handMenu.handMenuUIGameObject, assets);
    }

    static void Build(GameObject uiRoot, SteelArmUIAssets assets)
    {
        // The template's panel: the biggest top-level canvas under the hand menu UI.
        Canvas template = null;
        float bestArea = 0f;
        foreach (Canvas c in uiRoot.GetComponentsInChildren<Canvas>(true))
        {
            if (c.transform != uiRoot.transform && c.transform.parent.GetComponentInParent<Canvas>(true) != null)
                continue; // nested canvas
            var r = (RectTransform)c.transform;
            float area = r.rect.width * r.rect.height * r.lossyScale.x * r.lossyScale.y;
            if (area > bestArea)
            {
                bestArea = area;
                template = c;
            }
        }

        var go = new GameObject("SteelArm Settings (wrist)", typeof(RectTransform));
        var panel = (RectTransform)go.transform;
        if (template != null && template.transform != uiRoot.transform)
        {
            // Same slot as the template's panel: parent, pose, size and scale.
            var t = (RectTransform)template.transform;
            go.layer = t.gameObject.layer;
            panel.SetParent(t.parent, false);
            panel.anchorMin = t.anchorMin;
            panel.anchorMax = t.anchorMax;
            panel.pivot = t.pivot;
            panel.sizeDelta = t.sizeDelta;
            panel.anchoredPosition3D = t.anchoredPosition3D;
            panel.localRotation = t.localRotation;
            panel.localScale = t.localScale * PanelScale;
            template.gameObject.SetActive(false);   // the template's pages (planes, anchors, ...): kept, only hidden
        }
        else
        {
            // Unexpected layout (no separate canvas): the template's size, at the hand menu's own pose.
            go.layer = uiRoot.layer;
            panel.SetParent(uiRoot.transform, false);
            panel.sizeDelta = new Vector2(360f, 640f);
            panel.localScale = Vector3.one * (0.000375f * PanelScale);
            foreach (Transform child in uiRoot.transform)
            {
                if (child != panel)
                    child.gameObject.SetActive(false);
            }
        }

        go.AddComponent<WristSettingsPanel>().Build(assets);
        s_Settings = go;

        Debug.Log("[steelarm] Settings panel placed on the hand menu (turn a palm toward you).");
    }
}
