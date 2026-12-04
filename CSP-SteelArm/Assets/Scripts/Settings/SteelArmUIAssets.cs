using UnityEngine;

// Prefabs and sprites that scripts use at runtime without a scene reference (a reference here also keeps them in
// the build). Lives at Assets/Resources/SteelArmUIAssets.asset (filled by SteelArm > Build Settings Menu Prefab).
public class SteelArmUIAssets : ScriptableObject
{
    public GameObject settingsMenuPrefab;

    [Header("Wrist settings panel (MR template sprites)")]
    public Sprite round;            // Round_Radius_10: rounded rectangle, 40 px corners (sliced)
    public Sprite roundOutline;     // Round_Radius_10_Outline
    public Sprite circle;           // CircleMask
    [Tooltip("One icon per settings tab, in the order of SettingsPages.All: connection, debug, accessibility, view.")]
    public Sprite[] tabIcons;
    [Tooltip("Display styles, in the order of AppSettings.ObjectStyle: silhouette, cube, box (Assets/Images/Icons).")]
    public Sprite[] styleIcons;

    static SteelArmUIAssets s_Instance;

    public static SteelArmUIAssets Instance
    {
        get
        {
            if (s_Instance == null)
                s_Instance = Resources.Load<SteelArmUIAssets>("SteelArmUIAssets");
            return s_Instance;
        }
    }
}
