using System;
using System.Collections;
using System.Collections.Generic;
using TMPro;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.UI;

// The settings panel. Tabs on the left; the selected tab's rows on the right. Rows are made at runtime from the row
// templates in the prefab, so the look of each row type is edited in one place. Every change is applied right away
// (AppSettings.Changed).
//
// Two ways to show it:
//   Embedded (now)  on the hand (wrist) menu: WristDebugMenu puts the prefab there and calls Embed(). The hand menu
//                   shows and hides it; no dimming, the scan results stay visible.
//   Floating (old)  the left controller ≡ button (SettingsMenuOpener, turned off): opens in front of the gaze, the bar
//                   under it (SettingsGrabBar) carries it, the surroundings are dimmed and the scan results hidden.
//
// The tabs and their rows: Build*Page() below. Texts: Loc.cs.
public class SettingsMenu : MonoBehaviour
{
    [Header("Parts (filled in by the prefab builder)")]
    public CanvasGroup canvasGroup;
    public TMP_Text navTitle;
    public TMP_Text navHint;
    public TMP_Text pageTitle;
    public TMP_Text resetLabel;
    public RectTransform tabRoot;
    public RectTransform rowRoot;
    public MenuButtonVisual closeButton;
    public MenuButtonVisual resetButton;
    [Header("Templates")]
    public MenuButtonVisual tabTemplate;
    public MenuButtonVisual segmentTemplate;
    public SettingsRow segmentedRowTemplate;
    public SettingsRow toggleRowTemplate;
    public SettingsRow sliderRowTemplate;
    public SettingsRow infoRowTemplate;

    [Header("Placement")]
    [Tooltip("Distance from the player's eyes (meters).")]
    public float distance = 0.8f;
    [Tooltip("Height relative to eye level (meters).")]
    public float heightOffset = -0.05f;
    public float animationTime = 0.15f;

    [Header("Dim the surroundings")]
    [Tooltip("How dark everything behind the panel gets while it is open (0 = off).")]
    [Range(0f, 1f)] public float dimAmount = 0.6f;

    static readonly Color Accent = new Color(0.29f, 0.87f, 0.5f, 1f);
    static readonly Color AccentText = new Color(0.04f, 0.14f, 0.08f, 1f);
    static readonly Color Muted = new Color(0.76f, 0.79f, 0.82f, 1f);
    static readonly Color Danger = new Color(0.94f, 0.27f, 0.27f, 1f);
    static readonly Color Clear = new Color(1f, 1f, 1f, 0f);
    static readonly Color HoverTint = new Color(1f, 1f, 1f, 0.12f);
    static readonly Color TabSelected = new Color(0.29f, 0.87f, 0.5f, 0.16f);
    static readonly Color SwitchOff = new Color(1f, 1f, 1f, 0.18f);
    static readonly Color KnobOff = new Color(0.85f, 0.87f, 0.9f, 1f);
    static readonly Color DotOff = new Color(1f, 1f, 1f, 0.25f);


    static AppSettings S => AppSettings.Current;

    int tab;            // index into SettingsPages.All
    Transform head;
    Vector3 baseScale;
    bool open;
    bool applying;      // our own change is being applied: don't rebuild in response to it
    bool unsaved;       // slider changes are saved when the panel closes
    Coroutine fade;
    readonly List<Action> refreshers = new List<Action>();
    readonly List<(TMP_Text text, Func<string> value)> infoRows = new List<(TMP_Text, Func<string>)>();
    float nextStatusTime;
    bool awake;

    public bool IsOpen => open;
    public bool Embedded { get; private set; }

    // true while a settings panel is open; YoloBoxVisualizer hides the scan results and blocks scanning meanwhile.
    public static bool AnyOpen { get; private set; }
    public static event Action<bool> OpenStateChanged;

    GameObject dimmer;
    Material dimMaterial;
    bool warnedNoDimmer;

    // ---------- open / close ----------

    void Awake()
    {
        baseScale = transform.localScale;
        foreach (Component template in new Component[] { tabTemplate, segmentTemplate, segmentedRowTemplate, toggleRowTemplate, sliderRowTemplate, infoRowTemplate })
        {
            if (template != null)
                template.gameObject.SetActive(false);
        }

        closeButton.GetComponent<Button>().onClick.AddListener(Close);
        resetButton.GetComponent<Button>().onClick.AddListener(AppSettings.ResetToDefaults);

        var canvas = GetComponent<Canvas>();
        if (canvas != null && canvas.worldCamera == null)
            canvas.worldCamera = Camera.main;
        awake = true;
        if (Embedded)
            SetUpEmbedded();
    }

    // Shown by the hand menu instead of opening in front of the gaze. Call once, right after Instantiate.
    public void Embed()
    {
        Embedded = true;
        if (awake)          // otherwise Awake does it when the hand menu first shows the panel
        {
            SetUpEmbedded();
            Rebuild();
        }
    }

    void SetUpEmbedded()
    {
        canvasGroup.alpha = 1f;
        canvasGroup.interactable = true;
        canvasGroup.blocksRaycasts = true;
        // Only the tabs and rows: no close / reset buttons, no carry bar, no "≡ opens" hint.
        closeButton.gameObject.SetActive(false);
        resetButton.gameObject.SetActive(false);
        if (navHint != null)
            navHint.gameObject.SetActive(false);
        foreach (SettingsGrabBar bar in GetComponentsInChildren<SettingsGrabBar>(true))
            bar.gameObject.SetActive(false);
    }

    void OnEnable()
    {
        AppSettings.Changed += OnSettingsChanged;
        if (Embedded && awake)
            Rebuild();      // the hand menu just showed it: current values
    }

    void OnDisable()
    {
        AppSettings.Changed -= OnSettingsChanged;
        SaveIfNeeded();
    }

    public void Toggle()
    {
        if (open)
            Close();
        else
            Open();
    }

    public void Open()
    {
        head = Camera.main != null ? Camera.main.transform : null;
        if (!gameObject.activeSelf)
        {
            canvasGroup.alpha = 0f;
            gameObject.SetActive(true);
        }
        open = true;
        // Every time it opens: in front of where the player is looking now.
        if (head != null)
        {
            transform.position = TargetPosition();
            FaceHead();
        }
        SetOpenState(true);
        closeButton.SetHoverColors(Danger, Color.white);
        resetButton.SetHoverColors(Danger, Color.white);
        Rebuild();
        Animate(true);
    }

    public void Close()
    {
        if (!open)
            return;
        open = false;
        SaveIfNeeded();
        Animate(false);
        SetOpenState(false);
    }

    static void SetOpenState(bool value)
    {
        if (AnyOpen == value)
            return;
        AnyOpen = value;
        OpenStateChanged?.Invoke(value);
    }

    void OnDestroy()
    {
        if (open)
            SetOpenState(false);
        if (dimmer != null)
            Destroy(dimmer);
        if (dimMaterial != null)
            Destroy(dimMaterial);
    }

    void SaveIfNeeded()
    {
        if (!unsaved)
            return;
        unsaved = false;
        AppSettings.Save();
    }

    void Animate(bool show)
    {
        if (fade != null)
            StopCoroutine(fade);
        fade = StartCoroutine(AnimateRoutine(show));
    }

    IEnumerator AnimateRoutine(bool show)
    {
        canvasGroup.interactable = show;
        canvasGroup.blocksRaycasts = show;
        float from = canvasGroup.alpha;
        float to = show ? 1f : 0f;
        float elapsed = 0f;
        while (elapsed < animationTime)
        {
            elapsed += Time.deltaTime;
            float alpha = Mathf.Lerp(from, to, Mathf.Clamp01(elapsed / animationTime));
            canvasGroup.alpha = alpha;
            SetDim(alpha);
            transform.localScale = baseScale * Mathf.Lerp(0.92f, 1f, alpha);
            yield return null;
        }
        canvasGroup.alpha = to;
        SetDim(to);
        transform.localScale = baseScale;
        fade = null;
        if (!show)
            gameObject.SetActive(false);
    }

    // ---------- dim the surroundings ----------

    // A dark sphere around the head, drawn before the UI (SteelArm/Dimmer), faded in and out with the panel.
    void SetDim(float amount)
    {
        if (amount <= 0f || dimAmount <= 0f)
        {
            if (dimmer != null)
                dimmer.SetActive(false);
            return;
        }
        if (dimmer == null && !CreateDimmer())
            return;
        dimmer.SetActive(true);
        dimMaterial.color = new Color(0f, 0f, 0f, dimAmount * amount);
    }

    bool CreateDimmer()
    {
        Camera cam = Camera.main;
        Shader shader = Shader.Find("SteelArm/Dimmer");
        if (cam == null || shader == null)
        {
            if (shader == null && !warnedNoDimmer)
            {
                warnedNoDimmer = true;
                Debug.LogWarning("[steelarm] Shader SteelArm/Dimmer not found; the surroundings are not dimmed.");
            }
            return false;
        }
        dimmer = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        dimmer.name = "SettingsDimmer";
        Destroy(dimmer.GetComponent<Collider>());
        dimmer.transform.SetParent(cam.transform, false);
        // Just outside the near clip plane; ZTest Always, so its size doesn't matter otherwise.
        float radius = Mathf.Clamp(cam.nearClipPlane * 2f, 0.2f, 0.6f);
        dimmer.transform.localScale = Vector3.one * (radius * 2f);
        dimMaterial = new Material(shader);
        var dimRenderer = dimmer.GetComponent<MeshRenderer>();
        dimRenderer.sharedMaterial = dimMaterial;
        dimRenderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        dimRenderer.receiveShadows = false;
        return true;
    }

    // ---------- status ----------

    void Update()
    {
        if ((open || Embedded) && infoRows.Count > 0 && Time.unscaledTime >= nextStatusTime)
        {
            nextStatusTime = Time.unscaledTime + 0.5f;
            UpdateStatus();
        }
    }

    // In front of the eyes; the pitch is limited so the panel never ends up on the floor or the ceiling.
    Vector3 TargetPosition()
    {
        Vector3 flat = new Vector3(head.forward.x, 0f, head.forward.z);
        if (flat.sqrMagnitude < 1e-4f)
            flat = new Vector3(transform.position.x - head.position.x, 0f, transform.position.z - head.position.z);
        if (flat.sqrMagnitude < 1e-4f)
            flat = Vector3.forward;
        flat.Normalize();

        float pitch = Mathf.Clamp(Mathf.Asin(Mathf.Clamp(head.forward.y, -1f, 1f)) * Mathf.Rad2Deg, -30f, 20f);
        Vector3 right = Vector3.Cross(Vector3.up, flat);
        Vector3 direction = Quaternion.AngleAxis(-pitch, right) * flat;
        return head.position + direction * distance + Vector3.up * heightOffset;
    }

    void FaceHead()
    {
        if (head != null)
            transform.rotation = Quaternion.LookRotation(transform.position - head.position, Vector3.up);
    }

    // ---------- content ----------

    void OnSettingsChanged()
    {
        // Changes made elsewhere (reset, the thumbstick, ...) rebuild the page; our own changes refresh it in place.
        if (!applying && (open || Embedded) && isActiveAndEnabled)
            Rebuild();
    }

    // Applies a change made on the panel. save = false while a slider is dragged (saved when the panel closes).
    void Commit(bool save = true, bool rebuild = false)
    {
        applying = true;
        try { AppSettings.NotifyChanged(save); }
        finally { applying = false; }
        if (!save)
            unsaved = true;
        if (rebuild)
            Rebuild();
        else
            foreach (var refresh in refreshers)
                refresh();
    }

    void Rebuild()
    {
        Loc.Set(navTitle, "settings.title");
        Loc.Set(navHint, "settings.hint");
        Loc.Set(resetLabel, "settings.reset");
        BuildTabs();

        Loc.Set(pageTitle, SettingsPages.All[tab].titleKey);
        ClearChildren(rowRoot);
        refreshers.Clear();
        infoRows.Clear();

        BuildPage();
        UpdateStatus();
    }

    void BuildTabs()
    {
        ClearChildren(tabRoot);
        // The prefab sized the tab strip for 5 tabs; fit it to the current count (48 px tabs, 6 px apart).
        int count = SettingsPages.All.Length;
        tabRoot.offsetMin = new Vector2(tabRoot.offsetMin.x, tabRoot.offsetMax.y - (count * 48f + (count - 1) * 6f));
        for (int i = 0; i < count; i++)
        {
            int t = i;
            bool selected = t == tab;
            MenuButtonVisual button = Instantiate(tabTemplate, tabRoot);
            button.gameObject.SetActive(true);
            button.SetLabel(Loc.T(SettingsPages.All[i].titleKey));
            Loc.ApplyFont(button.label);
            button.SetNormalColors(selected ? TabSelected : Clear, selected ? Color.white : Muted);
            button.SetHoverColors(selected ? TabSelected : HoverTint, Color.white);
            Transform dot = button.transform.Find("Dot");
            if (dot != null && dot.TryGetComponent(out Image dotImage))
                dotImage.color = selected ? Accent : DotOff;
            button.GetComponent<Button>().onClick.AddListener(() =>
            {
                if (tab == t)
                    return;
                tab = t;
                Rebuild();
            });
        }
    }

    // ---------- page ----------

    // The rows of the selected tab (SettingsPages).
    void BuildPage()
    {
        foreach (SettingsPages.Row row in SettingsPages.All[tab].rows)
        {
            SettingsPages.Row r = row;
            if (!SettingsPages.IsVisible(r))
                continue;
            switch (r.kind)
            {
                case SettingsPages.Kind.Info:
                    AddInfo(r.labelKey, () => SettingsPages.SafeValue(r));
                    break;
                case SettingsPages.Kind.Toggle:
                    AddToggle(r.labelKey, r.descriptionKey, r.getBool, r.setBool);
                    break;
                case SettingsPages.Kind.Choice:
                    AddSegmented(r.labelKey, r.descriptionKey, Keys(r.optionKeys), r.getIndex, r.setIndex);
                    break;
                case SettingsPages.Kind.Slider:
                    AddSlider(r.labelKey, r.min, r.max, r.step, r.getFloat, r.setFloat, r.format);
                    break;
            }
        }
    }

    static string[] Keys(params string[] keys)
    {
        var texts = new string[keys.Length];
        for (int i = 0; i < keys.Length; i++)
            texts[i] = Loc.T(keys[i]);
        return texts;
    }

    // ---------- rows ----------

    SettingsRow AddRow(SettingsRow template, string labelKey, string descriptionKey)
    {
        SettingsRow row = Instantiate(template, rowRoot);
        row.gameObject.SetActive(true);
        Loc.Set(row.label, labelKey);
        if (row.description != null)
        {
            if (descriptionKey != null)
                Loc.Set(row.description, descriptionKey);
            else
                row.description.gameObject.SetActive(false);
        }
        return row;
    }

    void AddSegmented(string labelKey, string descriptionKey, string[] options, Func<int> get, Action<int> set,
        bool rebuildAfterChange = false, bool[] koreanFont = null)
    {
        SettingsRow row = AddRow(segmentedRowTemplate, labelKey, descriptionKey);
        var buttons = new List<MenuButtonVisual>();
        for (int i = 0; i < options.Length; i++)
        {
            MenuButtonVisual button = Instantiate(segmentTemplate, row.segmentRoot);
            button.gameObject.SetActive(true);
            button.SetLabel(options[i]);
            Loc.ApplyFont(button.label, koreanFont != null && koreanFont[i]);
            var rect = (RectTransform)button.transform;
            rect.sizeDelta = new Vector2(Mathf.Max(72f, button.label.GetPreferredValues(options[i]).x + 32f), rect.sizeDelta.y);
            int index = i;
            button.GetComponent<Button>().onClick.AddListener(() =>
            {
                if (get() == index)
                    return;
                set(index);
                Commit(true, rebuildAfterChange);
            });
            buttons.Add(button);
        }

        // The label and description use the room the segment buttons leave.
        LayoutRebuilder.ForceRebuildLayoutImmediate(row.segmentRoot);
        float room = row.segmentRoot.rect.width + 30f;
        foreach (TMP_Text text in new[] { row.label, row.description })
        {
            if (text != null)
                text.rectTransform.offsetMax = new Vector2(-room, text.rectTransform.offsetMax.y);
        }

        void Refresh()
        {
            int selected = get();
            for (int i = 0; i < buttons.Count; i++)
            {
                bool on = i == selected;
                buttons[i].SetNormalColors(on ? Accent : Clear, on ? AccentText : Color.white);
                buttons[i].SetHoverColors(on ? Accent : HoverTint, on ? AccentText : Color.white);
            }
        }
        Refresh();
        refreshers.Add(Refresh);
    }

    void AddToggle(string labelKey, string descriptionKey, Func<bool> get, Action<bool> set, Func<bool> available = null)
    {
        SettingsRow row = AddRow(toggleRowTemplate, labelKey, descriptionKey);
        row.switchButton.onClick.AddListener(() =>
        {
            if (available != null && !available())
                return;
            set(!get());
            Commit();
        });

        void Refresh()
        {
            bool on = get();
            bool usable = available == null || available();
            row.switchTrack.color = on ? Accent : SwitchOff;
            row.switchKnobImage.color = on ? AccentText : KnobOff;
            row.switchKnob.anchoredPosition = new Vector2(on ? 12f : -12f, 0f);
            row.switchButton.interactable = usable;
            if (row.group != null)
                row.group.alpha = usable ? 1f : 0.45f;
        }
        Refresh();
        refreshers.Add(Refresh);
    }

    void AddSlider(string labelKey, float min, float max, float step, Func<float> get, Action<float> set, Func<float, string> format)
    {
        SettingsRow row = AddRow(sliderRowTemplate, labelKey, null);
        Slider slider = row.slider;
        slider.minValue = min;
        slider.maxValue = max;
        slider.wholeNumbers = false;
        slider.SetValueWithoutNotify(get());
        row.value.text = format(get());
        Loc.ApplyFont(row.value);
        slider.onValueChanged.AddListener(raw =>
        {
            float value = Mathf.Clamp(Mathf.Round(raw / step) * step, min, max);
            if (Mathf.Approximately(value, get()))
                return;
            set(value);
            Commit(save: false);
        });
        refreshers.Add(() =>
        {
            slider.SetValueWithoutNotify(get());
            row.value.text = format(get());
        });
    }

    // A read-only line; value is asked again twice a second while the page is shown. Long values wrap and shrink.
    void AddInfo(string captionKey, Func<string> value)
    {
        SettingsRow row = AddRow(infoRowTemplate, captionKey, null);
        var rect = (RectTransform)row.transform;
        rect.sizeDelta = new Vector2(rect.sizeDelta.x, 56f);
        Loc.ApplyFont(row.value);
        row.value.textWrappingMode = TextWrappingModes.Normal;
        row.value.enableAutoSizing = true;
        row.value.fontSizeMax = row.value.fontSize;
        row.value.fontSizeMin = 10f;
        infoRows.Add((row.value, value));
    }

    void UpdateStatus()
    {
        foreach (var (text, value) in infoRows)
        {
            try { text.text = value(); }
            catch (Exception e) { text.text = "?"; Debug.LogWarning("[steelarm] Settings value failed: " + e.Message); }
        }
    }

    static void ClearChildren(Transform parent)
    {
        for (int i = parent.childCount - 1; i >= 0; i--)
        {
            GameObject child = parent.GetChild(i).gameObject;
            child.SetActive(false); // leaves the layout right away; destroyed at the end of the frame
            Destroy(child);
        }
    }
}
