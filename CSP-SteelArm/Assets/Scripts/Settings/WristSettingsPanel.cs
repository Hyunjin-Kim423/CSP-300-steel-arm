using System;
using System.Collections.Generic;
using TMPro;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.Interaction.Toolkit.UI;

// The compact, portrait settings panel on the hand (wrist) menu. Built in code; WristDebugMenu creates it in the
// template's panel slot (360 x 640 canvas units, about 13.5 x 24 cm).
//
//   title (current tab)
//   [icon] [icon] [icon] [icon]      tabs: SettingsPages.All, icons: SteelArmUIAssets.tabIcons
//   rows of the tab                  Info: caption + value · Toggle: label + switch · Choice: option buttons ·
//                                    Button: one wide button (e.g. Scan now)
//
// Same colors as the floating settings panel. What the rows are: SettingsPages.cs. Texts: Loc.cs.
public class WristSettingsPanel : MonoBehaviour
{
    // ---------- look ----------
    static readonly Color Panel = new Color(0.07f, 0.078f, 0.094f, 0.93f);
    static readonly Color Border = new Color(1f, 1f, 1f, 0.16f);
    static readonly Color RowBack = new Color(1f, 1f, 1f, 0.05f);
    static readonly Color ButtonBack = new Color(1f, 1f, 1f, 0.08f);
    static readonly Color TabSelected = new Color(0.29f, 0.87f, 0.5f, 0.2f);
    static readonly Color Accent = new Color(0.29f, 0.87f, 0.5f, 1f);
    static readonly Color AccentText = new Color(0.04f, 0.14f, 0.08f, 1f);
    static readonly Color Muted = new Color(0.67f, 0.69f, 0.73f, 1f);
    static readonly Color SwitchOff = new Color(1f, 1f, 1f, 0.18f);
    static readonly Color KnobOff = new Color(0.85f, 0.87f, 0.9f, 1f);

    // ---------- layout (canvas units; the canvas is about 360 x 640) ----------
    const float Pad = 20f, Gap = 10f;
    const float TitleTop = 18f, TitleH = 44f, TitleSize = 30f;
    const float TabTop = 70f, TabH = 64f, TabGap = 8f, IconSize = 36f;
    const float RowsTop = TabTop + TabH + 16f;
    // Text sizes: 0.9375 x the first version; with the panel at 80 % (WristDebugMenu) they read at 75 %.
    // Row labels match the compact Connection tab (caption 16, value 18): smaller than the first version.
    const float CaptionSize = 16f, ValueSize = 18f, LabelSize = 17f, DescSize = 13f, OptionSize = 16f;
    const float HeaderSize = CaptionSize;   // every row's header looks like the Connection tab's captions (16, gray)
    const float InfoH = 84f, ToggleH = 92f, OptionH = 52f, OptionGap = 8f, ButtonH = 60f, SliderH = 96f;
    const float CompactH = 56f;     // compact Info rows: caption and value on one line

    SteelArmUIAssets assets;
    SettingsPages.Page[] pages = SettingsPages.All;
    RectTransform root;
    TMP_Text title;
    readonly List<Image> tabBacks = new List<Image>();
    readonly List<Graphic> tabMarks = new List<Graphic>();
    RectTransform rows;
    int tab;
    bool applying;
    bool conditionalRows;   // the page has rows shown only sometimes: rebuild after a change
    bool compactPage;
    float saveAt = -1f;     // slider changes are saved a moment after the last one (not on every drag step)
    readonly List<Action> sliderRows = new List<Action>();
    float nextInfo;
    readonly List<Action> refreshers = new List<Action>();
    readonly List<(TMP_Text text, SettingsPages.Row row)> infoRows = new List<(TMP_Text, SettingsPages.Row)>();

    // Builds the panel on this GameObject (a RectTransform the size of the slot).
    // pages: the tabs to show (default: the wrist menu, SettingsPages.All).
    public void Build(SteelArmUIAssets uiAssets, SettingsPages.Page[] tabPages = null)
    {
        pages = tabPages ?? SettingsPages.All;
        SettingsPages.RegisterCommandTopic();
        assets = uiAssets;
        root = (RectTransform)transform;
        var canvas = gameObject.AddComponent<Canvas>();
        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = Camera.main;
        gameObject.AddComponent<TrackedDeviceGraphicRaycaster>();

        Image plate = NewImage(root, Panel, assets != null ? assets.round : null, 28f);
        plate.raycastTarget = true; // pointing at the panel counts as pointing at the UI (nothing behind it is picked)
        Image outline = NewImage(root, Border, assets != null ? assets.roundOutline : null, 28f, 42f);
        outline.raycastTarget = false;
        if (assets == null || assets.roundOutline == null)
            outline.enabled = false;

        title = NewText(root, "", TitleSize, Color.white, FontStyles.Bold, TextAlignmentOptions.Left);
        Place(title.rectTransform, TitleTop, TitleH);

        // Tabs
        RectTransform tabStrip = NewRect("Tabs", root);
        Place(tabStrip, TabTop, TabH);
        int count = pages.Length;
        for (int i = 0; i < count; i++)
        {
            int index = i;
            RectTransform t = NewRect("Tab " + i, tabStrip);
            float w = 1f / count;
            t.anchorMin = new Vector2(i * w, 0f);
            t.anchorMax = new Vector2((i + 1) * w, 1f);
            t.offsetMin = new Vector2(i == 0 ? 0f : TabGap * 0.5f, 0f);
            t.offsetMax = new Vector2(i == count - 1 ? 0f : -TabGap * 0.5f, 0f);
            Image back = NewImage(t, ButtonBack, assets != null ? assets.round : null, 14f);
            tabBacks.Add(back);

            int iconIndex = pages[i].icon;
            Sprite icon = assets != null && assets.tabIcons != null && iconIndex >= 0 && iconIndex < assets.tabIcons.Length
                ? assets.tabIcons[iconIndex] : null;
            if (icon != null)
            {
                RectTransform iconRect = NewRect("Icon", t);
                iconRect.anchorMin = iconRect.anchorMax = new Vector2(0.5f, 0.5f);
                iconRect.sizeDelta = new Vector2(IconSize, IconSize);
                var image = iconRect.gameObject.AddComponent<Image>();
                image.sprite = icon;
                image.preserveAspect = true;
                image.raycastTarget = false;
                tabMarks.Add(image);
            }
            else
            {
                // No icon: the tab's name, small.
                TMP_Text label = NewText(t, Loc.T(pages[i].titleKey), 14f, Muted, FontStyles.Bold, TextAlignmentOptions.Center);
                Stretch(label.rectTransform, 2f, 0f, 2f, 0f);
                label.enableAutoSizing = true;
                label.fontSizeMin = 9f;
                label.fontSizeMax = 14f;
                tabMarks.Add(label);
            }

            var button = t.gameObject.AddComponent<Button>();
            button.targetGraphic = back;
            button.onClick.AddListener(() =>
            {
                if (tab == index)
                    return;
                tab = index;
                Rebuild();
            });
        }

        rows = NewRect("Rows", root);
        Stretch(rows, Pad, RowsTop, Pad, Pad);
        Rebuild();
    }

    void OnEnable()
    {
        AppSettings.Changed += OnSettingsChanged;
        if (rows != null)
            Rebuild();      // the hand menu just showed it: current values
    }

    void OnDisable()
    {
        AppSettings.Changed -= OnSettingsChanged;
        SaveSliders();
    }

    void SaveSliders()
    {
        if (saveAt < 0f)
            return;
        saveAt = -1f;
        AppSettings.Save();
    }

    void OnSettingsChanged()
    {
        if (!applying && rows != null)
            Rebuild();
    }

    void Update()
    {
        if (saveAt >= 0f && Time.unscaledTime >= saveAt)
            SaveSliders();
        if (infoRows.Count + sliderRows.Count == 0 || Time.unscaledTime < nextInfo)
            return;
        nextInfo = Time.unscaledTime + 0.5f;
        RefreshInfo();
    }

    void RefreshInfo()
    {
        foreach (var (text, row) in infoRows)
            text.text = SettingsPages.SafeValue(row);
        foreach (Action follow in sliderRows)
            follow();
    }

    // A change made on the panel: save, tell everyone, refresh our rows in place.
    void Commit()
    {
        applying = true;
        try { AppSettings.NotifyChanged(); }
        finally { applying = false; }
        if (conditionalRows)
        {
            Rebuild();      // e.g. "Scan now" appears / disappears with the scan mode
            return;
        }
        foreach (Action refresh in refreshers)
            refresh();
    }

    // ---------- page ----------

    void Rebuild()
    {
        SettingsPages.Page page = pages[tab];
        title.text = Loc.T(page.titleKey);
        Loc.ApplyFont(title);
        for (int i = 0; i < tabBacks.Count; i++)
        {
            bool on = i == tab;
            tabBacks[i].color = on ? TabSelected : ButtonBack;
            tabMarks[i].color = on ? Accent : Muted;
        }

        for (int i = rows.childCount - 1; i >= 0; i--)
        {
            GameObject child = rows.GetChild(i).gameObject;
            child.SetActive(false);
            Destroy(child);
        }
        refreshers.Clear();
        infoRows.Clear();
        sliderRows.Clear();
        conditionalRows = false;
        foreach (SettingsPages.Row r in page.rows)
            conditionalRows |= r.visible != null;

        // Info rows use one fixed height (stretching them to fill the page made them too tall); compact pages use short rows.
        float infoH = page.compact ? CompactH : InfoH;
        compactPage = page.compact;

        float y = 0f;
        foreach (SettingsPages.Row row in page.rows)
        {
            if (!SettingsPages.IsVisible(row))
                continue;
            switch (row.kind)
            {
                case SettingsPages.Kind.Info: y += AddInfo(row, y, infoH) + Gap; break;
                case SettingsPages.Kind.Toggle: y += AddToggle(row, y) + Gap; break;
                case SettingsPages.Kind.Choice: y += AddChoice(row, y) + Gap; break;
                case SettingsPages.Kind.Button: y += AddButton(row, y) + Gap; break;
                case SettingsPages.Kind.Slider: y += AddSlider(row, y) + Gap; break;
            }
        }
        RefreshInfo();
    }

    RectTransform NewRow(string name, float top, float height, bool background = true)
    {
        RectTransform r = NewRect(name, rows);
        r.anchorMin = new Vector2(0f, 1f);
        r.anchorMax = new Vector2(1f, 1f);
        r.pivot = new Vector2(0.5f, 1f);
        r.offsetMin = new Vector2(0f, -top - height);
        r.offsetMax = new Vector2(0f, -top);
        if (background)
            NewImage(r, RowBack, assets != null ? assets.round : null, 16f).raycastTarget = false;
        return r;
    }

    // Caption on top, the value below (wraps and shrinks when long).
    float AddInfo(SettingsPages.Row row, float top, float height)
    {
        if (compactPage)
            return AddCompactInfo(row, top, height);
        RectTransform r = NewRow(row.labelKey, top, height);
        TMP_Text caption = NewText(r, Loc.T(row.labelKey), CaptionSize, Color.white, FontStyles.Normal, TextAlignmentOptions.TopLeft);
        Stretch(caption.rectTransform, 16f, 10f, 16f, 0f);
        caption.rectTransform.anchorMin = new Vector2(0f, 1f);
        caption.rectTransform.offsetMin = new Vector2(16f, -10f - 24f);

        TMP_Text value = NewText(r, "", ValueSize, Color.white, FontStyles.Normal, TextAlignmentOptions.TopLeft);
        Stretch(value.rectTransform, 16f, 38f, 16f, 8f);
        value.textWrappingMode = TextWrappingModes.Normal;
        value.enableAutoSizing = true;
        value.fontSizeMin = 13f;
        value.fontSizeMax = ValueSize;
        infoRows.Add((value, row));
        return height;
    }

    // One short line: caption on the left, the value on the right (two small lines if it needs them).
    float AddCompactInfo(SettingsPages.Row row, float top, float height)
    {
        float split = row.wide ? 0.3f : 0.42f;   // where the caption ends and the value starts
        if (row.wide)
            height *= 1.6f;
        RectTransform r = NewRow(row.labelKey, top, height);
        TMP_Text caption = NewText(r, Loc.T(row.labelKey), CaptionSize, Color.white, FontStyles.Normal, TextAlignmentOptions.Left);
        Stretch(caption.rectTransform, 14f, 0f, 0f, 0f);
        caption.rectTransform.anchorMax = new Vector2(split, 1f);
        caption.textWrappingMode = TextWrappingModes.Normal;
        caption.enableAutoSizing = true;
        caption.fontSizeMin = 11f;
        caption.fontSizeMax = CaptionSize;
        TMP_Text value = NewText(r, "", ValueSize, Color.white, FontStyles.Normal, TextAlignmentOptions.Right);
        Stretch(value.rectTransform, 0f, 4f, 14f, 4f);
        value.rectTransform.anchorMin = new Vector2(split, 0f);
        value.textWrappingMode = TextWrappingModes.Normal;
        value.enableAutoSizing = true;
        value.fontSizeMin = 10f;
        value.fontSizeMax = ValueSize;
        if (row.tagGauge)
        {
            RectTransform area = NewRect("Gauge Area", r);
            Stretch(area, 0f, 0f, 14f, 0f);
            area.anchorMin = new Vector2(split, 0f);
            value.rectTransform.SetParent(area, false);
            TMP_Text number = NewText(area, "", 20f, Color.white, FontStyles.Bold, TextAlignmentOptions.Center);
            area.gameObject.AddComponent<TagLockGauge>().Build(area, value, number);
            return height;
        }
        infoRows.Add((value, row));
        return height;
    }

    // Label (and a short description) on the left, a switch on the right. The whole row is the button.
    float AddToggle(SettingsPages.Row row, float top)
    {
        RectTransform r = NewRow(row.labelKey, top, ToggleH);
        Image back = r.GetComponent<Image>();
        back.raycastTarget = true;
        bool hasDescription = !string.IsNullOrEmpty(row.descriptionKey);

        TMP_Text label = NewText(r, Loc.T(row.labelKey), HeaderSize, Color.white, FontStyles.Normal,
            hasDescription ? TextAlignmentOptions.TopLeft : TextAlignmentOptions.Left);
        Stretch(label.rectTransform, 16f, hasDescription ? 10f : 0f, 104f, hasDescription ? ToggleH - 10f - 30f : 0f);
        label.enableAutoSizing = true;      // a long label shrinks a little instead of being cut off
        label.fontSizeMin = HeaderSize * 0.75f;
        label.fontSizeMax = HeaderSize;
        if (hasDescription)
        {
            TMP_Text description = NewText(r, Loc.T(row.descriptionKey), DescSize, Muted, FontStyles.Normal, TextAlignmentOptions.TopLeft);
            Stretch(description.rectTransform, 16f, 42f, 104f, 6f);
            description.textWrappingMode = TextWrappingModes.Normal;
            description.enableAutoSizing = true;
            description.fontSizeMin = 11f;
            description.fontSizeMax = DescSize;
        }

        RectTransform track = NewRect("Switch", r);
        track.anchorMin = track.anchorMax = new Vector2(1f, 0.5f);
        track.pivot = new Vector2(1f, 0.5f);
        track.sizeDelta = new Vector2(76f, 42f);
        track.anchoredPosition = new Vector2(-16f, 0f);
        Image trackImage = NewImage(track, SwitchOff, assets != null ? assets.round : null, 21f);
        trackImage.raycastTarget = false;
        RectTransform knob = NewRect("Knob", track);
        knob.anchorMin = knob.anchorMax = new Vector2(0.5f, 0.5f);
        knob.sizeDelta = new Vector2(32f, 32f);
        Image knobImage = knob.gameObject.AddComponent<Image>();
        if (assets != null && assets.circle != null)
            knobImage.sprite = assets.circle;
        knobImage.raycastTarget = false;

        var button = r.gameObject.AddComponent<Button>();
        button.targetGraphic = back;
        SettingsPages.Row it = row;
        button.onClick.AddListener(() =>
        {
            it.setBool(!it.getBool());
            Commit();
        });

        void Refresh()
        {
            bool on = it.getBool();
            trackImage.color = on ? Accent : SwitchOff;
            knobImage.color = on ? AccentText : KnobOff;
            knob.anchoredPosition = new Vector2(on ? 17f : -17f, 0f);
        }
        Refresh();
        refreshers.Add(Refresh);
        return ToggleH;
    }

    // Label, then the options: side by side when there are two, one under the other when there are more.
    float AddChoice(SettingsPages.Row row, float top)
    {
        int n = row.optionKeys.Length;
        bool icons = row.optionIcons;
        bool sideBySide = icons || n <= 2;
        // Icon choices show the chosen option's name in the line under the label.
        bool hasDescription = icons || !string.IsNullOrEmpty(row.descriptionKey);
        float header = hasDescription ? 58f : 36f;
        float optionsH = sideBySide ? OptionH : n * OptionH + (n - 1) * OptionGap;
        float height = header + optionsH;
        RectTransform r = NewRow(row.labelKey, top, height, background: false);

        TMP_Text label = NewText(r, Loc.T(row.labelKey), HeaderSize, Color.white, FontStyles.Normal, TextAlignmentOptions.TopLeft);
        Stretch(label.rectTransform, 4f, 0f, 4f, 0f);
        label.rectTransform.anchorMin = new Vector2(0f, 1f);
        label.rectTransform.offsetMin = new Vector2(4f, -32f);
        TMP_Text description = null;
        if (hasDescription)
        {
            description = NewText(r, icons ? "" : Loc.T(row.descriptionKey), DescSize, Muted, FontStyles.Normal, TextAlignmentOptions.TopLeft);
            Stretch(description.rectTransform, 4f, 32f, 4f, 0f);
            description.rectTransform.anchorMin = new Vector2(0f, 1f);
            description.rectTransform.offsetMin = new Vector2(4f, -54f);
        }

        var backs = new Image[n];
        var marks = new Graphic[n];
        for (int i = 0; i < n; i++)
        {
            RectTransform o = NewRect("Option " + i, r);
            if (sideBySide)
            {
                float w = 1f / n;
                o.anchorMin = new Vector2(i * w, 1f);
                o.anchorMax = new Vector2((i + 1) * w, 1f);
                o.offsetMin = new Vector2(i == 0 ? 0f : OptionGap * 0.5f, -header - OptionH);
                o.offsetMax = new Vector2(i == n - 1 ? 0f : -OptionGap * 0.5f, -header);
            }
            else
            {
                float y0 = header + i * (OptionH + OptionGap);
                o.anchorMin = new Vector2(0f, 1f);
                o.anchorMax = new Vector2(1f, 1f);
                o.offsetMin = new Vector2(0f, -y0 - OptionH);
                o.offsetMax = new Vector2(0f, -y0);
            }
            backs[i] = NewImage(o, ButtonBack, assets != null ? assets.round : null, 12f);

            Sprite icon = icons && assets != null && assets.styleIcons != null && i < assets.styleIcons.Length
                ? assets.styleIcons[i] : null;
            if (icon != null)
            {
                RectTransform iconRect = NewRect("Icon", o);
                iconRect.anchorMin = iconRect.anchorMax = new Vector2(0.5f, 0.5f);
                iconRect.sizeDelta = new Vector2(IconSize, IconSize);
                var image = iconRect.gameObject.AddComponent<Image>();
                image.sprite = icon;
                image.preserveAspect = true;
                image.raycastTarget = false;
                marks[i] = image;
            }
            else
            {
                // Text option; an icon choice without its icon falls back to the option's initial.
                string text = Loc.T(row.optionKeys[i]);
                if (icons && text.Length > 0)
                    text = text.Substring(0, 1);
                TMP_Text t = NewText(o, text, OptionSize, Color.white, FontStyles.Bold,
                    sideBySide ? TextAlignmentOptions.Center : TextAlignmentOptions.Left);
                Stretch(t.rectTransform, sideBySide ? 6f : 18f, 0f, 6f, 0f);
                marks[i] = t;
            }

            int index = i;
            var button = o.gameObject.AddComponent<Button>();
            button.targetGraphic = backs[i];
            SettingsPages.Row it = row;
            button.onClick.AddListener(() =>
            {
                if (it.getIndex() == index)
                    return;
                it.setIndex(index);
                Commit();
            });
        }

        void Refresh()
        {
            int selected = row.getIndex();
            for (int i = 0; i < n; i++)
            {
                bool on = i == selected;
                backs[i].color = on ? Accent : ButtonBack;
                marks[i].color = on ? AccentText : Color.white;
            }
            if (icons && description != null && selected >= 0 && selected < n)
                description.text = Loc.F("view.current", Loc.T(row.optionKeys[selected]));
        }
        Refresh();
        refreshers.Add(Refresh);
        return height;
    }

    // Label and value on top, the slider below. Dragging applies at once (the open object menu moves);
    // it is saved a moment after the last change.
    float AddSlider(SettingsPages.Row row, float top)
    {
        RectTransform r = NewRow(row.labelKey, top, SliderH);
        TMP_Text label = NewText(r, Loc.T(row.labelKey), HeaderSize, Color.white, FontStyles.Normal, TextAlignmentOptions.TopLeft);
        Stretch(label.rectTransform, 16f, 10f, 100f, SliderH - 10f - 30f);
        label.enableAutoSizing = true;
        label.fontSizeMin = HeaderSize * 0.75f;
        label.fontSizeMax = HeaderSize;
        TMP_Text value = NewText(r, "", LabelSize, Accent, FontStyles.Bold, TextAlignmentOptions.TopRight);
        Stretch(value.rectTransform, 16f, 10f, 16f, SliderH - 10f - 30f);
        value.rectTransform.anchorMin = new Vector2(1f, 0f);
        value.rectTransform.offsetMin = new Vector2(-96f, value.rectTransform.offsetMin.y);

        // Slider: track, fill, round handle.
        RectTransform area = NewRect("Slider", r);
        Stretch(area, 22f, SliderH - 38f, 22f, 12f);
        Image track = NewImage(area, SwitchOff, assets != null ? assets.round : null, 6f);
        track.raycastTarget = true;
        RectTransform trackLine = NewRect("Track", area);
        trackLine.anchorMin = new Vector2(0f, 0.5f);
        trackLine.anchorMax = new Vector2(1f, 0.5f);
        trackLine.sizeDelta = new Vector2(0f, 8f);
        track.color = new Color(1f, 1f, 1f, 0f);    // the area only catches the pointer; the line is drawn below
        NewImage(trackLine, SwitchOff, assets != null ? assets.round : null, 4f).raycastTarget = false;

        RectTransform fillArea = NewRect("Fill Area", area);
        fillArea.anchorMin = new Vector2(0f, 0.5f);
        fillArea.anchorMax = new Vector2(1f, 0.5f);
        fillArea.sizeDelta = new Vector2(0f, 8f);
        RectTransform fill = NewRect("Fill", fillArea);
        fill.sizeDelta = Vector2.zero;
        NewImage(fill, Accent, assets != null ? assets.round : null, 4f).raycastTarget = false;

        RectTransform handleArea = NewRect("Handle Area", area);
        Stretch(handleArea, 0f, 0f, 0f, 0f);
        RectTransform handle = NewRect("Handle", handleArea);
        handle.anchorMin = new Vector2(0f, 0f);     // full height; the slider moves it along x
        handle.anchorMax = new Vector2(0f, 1f);
        handle.sizeDelta = new Vector2(30f, 0f);
        Image handleImage = handle.gameObject.AddComponent<Image>();
        if (assets != null && assets.circle != null)
            handleImage.sprite = assets.circle;
        handleImage.preserveAspect = true;
        handleImage.color = Color.white;

        Slider slider = area.gameObject.AddComponent<Slider>();
        slider.fillRect = fill;
        slider.handleRect = handle;
        slider.targetGraphic = handleImage;
        slider.direction = Slider.Direction.LeftToRight;
        slider.minValue = row.min;
        slider.maxValue = row.max;
        slider.wholeNumbers = false;
        var navigation = slider.navigation;
        navigation.mode = Navigation.Mode.None;
        slider.navigation = navigation;
        slider.SetValueWithoutNotify(row.getFloat());
        value.text = row.format(row.getFloat());

        SettingsPages.Row it = row;
        slider.onValueChanged.AddListener(raw =>
        {
            float v = Mathf.Clamp(Mathf.Round(raw / it.step) * it.step, it.min, it.max);
            value.text = it.format(v);
            if (Mathf.Approximately(v, it.getFloat()))
                return;
            it.setFloat(v);
            applying = true;
            try { AppSettings.NotifyChanged(save: false); }
            finally { applying = false; }
            saveAt = Time.unscaledTime + 0.5f;
        });

        // Changed elsewhere (the thumbstick): follow it.
        sliderRows.Add(() =>
        {
            float v = it.getFloat();
            if (!Mathf.Approximately(slider.value, v) && Mathf.Abs(slider.value - v) >= it.step * 0.5f)
            {
                slider.SetValueWithoutNotify(v);
                value.text = it.format(v);
            }
        });
        return SliderH;
    }

    // One wide button in the accent color.
    float AddButton(SettingsPages.Row row, float top)
    {
        RectTransform r = NewRow(row.labelKey, top, ButtonH, background: false);
        if (row.sideRun != null)
        {
            // A square trash button on the right; the main button takes the rest of the row.
            RectTransform side = NewRect("Clear", r);
            side.anchorMin = new Vector2(1f, 0f);
            side.anchorMax = new Vector2(1f, 1f);
            side.pivot = new Vector2(1f, 0.5f);
            side.sizeDelta = new Vector2(ButtonH, 0f);
            Image sideBack = NewImage(side, ButtonBack, assets != null ? assets.round : null, 14f);
            RectTransform iconRect = NewRect("Trash", side);
            iconRect.anchorMin = iconRect.anchorMax = new Vector2(0.5f, 0.5f);
            iconRect.sizeDelta = new Vector2(32f, 32f);
            DrawTrash(iconRect.gameObject.AddComponent<VectorGraphic>(), Color.white);
            var sideButton = side.gameObject.AddComponent<Button>();
            sideButton.targetGraphic = sideBack;
            SettingsPages.Row s = row;
            sideButton.onClick.AddListener(() => s.sideRun?.Invoke());

            RectTransform main = NewRect("Main", r);
            Stretch(main, 0f, 0f, ButtonH + Gap, 0f);
            r = main;
        }
        Image back = NewImage(r, Accent, assets != null ? assets.round : null, 14f);
        TMP_Text label = NewText(r, Loc.T(row.labelKey), LabelSize, AccentText, FontStyles.Bold, TextAlignmentOptions.Center);
        Stretch(label.rectTransform, 8f, 0f, 8f, 0f);
        var button = r.gameObject.AddComponent<Button>();
        button.targetGraphic = back;
        SettingsPages.Row it = row;
        button.onClick.AddListener(() => it.run?.Invoke());
        return ButtonH;
    }

    // A small trash can (lid, handle, body with two lines), drawn in a 32 x 32 box around its center.
    static void DrawTrash(VectorGraphic g, Color c)
    {
        g.Begin();
        const float w = 2.6f;
        g.Line(new Vector2(-11f, 9f), new Vector2(11f, 9f), w, c);            // lid
        g.Line(new Vector2(-4f, 9f), new Vector2(-4f, 13f), w, c);            // handle
        g.Line(new Vector2(-4f, 13f), new Vector2(4f, 13f), w, c);
        g.Line(new Vector2(4f, 13f), new Vector2(4f, 9f), w, c);
        g.Line(new Vector2(-8.5f, 5f), new Vector2(-7f, -13f), w, c);         // body
        g.Line(new Vector2(-7f, -13f), new Vector2(7f, -13f), w, c);
        g.Line(new Vector2(7f, -13f), new Vector2(8.5f, 5f), w, c);
        g.Line(new Vector2(-2.5f, 1f), new Vector2(-2.5f, -9f), w, c);        // lines on the body
        g.Line(new Vector2(2.5f, 1f), new Vector2(2.5f, -9f), w, c);
        g.End();
    }

    // ---------- helpers ----------

    static RectTransform NewRect(string name, Transform parent)
    {
        var go = new GameObject(name, typeof(RectTransform));
        go.layer = parent.gameObject.layer;
        go.transform.SetParent(parent, false);
        return (RectTransform)go.transform;
    }

    static void Stretch(RectTransform r, float left, float top, float right, float bottom)
    {
        r.anchorMin = Vector2.zero;
        r.anchorMax = Vector2.one;
        r.offsetMin = new Vector2(left, bottom);
        r.offsetMax = new Vector2(-right, -top);
    }

    // A full-width strip at the top of the panel (inside the padding).
    static void Place(RectTransform r, float top, float height)
    {
        r.anchorMin = new Vector2(0f, 1f);
        r.anchorMax = new Vector2(1f, 1f);
        r.pivot = new Vector2(0.5f, 1f);
        r.offsetMin = new Vector2(Pad, -top - height);
        r.offsetMax = new Vector2(-Pad, -top);
    }

    // An image filling its parent. With the rounded sprite (40 px corners), radius sets the corner size in canvas
    // units (pixelsPerUnitMultiplier = 40 / radius); spriteCorner is the sprite's corner size in pixels.
    static Image NewImage(RectTransform parent, Color color, Sprite sprite, float radius, float spriteCorner = 40f)
    {
        RectTransform r = parent.GetComponent<Image>() == null && parent.GetComponent<TMP_Text>() == null
            ? parent : NewRect("Image", parent);
        if (r != parent)
            Stretch(r, 0f, 0f, 0f, 0f);
        var image = r.gameObject.AddComponent<Image>();
        image.color = color;
        if (sprite != null)
        {
            image.sprite = sprite;
            image.type = Image.Type.Sliced;
            image.pixelsPerUnitMultiplier = spriteCorner / Mathf.Max(radius, 1f);
        }
        return image;
    }

    static TMP_Text NewText(RectTransform parent, string text, float size, Color color, FontStyles style, TextAlignmentOptions align)
    {
        RectTransform r = NewRect("Text", parent);
        var t = r.gameObject.AddComponent<TextMeshProUGUI>();
        Loc.ApplyFont(t);
        t.text = text;
        t.fontSize = size;
        t.color = color;
        t.fontStyle = style;
        t.alignment = align;
        t.textWrappingMode = TextWrappingModes.NoWrap;
        t.overflowMode = TextOverflowModes.Ellipsis;
        t.raycastTarget = false;
        return t;
    }
}
