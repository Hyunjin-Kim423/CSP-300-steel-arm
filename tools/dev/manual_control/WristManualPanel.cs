using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using TMPro;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

// Manual control of the arm, on the hand (wrist) menu: wrist menu > Debug > Manual control.
// Works with the dashboard's manual modes (5, or 6 = dry run): tools/steelarm/manual_arm.py moves the arm.
//
//   left panel   arm preview (side view: one arrow per joint; white = now, dashed yellow = target, green = selected),
//                angle and motor value of the selected joint, mini views (pan from above, roll from the hand's end,
//                gripper), joint chips, Home pose
//   right strip  close (back to the settings), a spring slider: push the knob up / down to change the selected
//                joint (the farther, the faster); let go and it springs back to the middle and the change stops
//
// The app keeps the targets (raw motor values) and sends them; the node moves each joint toward its target at a safe
// speed inside its range, and sends back where the joints are. A target past the range simply stops at its end.
public class WristManualPanel : MonoBehaviour
{
    const string StateTopic = "/steelarm/manual_state";
    const string CommandTopic = "/steelarm/manual_cmd";
    const float StaleSeconds = 2f;
    const float MaxDegPerSecond = 45f;     // spring slider pushed all the way (the arm itself is limited to 40 deg/s)
    const float SliderDeadZone = 0.12f;    // a slight push does nothing
    const float TicksPerDeg = 4096f / 360f;
    static readonly string[] Joints = { "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper" };
    static readonly string[] ChipKeys = { "man.pan", "man.lift", "man.elbow", "man.wrist", "man.roll", "man.grip" };

    // look (same palette as the settings panel)
    static readonly Color Panel = new Color(0.07f, 0.078f, 0.094f, 0.93f);
    static readonly Color Border = new Color(1f, 1f, 1f, 0.16f);
    static readonly Color Card = new Color(1f, 1f, 1f, 0.05f);
    static readonly Color ButtonBack = new Color(1f, 1f, 1f, 0.08f);
    static readonly Color Accent = new Color(0.29f, 0.87f, 0.5f, 1f);
    static readonly Color AccentBack = new Color(0.29f, 0.87f, 0.5f, 0.2f);
    static readonly Color Yellow = new Color(0.96f, 0.77f, 0.09f, 1f);
    static readonly Color Now = new Color(0.91f, 0.92f, 0.93f, 1f);
    static readonly Color Muted = new Color(0.67f, 0.69f, 0.73f, 1f);
    static readonly Color Faint = new Color(1f, 1f, 1f, 0.22f);
    static readonly Color Close = new Color(0.73f, 0.11f, 0.11f, 1f);
    static readonly Color Warn = new Color(0.99f, 0.83f, 0.3f, 1f);

    [Serializable]
    class State
    {
        public bool dry;
        public string[] joints;
        public float[] raw, target, min, max, zero, sign;
        public bool[] percent;
        public bool following;
    }

    // layout (canvas units; the panel is the settings panel's size, the strip sits to its right)
    const float Pad = 20f, StripGap = 12f, StripWidth = 84f;

    SteelArmUIAssets assets;
    RectTransform root;
    TMP_Text subtitle, readout;
    VectorGraphic preview, panView, rollView, gripView;
    readonly Image[] chipBacks = new Image[6];
    readonly TMP_Text[] chipTexts = new TMP_Text[6];
    readonly Image[] cardBacks = new Image[3];
    ROSConnection ros;
    State state;
    float stateTime = -1f;
    float[] target;                        // raw, kept by the app while the user edits
    float lastEditTime = -10f;
    float lastSendTime, lastPingTime;
    bool dirty;
    int selected = 3;                      // wrist
    SpringSlider slider;
    VectorGraphic sliderView;

    public static event Action CloseRequested;
    public static event Action Shown;
    RectTransform strip;

    // The strip goes on the side away from the hand that holds the menu (so it never covers the palm).
    public void SetStripSide(bool right)
    {
        if (strip == null)
            return;
        strip.anchorMin = new Vector2(right ? 1f : 0f, 0f);
        strip.anchorMax = new Vector2(right ? 1f : 0f, 1f);
        strip.pivot = new Vector2(right ? 0f : 1f, 0.5f);
        strip.anchoredPosition = new Vector2(right ? StripGap : -StripGap, 0f);
    }

    public void Build(SteelArmUIAssets uiAssets)
    {
        assets = uiAssets;
        root = (RectTransform)transform;
        var canvas = gameObject.AddComponent<Canvas>();
        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = Camera.main;
        gameObject.AddComponent<UnityEngine.XR.Interaction.Toolkit.UI.TrackedDeviceGraphicRaycaster>();
        float W = root.sizeDelta.x, H = root.sizeDelta.y;

        // ----- left panel
        RectTransform panel = NewRect("Panel", root);
        Stretch(panel, 0f, 0f, 0f, 0f);
        Image plate = NewImage(panel, Panel, assets != null ? assets.round : null, 28f);
        plate.raycastTarget = true;
        if (assets != null && assets.roundOutline != null)
            Stretch(NewImage(NewRect("Outline", panel), Border, assets.roundOutline, 28f, 42f).rectTransform, 0f, 0f, 0f, 0f);

        TMP_Text title = NewText(panel, Loc.T("man.title"), 30f, Color.white, FontStyles.Bold, TextAlignmentOptions.TopLeft);
        Place(title.rectTransform, 18f, 40f);
        subtitle = NewText(panel, Loc.T("man.subtitle"), 14f, Muted, FontStyles.Normal, TextAlignmentOptions.TopLeft);
        Place(subtitle.rectTransform, 56f, 20f);

        // preview box: side view + readout
        float pTop = 84f, pH = 236f;
        RectTransform box = NewRect("Preview", panel);
        Place(box, pTop, pH);
        NewImage(box, Card, assets != null ? assets.round : null, 16f).raycastTarget = false;
        preview = NewVector(box);
        readout = NewText(box, "", 16f, Color.white, FontStyles.Normal, TextAlignmentOptions.Center);
        readout.richText = true;
        var rr = readout.rectTransform;
        rr.anchorMin = new Vector2(0f, 0f);
        rr.anchorMax = new Vector2(1f, 0f);
        rr.pivot = new Vector2(0.5f, 0f);
        rr.offsetMin = new Vector2(10f, 8f);
        rr.offsetMax = new Vector2(-10f, 34f);
        readout.enableAutoSizing = true;
        readout.fontSizeMin = 11f;
        readout.fontSizeMax = 16f;

        // mini views: pan (top view), roll (end view), gripper
        float cTop = pTop + pH + 10f, cH = 92f, cw = (W - 2 * Pad - 2 * 8f) / 3f;
        string[] cardLabels = { "man.viewPan", "man.viewRoll", "man.viewGrip" };
        int[] cardJoint = { 0, 4, 5 };
        VectorGraphic[] views = new VectorGraphic[3];
        for (int i = 0; i < 3; i++)
        {
            RectTransform c = NewRect("Card " + i, panel);
            c.anchorMin = c.anchorMax = new Vector2(0f, 1f);
            c.pivot = new Vector2(0f, 1f);
            c.anchoredPosition = new Vector2(Pad + i * (cw + 8f), -cTop);
            c.sizeDelta = new Vector2(cw, cH);
            cardBacks[i] = NewImage(c, Card, assets != null ? assets.round : null, 12f);
            views[i] = NewVector(c);
            TMP_Text label = NewText(c, Loc.T(cardLabels[i]), 12f, Muted, FontStyles.Normal, TextAlignmentOptions.Bottom);
            Stretch(label.rectTransform, 2f, 0f, 2f, 6f);
            int joint = cardJoint[i];
            var button = c.gameObject.AddComponent<Button>();
            button.targetGraphic = cardBacks[i];
            button.onClick.AddListener(() => selected = joint);
        }
        panView = views[0];
        rollView = views[1];
        gripView = views[2];

        // joint chips (2 x 3)
        float chTop = cTop + cH + 10f, chH = 46f;
        for (int i = 0; i < 6; i++)
        {
            int col = i % 3, row = i / 3, index = i;
            RectTransform c = NewRect("Chip " + i, panel);
            c.anchorMin = c.anchorMax = new Vector2(0f, 1f);
            c.pivot = new Vector2(0f, 1f);
            c.anchoredPosition = new Vector2(Pad + col * (cw + 8f), -(chTop + row * (chH + 8f)));
            c.sizeDelta = new Vector2(cw, chH);
            chipBacks[i] = NewImage(c, ButtonBack, assets != null ? assets.round : null, 12f);
            chipTexts[i] = NewText(c, Loc.T(ChipKeys[i]), 18f, Color.white, FontStyles.Bold, TextAlignmentOptions.Center);
            Stretch(chipTexts[i].rectTransform, 4f, 0f, 4f, 0f);
            chipTexts[i].enableAutoSizing = true;
            chipTexts[i].fontSizeMin = 12f;
            chipTexts[i].fontSizeMax = 18f;
            var button = c.gameObject.AddComponent<Button>();
            button.targetGraphic = chipBacks[i];
            button.onClick.AddListener(() => selected = index);
        }

        // Home pose
        RectTransform home = NewRect("Home", panel);
        home.anchorMin = new Vector2(0f, 0f);
        home.anchorMax = new Vector2(1f, 0f);
        home.pivot = new Vector2(0.5f, 0f);
        home.offsetMin = new Vector2(Pad, Pad);
        home.offsetMax = new Vector2(-Pad, Pad + 50f);
        Image homeBack = NewImage(home, ButtonBack, assets != null ? assets.round : null, 14f);
        TMP_Text homeText = NewText(home, Loc.T("man.home"), 19f, Color.white, FontStyles.Bold, TextAlignmentOptions.Center);
        Stretch(homeText.rectTransform, 0f, 0f, 0f, 0f);
        var homeButton = home.gameObject.AddComponent<Button>();
        homeButton.targetGraphic = homeBack;
        homeButton.onClick.AddListener(() => { Send("{\"home\":true}"); lastEditTime = -10f; target = null; });

        // ----- right strip: close, up, down
        strip = NewRect("Strip", root);
        strip.anchorMin = new Vector2(1f, 0f);
        strip.anchorMax = new Vector2(1f, 1f);
        strip.pivot = new Vector2(0f, 0.5f);
        strip.anchoredPosition = new Vector2(StripGap, 0f);
        strip.sizeDelta = new Vector2(StripWidth, 0f);

        RectTransform close = StripItem(strip, "Close", 0f, StripWidth);
        Image closeBack = NewImage(close, Close, assets != null ? assets.round : null, 16f);
        VectorGraphic x = NewVector(close);
        x.Begin();
        float s = StripWidth * 0.22f;
        x.Line(new Vector2(-s, -s), new Vector2(s, s), 5f, Color.white);
        x.Line(new Vector2(-s, s), new Vector2(s, -s), 5f, Color.white);
        x.End();
        var closeButton = close.gameObject.AddComponent<Button>();
        closeButton.targetGraphic = closeBack;
        closeButton.onClick.AddListener(() => CloseRequested?.Invoke());

        // Spring slider (a jog dial and up / down buttons were tried first: hard to use by poking).
        float sTop = StripWidth + 16f;
        RectTransform track = StripItem(strip, "Slider", sTop, H - sTop);
        Image trackBack = NewImage(track, Panel, assets != null ? assets.round : null, StripWidth * 0.5f);
        trackBack.raycastTarget = true;
        if (assets != null && assets.roundOutline != null)
            Stretch(NewImage(NewRect("Outline", track), Border, assets.roundOutline, StripWidth * 0.5f, 42f).rectTransform, 0f, 0f, 0f, 0f);
        sliderView = NewVector(track);
        slider = track.gameObject.AddComponent<SpringSlider>();
        slider.knobMargin = StripWidth * 0.5f;
    }

    RectTransform StripItem(RectTransform strip, string name, float top, float height)
    {
        RectTransform r = NewRect(name, strip);
        r.anchorMin = new Vector2(0f, 1f);
        r.anchorMax = new Vector2(1f, 1f);
        r.pivot = new Vector2(0.5f, 1f);
        r.offsetMin = new Vector2(0f, -top - height);
        r.offsetMax = new Vector2(0f, -top);
        return r;
    }

    void OnEnable()
    {
        if (ros == null)
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>(CommandTopic);
            ros.Subscribe<StringMsg>(StateTopic, OnState);
        }
        target = null;          // take the arm's targets again
        lastEditTime = -10f;
        Shown?.Invoke();        // menu re-shown: re-pick the strip side
    }


    void OnState(StringMsg msg)
    {
        try
        {
            var s = JsonUtility.FromJson<State>(msg.data);
            if (s == null || s.raw == null || s.raw.Length != Joints.Length)
                return;
            state = s;
            stateTime = Time.unscaledTime;
            // While the user is not editing, follow the node's targets (Home, a hold after a lost link, ...).
            if (target == null || Time.unscaledTime - lastEditTime > 1f)
                target = (float[])s.target.Clone();
        }
        catch (Exception e)
        {
            Debug.LogWarning("[steelarm] Manual state could not be read: " + e.Message);
        }
    }

    bool Fresh => state != null && Time.unscaledTime - stateTime < StaleSeconds;

    // Changes the selected joint's target by `deg` degrees of its display angle (or % for the gripper).
    void Nudge(float deg)
    {
        if (!Fresh || target == null)
            return;
        int j = selected;
        float delta = state.percent[j] ? deg / 100f * (state.max[j] - state.min[j]) : deg * TicksPerDeg * Sign(j);
        target[j] = Mathf.Clamp(target[j] + delta, state.min[j], state.max[j]);
        lastEditTime = Time.unscaledTime;
        dirty = true;
    }

    float Sign(int j) => state.sign[j] < 0 ? -1f : 1f;

    void Update()
    {
        // Spring slider: rate control. Squared, so small pushes are fine and a full push is fast.
        float v = slider != null ? slider.Value : 0f;
        if (Mathf.Abs(v) > SliderDeadZone)
        {
            float k = (Mathf.Abs(v) - SliderDeadZone) / (1f - SliderDeadZone);
            Nudge(Mathf.Sign(v) * k * k * MaxDegPerSecond * Time.unscaledDeltaTime);
        }

        // send: targets when changed (at most 20 per second), "panel open" a few times a second
        float now = Time.unscaledTime;
        if (dirty && now - lastSendTime > 0.05f && target != null)
        {
            dirty = false;
            lastSendTime = lastPingTime = now;
            var parts = new List<string>();
            for (int j = 0; j < Joints.Length; j++)
                parts.Add($"\"{Joints[j]}\":{Mathf.RoundToInt(target[j])}");
            Send("{\"targets\":{" + string.Join(",", parts) + "}}");
        }
        else if (now - lastPingTime > 0.25f)
        {
            lastPingTime = now;
            Send("{\"ping\":1}");
        }
        Draw();
    }

    void Send(string json)
    {
        if (ros != null)
            ros.Publish(CommandTopic, new StringMsg(json));
    }

    // ---------- drawing ----------

    float Angle(int j, float raw) => state.percent[j]
        ? (raw - state.min[j]) / Mathf.Max(1f, state.max[j] - state.min[j]) * 100f
        : (raw - state.zero[j]) * Sign(j) / TicksPerDeg;

    void Draw()
    {
        for (int i = 0; i < 6; i++)
        {
            bool on = i == selected;
            chipBacks[i].color = on ? AccentBack : ButtonBack;
            chipTexts[i].color = on ? Accent : Color.white;
        }
        int[] cardJoint = { 0, 4, 5 };
        for (int i = 0; i < 3; i++)
            cardBacks[i].color = cardJoint[i] == selected ? AccentBack : Card;

        bool fresh = Fresh && target != null;
        subtitle.text = !Fresh ? Loc.T("man.noNode") : state.dry ? Loc.T("man.dry") : Loc.T("man.subtitle");
        subtitle.color = Fresh ? Muted : Warn;
        Loc.ApplyFont(subtitle);

        DrawPreview(fresh);
        DrawPan(fresh);
        DrawRoll(fresh);
        DrawGrip(fresh);
        DrawSlider();

        if (fresh)
        {
            int j = selected;
            string unit = state.percent[j] ? "%" : "°";
            readout.text = $"<color=#A8AEB8>{Loc.T("man.angle")}</color> {Angle(j, state.raw[j]):0}{unit}  >  " +
                           $"<color=#F5C518>{Angle(j, target[j]):0}{unit}</color>     " +
                           $"<color=#A8AEB8>{Loc.T("man.motor")}</color> {state.raw[j]:0}";
        }
        else
        {
            readout.text = "";
        }
        Loc.ApplyFont(readout);
    }

    // Side view: upper arm, forearm, hand as arrows, with the arm model of arm_pointer/mapping.py (PlanarArm, from
    // so101_new_calib_abs.urdf). At all-zero angles the parts are NOT an exact "L": the upper arm is 76.03 deg above
    // the horizontal front, the forearm 2.21 deg, the hand -2.84 deg. + angle tilts everything after the joint down.
    // The zero values come from params.yaml (first guesses from photos, see there).
    void DrawPreview(bool fresh)
    {
        Rect r = ((RectTransform)preview.transform).rect;
        preview.Begin();
        float groundY = r.yMin + 52f;
        preview.Line(new Vector2(r.xMin + 22f, groundY), new Vector2(r.xMax - 22f, groundY), 1.5f, Faint);
        Vector2 basePoint = new Vector2(r.center.x - 30f, groundY + 12f);
        preview.FillRect(new Rect(basePoint.x - 18f, groundY, 36f, 12f), new Color(1f, 1f, 1f, 0.28f));
        if (fresh)
        {
            Chain(basePoint, target, Yellow, true);
            Chain(basePoint, state.raw, Now, false);
        }
        preview.End();
    }

    void Chain(Vector2 start, float[] raw, Color color, bool dashed)
    {
        // Real lengths 0.116 / 0.135 / 0.159 m (hand = wrist axis to the gripper tip) at 380 px/m;
        // the hand arrow stops where the jaws (14 px) start, so the jaw tips are the gripper tip.
        float[] lengths = { 44f, 51f, 61f - 14f };
        float[] zeroPitch = { 76.03f, 2.21f, -2.84f };
        float a = 90f, bend = 0f;
        Vector2 p = start;
        for (int k = 0; k < 3; k++)
        {
            int j = k + 1;   // lift, elbow, wrist
            bend += Angle(j, raw[j]);
            a = zeroPitch[k] - bend;
            Vector2 q = p + new Vector2(Mathf.Cos(a * Mathf.Deg2Rad), Mathf.Sin(a * Mathf.Deg2Rad)) * lengths[k];
            bool hi = !dashed && selected == j;
            preview.Arrow(p, q, hi ? 6f : 4.5f, hi ? Accent : color, dashed);
            p = q;
        }
        // gripper jaws at the tip
        float open = 3f + Angle(5, raw[5]) * 0.09f;
        Vector2 dir = new Vector2(Mathf.Cos(a * Mathf.Deg2Rad), Mathf.Sin(a * Mathf.Deg2Rad));
        Vector2 n = new Vector2(-dir.y, dir.x);
        Color jaw = !dashed && selected == 5 ? Accent : color;
        foreach (float side in new[] { -1f, 1f })
        {
            Vector2 b = p + n * (open * side);
            if (dashed) preview.Dashed(p, b, 2.5f, jaw, 3f, 3f); else preview.Line(p, b, 3f, jaw);
            if (dashed) preview.Dashed(b, b + dir * 14f, 2.5f, jaw, 4f, 3f); else preview.Line(b, b + dir * 14f, 3.5f, jaw);
        }
    }

    Vector2 MiniCenter(VectorGraphic g) => ((RectTransform)g.transform).rect.center + new Vector2(0f, 9f);

    void DrawPan(bool fresh)
    {
        panView.Begin();
        Vector2 c = MiniCenter(panView);
        panView.Circle(c, 24f, 2f, Faint);
        if (fresh)
        {
            DialArrow(panView, c, 90f + Angle(0, target[0]), Yellow, true);
            DialArrow(panView, c, 90f + Angle(0, state.raw[0]), selected == 0 ? Accent : Now, false);
        }
        panView.End();
    }

    void DialArrow(VectorGraphic g, Vector2 c, float deg, Color color, bool dashed)
    {
        Vector2 d = new Vector2(Mathf.Cos(deg * Mathf.Deg2Rad), Mathf.Sin(deg * Mathf.Deg2Rad));
        g.Arrow(c, c + d * 20f, dashed ? 2.5f : 3.5f, color, dashed);
    }

    void DrawRoll(bool fresh)
    {
        rollView.Begin();
        Vector2 c = MiniCenter(rollView);
        rollView.Circle(c, 24f, 2f, Faint);
        if (fresh)
        {
            RollBar(c, Angle(4, target[4]), Yellow, true);
            RollBar(c, Angle(4, state.raw[4]), selected == 4 ? Accent : Now, false);
        }
        rollView.End();
    }

    void RollBar(Vector2 c, float deg, Color color, bool dashed)
    {
        Vector2 d = new Vector2(Mathf.Cos((90f + deg) * Mathf.Deg2Rad), Mathf.Sin((90f + deg) * Mathf.Deg2Rad));
        Vector2 n = new Vector2(-d.y, d.x);
        float w = dashed ? 2.5f : 3.5f;
        if (dashed) rollView.Dashed(c - d * 17f, c + d * 17f, w, color, 4f, 3f); else rollView.Line(c - d * 17f, c + d * 17f, w, color);
        rollView.Line(c + d * 17f - n * 6f, c + d * 17f + n * 6f, w, color);   // the jaws' side
    }

    void DrawGrip(bool fresh)
    {
        gripView.Begin();
        Vector2 c = MiniCenter(gripView);
        if (fresh)
        {
            Jaws(c, Angle(5, target[5]), Yellow, true);
            Jaws(c, Angle(5, state.raw[5]), selected == 5 ? Accent : Now, false);
        }
        else
        {
            Jaws(c, 30f, Faint, false);
        }
        gripView.End();
    }

    void Jaws(Vector2 c, float percent, Color color, bool dashed)
    {
        float o = 6f + Mathf.Clamp(percent, 0f, 100f) * 0.13f, w = dashed ? 2.5f : 3.5f;
        Vector2 bl = c + new Vector2(-o, -12f), br = c + new Vector2(o, -12f);
        if (dashed)
        {
            gripView.Dashed(bl, bl + new Vector2(0f, 26f), w, color, 4f, 3f);
            gripView.Dashed(br, br + new Vector2(0f, 26f), w, color, 4f, 3f);
            gripView.Dashed(bl, br, w, color, 4f, 3f);
        }
        else
        {
            gripView.Line(bl, bl + new Vector2(0f, 26f), w, color);
            gripView.Line(br, br + new Vector2(0f, 26f), w, color);
            gripView.Line(bl, br, w, color);
        }
    }

    void DrawSlider()
    {
        Rect r = ((RectTransform)sliderView.transform).rect;
        float m = slider.knobMargin, top = r.yMax - m, bottom = r.yMin + m, mid = (top + bottom) * 0.5f, half = (top - bottom) * 0.5f;
        float x = r.center.x, knobY = mid + slider.Value * half;
        sliderView.Begin();
        sliderView.Line(new Vector2(x, bottom), new Vector2(x, top), 4f, Faint);                     // rail
        sliderView.Line(new Vector2(x - 16f, mid), new Vector2(x + 16f, mid), 2f, Faint);            // center mark
        if (Mathf.Abs(slider.Value) > 0.01f)
            sliderView.Line(new Vector2(x, mid), new Vector2(x, knobY), 7f, Accent);                 // how far it is pushed
        float h = 10f;                                                                                // + / - ends
        sliderView.Triangle(new Vector2(x, r.yMax - 14f), new Vector2(x - h, r.yMax - 14f - h * 1.4f), new Vector2(x + h, r.yMax - 14f - h * 1.4f), Muted);
        sliderView.Triangle(new Vector2(x, r.yMin + 14f), new Vector2(x - h, r.yMin + 14f + h * 1.4f), new Vector2(x + h, r.yMin + 14f + h * 1.4f), Muted);
        sliderView.Disc(new Vector2(x, knobY), m - 10f, slider.Held ? Accent : Color.white, 32);   // knob
        sliderView.End();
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

    static void Place(RectTransform r, float top, float height)
    {
        r.anchorMin = new Vector2(0f, 1f);
        r.anchorMax = new Vector2(1f, 1f);
        r.pivot = new Vector2(0.5f, 1f);
        r.offsetMin = new Vector2(Pad, -top - height);
        r.offsetMax = new Vector2(-Pad, -top);
    }

    static VectorGraphic NewVector(RectTransform parent)
    {
        RectTransform r = NewRect("Vector", parent);
        Stretch(r, 0f, 0f, 0f, 0f);
        return r.gameObject.AddComponent<VectorGraphic>();
    }

    // An image on the parent itself (or a stretched child if it already has a graphic).
    // radius: corner size in canvas units for the rounded sprite (40 px corners); spriteCorner 0 = not sliced.
    static Image NewImage(RectTransform parent, Color color, Sprite sprite, float radius, float spriteCorner = 40f)
    {
        RectTransform r = parent.GetComponent<Graphic>() == null ? parent : NewRect("Image", parent);
        if (r != parent)
            Stretch(r, 0f, 0f, 0f, 0f);
        var image = r.gameObject.AddComponent<Image>();
        image.color = color;
        if (sprite != null)
        {
            image.sprite = sprite;
            if (spriteCorner > 0f)
            {
                image.type = Image.Type.Sliced;
                image.pixelsPerUnitMultiplier = spriteCorner / Mathf.Max(radius, 1f);
            }
            else
            {
                image.preserveAspect = true;
            }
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

// Spring slider: Value -1 (bottom) .. +1 (top) follows the pointer while pressed (pressing anywhere on the track moves
// the knob there, so a poke works too); let go and it springs back to 0.
public class SpringSlider : MonoBehaviour, IPointerDownHandler, IDragHandler, IPointerUpHandler
{
    public float knobMargin = 40f;      // the knob's travel stops this far from the ends (canvas units)
    public float Value { get; private set; }
    public bool Held { get; private set; }
    const float SpringBack = 12f;       // how fast the knob returns to the middle

    public void OnPointerDown(PointerEventData e)
    {
        Held = true;
        Follow(e);
    }

    public void OnDrag(PointerEventData e) => Follow(e);

    public void OnPointerUp(PointerEventData e) => Held = false;

    void OnDisable()
    {
        Held = false;
        Value = 0f;
    }

    void Update()
    {
        if (!Held && Value != 0f)
        {
            Value = Mathf.MoveTowards(Value, 0f, SpringBack * Time.unscaledDeltaTime);
            if (Mathf.Abs(Value) < 0.01f)
                Value = 0f;
        }
    }

    void Follow(PointerEventData e)
    {
        RaycastResult hit = e.pointerCurrentRaycast;
        if (!hit.isValid)
            return;
        var rect = (RectTransform)transform;
        Vector3 local = rect.InverseTransformPoint(hit.worldPosition);
        Rect r = rect.rect;
        float half = (r.height - 2f * knobMargin) * 0.5f;
        if (half <= 1f)
            return;
        Value = Mathf.Clamp((local.y - r.center.y) / half, -1f, 1f);
    }
}
