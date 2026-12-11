using System.Collections.Generic;
using TMPro;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UI;
using UnityEngine.XR.Interaction.Toolkit.UI;

// Object action menu: a ring of rectangular-ish segments beside the selected object.
//
//         [ X ]  <- cancel: fixed size and place at the top
//              [ Point ]   common actions (orange border), from robot_actions.json "common"
//   CUP ______ [ Greet ]
//   Confidence [ Grab  ]   the object's own actions (green border)
//      /       [ Push  ]
//     o  <- object
//
// - The action arc starts a little below the cancel button and grows with the number of actions
//   (base arc for up to 3, + "arc per action" for each more), never past the vertical line at the bottom.
// - The title line: as long as the name (at least a base length); its slanted part runs to the object, so it gets
//   longer or shorter as the menu follows the gaze up / down. The horizontal part bends with it (45 degree slant),
//   but never shorter than the name.
// - Hover: the segment's own color, brighter, and it pops out a little. Press: it sinks back onto its back plate (z).
//   The action is chosen on pinch / trigger PRESS (the segment under the ray then), and sent on release:
//   the ray often moves while pinching.
// - Every segment has a darker plate behind it, a little behind in depth (local z): it shows when seen at an angle.
// - The ring sits on the side away from the object (mirrored when the object is on its right).
// - Follows the gaze like the old radial menu; thumbstick forward / back changes the distance.
// Sizes come from the "Action menu tuning" window (AppSettings am*), live.
public class ActionMenu : MonoBehaviour
{
    // Design colors (same palette as the wrist settings panel).
    static readonly Color PanelBase = new Color(18 / 255f, 20 / 255f, 24 / 255f, 1f);
    static readonly Color Common = Hex(0xFB923C);     // orange
    static readonly Color Own = Hex(0x4ADE80);        // green (the settings accent)
    static readonly Color Cancel = Hex(0xEF4444);     // red
    static readonly Color Unavailable = Hex(0x6B7280);
    static readonly Color BackPlate = new Color(6 / 255f, 7 / 255f, 9 / 255f, 0.9f);
    static readonly Color Muted = new Color(0.67f, 0.69f, 0.73f, 1f);
    static readonly Color LineColor = Hex(0xC9CDD4);

    const float CanvasScale = 0.00045f;     // meters per canvas unit at "menu scale" 1 (outer radius 250 = 11 cm)
    const float CancelHigh = 118f, CancelLow = 92f;   // the cancel arc for the ring on the right (mirrored on the left)
    const float LineY = -12f, TitleGap = 14f, TitleBaseLength = 230f, TitleMaxLength = 700f;
    const float BackDrop = 2f;     // the back plates sit "am depth" behind the segments (local z), and this much lower
    const float AppearTime = 0.25f, AppearStagger = 0.04f, CloseTime = 0.18f;

    // Follow (same as the old radial menu).
    const float MinSideAngle = 12f, FollowSpeed = 3f, InFrontOfObject = 0.15f, MinDistance = 0.3f, MaxDistance = 1.2f;
    const float HeightOffset = 0.03f, StickSpeed = 0.4f, StickDeadZone = 0.25f, MirrorHysteresis = 24f;
    const float LineWidth = 0.003f, DotRadius = 0.008f;
    const int DotSegments = 16;

    class Segment
    {
        public ActionCatalog.Action action;     // null: the cancel button
        public Color color;
        public bool available;
        public float lo, hi;                    // angles (degrees) on the current side
        public ArcSegmentGraphic back, front;
        public ArcHitArea hit;
        public RectTransform labelRect;
        public TMP_Text label;
        public VectorGraphic icon;              // the cancel X
        public float hover, press, appear;      // animated 0..1
        public float appearDelay;
    }

    static Material s_LineMaterial;

    MenuTarget target;
    Transform head;
    RectTransform root, backs, fronts, hits, catcher;
    TMP_Text title, info;
    LineRenderer connector, anchorDot;
    readonly List<Segment> segments = new List<Segment>();
    readonly Vector3[] linePoints = new Vector3[3];
    readonly Vector3[] dot = new Vector3[DotSegments];
    int hovered = -1, pressed = -1;
    int side = 1;                   // +1: ring on the right (object on the left), -1: mirrored
    float yaw, pitch, lineLength = TitleBaseLength, sinceOpen, closing = -1f, statusUntil;
    float currentDistance = -1f;
    bool distanceChanged;
    InputAction leftStick, rightStick;
    Vector3 lastAnchor;
    string confidenceText;

    public bool IsClosing => closing >= 0f;

    static AppSettings S => AppSettings.Current;

    // ---------- open / close ----------

    public static ActionMenu Create(MenuTarget target)
    {
        var go = new GameObject("Action Menu", typeof(RectTransform));
        var menu = go.AddComponent<ActionMenu>();
        menu.Build(target);
        return menu;
    }

    void Build(MenuTarget menuTarget)
    {
        target = menuTarget;
        head = Camera.main != null ? Camera.main.transform : null;
        ActionCatalog.RegisterTopic();

        root = (RectTransform)transform;
        root.sizeDelta = new Vector2(1600f, 900f);
        var canvas = gameObject.AddComponent<Canvas>();
        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = Camera.main;
        gameObject.AddComponent<TrackedDeviceGraphicRaycaster>();
        ApplyScale();

        // Invisible plate behind the ring: a click between segments still counts as "on the menu"
        // (it neither picks the object behind nor drops a ping).
        catcher = NewRect("Click Catcher", root);
        catcher.anchorMin = catcher.anchorMax = new Vector2(0.5f, 0.5f);
        var catcherImage = catcher.gameObject.AddComponent<Image>();
        catcherImage.color = new Color(1f, 1f, 1f, 0f);
        catcherImage.raycastTarget = true;

        // Draw order: all back plates, then all segments, then the (invisible) pointer targets; labels on top.
        backs = NewRect("Back Plates", root);
        fronts = NewRect("Segments", root);
        hits = NewRect("Pointer Targets", root);
        Stretch(backs);
        Stretch(fronts);
        Stretch(hits);
        // The canvas faces the player with +z pointing away: + local z = behind.

        title = NewText(root, target.name.ToUpperInvariant(), 44f, Color.white, FontStyles.Bold);
        confidenceText = Loc.F("menu.confidence", target.confidence);
        info = NewText(root, confidenceText, 17f, Muted, FontStyles.Normal);

        // Segments: the cancel button, then the actions top to bottom (common first).
        AddSegment(null, Cancel, true);
        foreach (ActionCatalog.Item item in ActionCatalog.MenuFor(target.name))
            AddSegment(item.action, item.common ? Common : Own, ActionCatalog.IsAvailable(item.action));

        SetUpLines();
        leftStick = new InputAction(binding: "<XRController>{LeftHand}/{Primary2DAxis}");
        rightStick = new InputAction(binding: "<XRController>{RightHand}/{Primary2DAxis}");
        leftStick.Enable();
        rightStick.Enable();

        if (head != null)
        {
            yaw = TargetYaw();
            pitch = TargetPitch();
            PlaceMenu();
            lastAnchor = NearestOutlinePoint(transform.position);
            side = transform.InverseTransformPoint(lastAnchor).x > 0f ? -1 : 1;
        }
        Layout(true);
        UpdateVisuals(0f);
        UpdateTitleAndLine(true);
    }

    void AddSegment(ActionCatalog.Action action, Color color, bool available)
    {
        var s = new Segment { action = action, color = color, available = available };
        int index = segments.Count;
        s.back = NewLayer<ArcSegmentGraphic>(backs, "Back " + index);
        s.front = NewLayer<ArcSegmentGraphic>(fronts, "Segment " + index);
        s.labelRect = NewRect("Label " + index, root);
        s.labelRect.anchorMin = s.labelRect.anchorMax = new Vector2(0.5f, 0.5f);
        s.labelRect.sizeDelta = new Vector2(130f, 50f);
        if (action != null)
        {
            s.label = NewText(s.labelRect, action.label, S.amTextSize, available ? Color.white : Unavailable, FontStyles.Bold);
            Stretch(s.label.rectTransform);
            s.label.alignment = TextAlignmentOptions.Center;
            s.label.enableAutoSizing = true;   // long names shrink to fit the segment
            s.label.fontSizeMin = 11f;
            s.label.fontSizeMax = S.amTextSize;
        }
        else
        {
            RectTransform iconRect = NewRect("X", s.labelRect);
            iconRect.anchorMin = iconRect.anchorMax = new Vector2(0.5f, 0.5f);
            iconRect.sizeDelta = new Vector2(26f, 26f);
            s.icon = iconRect.gameObject.AddComponent<VectorGraphic>();
        }
        segments.Add(s);
    }

    // One pointer target per segment (kept in sync with the settings).
    void AddHitAreas()
    {
        for (int i = 0; i < segments.Count; i++)
        {
            Segment s = segments[i];
            if (s.hit == null)
            {
                s.hit = NewLayer<ArcHitArea>(hits, "Target " + i);
                s.hit.index = i;
                s.hit.handler = OnPointer;
            }
            s.hit.raycastTarget = s.available;
            s.hit.holdDeg = S.amHoverHold;
        }
    }

    public void Close()
    {
        if (closing >= 0f)
            return;
        closing = 0f;
        foreach (Segment s in segments)
        {
            if (s.hit != null)
                s.hit.raycastTarget = false;
        }
        catcher.GetComponent<Image>().raycastTarget = false;
        connector.enabled = false;
        anchorDot.enabled = false;
    }

    void OnDestroy()
    {
        SaveDistance();
        leftStick?.Dispose();
        rightStick?.Dispose();
    }

    // ---------- layout ----------

    float Inner => S.amInner;
    float Outer => S.amInner + S.amThickness;

    void ApplyScale() => root.localScale = Vector3.one * (CanvasScale * Mathf.Max(0.2f, S.amScale));

    // Angles of every segment for the current side and settings. replay: the segments fan out again.
    void Layout(bool replay)
    {
        int n = segments.Count - 1;     // actions (segment 0 is the cancel button)
        float start = CancelLow - S.amCancelGap;
        float span = Mathf.Min(S.amBaseArc + Mathf.Max(0, n - 3) * S.amArcPerAction, start + 90f);
        int commonCount = 0;
        for (int i = 1; i < segments.Count; i++)
            commonCount += segments[i].color == Common ? 1 : 0;
        float groupGap = commonCount > 0 && commonCount < n ? S.amGap * 2f : 0f;
        float each = n > 0 ? Mathf.Max(1f, (span - S.amGap * (n - 1) - groupGap) / n) : 0f;

        SetAngles(segments[0], CancelHigh, CancelLow);
        float a = start;
        for (int i = 1; i < segments.Count; i++)
        {
            if (i > 1)
                a -= S.amGap + (segments[i].color != segments[i - 1].color ? groupGap : 0f);
            SetAngles(segments[i], a, a - each);
            a -= each;
        }

        AddHitAreas();
        float mid = (Inner + Outer) * 0.5f;
        foreach (Segment s in segments)
        {
            s.hit.SetShape(Vector2.zero, Inner, Outer, s.lo, s.hi);
            // The label box fits inside the segment, so auto size shrinks long names instead of letting them spill.
            float chord = 2f * mid * Mathf.Sin((s.hi - s.lo) * 0.5f * Mathf.Deg2Rad);
            s.labelRect.sizeDelta = new Vector2(Mathf.Max(30f, S.amThickness - 2f * S.amBorder - 16f), Mathf.Clamp(chord * 0.7f, 18f, 60f));
        }
        backs.localPosition = new Vector3(0f, 0f, S.amDepth);

        catcher.sizeDelta = Vector2.one * (2f * Outer + 60f);

        if (replay)
        {
            for (int i = 0; i < segments.Count; i++)
            {
                segments[i].appear = 0f;
                segments[i].appearDelay = i * AppearStagger;
            }
            sinceOpen = 0f;
        }
    }

    // high / low for the ring on the right; mirrored (180 - angle) on the left.
    void SetAngles(Segment s, float high, float low)
    {
        if (side > 0)
        {
            s.lo = low;
            s.hi = high;
        }
        else
        {
            s.lo = 180f - high;
            s.hi = 180f - low;
        }
    }

    // ---------- pointer ----------

    void OnPointer(int index, ArcHitArea.Event e)
    {
        if (closing >= 0f)
            return;
        switch (e)
        {
            case ArcHitArea.Event.Enter:
                SetHovered(index);
                break;
            case ArcHitArea.Event.Exit:
                if (hovered == index)
                    SetHovered(-1);
                break;
            case ArcHitArea.Event.Down:
                pressed = index;    // chosen now, at the press
                break;
            case ArcHitArea.Event.Up:
                if (pressed == index)
                    Activate(index);
                pressed = -1;
                break;
        }
    }

    void SetHovered(int index)
    {
        if (hovered >= 0 && hovered < segments.Count)
            segments[hovered].hit.hovered = false;
        hovered = index;
        if (index >= 0)
        {
            Segment s = segments[index];
            s.hit.hovered = true;
            s.hit.transform.SetAsLastSibling();     // wins where the enlarged target overlaps a neighbor
        }
    }

    void Activate(int index)
    {
        Segment s = segments[index];
        if (s.action == null)
        {
            if (ObjectMenuGenerator._instance != null)
                ObjectMenuGenerator._instance.CloseCurrent();
            else
                Close();
            return;
        }
        ActionCatalog.Send(s.action, target.name);
        info.text = Loc.F("am.sent", s.action.label);
        statusUntil = Time.time + 2f;
    }

    // ---------- every frame ----------

    void Update()
    {
        if (head == null)
        {
            if (Camera.main == null)
                return;
            head = Camera.main.transform;
        }
        float dt = Time.deltaTime;

        if (closing >= 0f)
        {
            closing += dt;
            UpdateVisuals(dt);
            if (closing >= CloseTime)
                Destroy(gameObject);
            return;
        }

        ApplyScale();
        float follow = 1f - Mathf.Exp(-FollowSpeed * dt);
        yaw = Mathf.Lerp(yaw, TargetYaw(), follow);
        pitch = Mathf.Lerp(pitch, TargetPitch(), follow);
        AdjustDistanceWithStick();
        PlaceMenu();

        // Ring on the side away from the object (with a dead band in the middle).
        lastAnchor = NearestOutlinePoint(transform.TransformPoint(new Vector3(-side * 100f, LineY, 0f)));
        float objectX = transform.InverseTransformPoint(lastAnchor).x;
        int wanted = !S.menuMirror ? 1 : objectX < -MirrorHysteresis ? 1 : objectX > MirrorHysteresis ? -1 : side;
        if (wanted != side)
        {
            side = wanted;
            SetHovered(-1);
            pressed = -1;
            Layout(true);
        }
        else
        {
            Layout(false);      // tuning sliders apply live
        }

        if (statusUntil > 0f && Time.time > statusUntil)
        {
            statusUntil = 0f;
            info.text = confidenceText;
        }
        sinceOpen += dt;
        UpdateVisuals(dt);
        UpdateTitleAndLine(false);
    }

    void UpdateVisuals(float dt)
    {
        float closeFade = closing >= 0f ? 1f - Mathf.Clamp01(closing / CloseTime) : 1f;
        float rate = 1f - Mathf.Exp(-18f * dt);
        float mid = (Inner + Outer) * 0.5f;
        for (int i = 0; i < segments.Count; i++)
        {
            Segment s = segments[i];
            bool on = i == hovered && s.available, down = i == pressed && s.available;
            s.hover = dt > 0f ? Mathf.Lerp(s.hover, on ? 1f : 0f, rate) : 0f;
            s.press = dt > 0f ? Mathf.Lerp(s.press, down ? 1f : 0f, rate) : 0f;
            s.appear = Mathf.Clamp01((sinceOpen - s.appearDelay) / AppearTime);
            float e = EaseOutBack(s.appear), alpha = Mathf.Clamp01(s.appear * 2f) * closeFade;

            float m = (s.lo + s.hi) * 0.5f;
            Vector2 u = ArcSegmentGraphic.Dir(m);
            float pop = S.amPop * (s.hover * (1f - 0.5f * s.press)) - 30f * (1f - e);
            Vector2 offset = u * pop;
            float sink = S.amDepth * 0.6f * s.press;     // pressed: toward the back plate

            Color c = s.available ? s.color : Unavailable;
            Color fill = Mix(PanelBase, c, s.available ? 0.10f + 0.18f * s.hover : 0f);
            fill.a = 0.94f * alpha * (s.available ? 1f : 0.7f);
            Color border = s.available ? Color.Lerp(c, Color.white, 0.45f * s.hover) : c;
            border.a = alpha * (s.available ? 1f : 0.6f);
            Color back = BackPlate;
            back.a *= alpha;

            s.back.Set(Vector2.down * BackDrop + u * (-30f * (1f - e)), Inner, Outer, s.lo, s.hi, back, Color.clear, 0f, S.amCorner);
            s.front.Set(offset, Inner - 2f * s.hover, Outer + 6f * s.hover, s.lo, s.hi, fill, border, S.amBorder + s.hover, S.amCorner);
            SetZ(s.front.rectTransform, sink);

            s.labelRect.anchoredPosition = u * mid + offset;
            SetZ(s.labelRect, sink);
            if (s.label != null)
            {
                if (s.label.fontSizeMax != S.amTextSize)
                    s.label.fontSizeMax = S.amTextSize;
                s.label.alpha = alpha;
            }
            if (s.icon != null)
            {
                Color x = Color.white;
                x.a = alpha;
                s.icon.Begin();
                s.icon.Line(new Vector2(-8f, -8f), new Vector2(8f, 8f), 4f, x);
                s.icon.Line(new Vector2(8f, -8f), new Vector2(-8f, 8f), 4f, x);
                s.icon.End();
            }
        }
        if (title != null)
        {
            title.alpha = closeFade;
            info.alpha = closeFade;
        }
    }

    // Title, info and the line to the object.
    void UpdateTitleAndLine(bool snap)
    {
        float endX = -side * TitleGap;
        var pivotX = side > 0 ? 1f : 0f;
        title.alignment = side > 0 ? TextAlignmentOptions.BottomRight : TextAlignmentOptions.BottomLeft;
        info.alignment = side > 0 ? TextAlignmentOptions.TopRight : TextAlignmentOptions.TopLeft;
        title.rectTransform.pivot = new Vector2(pivotX, 0f);
        title.rectTransform.anchoredPosition = new Vector2(endX, LineY + 2f);
        info.rectTransform.pivot = new Vector2(pivotX, 1f);
        info.rectTransform.anchoredPosition = new Vector2(endX, LineY - 8f);

        // Horizontal part: reaches toward the object with a 45 degree slant, never shorter than the name.
        Vector3 anchorLocal = transform.InverseTransformPoint(lastAnchor);
        float minLength = Mathf.Max(TitleBaseLength, title.preferredWidth + 40f);
        float elbowTarget = anchorLocal.x + side * Mathf.Abs(anchorLocal.y - LineY);
        float wanted = Mathf.Clamp(side * (endX - elbowTarget), minLength, TitleMaxLength);
        lineLength = snap ? wanted : Mathf.Lerp(lineLength, wanted, 1f - Mathf.Exp(-6f * Time.deltaTime));
        float elbowX = endX - side * lineLength;

        linePoints[0] = transform.TransformPoint(new Vector3(endX, LineY, 0f));
        linePoints[1] = transform.TransformPoint(new Vector3(elbowX, LineY, 0f));
        linePoints[2] = lastAnchor;
        connector.SetPositions(linePoints);

        Vector3 toHead = (head != null ? head.position - lastAnchor : -transform.forward).normalized;
        Vector3 right = Vector3.Cross(Vector3.up, toHead).normalized;
        Vector3 up = Vector3.Cross(toHead, right);
        for (int i = 0; i < DotSegments; i++)
        {
            float a = i * Mathf.PI * 2f / DotSegments;
            dot[i] = lastAnchor + (right * Mathf.Cos(a) + up * Mathf.Sin(a)) * DotRadius;
        }
        anchorDot.SetPositions(dot);
        float grow = Mathf.Clamp01(sinceOpen / AppearTime);
        connector.widthMultiplier = LineWidth * grow;
        anchorDot.widthMultiplier = LineWidth * grow;
    }

    void SetUpLines()
    {
        if (s_LineMaterial == null)
            s_LineMaterial = new Material(Shader.Find("Sprites/Default"));
        connector = NewLine("Connector", 3, false);
        anchorDot = NewLine("Anchor", DotSegments, true);
    }

    LineRenderer NewLine(string name, int points, bool loop)
    {
        var go = new GameObject(name);
        go.transform.SetParent(transform, false);
        var line = go.AddComponent<LineRenderer>();
        line.useWorldSpace = true;
        line.loop = loop;
        line.positionCount = points;
        line.widthMultiplier = 0f;
        line.numCapVertices = 4;
        line.numCornerVertices = 2;
        line.sharedMaterial = s_LineMaterial;
        line.startColor = line.endColor = LineColor;
        return line;
    }

    Vector3 NearestOutlinePoint(Vector3 from)
    {
        if (target.outline == null || target.outline.Length == 0)
            return target.center;
        Vector3 best = target.outline[0];
        float bestDistance = float.MaxValue;
        foreach (Vector3 p in target.outline)
        {
            float d = (p - from).sqrMagnitude;
            if (d < bestDistance)
            {
                bestDistance = d;
                best = p;
            }
        }
        return best;
    }

    // ---------- follow the gaze (as the old radial menu) ----------

    // Where the menu should be around the object, as a yaw angle (degrees) from the player->object direction.
    float TargetYaw()
    {
        Vector3 toObject = Flat(target.center - head.position);
        float flatDistance = toObject.magnitude;
        if (flatDistance < 1e-4f)
            return yaw;
        float gazeYaw = Vector3.SignedAngle(toObject, Flat(head.forward), Vector3.up);
        float menuHalfWidth = (Outer + 50f) * root.lossyScale.x;
        float objectAngle = Mathf.Atan2(target.halfWidth, flatDistance) * Mathf.Rad2Deg;
        float menuAngle = Mathf.Atan2(menuHalfWidth, MenuDistance(flatDistance)) * Mathf.Rad2Deg;
        float minAngle = Mathf.Max(MinSideAngle, objectAngle + menuAngle);
        float maxAngle = Mathf.Max(S.menuYawAngle, minAngle);
        float result = Mathf.Clamp(gazeYaw, -maxAngle, maxAngle);
        if (Mathf.Abs(result) < minAngle)
            result = (gazeYaw >= 0f ? 1f : -1f) * minAngle;
        return result;
    }

    float TargetPitch()
    {
        float gazeElevation = Mathf.Asin(Mathf.Clamp(head.forward.y, -1f, 1f)) * Mathf.Rad2Deg;
        return Mathf.Clamp(gazeElevation - ObjectElevation(), -S.menuPitchAngle, S.menuPitchAngle);
    }

    float ObjectElevation()
    {
        Vector3 toObject = target.center - head.position;
        return Mathf.Atan2(toObject.y, Flat(toObject).magnitude) * Mathf.Rad2Deg;
    }

    float MenuDistance(float flatDistance)
    {
        float farthest = Mathf.Max(MinDistance, Mathf.Min(MaxDistance, flatDistance - 0.05f));
        float wanted = Mathf.Min(S.menuDistance, flatDistance - InFrontOfObject);
        return Mathf.Clamp(wanted, MinDistance, farthest);
    }

    void PlaceMenu()
    {
        Vector3 toObject = Flat(target.center - head.position);
        float flatDistance = toObject.magnitude;
        if (flatDistance < 1e-4f)
            return;
        Vector3 direction = Quaternion.AngleAxis(yaw, Vector3.up) * (toObject / flatDistance);
        float distance = MenuDistance(flatDistance);
        currentDistance = distance;
        float elevation = Mathf.Clamp(ObjectElevation() + pitch, -60f, 60f);
        Vector3 position = head.position + direction * distance;
        position.y = head.position.y + Mathf.Tan(elevation * Mathf.Deg2Rad) * distance + HeightOffset;
        transform.position = position;
        transform.rotation = Quaternion.LookRotation(position - head.position, Vector3.up);
    }

    void AdjustDistanceWithStick()
    {
        float input = StickInput(leftStick) + StickInput(rightStick);
        if (input != 0f && currentDistance > 0f)
        {
            S.menuDistance = Mathf.Clamp(currentDistance + input * StickSpeed * Time.deltaTime, MinDistance, MaxDistance);
            distanceChanged = true;
        }
        else
        {
            SaveDistance();
        }
    }

    void SaveDistance()
    {
        if (!distanceChanged)
            return;
        distanceChanged = false;
        AppSettings.NotifyChanged();
    }

    static float StickInput(InputAction stick)
    {
        if (stick == null)
            return 0f;
        Vector2 v = stick.ReadValue<Vector2>();
        return Mathf.Abs(v.y) < StickDeadZone || Mathf.Abs(v.y) < Mathf.Abs(v.x) ? 0f : v.y;
    }

    // ---------- helpers ----------

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0f, v.z);

    static void SetZ(RectTransform r, float z)
    {
        Vector3 p = r.localPosition;
        if (p.z != z)
            r.localPosition = new Vector3(p.x, p.y, z);
    }

    static float EaseOutBack(float x)
    {
        const float c1 = 1.70158f, c3 = c1 + 1f;
        return 1f + c3 * Mathf.Pow(x - 1f, 3f) + c1 * Mathf.Pow(x - 1f, 2f);
    }

    static Color Mix(Color a, Color b, float t) => new Color(Mathf.Lerp(a.r, b.r, t), Mathf.Lerp(a.g, b.g, t), Mathf.Lerp(a.b, b.b, t), 1f);

    static Color Hex(int rgb) => new Color(((rgb >> 16) & 255) / 255f, ((rgb >> 8) & 255) / 255f, (rgb & 255) / 255f, 1f);

    static T NewLayer<T>(RectTransform parent, string name) where T : Graphic
    {
        RectTransform r = NewRect(name, parent);
        Stretch(r);
        return r.gameObject.AddComponent<T>();
    }

    static RectTransform NewRect(string name, Transform parent)
    {
        var go = new GameObject(name, typeof(RectTransform));
        go.layer = parent.gameObject.layer;
        go.transform.SetParent(parent, false);
        return (RectTransform)go.transform;
    }

    static void Stretch(RectTransform r)
    {
        r.anchorMin = Vector2.zero;
        r.anchorMax = Vector2.one;
        r.offsetMin = r.offsetMax = Vector2.zero;
    }

    static TMP_Text NewText(RectTransform parent, string text, float size, Color color, FontStyles style)
    {
        RectTransform r = NewRect("Text", parent);
        r.anchorMin = r.anchorMax = new Vector2(0.5f, 0.5f);
        r.sizeDelta = new Vector2(600f, 60f);
        var t = r.gameObject.AddComponent<TextMeshProUGUI>();
        Loc.ApplyFont(t);
        t.text = text;
        t.fontSize = size;
        t.color = color;
        t.fontStyle = style;
        t.textWrappingMode = TextWrappingModes.NoWrap;
        t.raycastTarget = false;
        return t;
    }
}
