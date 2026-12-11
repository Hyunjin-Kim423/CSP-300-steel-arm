using TMPro;
using UnityEngine;

// The AprilTag LOCK value on the Connection tab: status text plus a radial gauge.
//   no tag seen yet  -> "Look at the Tag" (text only, no ring)
//   collecting       -> "Scanning..."  + green ring filling n/10, n in the middle
//   samples disagree -> "Hold Still"   + the ring turns orange and shows how many samples agree
//   lock done        -> ring fills, a check pops in the middle, ring + check fade out, then
//                       "LOCKED" with the error range (±cm · °) under it
// Reads DebugHud.Latest every frame (the animation needs it); the panel's 0.5 s refresh does not touch this row.
public class TagLockGauge : MonoBehaviour
{
    static readonly Color Green = new Color(0.29f, 0.87f, 0.5f, 1f);
    static readonly Color Orange = new Color(1f, 0.6f, 0.16f, 1f);
    static readonly Color Track = new Color(1f, 1f, 1f, 0.14f);
    const string LockedHex = "#4ADE80";

    const float RingOuter = 31f, RingWidth = 7f, RingGap = 12f;
    const float FillSpeed = 2.5f;                       // fraction per second while catching up
    const float FillEnd = 0.25f, CheckIn = 0.25f, CheckHold = 0.7f, FadeOut = 0.35f, TextIn = 0.3f;

    enum Phase { Text, Gauge, Locking, Locked }

    TMP_Text status, number;
    VectorGraphic ring;
    RectTransform ringRect, statusRect;
    Phase phase = Phase.Text;
    float shown;          // the drawn fill (0..1), eases toward the real progress
    float phaseTime;      // when the current phase started
    int samples, total = 10;
    bool hold;

    // value: the row's value area (right side of the row). Text and ring are made inside it.
    public void Build(RectTransform value, TMP_Text statusText, TMP_Text numberText)
    {
        status = statusText;
        statusRect = status.rectTransform;
        statusRect.anchorMin = Vector2.zero;
        statusRect.anchorMax = Vector2.one;
        statusRect.offsetMin = Vector2.zero;
        statusRect.offsetMax = Vector2.zero;
        status.richText = true;

        ringRect = new GameObject("Gauge", typeof(RectTransform)).GetComponent<RectTransform>();
        ringRect.gameObject.layer = value.gameObject.layer;
        ringRect.SetParent(value, false);
        ringRect.anchorMin = ringRect.anchorMax = new Vector2(1f, 0.5f);
        ringRect.pivot = new Vector2(1f, 0.5f);
        ringRect.sizeDelta = new Vector2(RingOuter * 2f, RingOuter * 2f);
        ringRect.anchoredPosition = Vector2.zero;
        ring = ringRect.gameObject.AddComponent<VectorGraphic>();

        number = numberText;
        RectTransform n = number.rectTransform;
        n.SetParent(ringRect, false);
        n.anchorMin = Vector2.zero;
        n.anchorMax = Vector2.one;
        n.offsetMin = n.offsetMax = Vector2.zero;
        number.alignment = TextAlignmentOptions.Center;
        phase = Phase.Gauge;    // force the first Apply
        Apply(Phase.Text);
    }

    void OnEnable()
    {
        // Coming back to the tab: no replay of an old lock animation.
        DebugHud.Status s = DebugHud.Latest;
        if (status != null && phase == Phase.Locking)
            Apply(s != null && s.lock_state == "OK" ? Phase.Locked : Phase.Text);
    }

    void Update()
    {
        if (status == null)
            return;
        DebugHud.Status s = DebugHud.Latest;
        bool locked = s != null && s.lock_state == "OK";

        if (s == null)
            Apply(Phase.Text);
        else if (locked)
        {
            if (phase == Phase.Gauge)
                Apply(Phase.Locking);       // watched it fill: play the finish
            else if (phase == Phase.Text)
                Apply(Phase.Locked);        // already locked when the row appeared
        }
        else
        {
            ReadProgress(s);
            Apply(s.tag_seen == 0 && samples == 0 ? Phase.Text : Phase.Gauge);
        }

        switch (phase)
        {
            case Phase.Text:
                status.text = s == null ? Loc.T("status.noDashboard") : Loc.T("tag.look");
                status.alpha = DebugHud.LatestFresh ? 1f : 0.5f;
                break;
            case Phase.Gauge:
                status.text = Loc.T(hold ? "tag.holdStill" : "tag.scanning");
                status.alpha = DebugHud.LatestFresh ? 1f : 0.5f;
                shown = Mathf.MoveTowards(shown, (float)samples / Mathf.Max(total, 1), FillSpeed * Time.unscaledDeltaTime);
                number.text = samples.ToString();
                number.alpha = 1f;
                DrawRing(shown, hold ? Orange : Green, 1f, 0f, 0f);
                break;
            case Phase.Locking:
                Locking();
                break;
            case Phase.Locked:
                status.text = LockedText(s);
                status.alpha = Mathf.Clamp01((Time.unscaledTime - phaseTime) / TextIn);
                break;
        }
    }

    // Fill to the end -> check pops in -> hold -> ring and check fade -> LOCKED text.
    void Locking()
    {
        float t = Time.unscaledTime - phaseTime;
        number.alpha = 0f;
        float checkStart = FillEnd, fadeStart = FillEnd + CheckIn + CheckHold, end = fadeStart + FadeOut;
        float fill = Mathf.Lerp(shown, 1f, Mathf.Clamp01(t / FillEnd));
        float check = Mathf.Clamp01((t - checkStart) / CheckIn);
        float alpha = 1f - Mathf.Clamp01((t - fadeStart) / FadeOut);
        status.alpha = alpha;
        DrawRing(fill, Green, alpha, check, alpha);
        if (t >= end)
        {
            Apply(Phase.Locked);
            status.alpha = 0f;
        }
    }

    void Apply(Phase next)
    {
        if (phase == next)
            return;
        phase = next;
        phaseTime = Time.unscaledTime;
        bool gauge = next == Phase.Gauge || next == Phase.Locking;
        ring.enabled = gauge;
        number.enabled = gauge;
        // The text keeps the ring's room only while the ring is shown.
        statusRect.offsetMax = new Vector2(gauge ? -(RingOuter * 2f + RingGap) : 0f, 0f);
        if (next == Phase.Text || next == Phase.Locked)
            shown = 0f;
    }

    void ReadProgress(DebugHud.Status s)
    {
        hold = s.lock_disagree;
        string p = s.lock_progress;
        int slash = string.IsNullOrEmpty(p) ? -1 : p.IndexOf('/');
        if (slash > 0 && int.TryParse(p.Substring(0, slash), out int n) && int.TryParse(p.Substring(slash + 1), out int all))
        {
            samples = n;
            total = Mathf.Max(all, 1);
        }
        else
            samples = 0;
        // While the samples disagree, the dashboard sends how many of them agree (e.g. 7/10).
    }

    // "LOCKED" and, under it, the error range from the dashboard ("0.4cm / 1.2" -> "±0.4 cm · 1.2°").
    static string LockedText(DebugHud.Status s)
    {
        string head = $"<color={LockedHex}>LOCKED</color>";
        string spread = s != null ? s.lock_spread : null;
        if (string.IsNullOrEmpty(spread))
            return head;
        string[] parts = spread.Replace("cm", "").Split('/');
        if (parts.Length != 2)
            return head;
        return head + "\n" + Loc.F("tag.error", parts[0].Trim(), parts[1].Trim());
    }

    void DrawRing(float fill, Color color, float ringAlpha, float check, float checkAlpha)
    {
        Vector2 c = ringRect.rect.center;
        float r = RingOuter - RingWidth * 0.5f;
        ring.Begin();
        ring.Arc(c, r, RingWidth, 90f, -360f, Fade(Track, ringAlpha));
        if (fill > 0.001f)
            ring.Arc(c, r, RingWidth, 90f, -360f * Mathf.Clamp01(fill), Fade(color, ringAlpha));
        if (check > 0f)
        {
            // pop: grow a little past full size, then settle
            float k = check < 0.7f ? Mathf.Lerp(0f, 1.15f, check / 0.7f) : Mathf.Lerp(1.15f, 1f, (check - 0.7f) / 0.3f);
            float u = 11f * k;
            Color cc = Fade(Green, checkAlpha);
            Vector2 a = c + new Vector2(-0.9f, 0.05f) * u, b = c + new Vector2(-0.25f, -0.6f) * u, d = c + new Vector2(0.95f, 0.65f) * u;
            ring.Line(a, b, 4.5f * Mathf.Max(k, 0.01f), cc);
            ring.Line(b, d, 4.5f * Mathf.Max(k, 0.01f), cc);
            ring.Disc(b, 2.25f * k, cc, 12);   // closes the corner of the check
        }
        ring.End();
    }

    static Color Fade(Color c, float a) => new Color(c.r, c.g, c.b, c.a * a);
}
