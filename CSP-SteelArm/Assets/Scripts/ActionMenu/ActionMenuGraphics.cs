using System;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

// Shapes of the object action menu (ActionMenu). Angles in degrees: 0 = right, 90 = up (counter-clockwise).

// One ring segment: an annular sector with rounded corners and a border, drawn around `center` (local canvas units).
// The shape is built in polar strips: for each angle, the radial span [inner, outer] of the rounded sector.
// The border is the full shape in the border color with the shape inset by the border width on top.
public class ArcSegmentGraphic : MaskableGraphic
{
    Vector2 center;
    float r1, r2, lo, hi, borderWidth, corner;
    Color fill, border;

    protected override void Awake()
    {
        base.Awake();
        raycastTarget = false;
    }

    // Redraws only when something changed.
    public void Set(Vector2 c, float inner, float outer, float fromDeg, float toDeg, Color fillColor, Color borderColor,
        float width, float cornerRadius)
    {
        float a = Mathf.Min(fromDeg, toDeg), b = Mathf.Max(fromDeg, toDeg);
        if (c == center && inner == r1 && outer == r2 && a == lo && b == hi && fillColor == fill && borderColor == border
            && width == borderWidth && cornerRadius == corner)
            return;
        center = c; r1 = inner; r2 = outer; lo = a; hi = b;
        fill = fillColor; border = borderColor; borderWidth = width; corner = cornerRadius;
        SetVerticesDirty();
    }

    protected override void OnPopulateMesh(VertexHelper vh)
    {
        vh.Clear();
        if (hi - lo < 0.01f || r2 <= r1)
            return;
        bool hasBorder = borderWidth > 0f && border.a > 0f;
        if (!hasBorder)
        {
            AddRounded(vh, center, r1, r2, lo, hi, corner, fill);
            return;
        }
        float w = Mathf.Min(borderWidth, (r2 - r1) * 0.45f);
        float inset = w / ((r1 + r2) * 0.5f) * Mathf.Rad2Deg;   // the border width as an angle at the middle radius
        AddRounded(vh, center, r1, r2, lo, hi, corner, border);
        AddRounded(vh, center, r1 + w, r2 - w, lo + inset, hi - inset, Mathf.Max(0f, corner - w), fill);
    }

    public static Vector2 Dir(float deg) => new Vector2(Mathf.Cos(deg * Mathf.Deg2Rad), Mathf.Sin(deg * Mathf.Deg2Rad));

    // A filled annular sector [r1, r2] x [lo, hi] (degrees) with corners rounded by radius rc.
    public static void AddRounded(VertexHelper vh, Vector2 c, float r1, float r2, float lo, float hi, float rc, Color color)
    {
        if (hi - lo < 0.01f || r2 <= r1)
            return;
        // Keep the corner circles inside the segment.
        rc = Mathf.Clamp(rc, 0f, (r2 - r1) * 0.5f - 0.01f);
        float half = (hi - lo) * 0.5f;
        while (rc > 0.5f && Mathf.Asin(Mathf.Min(1f, rc / (r1 + rc))) * Mathf.Rad2Deg > half * 0.95f)
            rc *= 0.8f;
        if (rc <= 0.5f)
            rc = 0f;
        float co = r2 - rc, ci = r1 + rc;      // distance of the corner circles' centers from c
        float zo = rc > 0f ? Mathf.Asin(rc / co) * Mathf.Rad2Deg : 0f;   // angular size of the outer / inner corner zones
        float zi = rc > 0f ? Mathf.Asin(rc / ci) * Mathf.Rad2Deg : 0f;

        // Angles: dense in the corner zones, every 3 degrees between them.
        var angles = new System.Collections.Generic.List<float>();
        float zone = Mathf.Max(zo, zi);
        const int CornerSteps = 6;
        for (int i = 0; i <= CornerSteps; i++)
            angles.Add(lo + zone * i / CornerSteps);
        int middle = Mathf.Max(1, Mathf.CeilToInt((hi - lo - 2f * zone) / 3f));
        for (int i = 1; i < middle; i++)
            angles.Add(Mathf.Lerp(lo + zone, hi - zone, i / (float)middle));
        for (int i = CornerSteps; i >= 0; i--)
            angles.Add(hi - zone * i / CornerSteps);

        Vector2 prevIn = Vector2.zero, prevOut = Vector2.zero;
        for (int k = 0; k < angles.Count; k++)
        {
            float a = angles[k];
            float rout = r2, rin = r1;
            if (rc > 0f)
            {
                if (a < lo + zo) rout = CornerHit(a, co, lo + zo, rc, true);
                else if (a > hi - zo) rout = CornerHit(a, co, hi - zo, rc, true);
                if (a < lo + zi) rin = CornerHit(a, ci, lo + zi, rc, false);
                else if (a > hi - zi) rin = CornerHit(a, ci, hi - zi, rc, false);
            }
            Vector2 u = Dir(a), pin = c + u * rin, pout = c + u * Mathf.Max(rin, rout);
            if (k > 0)
                AddQuad(vh, prevIn, prevOut, pout, pin, color);
            prevIn = pin;
            prevOut = pout;
        }
    }

    // Where the ray at angle a meets a corner circle (center at distance d, angle centerDeg, radius rc):
    // the far side for an outer corner, the near side for an inner one.
    static float CornerHit(float a, float d, float centerDeg, float rc, bool far)
    {
        float b = d * Mathf.Cos((a - centerDeg) * Mathf.Deg2Rad);   // u . C
        float disc = Mathf.Max(0f, b * b - (d * d - rc * rc));
        return far ? b + Mathf.Sqrt(disc) : b - Mathf.Sqrt(disc);
    }

    public static void AddBand(VertexHelper vh, Vector2 c, float ra, float rb, float lo, float hi, int n, Color color)
    {
        for (int i = 0; i < n; i++)
        {
            Vector2 d0 = Dir(Mathf.Lerp(lo, hi, i / (float)n)), d1 = Dir(Mathf.Lerp(lo, hi, (i + 1) / (float)n));
            AddQuad(vh, c + d0 * ra, c + d0 * rb, c + d1 * rb, c + d1 * ra, color);
        }
    }

    static void AddQuad(VertexHelper vh, Vector2 a, Vector2 b, Vector2 c, Vector2 d, Color color)
    {
        int i = vh.currentVertCount;
        UIVertex v = UIVertex.simpleVert;
        v.color = color;
        v.position = a; vh.AddVert(v);
        v.position = b; vh.AddVert(v);
        v.position = c; vh.AddVert(v);
        v.position = d; vh.AddVert(v);
        vh.AddTriangle(i, i + 1, i + 2);
        vh.AddTriangle(i, i + 2, i + 3);
    }
}

// The pointer target of one segment: invisible, the segment's exact shape, and it never moves (the visible segment
// pops out and sinks in, but the target stays, so the pointer does not slip off it while it animates).
// While hovered it is a little larger (holdDeg degrees at each end, 4 x that in canvas units in and out), so a small
// shake at a border does not flick between two segments.
public class ArcHitArea : MaskableGraphic, ICanvasRaycastFilter,
    IPointerEnterHandler, IPointerExitHandler, IPointerDownHandler, IPointerUpHandler
{
    public enum Event { Enter, Exit, Down, Up }

    public int index;
    public Action<int, Event> handler;
    public float holdDeg = 2f;
    public bool hovered;

    Vector2 center;
    float r1, r2, lo, hi;

    public void SetShape(Vector2 c, float inner, float outer, float fromDeg, float toDeg)
    {
        float a = Mathf.Min(fromDeg, toDeg), b = Mathf.Max(fromDeg, toDeg);
        if (c == center && inner == r1 && outer == r2 && a == lo && b == hi)
            return;
        center = c; r1 = inner; r2 = outer; lo = a; hi = b;
        SetVerticesDirty();
    }

    protected override void OnPopulateMesh(VertexHelper vh)
    {
        // Drawn fully transparent: the canvas must "draw" a graphic for the UI rays to test it.
        vh.Clear();
        if (hi - lo < 0.01f || r2 <= r1)
            return;
        ArcSegmentGraphic.AddBand(vh, center, r1, r2, lo, hi, Mathf.Max(2, Mathf.CeilToInt((hi - lo) / 6f)), new Color(1f, 1f, 1f, 0f));
    }

    public bool IsRaycastLocationValid(Vector2 screenPoint, Camera eventCamera)
    {
        if (!RectTransformUtility.ScreenPointToLocalPointInRectangle(rectTransform, screenPoint, eventCamera, out Vector2 p))
            return false;
        Vector2 d = p - center;
        float r = d.magnitude, extraDeg = hovered ? holdDeg : 0f, extraR = hovered ? holdDeg * 4f : 0f;
        if (r < r1 - extraR || r > r2 + extraR)
            return false;
        float a = Mathf.Atan2(d.y, d.x) * Mathf.Rad2Deg;
        while (a < lo - 180f) a += 360f;
        while (a > lo + 180f) a -= 360f;
        return a >= lo - extraDeg && a <= hi + extraDeg;
    }

    public void OnPointerEnter(PointerEventData e) => handler?.Invoke(index, Event.Enter);
    public void OnPointerExit(PointerEventData e) => handler?.Invoke(index, Event.Exit);
    public void OnPointerDown(PointerEventData e) => handler?.Invoke(index, Event.Down);
    public void OnPointerUp(PointerEventData e) => handler?.Invoke(index, Event.Up);
}
