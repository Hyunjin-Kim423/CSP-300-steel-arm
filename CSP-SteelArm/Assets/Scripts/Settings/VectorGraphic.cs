using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;

// A UI graphic made of simple vector shapes (lines, dashed lines, arrows, circles, filled rectangles), drawn in the
// RectTransform's local units (y up). Fill it every frame: Begin(), then the shapes, then End().
// Used by the manual control panel (arm preview, mini dials). No textures.
public class VectorGraphic : MaskableGraphic
{
    struct Quad { public Vector2 a, b, c, d; public Color32 color; }
    struct Tri { public Vector2 a, b, c; public Color32 color; }

    readonly List<Quad> quads = new List<Quad>();
    readonly List<Tri> tris = new List<Tri>();

    protected override void Awake()
    {
        base.Awake();
        raycastTarget = false;
    }

    public void Begin()
    {
        quads.Clear();
        tris.Clear();
    }

    public void End() => SetVerticesDirty();

    public void Line(Vector2 a, Vector2 b, float width, Color color)
    {
        Vector2 d = b - a;
        if (d.sqrMagnitude < 1e-6f)
            return;
        Vector2 n = new Vector2(-d.y, d.x).normalized * (width * 0.5f);
        quads.Add(new Quad { a = a - n, b = a + n, c = b + n, d = b - n, color = color });
        // round-ish ends: a small square cap keeps joints closed
        Vector2 t = d.normalized * (width * 0.5f);
        quads.Add(new Quad { a = b - n, b = b + n, c = b + n + t, d = b - n + t, color = color });
    }

    public void Dashed(Vector2 a, Vector2 b, float width, Color color, float dash = 7f, float gap = 5f)
    {
        float length = Vector2.Distance(a, b);
        if (length < 1e-3f)
            return;
        Vector2 dir = (b - a) / length;
        for (float s = 0f; s < length; s += dash + gap)
            Line(a + dir * s, a + dir * Mathf.Min(s + dash, length), width, color);
    }

    public void Arrow(Vector2 a, Vector2 b, float width, Color color, bool dashed = false)
    {
        Vector2 d = b - a;
        float length = d.magnitude;
        if (length < 1e-3f)
            return;
        Vector2 dir = d / length;
        float head = Mathf.Min(width * 3.2f, length * 0.5f);
        Vector2 baseCenter = b - dir * head;
        if (dashed)
            Dashed(a, baseCenter, width, color);
        else
            Line(a, baseCenter, width, color);
        Vector2 n = new Vector2(-dir.y, dir.x) * (head * 0.62f);
        tris.Add(new Tri { a = b, b = baseCenter + n, c = baseCenter - n, color = color });
    }

    public void Triangle(Vector2 a, Vector2 b, Vector2 c, Color color)
        => tris.Add(new Tri { a = a, b = b, c = c, color = color });

    public void Circle(Vector2 center, float radius, float width, Color color, int segments = 40)
    {
        Vector2 prev = center + new Vector2(radius, 0f);
        for (int i = 1; i <= segments; i++)
        {
            float a = i * 2f * Mathf.PI / segments;
            Vector2 p = center + new Vector2(Mathf.Cos(a), Mathf.Sin(a)) * radius;
            Line(prev, p, width, color);
            prev = p;
        }
    }

    // A ring segment (clean joins, unlike Circle's line pieces). Angles in degrees, 0 = +x, counter-clockwise;
    // a negative sweep goes clockwise.
    public void Arc(Vector2 center, float radius, float width, float startDeg, float sweepDeg, Color color, int segmentsPerTurn = 64)
    {
        int n = Mathf.Max(1, Mathf.CeilToInt(Mathf.Abs(sweepDeg) / 360f * segmentsPerTurn));
        float rIn = radius - width * 0.5f, rOut = radius + width * 0.5f;
        float a0 = startDeg * Mathf.Deg2Rad, step = sweepDeg * Mathf.Deg2Rad / n;
        Vector2 dir0 = new Vector2(Mathf.Cos(a0), Mathf.Sin(a0));
        for (int i = 1; i <= n; i++)
        {
            float a1 = a0 + step * i;
            Vector2 dir1 = new Vector2(Mathf.Cos(a1), Mathf.Sin(a1));
            quads.Add(new Quad { a = center + dir0 * rIn, b = center + dir0 * rOut, c = center + dir1 * rOut, d = center + dir1 * rIn, color = color });
            dir0 = dir1;
        }
    }

    public void Disc(Vector2 center, float radius, Color color, int segments = 24)
    {
        for (int i = 0; i < segments; i++)
        {
            float a0 = i * 2f * Mathf.PI / segments, a1 = (i + 1) * 2f * Mathf.PI / segments;
            tris.Add(new Tri
            {
                a = center,
                b = center + new Vector2(Mathf.Cos(a0), Mathf.Sin(a0)) * radius,
                c = center + new Vector2(Mathf.Cos(a1), Mathf.Sin(a1)) * radius,
                color = color
            });
        }
    }

    public void FillRect(Rect r, Color color)
        => quads.Add(new Quad { a = r.min, b = new Vector2(r.xMin, r.yMax), c = r.max, d = new Vector2(r.xMax, r.yMin), color = color });

    protected override void OnPopulateMesh(VertexHelper vh)
    {
        vh.Clear();
        var v = UIVertex.simpleVert;
        foreach (Quad q in quads)
        {
            int i = vh.currentVertCount;
            v.color = q.color;
            v.position = q.a; vh.AddVert(v);
            v.position = q.b; vh.AddVert(v);
            v.position = q.c; vh.AddVert(v);
            v.position = q.d; vh.AddVert(v);
            vh.AddTriangle(i, i + 1, i + 2);
            vh.AddTriangle(i, i + 2, i + 3);
        }
        foreach (Tri t in tris)
        {
            int i = vh.currentVertCount;
            v.color = t.color;
            v.position = t.a; vh.AddVert(v);
            v.position = t.b; vh.AddVert(v);
            v.position = t.c; vh.AddVert(v);
            vh.AddTriangle(i, i + 1, i + 2);
        }
    }
}
