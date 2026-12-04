using UnityEngine;

// The yellow "surface ping": an arrow standing on the surface normal and pointing at the pinged spot, with a dot
// on the surface. Built in code (no assets).
//
//   appears   the arrow glides down to its place and fades in, slowing to a stop (no bounce); a ring spreads once
//   resting   the arrow breathes slowly up and down (only to show it is alive)
//   facing    the arrow keeps pointing along the surface normal; its flat shape turns around that axis to face the
//             viewer (an axis-locked billboard). A thin light outline keeps it readable when seen along the axis.
public class PingMarker
{
    static readonly Color Fill = new Color(0.96f, 0.77f, 0.09f, 1f);       // yellow (same as the target gizmo)
    static readonly Color Outline = new Color(1f, 0.95f, 0.66f, 1f);       // lighter yellow
    // Sizes (meters)
    const float ArrowLength = 0.075f, HeadLength = 0.032f, HeadWidth = 0.05f, ShaftWidth = 0.02f;
    const float RestHeight = 0.035f;       // tip above the surface
    const float DropFrom = 0.14f;          // extra height the arrow glides down from
    const float AppearTime = 0.45f;
    const float RippleTime = 0.6f, RippleRadius = 0.06f;
    const float BreathAmplitude = 0.006f, BreathPeriod = 3.2f;
    const float DotRadius = 0.008f, OutlineWidth = 0.0025f;

    readonly GameObject root;
    readonly Transform arrow;              // tip at its origin, pointing down its local -y
    readonly MeshRenderer arrowRenderer;
    readonly LineRenderer arrowOutline;
    readonly LineRenderer ripple;
    readonly Transform dot;
    readonly Material fillMaterial, dotMaterial;
    Vector3 point, normal;
    float placedTime = -1f;
    Quaternion facing = Quaternion.identity;

    public bool Visible => root.activeSelf;
    public Vector3 Point => point;
    public Vector3 Normal => normal;

    public PingMarker(Material lineMaterial)
    {
        root = new GameObject("SurfacePing");
        Shader shader = Shader.Find("Sprites/Default");   // same shader as the silhouettes (kept in builds), double-sided

        arrow = new GameObject("Arrow").transform;
        arrow.SetParent(root.transform, false);
        fillMaterial = new Material(shader) { color = Fill };
        arrow.gameObject.AddComponent<MeshFilter>().sharedMesh = ArrowMesh();
        arrowRenderer = arrow.gameObject.AddComponent<MeshRenderer>();
        arrowRenderer.sharedMaterial = fillMaterial;
        arrowRenderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        arrowOutline = NewLine("Outline", arrow, lineMaterial, false, OutlineWidth);
        arrowOutline.sortingOrder = 1;     // drawn over the fill
        arrowOutline.loop = true;
        Vector3[] outline = ArrowOutline();
        arrowOutline.positionCount = outline.Length;
        arrowOutline.SetPositions(outline);

        ripple = NewLine("Ripple", root.transform, lineMaterial, true, 0.004f);
        ripple.loop = true;
        ripple.positionCount = 40;

        dot = new GameObject("Dot").transform;
        dot.SetParent(root.transform, false);
        dotMaterial = new Material(shader) { color = Fill };
        dot.gameObject.AddComponent<MeshFilter>().sharedMesh = DiscMesh(24);
        var dotRenderer = dot.gameObject.AddComponent<MeshRenderer>();
        dotRenderer.sharedMaterial = dotMaterial;
        dotRenderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        dot.localScale = Vector3.one * DotRadius;

        root.SetActive(false);
    }

    public void Place(Vector3 surfacePoint, Vector3 surfaceNormal, float now)
    {
        point = surfacePoint;
        normal = surfaceNormal.normalized;
        placedTime = now;
        root.transform.SetPositionAndRotation(point, Quaternion.FromToRotation(Vector3.up, normal));
        dot.localPosition = Vector3.up * 0.002f;          // just above the surface (no z-fighting)
        root.SetActive(true);
    }

    public void Hide() => root.SetActive(false);

    // Call every frame.
    public void Animate(float now, Vector3 viewer)
    {
        if (!root.activeSelf)
            return;
        float t = now - placedTime;

        // Arrow: glides down and fades in, slowing to a stop; then breathes.
        float k = Mathf.Clamp01(t / AppearTime);
        float settle = 1f - (1f - k) * (1f - k) * (1f - k);   // ease out (cubic)
        float breath = t > AppearTime
            ? BreathAmplitude * (1f - Mathf.Cos((t - AppearTime) * 2f * Mathf.PI / BreathPeriod)) * 0.5f
            : 0f;
        float height = RestHeight + DropFrom * (1f - settle) + breath;
        arrow.position = point + normal * height;
        SetAlpha(Mathf.Clamp01(t / (AppearTime * 0.6f)));

        // Axis-locked billboard: keep pointing along the normal, turn the flat face toward the viewer.
        Vector3 toViewer = Vector3.ProjectOnPlane(viewer - arrow.position, normal);
        if (toViewer.sqrMagnitude > 1e-6f)
            facing = Quaternion.LookRotation(-toViewer.normalized, normal);
        arrow.rotation = facing;

        // Ripple: one ring spreading on the surface when the arrow arrives.
        float r = (t - AppearTime * 0.5f) / RippleTime;
        if (r > 0f && r < 1f)
        {
            ripple.enabled = true;
            float radius = Mathf.Lerp(0.01f, RippleRadius, 1f - (1f - r) * (1f - r));
            for (int i = 0; i < ripple.positionCount; i++)
            {
                float a = i * 2f * Mathf.PI / ripple.positionCount;
                Vector3 local = new Vector3(Mathf.Cos(a) * radius, 0.003f, Mathf.Sin(a) * radius);
                ripple.SetPosition(i, root.transform.TransformPoint(local));
            }
            Color c = Fill;
            c.a = 1f - r;
            ripple.startColor = ripple.endColor = c;
        }
        else
        {
            ripple.enabled = false;
        }
    }

    void SetAlpha(float a)
    {
        Color f = Fill;
        f.a = a;
        fillMaterial.color = f;
        Color o = Outline;
        o.a = a;
        arrowOutline.startColor = arrowOutline.endColor = o;
    }

    public void Destroy()
    {
        Object.Destroy(root);
        Object.Destroy(fillMaterial);
        Object.Destroy(dotMaterial);
    }

    // ---------- shapes (local: tip at the origin, the arrow up along +y, flat in the x-y plane) ----------

    static Vector3[] ArrowOutline()
    {
        float hw = HeadWidth / 2f, sw = ShaftWidth / 2f;
        return new[]
        {
            new Vector3(0f, 0f, 0f), new Vector3(hw, HeadLength, 0f), new Vector3(sw, HeadLength, 0f),
            new Vector3(sw, ArrowLength, 0f), new Vector3(-sw, ArrowLength, 0f), new Vector3(-sw, HeadLength, 0f),
            new Vector3(-hw, HeadLength, 0f),
        };
    }

    static Mesh ArrowMesh()
    {
        float hw = HeadWidth / 2f, sw = ShaftWidth / 2f;
        var mesh = new Mesh { name = "PingArrow" };
        mesh.vertices = new[]
        {
            new Vector3(0f, 0f, 0f), new Vector3(hw, HeadLength, 0f), new Vector3(-hw, HeadLength, 0f),   // head
            new Vector3(-sw, HeadLength, 0f), new Vector3(sw, HeadLength, 0f),                             // shaft
            new Vector3(sw, ArrowLength, 0f), new Vector3(-sw, ArrowLength, 0f),
        };
        mesh.triangles = new[] { 0, 2, 1, 3, 6, 5, 3, 5, 4 };
        mesh.RecalculateBounds();
        return mesh;
    }

    static Mesh DiscMesh(int segments)
    {
        var vertices = new Vector3[segments + 1];
        var triangles = new int[segments * 3];
        for (int i = 0; i < segments; i++)
        {
            float a = i * 2f * Mathf.PI / segments;
            vertices[i + 1] = new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a));
            triangles[i * 3] = 0;
            triangles[i * 3 + 1] = (i + 1) % segments + 1;
            triangles[i * 3 + 2] = i + 1;
        }
        var mesh = new Mesh { name = "PingDot", vertices = vertices, triangles = triangles };
        mesh.RecalculateBounds();
        return mesh;
    }

    static LineRenderer NewLine(string name, Transform parent, Material material, bool worldSpace, float width)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        var line = go.AddComponent<LineRenderer>();
        line.useWorldSpace = worldSpace;
        line.sharedMaterial = material;
        line.alignment = LineAlignment.View;
        line.widthMultiplier = width;
        line.numCornerVertices = 2;
        line.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        line.receiveShadows = false;
        return line;
    }
}

// The faint aiming dot: where a ping would land while a hand points at an empty surface (surface ping on).
public class PingReticle
{
    static readonly Color Tint = new Color(0.96f, 0.77f, 0.09f, 0.55f);
    const float DotRadius = 0.006f, RingRadius = 0.018f;

    readonly GameObject root;
    readonly Material material;

    public PingReticle(Material lineMaterial, string name)
    {
        root = new GameObject(name);
        Shader shader = Shader.Find("Sprites/Default");
        material = new Material(shader) { color = Tint };
        var dot = new GameObject("Dot");
        dot.transform.SetParent(root.transform, false);
        dot.transform.localPosition = Vector3.up * 0.002f;
        dot.transform.localScale = Vector3.one * DotRadius;
        dot.AddComponent<MeshFilter>().sharedMesh = Disc(20);
        var renderer = dot.AddComponent<MeshRenderer>();
        renderer.sharedMaterial = material;
        renderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;

        var ring = new GameObject("Ring").AddComponent<LineRenderer>();
        ring.transform.SetParent(root.transform, false);
        ring.useWorldSpace = false;
        ring.sharedMaterial = lineMaterial;
        ring.alignment = LineAlignment.TransformZ;   // lies flat on the surface
        ring.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);
        ring.loop = true;
        ring.widthMultiplier = 0.0025f;
        ring.startColor = ring.endColor = Tint;
        ring.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        ring.positionCount = 32;
        for (int i = 0; i < 32; i++)
        {
            float a = i * 2f * Mathf.PI / 32;
            ring.SetPosition(i, new Vector3(Mathf.Cos(a) * RingRadius, Mathf.Sin(a) * RingRadius, -0.002f));
        }
        root.SetActive(false);
    }

    public void Show(Vector3 point, Vector3 normal)
    {
        root.transform.SetPositionAndRotation(point, Quaternion.FromToRotation(Vector3.up, normal));
        if (!root.activeSelf)
            root.SetActive(true);
    }

    public void Hide()
    {
        if (root.activeSelf)
            root.SetActive(false);
    }

    public void Destroy()
    {
        Object.Destroy(root);
        Object.Destroy(material);
    }

    static Mesh Disc(int segments)
    {
        var vertices = new Vector3[segments + 1];
        var triangles = new int[segments * 3];
        for (int i = 0; i < segments; i++)
        {
            float a = i * 2f * Mathf.PI / segments;
            vertices[i + 1] = new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a));
            triangles[i * 3] = 0;
            triangles[i * 3 + 1] = (i + 1) % segments + 1;
            triangles[i * 3 + 2] = i + 1;
        }
        var mesh = new Mesh { name = "ReticleDot", vertices = vertices, triangles = triangles };
        mesh.RecalculateBounds();
        return mesh;
    }
}
