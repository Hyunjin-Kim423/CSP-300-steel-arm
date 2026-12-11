using System.Collections.Generic;
using UnityEngine;

// Draws one object as lines instead of its silhouette (wrist menu > View > Display):
//   Cube  the tracked 3D box (12 edges): what the tracker really keeps (center, size, facing).
//   Box   a flat rectangle facing the viewer around the silhouette, like a 2D detection box.
public class ObjectBoxLines
{
    // One path that covers all 12 edges of the box (corners 0-3 bottom, 4-7 top; some edges are drawn twice).
    static readonly int[] k_Path = { 0, 1, 2, 3, 0, 4, 5, 1, 5, 6, 2, 6, 7, 3, 7, 4 };

    readonly LineRenderer line;
    readonly Vector3[] corners = new Vector3[8];
    readonly Vector3[] points = new Vector3[k_Path.Length];
    readonly Vector3[] rectPoints = new Vector3[4];
    readonly List<Vector3> outline = new List<Vector3>();

    // The last rectangle (for pointing at it).
    Vector3 rectCenter, rectRight, rectUp, rectNormal;
    Vector2 rectMin, rectMax;
    bool rectValid;

    public ObjectBoxLines(string name, Material lineMaterial)
    {
        var go = new GameObject(name + " Box");
        line = go.AddComponent<LineRenderer>();
        line.useWorldSpace = true;
        line.sharedMaterial = lineMaterial;
        line.alignment = LineAlignment.View;
        line.numCornerVertices = 2;
        line.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        line.receiveShadows = false;
        go.SetActive(false);
    }

    // The 3D box when its center is at boxCenter.
    public void RenderCube(ObjectCube cube, Vector3 boxCenter, Color color, float width)
    {
        cube.GetCorners(boxCenter, corners);
        for (int i = 0; i < k_Path.Length; i++)
            points[i] = corners[k_Path[i]];
        line.loop = false;
        line.positionCount = points.Length;
        line.SetPositions(points);
        rectValid = false;
        Show(color, width);
    }

    // A rectangle around the silhouette (already placed this frame), in the plane facing the viewer.
    public void RenderRect(ObjectCube cube, Vector3 head, Color color, float width)
    {
        rectCenter = cube.silhouette.Position;
        rectNormal = rectCenter - head;
        if (rectNormal.sqrMagnitude < 1e-6f)
            rectNormal = Vector3.forward;
        rectNormal.Normalize();
        rectRight = Vector3.Cross(Vector3.up, rectNormal);
        if (rectRight.sqrMagnitude < 1e-6f)
            rectRight = Vector3.right;
        rectRight.Normalize();
        rectUp = Vector3.Cross(rectNormal, rectRight).normalized;

        cube.silhouette.GetWorldOutline(outline);
        if (outline.Count >= 3)
        {
            rectMin = new Vector2(float.MaxValue, float.MaxValue);
            rectMax = new Vector2(float.MinValue, float.MinValue);
            foreach (Vector3 p in outline)
            {
                Vector3 d = p - rectCenter;
                var q = new Vector2(Vector3.Dot(d, rectRight), Vector3.Dot(d, rectUp));
                rectMin = Vector2.Min(rectMin, q);
                rectMax = Vector2.Max(rectMax, q);
            }
        }
        else
        {
            // No outline yet: the box's size.
            var half = new Vector2(Mathf.Max(cube.size.x, 0.02f), Mathf.Max(cube.size.y, 0.02f)) * 0.5f;
            rectMin = -half;
            rectMax = half;
        }
        rectPoints[0] = Corner(rectMin.x, rectMin.y);
        rectPoints[1] = Corner(rectMax.x, rectMin.y);
        rectPoints[2] = Corner(rectMax.x, rectMax.y);
        rectPoints[3] = Corner(rectMin.x, rectMax.y);
        line.loop = true;
        line.positionCount = rectPoints.Length;
        line.SetPositions(rectPoints);
        rectValid = true;
        Show(color, width);
    }

    Vector3 Corner(float x, float y) => rectCenter + rectRight * x + rectUp * y;

    // True when the ray hits inside the last drawn rectangle.
    public bool RectHit(Ray ray, out float distance)
    {
        distance = 0f;
        if (!rectValid || !line.gameObject.activeSelf)
            return false;
        if (!new Plane(rectNormal, rectCenter).Raycast(ray, out distance) || distance < 0f)
            return false;
        Vector3 d = ray.GetPoint(distance) - rectCenter;
        float x = Vector3.Dot(d, rectRight), y = Vector3.Dot(d, rectUp);
        return x >= rectMin.x && x <= rectMax.x && y >= rectMin.y && y <= rectMax.y;
    }

    void Show(Color color, float width)
    {
        line.startColor = line.endColor = color;
        line.widthMultiplier = width;
        if (!line.gameObject.activeSelf)
            line.gameObject.SetActive(true);
    }

    public void Hide()
    {
        rectValid = false;
        if (line.gameObject.activeSelf)
            line.gameObject.SetActive(false);
    }

    public void Destroy() => Object.Destroy(line.gameObject);
}
