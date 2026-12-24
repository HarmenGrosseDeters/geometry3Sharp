using System;
using System.Collections.Generic;
using System.Linq;
using g3;

/// <summary>Closed curves of a horizontal cut through a closed mesh.</summary>
static class Sections
{
    public struct Loop { public double Area, MinX, MaxX, MinY, MaxY; public Vector2d Centre; }

    /// <summary>Loops at height z. Area is positive for an outer curve and negative for a hole; the mesh is oriented outwards.</summary>
    public static List<Loop> At(DMesh3 mesh, double z)
    {
        var segments = new List<(int E0, int E1, Vector2d P0, Vector2d P1)>();
        foreach (int t in mesh.TriangleIndices()) {
            var tri = mesh.GetTriangle(t);
            var te = mesh.GetTriEdges(t);
            int up = -1, down = -1; Vector2d pUp = default, pDown = default;
            for (int k = 0; k < 3; k++) {
                Vector3d a = mesh.GetVertex(tri[k]), b = mesh.GetVertex(tri[(k + 1) % 3]);
                if ((a.z < z) == (b.z < z)) continue;
                var p = Vector3d.Lerp(a, b, (z - a.z) / (b.z - a.z)).xy;
                if (a.z < z) { up = te[k]; pUp = p; } else { down = te[k]; pDown = p; }
            }
            // in an outward triangle the way from the falling edge to the rising edge has the inside on its left
            if (up >= 0 && down >= 0) segments.Add((down, up, pDown, pUp));
        }
        var parent = new Dictionary<int, int>();
        int Find(int x) { if (!parent.ContainsKey(x)) { parent[x] = x; return x; } while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
        foreach (var g in segments) parent[Find(g.E0)] = Find(g.E1);
        return segments.GroupBy(g => Find(g.E0)).Select(group => {
            double area = 0; var c = Vector2d.Zero;
            var l = new Loop { MinX = double.MaxValue, MaxX = double.MinValue, MinY = double.MaxValue, MaxY = double.MinValue };
            var o = group.First().P0;
            foreach (var g in group) {
                Vector2d a = g.P0 - o, b = g.P1 - o;
                double w = 0.5 * (a.x * b.y - a.y * b.x);
                area += w; c += (a + b) * (w / 3);
                l.MinX = Math.Min(l.MinX, g.P0.x); l.MaxX = Math.Max(l.MaxX, g.P0.x);
                l.MinY = Math.Min(l.MinY, g.P0.y); l.MaxY = Math.Max(l.MaxY, g.P0.y);
            }
            l.Area = area; l.Centre = o + (Math.Abs(area) > 0 ? c / area : c);
            return l;
        }).ToList();
    }
}
