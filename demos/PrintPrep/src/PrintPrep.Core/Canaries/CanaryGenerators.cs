using g3;

namespace PrintPrep.Core.Canaries;

public static class CanaryGenerators
{
    /// <summary>
    /// Builds a closed outward-oriented axis-aligned cube [0, side]^3.
    /// </summary>
    public static DMesh3 CreateCube(double side = 100.0)
    {
        var m = new DMesh3();
        int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
        int v1 = m.AppendVertex(new Vector3d(side, 0, 0));
        int v2 = m.AppendVertex(new Vector3d(side, side, 0));
        int v3 = m.AppendVertex(new Vector3d(0, side, 0));
        int v4 = m.AppendVertex(new Vector3d(0, 0, side));
        int v5 = m.AppendVertex(new Vector3d(side, 0, side));
        int v6 = m.AppendVertex(new Vector3d(side, side, side));
        int v7 = m.AppendVertex(new Vector3d(0, side, side));

        // Bottom (-Z)
        m.AppendTriangle(v0, v2, v1);
        m.AppendTriangle(v0, v3, v2);
        // Top (+Z)
        m.AppendTriangle(v4, v5, v6);
        m.AppendTriangle(v4, v6, v7);
        // Front (-Y)
        m.AppendTriangle(v0, v1, v5);
        m.AppendTriangle(v0, v5, v4);
        // Back (+Y)
        m.AppendTriangle(v3, v7, v6);
        m.AppendTriangle(v3, v6, v2);
        // Left (-X)
        m.AppendTriangle(v0, v4, v7);
        m.AppendTriangle(v0, v7, v3);
        // Right (+X)
        m.AppendTriangle(v1, v2, v6);
        m.AppendTriangle(v1, v6, v5);

        return m;
    }

    public static DMesh3 CreateBox(double x0, double y0, double z0, double x1, double y1, double z1)
    {
        DMesh3 m = CreateCube(1.0);
        foreach (int v in m.VertexIndices())
        {
            Vector3d p = m.GetVertex(v);
            m.SetVertex(v, new Vector3d(x0 + p.x * (x1 - x0), y0 + p.y * (y1 - y0), z0 + p.z * (z1 - z0)));
        }
        return m;
    }

    /// <summary>A slab on two legs: nothing but air under the centre of its bounding box.</summary>
    public static DMesh3 CreateTable()
    {
        DMesh3 legs = CreateBox(2, 2, 0, 18, 18, 52);
        MeshEditor.Append(legs, CreateBox(72, 72, 0, 88, 88, 52));
        var union = new gs.SolidBooleanPipeline(CreateBox(0, 0, 50, 90, 90, 64), legs, ExactMeshBoolean.Operations.Union) { PreventSelfIntersections = true };
        if (!union.Compute()) throw new InvalidOperationException(union.Error);
        return union.Result;
    }

    /// <summary>
    /// Builds a closed outward-oriented subdivided icosphere centered at <paramref name="center"/>.
    /// </summary>
    public static DMesh3 CreateIcosphere(double radius, int subdivisions, Vector3d center)
    {
        double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
        var verts = new List<Vector3d>
        {
            new(-1,  phi, 0), new( 1,  phi, 0), new(-1, -phi, 0), new( 1, -phi, 0),
            new( 0, -1,  phi), new( 0,  1,  phi), new( 0, -1, -phi), new( 0,  1, -phi),
            new( phi, 0, -1), new( phi, 0,  1), new(-phi, 0, -1), new(-phi, 0,  1)
        };
        for (int i = 0; i < verts.Count; i++)
            verts[i] = verts[i].Normalized;

        var tris = new List<(int a, int b, int c)>
        {
            (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
            (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
            (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
            (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)
        };

        for (int s = 0; s < subdivisions; s++)
        {
            var midpointCache = new Dictionary<(int, int), int>();
            var nextTris = new List<(int, int, int)>(tris.Count * 4);

            int GetMidpoint(int i, int j)
            {
                var key = i < j ? (i, j) : (j, i);
                if (midpointCache.TryGetValue(key, out int idx))
                    return idx;
                Vector3d mid = (verts[i] + verts[j]).Normalized;
                idx = verts.Count;
                verts.Add(mid);
                midpointCache[key] = idx;
                return idx;
            }

            foreach (var (a, b, c) in tris)
            {
                int ab = GetMidpoint(a, b);
                int bc = GetMidpoint(b, c);
                int ca = GetMidpoint(c, a);
                nextTris.Add((a, ab, ca));
                nextTris.Add((b, bc, ab));
                nextTris.Add((c, ca, bc));
                nextTris.Add((ab, bc, ca));
            }
            tris = nextTris;
        }

        var mesh = new DMesh3();
        for (int i = 0; i < verts.Count; i++)
            mesh.AppendVertex(center + verts[i] * radius);

        foreach (var (a, b, c) in tris)
            mesh.AppendTriangle(a, b, c);

        return mesh;
    }

    /// <summary>
    /// Combines an outward-oriented outer shell and an outward-oriented inner cavity shape
    /// (whose triangles are reversed) into a single closed hollow solid mesh.
    /// </summary>
    public static DMesh3 CombineHollowShell(DMesh3 outer, DMesh3 inner)
    {
        var hollow = new DMesh3();
        var mapOuter = new Dictionary<int, int>(outer.VertexCount);
        foreach (int vid in outer.VertexIndices())
            mapOuter[vid] = hollow.AppendVertex(outer.GetVertex(vid));
        foreach (int tid in outer.TriangleIndices())
        {
            Index3i t = outer.GetTriangle(tid);
            hollow.AppendTriangle(mapOuter[t.a], mapOuter[t.b], mapOuter[t.c]);
        }

        var mapInner = new Dictionary<int, int>(inner.VertexCount);
        foreach (int vid in inner.VertexIndices())
            mapInner[vid] = hollow.AppendVertex(inner.GetVertex(vid));
        foreach (int tid in inner.TriangleIndices())
        {
            Index3i t = inner.GetTriangle(tid);
            // Reverse winding so cavity normals point inward (toward the hollow void).
            hollow.AppendTriangle(mapInner[t.a], mapInner[t.c], mapInner[t.b]);
        }

        return hollow;
    }

    /// <summary>A box of six loose square plates (after #3494), each a little smaller than its side, so that a closed skin goes in along the edges, with a small closed box beside it.</summary>
    public static DMesh3 CreateBoxOfPlates(double side, double share = 0.96)
    {
        var mesh = new DMesh3();
        MeshEditor.Append(mesh, new TrivialBox3Generator { Box = new Box3d(new Vector3d(side, 0, 0), side / 8 * Vector3d.One) }.Generate().MakeDMesh());
        for (int axis = 0; axis < 3; axis++)
            foreach (int sign in new[] { -1, 1 })
            {
                Vector3d n = Vector3d.Zero, u = Vector3d.Zero;
                n[axis] = 0.5 * side * sign;
                u[(axis + 1) % 3] = 0.5 * share * side;
                Vector3d v = share * new Vector3d(axis == 1 ? 0.5 * side : 0, axis == 2 ? 0.5 * side : 0, axis == 0 ? 0.5 * side : 0) * sign;
                int a = mesh.AppendVertex(n - u - v), b = mesh.AppendVertex(n + u - v), c = mesh.AppendVertex(n + u + v), d = mesh.AppendVertex(n - u + v);
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            }
        return mesh;
    }
}
