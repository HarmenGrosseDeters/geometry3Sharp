using g3;

namespace PrintSplit.Tests;

/// <summary>
/// Procedural solids and non-solids for Stage 1 verification (no mesh files committed to git).
/// </summary>
public static class ProceduralParts
{
    public static DMesh3 Box(double sx, double sy, double sz, Vector3d? minCorner = null)
    {
        Vector3d min = minCorner ?? Vector3d.Zero;
        return new TrivialBox3Generator
        {
            Box = new Box3d(new AxisAlignedBox3d(min, min + new Vector3d(sx, sy, sz)))
        }.Generate().MakeDMesh();
    }

    public static DMesh3 SubdividedBox(double sx, double sy, double sz, int edgeVerts = 5)
    {
        return new GridBox3Generator
        {
            Box = new Box3d(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(sx, sy, sz))),
            EdgeVertices = edgeVerts
        }.Generate().MakeDMesh();
    }

    /// <summary>Oversized L-bracket (non-convex, needs multiple cuts).</summary>
    public static DMesh3 LBracket(double armX = 280, double armY = 240, double thickness = 60, double height = 70)
    {
        DMesh3 legX = Box(armX, thickness, height, Vector3d.Zero);
        DMesh3 legY = Box(thickness, armY, height, Vector3d.Zero);
        var op = new ExactMeshBoolean(legX, legY, ExactMeshBoolean.Operations.Union)
        {
            SafeRounding = true,
            StrictRounding = true
        };
        if (!op.Compute() || !op.RoundingClean || op.Result == null)
            throw new InvalidOperationException("Failed to build L-bracket: " + op.Error);
        return op.Result;
    }

    /// <summary>Oversized hollow rectangular enclosure (cavity inside; cut face is an annulus).</summary>
    public static DMesh3 HollowBox(double sx = 280, double sy = 120, double sz = 90, double wall = 14)
    {
        DMesh3 outer = Box(sx, sy, sz, Vector3d.Zero);
        DMesh3 inner = Box(sx - 2 * wall, sy - 2 * wall, sz - 2 * wall, new Vector3d(wall, wall, wall));
        var op = new ExactMeshBoolean(outer, inner, ExactMeshBoolean.Operations.Difference)
        {
            SafeRounding = true,
            StrictRounding = true
        };
        if (!op.Compute() || !op.RoundingClean || op.Result == null)
            throw new InvalidOperationException("Failed to build hollow box: " + op.Error);
        return op.Result;
    }

    /// <summary>Oversized U-arch: a horizontal cut through the legs produces two disconnected leg pieces.</summary>
    public static DMesh3 TwinLegArch(double width = 120, double depth = 80, double height = 280, double legWidth = 36, double topHeight = 50)
    {
        DMesh3 outer = Box(width, depth, height, Vector3d.Zero);
        DMesh3 cutout = Box(width - 2 * legWidth, depth + 20, height - topHeight + 10,
            new Vector3d(legWidth, -10, -10));
        var op = new ExactMeshBoolean(outer, cutout, ExactMeshBoolean.Operations.Difference)
        {
            SafeRounding = true,
            StrictRounding = true
        };
        if (!op.Compute() || !op.RoundingClean || op.Result == null)
            throw new InvalidOperationException("Failed to build arch: " + op.Error);
        return op.Result;
    }

    /// <summary>Box with a small removable triangle hole and one flipped face (repairable solid).</summary>
    public static DMesh3 BrokenRepairableBlock(double sx = 280, double sy = 100, double sz = 80)
    {
        DMesh3 mesh = SubdividedBox(sx, sy, sz, edgeVerts: 6);
        int firstTid = mesh.TriangleIndices().First();
        mesh.RemoveTriangle(firstTid);
        int secondTid = mesh.TriangleIndices().Skip(5).First();
        Index3i t = mesh.GetTriangle(secondTid);
        Vector3d va = mesh.GetVertex(t.a), vb = mesh.GetVertex(t.b), vc = mesh.GetVertex(t.c);
        mesh.RemoveTriangle(secondTid);
        int na = mesh.AppendVertex(va), nb = mesh.AppendVertex(vb), nc = mesh.AppendVertex(vc);
        mesh.AppendTriangle(na, nc, nb);
        return new DMesh3(mesh, bCompact: true);
    }

    /// <summary>Flat 2D sheet (not a solid).</summary>
    public static DMesh3 FlatSheet(double sx = 280, double sy = 120)
    {
        var m = new DMesh3();
        int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
        int v1 = m.AppendVertex(new Vector3d(sx, 0, 0));
        int v2 = m.AppendVertex(new Vector3d(sx, sy, 0));
        int v3 = m.AppendVertex(new Vector3d(0, sy, 0));
        m.AppendTriangle(v0, v1, v2);
        m.AppendTriangle(v0, v2, v3);
        return m;
    }

    /// <summary>Open 3D shell missing half its faces (not a solid).</summary>
    public static DMesh3 OpenHalfShell(double sx = 260, double sy = 100, double sz = 80)
    {
        DMesh3 box = SubdividedBox(sx, sy, sz, edgeVerts: 4);
        var toRemove = new List<int>();
        foreach (int tid in box.TriangleIndices())
        {
            Vector3d n = box.GetTriNormal(tid);
            if (n.z > 0.5 || n.x > 0.5 || n.y > 0.5)
                toRemove.Add(tid);
        }
        foreach (int tid in toRemove)
            box.RemoveTriangle(tid);
        return new DMesh3(box, bCompact: true);
    }

    public static DMesh3 TransformCopy(DMesh3 src, double scale, Quaterniond rotation, Vector3d translation)
    {
        var copy = new DMesh3(src, bCompact: true);
        if (scale != 1.0)
            MeshTransforms.Scale(copy, scale);
        if (!rotation.EpsilonEqual(Quaterniond.Identity, 0.0))
            MeshTransforms.Rotate(copy, Vector3d.Zero, rotation);
        if (translation != Vector3d.Zero)
            MeshTransforms.Translate(copy, translation);
        return copy;
    }
}
