using g3;

namespace PrintPrep.Core.Checks;

/// <summary>
/// Can the repair keep the file, without running it? The repair only keeps solids, so whatever is visible has to be near a piece that is closed, or that it can close
/// without a surface the verdict refuses. Loose surface beside such a piece (labels, panes, a second layer) changes nothing for it. It only decides what is tried first.
/// </summary>
public static class SolidPieces
{
    /// <summary>The share of the visible surface near a solid piece from which on the file may be kept: what the verdict asks for, less a little because the pieces are an estimate.</summary>
    public const double MinKept = PrintableCheck.MinInputKept - 0.001;
    // an opening is the bottom if its rim rises no more over the lowest point of the file than FlatCap allows: 1 degree
    private const double BottomSlope = 0.0175;

    // a piece whose closed volume over its surface is thinner than this is flat
    private const double FlatTolerance = 1e-5;

    public static bool HoldTheFile(DMesh3 input) => Of(input) is { TriangleCount: > 0 } solids
        && VisibleSurface.Kept(input, solids, [PrintableCheck.ShapeTolerance * input.GetBounds().DiagonalLength])[0] >= MinKept;

    /// <summary>The surface of the pieces that are closed or can be closed, with what closes them: loose surface may lie over an opening.</summary>
    internal static DMesh3 Of(DMesh3 input)
    {
        DMesh3 mesh = VisibleSurface.Weld(input);
        AxisAlignedBox3d bounds = input.GetBounds();
        double diagonal = bounds.DiagonalLength, near = PrintableCheck.ShapeTolerance * diagonal, bottom = bounds.Min.z + FlatCap.PlaneTolerance * diagonal;
        var tree = new DMeshAABBTree3(input, true);
        var solids = new DMesh3();
        var pieces = new MeshConnectedComponents(mesh);
        pieces.FindConnectedT();
        foreach (MeshConnectedComponents.Component piece in pieces)
        {
            var closing = new List<Triangle3d>();
            if (!IsSolid(mesh, piece.Indices, tree, near, bottom, FlatTolerance * diagonal, closing)) continue;
            foreach (Triangle3d t in piece.Indices.Select(t => new Triangle3d(mesh.GetTriVertex(t, 0), mesh.GetTriVertex(t, 1), mesh.GetTriVertex(t, 2))).Concat(closing))
                solids.AppendTriangle(solids.AppendVertex(t.V0), solids.AppendVertex(t.V1), solids.AppendVertex(t.V2));
        }
        return solids;
    }

    // Every opening is closed with a fan from its middle. That surface may be up to 5 % of the piece where nothing of the file is near, or the bottom.
    // A flat sheet encloses nothing that way (the only use of the volume, so the directions of the triangles do not matter), and what closes a bent one is far from it
    private static bool IsSolid(DMesh3 mesh, int[] tids, DMeshAABBTree3 file, double near, double bottom, double flat, List<Triangle3d> closing)
    {
        var rims = new Rims();
        var open = new List<Index2i>();
        Vector3d origin = mesh.GetTriVertex(tids[0], 0);
        double area = 0, volume = 0;
        foreach (int t in tids)
        {
            Index3i tri = mesh.GetTriangle(t), beside = mesh.GetTriNeighbourTris(t);
            area += mesh.GetTriArea(t);
            volume += Volume(mesh.GetVertex(tri.a), mesh.GetVertex(tri.b), mesh.GetVertex(tri.c));
            for (int j = 0; j < 3; j++)
            {
                if (beside[j] >= 0) continue;
                open.Add(new Index2i(tri[(j + 1) % 3], tri[j]));
                rims.Join(tri[j], tri[(j + 1) % 3]);
            }
        }
        if (open.Count == 0) return true;
        double added = 0;
        foreach (IGrouping<int, Index2i> rim in open.GroupBy(e => rims.Of(e.a)))
        {
            Vector3d middle = Vector3d.Zero;
            foreach (Index2i e in rim) middle += mesh.GetVertex(e.a) + mesh.GetVertex(e.b);
            middle /= 2.0 * rim.Count();
            AxisAlignedBox3d around = AxisAlignedBox3d.Empty;
            foreach (Index2i e in rim) around.Contain(mesh.GetVertex(e.a));
            bool isBottom = around.Max.z <= bottom + BottomSlope * Math.Sqrt(around.Width * around.Width + around.Height * around.Height);
            foreach (Index2i e in rim)
            {
                Vector3d a = mesh.GetVertex(e.a), b = mesh.GetVertex(e.b);
                closing.Add(new Triangle3d(a, b, middle));
                volume += Volume(a, b, middle);
                if (!isBottom) added += MathUtil.Area(a, b, middle) * ShareFarFrom(file, near, a, b, middle);
            }
        }
        return 2 * Math.Abs(volume) >= flat * area && added <= (1 - PrintableCheck.MinResultNearInput) * (area + added);

        double Volume(Vector3d a, Vector3d b, Vector3d c) => (a - origin).Dot((b - origin).Cross(c - origin)) / 6;
    }

    private static double ShareFarFrom(DMeshAABBTree3 file, double near, Vector3d a, Vector3d b, Vector3d c)
    {
        int far = 0;
        const int n = 6;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n - i; j++)
            {
                double u = (i + 1.0 / 3) / n, v = (j + 1.0 / 3) / n;
                if (file.FindNearestTriangle(a + u * (b - a) + v * (c - a), near) == DMesh3.InvalidID) far++;
            }
        return far / (n * (n + 1) / 2.0);
    }

    // which boundary vertices belong to one opening
    private sealed class Rims
    {
        private readonly Dictionary<int, int> parent = [];
        public int Of(int v)
        {
            while (parent.TryGetValue(v, out int p) && p != v) v = p;
            return v;
        }
        public void Join(int a, int b)
        {
            a = Of(a);
            b = Of(b);
            if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b);
        }
    }
}
