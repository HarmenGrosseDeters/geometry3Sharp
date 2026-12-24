using g3;

namespace PrintPrep.Core.Checks;

/// <summary>
/// How much of the bodies with a hole is empty in the skin (#3248)? A body here is a connected piece of the file's surface, taken with a lid on each of its rims. It is closed but for its holes if the
/// lids are less than a share of the whole, whatever stands around it and wherever the holes lead. The grid of OpenSpace cannot tell a small one from the open body it stands in.
/// It sees no body whose surface comes in several pieces.
/// </summary>
public static class HoledBodies
{
    private const int Points = 4000;

    /// <summary>The empty share, in units of the part's volume. pieces: the file, joined where its edges meet. inside: does the file enclose the place? isEmpty: is it empty in the skin?</summary>
    public static double Emptied(DMesh3 pieces, double partVolume, double maxLids, Func<Vector3d, bool> inside, Func<Vector3d, bool> isEmpty)
    {
        var found = new MeshConnectedComponents(pieces);
        found.FindConnectedT();
        double sum = 0;
        foreach (MeshConnectedComponents.Component piece in found.Components)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in piece.Indices) box.Contain(pieces.GetTriBounds(t));
            if (box.Volume < 1e-5 * partVolume) continue;
            if (WithLids(pieces, piece.Indices, maxLids) is not DMesh3 body) continue;
            DMeshAABBTree3 tree = LostVolume.Tree(body);
            var rnd = new Random(1);
            Vector3d[] places = [.. Enumerable.Range(0, Points).Select(_ => box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth))];
            int empty = 0;
            // (inside as well: just below a hole the lid still encloses a place that the file does not, and there a skin may be empty)
            Parallel.ForEach(places, p => { if (Math.Abs(tree.FastWindingNumber(p)) > 0.5 && inside(p) && isEmpty(p)) Interlocked.Increment(ref empty); });
            sum += empty * box.Volume / Points;
        }
        return sum / partVolume;
    }

    // null: open, or a rim that is no loop
    private static DMesh3? WithLids(DMesh3 pieces, int[] triangles, double maxLids)
    {
        var body = new DMesh3(new DSubmesh3(pieces, triangles).SubMesh, true);
        var rims = new MeshBoundaryLoops(body);
        if (rims.SawOpenSpans) return null;
        double own = Area(body);
        foreach (EdgeLoop rim in rims.Loops)
            if (!new SimpleHoleFiller(body, rim).Fill()) return null;
        double all = Area(body);
        return all - own < maxLids * all ? body : null;

        static double Area(DMesh3 m) => m.TriangleIndices().Sum(m.GetTriArea);
    }
}
