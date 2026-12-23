using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// Which hollow spaces of the file did a repair fill, how large are they and where (#3248)? The library only counts them. A hollow space is a separate surface inside the
/// solid that runs against it. It is filled if the file is empty and the part solid at most of the points halfway between its walls.
/// </summary>
public static class FilledHollows
{
    /// <summary>Volume and Center are in the units and the place of the file. MayBeOpen: without it, a part of its wall is not inside the solid, so it is a dent or a hole that a print shows, or joined to another space.</summary>
    public sealed record Space(double Volume, Vector3d Center, bool MayBeOpen);

    /// <summary>A filled share of the part above this is no small space.</summary>
    public const double MaxFilled = 0.001;

    private const int PointsPerSpace = 200, SolidPoints = 50000, Side = 40, MaxBatches = 40;

    public static List<Space> Find(DMesh3 file, DMesh3 part)
    {
        DMesh3 surface = Single(file);
        DMeshAABBTree3 before = Tree(surface), after = Tree(part);
        var pieces = new MeshConnectedComponents(surface);
        pieces.FindConnectedT();
        AxisAlignedBox3d[] boxes = pieces.Components.Select(c => { AxisAlignedBox3d b = AxisAlignedBox3d.Empty; foreach (int t in c.Indices) b.Contain(surface.GetTriBounds(t)); return b; }).ToArray();
        AxisAlignedBox3d all = surface.GetBounds();
        var found = new List<Space>();
        for (int i = 0; i < boxes.Length; i++)
        {
            if (boxes[i].Volume >= 0.999 * all.Volume) continue;      // the outside of the file
            var wall = new DMesh3(new DSubmesh3(surface, pieces.Components[i].Indices).SubMesh, true);
            DMeshAABBTree3 own = new(wall, true);
            int points = 0, filled = 0;
            foreach (Vector3d p in Halfway(wall, own))
            {
                points++;
                if (Math.Abs(before.FastWindingNumber(p)) < 0.5 && Math.Abs(after.FastWindingNumber(p)) > 0.5) filled++;
            }
            if (points == 0 || 2 * filled < points) continue;
            var others = new DMesh3(surface);
            foreach (int t in pieces.Components[i].Indices) others.RemoveTriangle(t);
            double outside = Outside(wall, others);
            if (outside > 0.5) continue;                              // it is around the space, not the space
            // (from its own middle, so that a wall with holes has about the right volume too)
            AxisAlignedBox3d box = boxes[i];
            double volume = Math.Abs(MeshMeasurements.VolumeArea(wall, wall.TriangleIndices(), v => wall.GetVertex(v) - box.Center).x);
            found.Add(new Space(volume, box.Center, outside > 0));
        }
        return found;
    }

    /// <summary>
    /// May the result of a repair of the file, made with RefuseFilledHollows = false, stay? No if one of the spaces that it filled may be open to the outside, if too much of
    /// the part was empty, or if not every space is found, because then nobody could be told. Gaps at rounding level, which the library lets pass, are only told.
    /// </summary>
    public static bool MayStay(DMesh3 file, MeshRobustRepair repair, out List<Space> filled)
    {
        filled = repair.HollowSpacesFilled == 0 ? [] : Find(file, repair.Mesh);
        int counted = repair.HollowSpacesFilled - repair.ThinHollowSpacesFilled;
        return counted == 0 || filled.Count >= counted && !filled.Any(s => s.MayBeOpen) && !TooMuch(file, repair.Mesh);
    }

    /// <summary>
    /// Is more than MaxFilled of the part empty in the file? The check of the surface alone takes a block for a hollow box with walls under 0.4 mm. True also if too little
    /// of the part was met to tell.
    /// </summary>
    public static bool TooMuch(DMesh3 file, DMesh3 part)
    {
        DMeshAABBTree3 before = Tree(Single(file)), after = Tree(part);
        AxisAlignedBox3d box = part.GetBounds();
        long solid = 0, empty = 0;
        for (int batch = 0; batch < MaxBatches && solid < SolidPoints; batch++)
        {
            Vector3d[] at = LostVolume.Points(box, Side, seed: batch + 1);
            Parallel.For(0, at.Length, i =>
            {
                if (Math.Abs(after.FastWindingNumber(at[i])) < 0.5) return;
                Interlocked.Increment(ref solid);
                if (Math.Abs(before.FastWindingNumber(at[i])) < 0.5) Interlocked.Increment(ref empty);
            });
        }
        return solid < SolidPoints / 10 || empty > MaxFilled * solid;
    }

    // the share of the wall's corners, edges and triangles that are not in what the other surfaces enclose
    private static double Outside(DMesh3 wall, DMesh3 others)
    {
        if (others.TriangleCount == 0) return 1;
        DMeshAABBTree3 solid = Tree(new DMesh3(others, true));
        return wall.Vertices().Concat(wall.EdgeIndices().Select(e => wall.GetEdgePoint(e, 0.5))).Concat(wall.TriangleIndices().Select(wall.GetTriCentroid))
            .Average(p => Math.Abs(solid.FastWindingNumber(p)) < 0.5 ? 1.0 : 0.0);
    }

    // the middle between a triangle and what lies opposite on the same wall, for evenly chosen triangles
    private static IEnumerable<Vector3d> Halfway(DMesh3 wall, DMeshAABBTree3 own)
    {
        int step = Math.Max(1, wall.TriangleCount / PointsPerSpace), at = 0;
        double off = 1e-9 * wall.GetBounds().DiagonalLength;
        foreach (int t in wall.TriangleIndices())
        {
            if (at++ % step != 0) continue;
            Vector3d n = wall.GetTriNormal(t), c = wall.GetTriCentroid(t);
            if (!(n.LengthSquared > 0.5)) continue;
            foreach (Vector3d d in new[] { n, -n })
            {
                var ray = new Ray3d(c + off * d, d);
                int hit = own.FindNearestHitTriangle(ray);
                if (hit != DMesh3.InvalidID) yield return ray.PointAt(0.5 * MeshQueries.TriangleIntersection(wall, hit, ray).RayParameter);
            }
        }
    }

    // one of each triangle: a surface that is stored twice would count twice in the winding number, and hide a hollow space
    private static DMesh3 Single(DMesh3 file)
    {
        DMesh3 mesh = VisibleSurface.Weld(file);
        var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();   // (by place: Weld leaves the second one loose)
        foreach (int t in mesh.TriangleIndices().ToArray())
        {
            Vector3d a = mesh.GetTriVertex(t, 0), b = mesh.GetTriVertex(t, 1), c = mesh.GetTriVertex(t, 2);
            // (turned so that the smallest comes first: the direction still counts)
            if (!seen.Add(a.CompareTo(b) < 0 && a.CompareTo(c) < 0 ? (a, b, c) : b.CompareTo(c) < 0 ? (b, c, a) : (c, a, b))) mesh.RemoveTriangle(t, true, false);
        }
        return new DMesh3(mesh, true);
    }

    private static DMeshAABBTree3 Tree(DMesh3 mesh)
    {
        var tree = new DMeshAABBTree3(mesh, true);
        tree.FastWindingNumber(Vector3d.Zero);   // builds its cache before the parallel use
        return tree;
    }
}
