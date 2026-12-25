using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// Which hollow spaces of the file did a repair fill, how large are they and where (#3248)? The library only counts them. A hollow space is a separate surface inside the
/// solid that runs against it. It is filled if the file is empty and the part solid at most of the points halfway between its wall and what lies opposite (also a loose core).
/// </summary>
public static class FilledHollows
{
    /// <summary>Volume and Center are in the units and the place of the file. MayBeOpen: without it, a part of its wall is not inside the solid, so it is a dent or a hole that a print shows, or joined to another space. Thickness: the widest gap that was met.</summary>
    public sealed record Space(double Volume, Vector3d Center, bool MayBeOpen, double Thickness = 0);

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
            DMeshAABBTree3 own = Tree(wall);
            int points = 0, filled = 0;
            double thickness = 0;
            foreach ((Vector3d p, double width) in Halfway(wall, surface, before))
            {
                // the solid on the other side of the wall, or a core; or the wall is a solid that pokes into the space
                if (Math.Abs(before.FastWindingNumber(p)) >= 0.5 || Math.Abs(own.FastWindingNumber(p)) < 0.5) continue;
                points++;
                if (Math.Abs(after.FastWindingNumber(p)) <= 0.5) continue;
                filled++;
                thickness = Math.Max(thickness, width);
            }
            if (points == 0 || 2 * filled < points) continue;
            // Winding numbers add up, so the other surfaces need no mesh of their own: a file can have thousands of pieces. Only where a point lies on one of them
            // the sum is too near one half, and they are asked alone.
            int[] piece = pieces.Components[i].Indices;
            DMeshAABBTree3? others = null;
            bool InOthers(Vector3d p)
            {
                double sum = Math.Abs(before.FastWindingNumber(p) - own.FastWindingNumber(p));
                return Math.Abs(sum - 0.5) > 0.01 ? sum > 0.5 : Math.Abs((others ??= Without(surface, piece)).FastWindingNumber(p)) >= 0.5;
            }
            double outside = Outside(wall, InOthers);
            if (outside > 0.5) continue;                              // it is around the space, not the space
            // (from its own middle, so that a wall with holes has about the right volume too)
            AxisAlignedBox3d box = boxes[i];
            double volume = Math.Abs(MeshMeasurements.VolumeArea(wall, wall.TriangleIndices(), v => wall.GetVertex(v) - box.Center).x);
            found.Add(new Space(volume, box.Center, outside > 0 || OpensWhereItCrosses(wall, own, Beside(surface, before, boxes[i], piece), 1e-6 * Around(boxes, i).DiagonalLength, InOthers), thickness));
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
        // (one at rounding level may not stand for one that was not found)
        double thin = 1e-5 * repair.Mesh.GetBounds().DiagonalLength;
        return counted == 0 || filled.Count(s => s.Thickness > thin) >= counted && !filled.Any(s => s.MayBeOpen) && !TooMuch(file, repair.Mesh);
    }

    /// <summary>
    /// Is more than MaxFilled of the part empty in the file? The check of the surface alone takes a block for a hollow box with walls under 0.4 mm. True also if too little
    /// of the part was met to tell. outward: a point is empty only if it is also empty once every piece of the file faces outward (a piece that is inside out
    /// cancels the solid around it). A hollow space whose wall has a hole is not seen then: its open wall is turned too, and the space reads as solid.
    /// </summary>
    public static bool TooMuch(DMesh3 file, DMesh3 part, bool outward = false)
    {
        DMesh3 single = Single(file);
        DMeshAABBTree3 before = Tree(single), after = Tree(part);
        DMeshAABBTree3? turned = null;
        if (outward)
        {
            new MeshRepairOrientation(single = new DMesh3(single)).OrientComponents();
            turned = Tree(LostVolume.Outward(single));
        }
        AxisAlignedBox3d box = part.GetBounds();
        long solid = 0, empty = 0;
        for (int batch = 0; batch < MaxBatches && solid < SolidPoints; batch++)
        {
            Vector3d[] at = LostVolume.Points(box, Side, seed: batch + 1);
            Parallel.For(0, at.Length, i =>
            {
                if (Math.Abs(after.FastWindingNumber(at[i])) < 0.5) return;
                Interlocked.Increment(ref solid);
                if (Math.Abs(before.FastWindingNumber(at[i])) < 0.5 && !(turned != null && Math.Abs(turned.FastWindingNumber(at[i])) >= 0.5)) Interlocked.Increment(ref empty);
            });
        }
        return solid < SolidPoints / 10 || empty > MaxFilled * solid;
    }

    // the share of the wall's corners, edges and triangles that are not in what the other surfaces enclose
    private static double Outside(DMesh3 wall, Func<Vector3d, bool> inOthers)
    {
        return wall.Vertices().Concat(wall.EdgeIndices().Select(e => wall.GetEdgePoint(e, 0.5))).Concat(wall.TriangleIndices().Select(wall.GetTriCentroid))
            .Average(p => inOthers(p) ? 0.0 : 1.0);
    }

    private static DMeshAABBTree3 Without(DMesh3 surface, int[] piece)
    {
        var others = new DMesh3(surface);
        foreach (int t in piece) others.RemoveTriangle(t);
        return Tree(new DMesh3(others, true));
    }

    private static AxisAlignedBox3d Around(AxisAlignedBox3d[] boxes, int without)
    {
        AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
        for (int i = 0; i < boxes.Length; i++) if (i != without) all.Contain(boxes[i]);
        return all;
    }

    // (AxisAlignedBox3d.Intersects says no for boxes that share only a face)
    private static bool Touches(AxisAlignedBox3d a, AxisAlignedBox3d b) =>
        a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;

    // the triangles of the other pieces that may touch this one
    private static DMesh3 Beside(DMesh3 surface, DMeshAABBTree3 all, AxisAlignedBox3d box, int[] piece)
    {
        var near = new List<int>();
        all.DoTraversal(new DMeshAABBTree3.TreeTraversal
        {
            NextBoxDF = (b, _) => Touches(b, box),
            NextTriangleF = t => { if (Touches(surface.GetTriBounds(t), box)) near.Add(t); }
        });
        return new DSubmesh3(surface, near.Except(piece).Order().ToArray()).SubMesh;
    }

    // A narrow opening lies between the points that Outside asks. Its rim is where the wall crosses the other surfaces, so the wall is outside the solid on one side of the rim.
    // Where only solids overlap at the space, both sides are inside.
    private static bool OpensWhereItCrosses(DMesh3 wall, DMeshAABBTree3 own, DMesh3 beside, double step, Func<Vector3d, bool> inOthers)
    {
        if (beside.TriangleCount == 0) return false;
        foreach (DMeshAABBTree3.SegmentIntersection s in own.FindAllIntersections(new DMeshAABBTree3(beside, true)).Segments)
        {
            Vector3d along = s.point1 - s.point0, side = step * wall.GetTriNormal(s.t0).Cross(along).Normalized;
            if (!(side.LengthSquared > 0)) continue;
            foreach (double at in new[] { 0.25, 0.5, 0.75 })
                foreach (Vector3d d in new[] { side, -side })
                {
                    Vector3d p = s.point0 + at * along + d;
                    Vector3d b = MathUtil.BarycentricCoords(p, wall.GetTriVertex(s.t0, 0), wall.GetTriVertex(s.t0, 1), wall.GetTriVertex(s.t0, 2));
                    if (b.x >= 0 && b.y >= 0 && b.z >= 0 && !inOthers(p)) return true;
                }
        }
        return false;
    }

    // the middle between a triangle of the wall and what lies opposite, on both sides, and how far that is, for evenly chosen triangles
    private static IEnumerable<(Vector3d At, double Width)> Halfway(DMesh3 wall, DMesh3 surface, DMeshAABBTree3 all)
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
                int hit = all.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID) continue;
                double width = MeshQueries.TriangleIntersection(surface, hit, ray).RayParameter;
                yield return (ray.PointAt(0.5 * width), width);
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
