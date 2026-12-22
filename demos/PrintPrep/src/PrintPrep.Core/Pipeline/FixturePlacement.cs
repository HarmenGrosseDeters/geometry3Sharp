using g3;
using gs;

namespace PrintPrep.Core.Pipeline;

/// <summary>Where stage 2 puts the drain holes.</summary>
public enum FixturePlacementMode
{
    /// <summary>Through the floor of each cavity (#3248).</summary>
    OnMaterial,
    /// <summary>The first version: the centre of the bounding box, whether or not there is material. Kept as the known-bad case of the tests.</summary>
    BoundingBoxCentre
}

/// <summary>A vertical drain hole: a frustum around the axis (x, y) from ZBottom to ZTop.</summary>
public readonly record struct DrainHole(Vector2d CenterXY, double ZBottom, double ZTop, double Radius);

/// <summary>Drain holes for the cavities of a hollow solid; CavitiesWithoutHole counts the cavities with no reachable floor.</summary>
public sealed record DrainPlan(List<DrainHole> Holes, int Cavities, int CavitiesWithoutHole);

/// <summary>
/// Places drain holes where the part has material. Every choice is a comparison of coordinates and ray hits that scale with
/// the input, so a 2^k scaled input gets the same choice.
/// </summary>
public static class FixturePlacement
{
    /// <summary>Components with |volume| below this fraction of the cubed diagonal are neither a cavity nor a piece (a hole is 1e-2 of the diagonal wide).</summary>
    public const double MinComponentVolumeRelative = 1e-9;

    /// <summary>Only the largest cavities get a hole; the others stay sealed and are reported.</summary>
    public const int MaxCavities = 128;

    private const int MaxFloorCandidates = 400;
    private const int RimSamples = 8;

    public static double HoleRadius(double wall, double diagonal) => Math.Max(0.75 * wall, 0.01 * diagonal);

    /// <summary>
    /// One hole through the lowest reachable floor of every cavity (the components of <paramref name="innerShell"/> with positive
    /// volume), and a second one, as far from the first as possible, where the same cavity has room (air in, resin out).
    /// </summary>
    public static DrainPlan PlanDrainHoles(DMesh3 outer, DMesh3 innerShell, double wall)
    {
        double diag = outer.CachedBounds.DiagonalLength;
        double radius = HoleRadius(wall, diag);
        var outerTree = new DMeshAABBTree3(outer, true);
        var innerTree = new DMeshAABBTree3(innerShell, true);
        var holes = new List<DrainHole>();
        int without = 0;

        List<(double volume, int[] tris)> cavities = SignedComponents(innerShell, diag).Where(c => c.volume > 0).ToList();
        cavities.Sort((a, b) => b.volume != a.volume ? b.volume.CompareTo(a.volume) : a.tris[0].CompareTo(b.tris[0]));

        for (int c = 0; c < cavities.Count; c++)
        {
            if (c >= MaxCavities) { without++; continue; }
            List<Vector3d> floor = FloorCandidates(innerShell, cavities[c].tris);
            // a hole whose full rim lies over the floor first; where the cavity is narrower than the hole, the axis alone has to
            DrainHole? first = null;
            bool fullRim = true;
            foreach (bool rim in new[] { true, false })
            {
                foreach (Vector3d p in floor)
                {
                    first = TryHole(outer, outerTree, innerShell, innerTree, p, wall, radius, rim);
                    if (first != null && !Overlaps(holes, first.Value)) { fullRim = rim; break; }
                    first = null;
                }
                if (first != null) break;
            }
            if (first == null) { without++; continue; }
            holes.Add(first.Value);

            if (!fullRim) continue;
            DrainHole? second = null;
            foreach (Vector3d p in floor.OrderByDescending(q => (q.xy - first.Value.CenterXY).LengthSquared))
            {
                second = TryHole(outer, outerTree, innerShell, innerTree, p, wall, radius, true);
                if (second != null && !Overlaps(holes, second.Value)) break;
                second = null;
            }
            if (second != null) holes.Add(second.Value);
        }
        return new DrainPlan(holes, cavities.Count, without);
    }

    /// <summary>Closed components with their signed volume, without the ones of near-zero volume.</summary>
    public static List<(double volume, int[] tris)> SignedComponents(DMesh3 mesh, double diagonal)
    {
        double min = MinComponentVolumeRelative * diagonal * diagonal * diagonal;
        var result = new List<(double, int[])>();
        var cc = new MeshConnectedComponents(mesh);
        cc.FindConnectedT();
        foreach (MeshConnectedComponents.Component comp in cc)
        {
            Vector3d o = mesh.GetTriVertex(comp.Indices[0], 0);   // relative to a vertex of its own, so a far away origin costs no digits
            double v6 = 0;
            foreach (int tid in comp.Indices)
                v6 += (mesh.GetTriVertex(tid, 0) - o).Dot(Vector3d.Cross(mesh.GetTriVertex(tid, 1) - o, mesh.GetTriVertex(tid, 2) - o));
            if (Math.Abs(v6 / 6) >= min) result.Add((v6 / 6, comp.Indices));
        }
        return result;
    }

    /// <summary>(separate pieces, enclosed cavities) = components with positive and with negative volume.</summary>
    public static (int pieces, int cavities) CountShells(DMesh3 mesh, double diagonal)
    {
        var comps = SignedComponents(mesh, diagonal);
        return (comps.Count(c => c.volume > 0), comps.Count(c => c.volume < 0));
    }

    private static List<Vector3d> FloorCandidates(DMesh3 shell, int[] tris)
    {
        var floor = new List<(Vector3d p, int tid)>();
        foreach (int tid in tris)
            if (shell.GetTriNormal(tid).z < -0.3) floor.Add((shell.GetTriCentroid(tid), tid));
        floor.Sort((a, b) => a.p.z != b.p.z ? a.p.z.CompareTo(b.p.z) : a.tid.CompareTo(b.tid));
        if (floor.Count <= MaxFloorCandidates) return floor.Select(f => f.p).ToList();
        // half from the lowest ones, half spread over the rest: an uneven floor can have its lowest places over other material
        var pick = floor.Take(MaxFloorCandidates / 2).Select(f => f.p).ToList();
        double step = (floor.Count - pick.Count) / (double)(MaxFloorCandidates / 2);
        for (int i = 0; i < MaxFloorCandidates / 2; i++) pick.Add(floor[MaxFloorCandidates / 2 + (int)(i * step)].p);
        return pick;
    }

    private static DrainHole? TryHole(DMesh3 outer, DMeshAABBTree3 outerTree, DMesh3 inner, DMeshAABBTree3 innerTree, Vector3d p, double wall, double radius, bool rim)
    {
        double maxFloor = 4.0 * wall;   // the vertical length of a wall whose normal is 73 degrees off the vertical
        if (FloorThickness(outer, outerTree, inner, innerTree, p, maxFloor) is not double t) return null;
        double zExit = p.z - t;
        if (rim)
            for (int i = 0; i < RimSamples; i++)
            {
                double ang = 2.0 * Math.PI * i / RimSamples;
                var q = new Vector3d(p.x + radius * Math.Cos(ang), p.y + radius * Math.Sin(ang), p.z + 0.5 * wall);
                // from inside the cavity down: its floor first, then the outside
                if (Hit(inner, innerTree, q, -Vector3d.AxisZ) is not double toFloor || toFloor > maxFloor || !innerTree.IsInside(q)) return null;
                if (FloorThickness(outer, outerTree, inner, innerTree, new Vector3d(q.x, q.y, q.z - toFloor), maxFloor) is not double tq) return null;
                zExit = Math.Min(zExit, q.z - toFloor - tq);
            }
        // stop halfway to whatever is below the exit
        double below = 0.5 * wall;
        double nudge = wall * (1.0 / (1 << 20));
        if (Hit(outer, outerTree, new Vector3d(p.x, p.y, p.z - t - nudge), -Vector3d.AxisZ) is double gap) below = Math.Min(below, 0.5 * gap);
        return new DrainHole(p.xy, zExit - below, p.z + 0.5 * wall, radius);
    }

    /// <summary>Distance straight down from a point of the cavity floor to the outside; null if that is far or another cavity comes first.</summary>
    private static double? FloorThickness(DMesh3 outer, DMeshAABBTree3 outerTree, DMesh3 inner, DMeshAABBTree3 innerTree, Vector3d p, double max)
    {
        if (Hit(outer, outerTree, p, -Vector3d.AxisZ) is not double t || t > max) return null;
        var start = new Vector3d(p.x, p.y, p.z - t * (1.0 / 1024));   // off the floor itself
        if (Hit(inner, innerTree, start, -Vector3d.AxisZ) is double other && other < t) return null;
        return t;
    }

    private static double? Hit(DMesh3 mesh, DMeshAABBTree3 tree, Vector3d from, Vector3d dir)
    {
        var ray = new Ray3d(from, dir);
        int tid = tree.FindNearestHitTriangle(ray);
        return tid == DMesh3.InvalidID ? null : MeshQueries.TriangleIntersection(mesh, tid, ray).RayParameter;
    }

    private static bool Overlaps(List<DrainHole> holes, DrainHole h)
    {
        foreach (DrainHole o in holes)
            if ((o.CenterXY - h.CenterXY).Length < 1.25 * (o.Radius + h.Radius) && o.ZBottom <= h.ZTop && h.ZBottom <= o.ZTop) return true;
        return false;
    }
}
