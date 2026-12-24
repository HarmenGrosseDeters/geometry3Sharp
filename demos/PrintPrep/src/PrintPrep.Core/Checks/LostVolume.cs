using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// How much of the solid of the input is empty in a closed skin around it (#3248, comment 7981972918 and its amendment)? A skin goes in through gaps wider than its detail and
/// lines the inside: the whole surface is there, and the solid is a hollow shell. A skin encloses its input, so a solid point outside it is lost volume.
/// A point is solid if its winding number, without its sign, is at least 0.75 once the triangles of each piece agree, and at least 58 of 64 rays from it hit the input.
/// It is possibly solid if only one of the two holds: 58 rays hit, and the winding number is above 0.25 or is at least 0.75 once the pieces face outward (pieces of opposite
/// direction cancel each other; a closed shell stored as a hollow space inside another one stays one); or the winding number is at least 0.75 and 48 rays hit (a box without its top). Between two sheets that cross fewer rays hit.
/// </summary>
public static class LostVolume
{
    /// <summary>More than this share of the reference and also of the part's own volume: too much is lost.</summary>
    public const double MaxLost = 0.05;

    private const double Solid = 0.75, Open = 0.25;
    private const int Rays = 64, MinHits = 58, SomeHits = 48, FewHits = 32, BatchSide = 30, MaxBatches = 60, EnoughSolid = 2000, EnoughOfPart = 20000, RayPoints = 20000;

    /// <summary>
    /// OfSolid: the lost share of the solid points. OfPossible: the same with the possibly solid ones that are lost added to both. ToPart, PossibleToPart: the lost volumes in units of the part's own.
    /// SolidToPart: the volume of the solid points in the same units (about 0: the input encloses nothing). ByRays: the lost share by a judge without winding numbers (inside: at least 58 of 64 rays hit).
    /// It is no verdict, because a hollow space behind a window counts as inside there. OpenToPart: what is empty and neither solid nor possibly solid, but more than half
    /// enclosed by both measures (an open vessel, the corner between sheets), in units of the part's volume; for a look, no verdict.
    /// </summary>
    public sealed record Result(double OfSolid, double ToPart, double OfPossible, double PossibleToPart, double SolidToPart, double ByRays, int SolidPoints, double OpenToPart)
    {
        public bool TooMuch => OfSolid > MaxLost && ToPart > MaxLost;
        /// <summary>Too much is lost only if the possibly solid points count.</summary>
        public bool Unclear => !TooMuch && OfPossible > MaxLost && PossibleToPart > MaxLost;
        public string Verdict => TooMuch ? "hollow" : Unclear ? "unclear" : "kept";
    }

    /// <summary>verdictOnly: it stops as soon as more points could not change the verdict (six standard deviations), which was 3 to 13 times faster on 7 of 9 web models. The shares are rougher then, and ByRays is not measured.
    /// openIsFine: a place that is empty in the skin is lost only if it lies behind a gap there. The solid stays the same. It is one part of <see cref="OpenShell"/> and no verdict alone: a flat body with a hole passes.</summary>
    public static Result Measure(DMesh3 input, DMesh3 skin, bool verdictOnly = false, OpenSpace? openIsFine = null)
    {
        (DMeshAABBTree3 file, DMeshAABBTree3 turned) = Windings(input);
        DMeshAABBTree3 part = Tree(skin), hits = new(input, true);
        Vector3d[] dirs = VisibleSurface.Sphere(Rays);
        AxisAlignedBox3d box = skin.GetBounds();
        double eps = 1e-9 * box.DiagonalLength;
        bool Lost(Vector3d p) => Math.Abs(part.FastWindingNumber(p)) < 0.5 && (openIsFine == null || openIsFine.IsBehindAGap(p));
        // how many of the rays hit; it stops when fewer than atLeast can
        int Hits(Vector3d p, int atLeast)
        {
            int left = Rays;
            foreach (Vector3d d in dirs)
                if (hits.FindNearestHitTriangle(new Ray3d(p + eps * d, d)) == DMesh3.InvalidID && --left < atLeast) break;
            return left;
        }

        double own = Math.Abs(MeshMeasurements.VolumeArea(skin, skin.TriangleIndices(), skin.GetVertex).x);
        // evenly spread points, one at a random place of each cell; more of them while the solid is only a small part of the box,
        // until the part itself has so many that 5 % of it are 1,000: a solid with fewer than that cannot decide
        long solid = 0, lost = 0, possible = 0, halfOpen = 0, points = 0;
        for (int batch = 0; batch < MaxBatches && solid < EnoughSolid && points * own < EnoughOfPart * box.Volume; batch++)
        {
            Vector3d[] at = Points(box, BatchSide, seed: batch + 1);
            points += at.Length;
            Parallel.For(0, at.Length, i =>
            {
                Vector3d p = at[i];
                double w = Math.Abs(file.FastWindingNumber(p));
                bool may = w > Open || Math.Abs(turned.FastWindingNumber(p)) >= Solid;
                if (!may) return;
                bool isLost = Lost(p);
                if (!isLost && w < Solid) return;
                int rays = Hits(p, FewHits);
                if (w >= Solid && rays >= MinHits)
                {
                    Interlocked.Increment(ref solid);
                    if (isLost) Interlocked.Increment(ref lost);
                }
                else if (!isLost) return;
                else if (rays >= MinHits || w >= Solid && rays >= SomeHits) Interlocked.Increment(ref possible);
                else if (w >= 0.5 && rays >= FewHits) Interlocked.Increment(ref halfOpen);
            });
            if (verdictOnly && IsSure(lost, possible, solid, points * own / box.Volume)) break;
        }
        long rayInside = 0, rayLost = 0;
        Vector3d[] few = verdictOnly ? [] : Points(box, (int)Math.Cbrt(RayPoints), seed: 99);
        Parallel.For(0, few.Length, i =>
        {
            if (Hits(few[i], MinHits) < MinHits) return;
            Interlocked.Increment(ref rayInside);
            if (Lost(few[i])) Interlocked.Increment(ref rayLost);
        });
        double each = box.Volume / points;
        return new Result(Share(lost, solid), lost * each / own, Share(lost + possible, solid + possible), (lost + possible) * each / own, solid * each / own, Share(rayLost, rayInside), (int)solid, halfOpen * each / own);
    }

    // for winding numbers: the triangles of each piece agree, and in the second one the pieces face outward too
    internal static (DMeshAABBTree3 File, DMeshAABBTree3 Turned) Windings(DMesh3 input)
    {
        DMesh3 welded = VisibleSurface.Weld(input);
        new MeshRepairOrientation(welded).OrientComponents();
        return (Tree(welded), Tree(Outward(welded)));
    }

    // ofPart: how many of the points a part of that volume has
    internal static bool IsSure(long lost, long possible, long solid, double ofPart)
    {
        // 1: surely more than MaxLost of all, -1: surely less, 0: open
        static int Side(long count, double all)
        {
            double limit = MaxLost * all, spread = 6 * Math.Sqrt(limit);
            return count > limit + spread ? 1 : count < limit - spread ? -1 : 0;
        }
        static int Both(int a, int b) => a < 0 || b < 0 ? -1 : Math.Min(a, b);
        int hollow = Both(Side(lost, solid), Side(lost, ofPart)), unclear = Both(Side(lost + possible, solid + possible), Side(lost + possible, ofPart));
        return hollow > 0 || hollow < 0 && unclear != 0;
    }

    // Every piece outward, but a closed piece inside a closed one of the opposite direction is a hollow space of the file and stays inward.
    // If the two cross, one of them is just inside out.
    internal static DMesh3 Outward(DMesh3 agreeing)
    {
        var outward = new DMesh3(agreeing);
        var turn = new MeshRepairOrientation(outward);
        turn.OrientComponents();
        turn.SolveGlobalOrientation();
        var pieces = new MeshConnectedComponents(agreeing);
        pieces.FindConnectedT();
        var closed = new List<(int[] Tris, double Volume, AxisAlignedBox3d Box)>();
        foreach (MeshConnectedComponents.Component c in pieces)
        {
            if (c.Indices.Any(t => agreeing.GetTriNeighbourTris(t) is var n && (n.a < 0 || n.b < 0 || n.c < 0))) continue;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in c.Indices) box.Contain(agreeing.GetTriBounds(t));
            closed.Add((c.Indices, MeshMeasurements.VolumeArea(agreeing, c.Indices, agreeing.GetVertex).x, box));
        }
        closed.Sort((a, b) => Math.Abs(b.Volume).CompareTo(Math.Abs(a.Volume)));
        var hollow = new bool[closed.Count];
        var trees = new DMeshAABBTree3?[closed.Count];
        for (int i = 0; i < closed.Count; i++)
        {
            // the smallest closed piece around it
            int around = -1;
            for (int k = i - 1; k >= 0 && around < 0; k--)
                if (closed[k].Box.Contains(closed[i].Box) && Inside(i, k)) around = k;
            hollow[i] = around >= 0 && !hollow[around] && Math.Sign(closed[i].Volume) != Math.Sign(closed[around].Volume);
            if (hollow[i] && MeshMeasurements.VolumeArea(outward, closed[i].Tris, outward.GetVertex).x > 0) Turn(closed[i].Tris);
            else if (!hollow[i] && MeshMeasurements.VolumeArea(outward, closed[i].Tris, outward.GetVertex).x < 0) Turn(closed[i].Tris);
        }
        return outward;

        void Turn(int[] tris) { foreach (int t in tris) outward.ReverseTriOrientation(t); }

        // no triangles of the two meet, so one point decides. Pieces that only touch count as crossing: the strict side
        bool Inside(int i, int k)
        {
            DMeshAABBTree3 inner = trees[i] ??= Piece(i), outer = trees[k] ??= Piece(k);
            return Math.Abs(outer.FastWindingNumber(agreeing.GetTriCentroid(closed[i].Tris[0]))) > 0.5 && !outer.TestIntersection(inner);
        }

        DMeshAABBTree3 Piece(int i) => Tree(new DSubmesh3(agreeing, closed[i].Tris).SubMesh);
    }

    private static double Share(long part, long all) => all == 0 ? 0 : part / (double)all;

    internal static DMeshAABBTree3 Tree(DMesh3 mesh)
    {
        var tree = new DMeshAABBTree3(mesh, true);
        tree.FastWindingNumber(Vector3d.Zero);   // builds its cache before the parallel use
        return tree;
    }

    internal static Vector3d[] Points(AxisAlignedBox3d box, int side, int seed)
    {
        var rnd = new Random(seed);
        var at = new Vector3d[side * side * side];
        for (int i = 0; i < at.Length; i++)
            at[i] = box.Min + new Vector3d((i % side + rnd.NextDouble()) / side * box.Width, (i / side % side + rnd.NextDouble()) / side * box.Height, (i / side / side + rnd.NextDouble()) / side * box.Depth);
        return at;
    }
}
