using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// How much of the solid of the input is empty in a closed skin around it (#3248, comment 7981972918 and its amendment)? A skin goes in through gaps wider than its detail and
/// lines the inside: the whole surface is there, and the solid is a hollow shell. A skin encloses its input, so a solid point outside it is lost volume.
/// A point is solid if its winding number, without its sign, is at least 0.75 once the triangles of each piece agree, and at least 58 of 64 rays from it hit the input.
/// It is possibly solid if only one of the two holds: 58 rays hit, and the winding number is above 0.25 or is at least 0.75 once the pieces face outward (pieces of opposite
/// direction cancel each other); or the winding number is at least 0.75 and 48 rays hit (a box without its top). Between two sheets that cross fewer rays hit.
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

    public static Result Measure(DMesh3 input, DMesh3 skin)
    {
        DMesh3 welded = VisibleSurface.Weld(input);
        new MeshRepairOrientation(welded).OrientComponents();
        var outward = new DMesh3(welded);
        var turn = new MeshRepairOrientation(outward);
        turn.OrientComponents();
        turn.SolveGlobalOrientation();
        DMeshAABBTree3 file = Tree(welded), turned = Tree(outward), part = Tree(skin), hits = new(input, true);
        Vector3d[] dirs = VisibleSurface.Sphere(Rays);
        AxisAlignedBox3d box = skin.GetBounds();
        double eps = 1e-9 * box.DiagonalLength;
        bool Lost(Vector3d p) => Math.Abs(part.FastWindingNumber(p)) < 0.5;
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
        long solid = 0, lost = 0, possible = 0, open = 0, points = 0;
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
                else if (w >= 0.5 && rays >= FewHits) Interlocked.Increment(ref open);
            });
        }
        long rayInside = 0, rayLost = 0;
        Vector3d[] few = Points(box, (int)Math.Cbrt(RayPoints), seed: 99);
        Parallel.For(0, few.Length, i =>
        {
            if (Hits(few[i], MinHits) < MinHits) return;
            Interlocked.Increment(ref rayInside);
            if (Lost(few[i])) Interlocked.Increment(ref rayLost);
        });
        double each = box.Volume / points;
        return new Result(Share(lost, solid), lost * each / own, Share(lost + possible, solid + possible), (lost + possible) * each / own, solid * each / own, Share(rayLost, rayInside), (int)solid, open * each / own);
    }

    private static double Share(long part, long all) => all == 0 ? 0 : part / (double)all;

    private static DMeshAABBTree3 Tree(DMesh3 mesh)
    {
        var tree = new DMeshAABBTree3(mesh, true);
        tree.FastWindingNumber(Vector3d.Zero);   // builds its cache before the parallel use
        return tree;
    }

    private static Vector3d[] Points(AxisAlignedBox3d box, int side, int seed)
    {
        var rnd = new Random(seed);
        var at = new Vector3d[side * side * side];
        for (int i = 0; i < at.Length; i++)
            at[i] = box.Min + new Vector3d((i % side + rnd.NextDouble()) / side * box.Width, (i / side % side + rnd.NextDouble()) / side * box.Height, (i / side / side + rnd.NextDouble()) / side * box.Depth);
        return at;
    }
}
