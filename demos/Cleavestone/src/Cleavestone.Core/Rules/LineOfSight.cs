using System;
using Cleavestone.Core.Geometry;
using g3;

namespace Cleavestone.Core.Rules;

public enum CoverLevel
{
    None = 0,
    Half = 1,
    Full = 2,
    Blocked = 3
}

public sealed record LosResult(
    CoverLevel Cover,
    int BlockedRays,
    int TotalRays,
    string Summary,
    double ElevationDelta = 0.0)
{
    public bool HasLineOfSight => Cover != CoverLevel.Blocked;
    public bool HasHighGround => ElevationDelta >= LineOfSight.HighGroundThreshold;
    public bool HasLowGround => ElevationDelta <= -LineOfSight.HighGroundThreshold;

    public int ElevationDamageModifier =>
        HasHighGround ? LineOfSight.HighGroundDamageBonus
        : (HasLowGround ? LineOfSight.LowGroundDamagePenalty : 0);

    public double ElevationRangeModifier =>
        HasHighGround ? LineOfSight.HighGroundRangeBonus
        : (HasLowGround ? LineOfSight.LowGroundRangePenalty : 0.0);

    public int DamageReduction => Cover switch
    {
        CoverLevel.Half => 1,
        CoverLevel.Full => 2,
        _ => 0
    };
}

public static class LineOfSight
{
    public const double HighGroundThreshold = 1.5;
    public const int HighGroundDamageBonus = 1;
    public const int LowGroundDamagePenalty = -1;
    public const double HighGroundRangeBonus = 2.0;
    public const double LowGroundRangePenalty = -1.5;

    private static readonly double[] TargetSampleHeights = { 0.55, 1.00, 1.45 };

    public static LosResult Evaluate(TerrainWorld world, Unit attacker, Unit target) =>
        EvaluateCells(world, attacker.Position, attacker.WorldY, target.Position, target.WorldY);

    public static LosResult EvaluateCells(
        TerrainWorld world,
        GridCoord from,
        double fromY,
        GridCoord to,
        double toY)
    {
        double elevDelta = fromY - toY;
        if (from == to)
            return new LosResult(CoverLevel.None, 0, TargetSampleHeights.Length, "Same cell", elevDelta);

        Vector3d origin = new(from.X + 0.5, fromY + 1.35, from.Z + 0.5);
        int blocked = 0;

        foreach (double h in TargetSampleHeights)
        {
            Vector3d targetPt = new(to.X + 0.5, toY + h, to.Z + 0.5);
            Vector3d delta = targetPt - origin;
            double len = delta.Length;
            if (len < 1e-6)
                continue;

            var ray = new Ray3d(origin, delta / len);
            bool hitSolid = world.RaycastAnySolid(ray, len - 0.30, out double hitDist, out _) && hitDist > 0.25;
            bool hitSteam = !hitSolid && RayHitsAnySteamCloud(world, ray, len - 0.15);
            if (hitSolid || hitSteam)
            {
                blocked++;
            }
        }

        CoverLevel cover = blocked switch
        {
            0 => CoverLevel.None,
            1 => CoverLevel.Half,
            2 => CoverLevel.Full,
            _ => CoverLevel.Blocked
        };

        string elevTag = elevDelta >= HighGroundThreshold ? " [+HG]"
            : (elevDelta <= -HighGroundThreshold ? " [-LG]" : "");
        return new LosResult(cover, blocked, TargetSampleHeights.Length, $"{cover} ({blocked}/3 rays blocked){elevTag}", elevDelta);
    }

    private static bool RayHitsAnySteamCloud(TerrainWorld world, Ray3d ray, double maxDist)
    {
        if (world.SteamClouds.Count == 0)
            return false;

        foreach (var (sx, sz) in world.SteamClouds.Keys)
        {
            double floorY = world.TryGetWaterSurface(sx + 0.5, sz + 0.5, out double wy)
                ? wy
                : (world.TryGetTopSolidSurface(sx + 0.5, sz + 0.5, out var hit) ? hit.Y : 0.0);

            var box = new AxisAlignedBox3d(sx, floorY, sz, sx + 1.0, floorY + 2.4, sz + 1.0);
            if (RayIntersectsBox(ray, box, 0.20, maxDist))
                return true;
        }
        return false;
    }

    private static bool RayIntersectsBox(Ray3d ray, AxisAlignedBox3d box, double minT, double maxT)
    {
        double t0 = minT;
        double t1 = maxT;
        for (int axis = 0; axis < 3; axis++)
        {
            double o = ray.Origin[axis];
            double d = ray.Direction[axis];
            double bMin = box.Min[axis];
            double bMax = box.Max[axis];
            if (Math.Abs(d) < 1e-9)
            {
                if (o < bMin || o > bMax) return false;
            }
            else
            {
                double invD = 1.0 / d;
                double tNear = (bMin - o) * invD;
                double tFar = (bMax - o) * invD;
                if (tNear > tFar) (tNear, tFar) = (tFar, tNear);
                if (tNear > t0) t0 = tNear;
                if (tFar < t1) t1 = tFar;
                if (t0 > t1) return false;
            }
        }
        return true;
    }
}
