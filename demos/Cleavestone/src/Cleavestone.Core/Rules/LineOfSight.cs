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

public sealed record LosResult(CoverLevel Cover, int BlockedRays, int TotalRays, string Summary)
{
    public bool HasLineOfSight => Cover != CoverLevel.Blocked;

    public int DamageReduction => Cover switch
    {
        CoverLevel.Half => 1,
        CoverLevel.Full => 2,
        _ => 0
    };
}

public static class LineOfSight
{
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
        if (from == to)
            return new LosResult(CoverLevel.None, 0, TargetSampleHeights.Length, "Same cell");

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

        return new LosResult(cover, blocked, TargetSampleHeights.Length, $"{cover} ({blocked}/3 rays blocked)");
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
