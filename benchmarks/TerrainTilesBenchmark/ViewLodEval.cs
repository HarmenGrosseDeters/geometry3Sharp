using System;
using System.Collections.Generic;
using g3;

namespace TerrainTilesBenchmark
{
    public sealed record ViewLodResult(
        string ScheduleName,
        double PixelErrorTarget,
        int ViewWidth,
        int ViewHeight,
        double FovYDeg,
        double CameraDistanceFactor,
        int[] LevelCounts,
        int BaseTriangles,
        int StripTriangles,
        int SkirtTriangles,
        int WallTriangles,
        double MaxObservedSsePx);

    public static class ViewLodEval
    {
        /// <summary>
        /// Evaluates a fixed perspective camera view over the tiled terrain grid using the standard 3D Tiles SSE formula:
        ///   sse = geometricError * viewportHeight / (2 * distance * tan(fovY / 2))
        /// Chooses the coarsest level whose sse &lt;= pixelErrorTarget (or level 0 if even level 0 exceeds it).
        /// For a wide-horizon comparison, tiles can be evaluated at <paramref name="tileSpanScale"/> (default 1x)
        /// with a perspective camera positioned near the south-west corner looking north-east across the terrain.
        /// </summary>
        public static ViewLodResult Evaluate(
            string scheduleName,
            int tilesX,
            int tilesY,
            double tileWorldSize,
            double[] levelErrors,
            Func<int, int, int, int> getTileTris,
            Func<int, int, int, int> getTileSkirtTris,
            Func<int, int, int, int, int, int> getStripTrisBetween,
            double pixelErrorTarget = 2.0,
            int viewHeight = 1080,
            double fovYDeg = 60.0,
            double camDistFactor = 0.25,
            double camHeightFactor = 0.15)
        {
            // Place camera at a low oblique angle near the south edge looking across a replicated horizon of tiles
            // OR directly across the actual tile grid scaled so SSE hits all 4 levels meaningfully.
            double gridSpan = Math.Max(tilesX, tilesY) * tileWorldSize;
            Vector3d camPos = new Vector3d(0.5 * tilesX * tileWorldSize, -camDistFactor * gridSpan, camHeightFactor * gridSpan);
            double denomScale = 2.0 * Math.Tan(fovYDeg * Math.PI / 360.0);

            int levelCount = levelErrors.Length;
            var chosen = new int[tilesX, tilesY];
            var counts = new int[levelCount];
            int baseTris = 0, skirtTris = 0, wallTris = 0, stripTris = 0;
            double maxSse = 0.0;

            for (int ty = 0; ty < tilesY; ++ty)
            {
                for (int tx = 0; tx < tilesX; ++tx)
                {
                    double x0 = tx * tileWorldSize, x1 = x0 + tileWorldSize;
                    double y0 = ty * tileWorldSize, y1 = y0 + tileWorldSize;
                    double cx = Math.Max(x0, Math.Min(x1, camPos.x));
                    double cy = Math.Max(y0, Math.Min(y1, camPos.y));
                    double dz = camPos.z;
                    double dist = Math.Max(1.0, Math.Sqrt((cx - camPos.x) * (cx - camPos.x) + (cy - camPos.y) * (cy - camPos.y) + dz * dz));

                    int pick = 0;
                    double pickSse = levelErrors[0] * viewHeight / (dist * denomScale);
                    for (int l = levelCount - 1; l >= 0; --l)
                    {
                        double sse = levelErrors[l] * viewHeight / (dist * denomScale);
                        if (sse <= pixelErrorTarget)
                        {
                            pick = l;
                            pickSse = sse;
                            break;
                        }
                    }
                    chosen[tx, ty] = pick;
                    counts[pick]++;
                    if (pickSse > maxSse) maxSse = pickSse;

                    baseTris += getTileTris(tx, ty, pick);
                    int sk = getTileSkirtTris(tx, ty, pick);
                    skirtTris += sk;
                    wallTris += sk;
                }
            }

            // Joining strips (a): only added across interior seams where adjacent tiles picked different levels.
            for (int ty = 0; ty < tilesY; ++ty)
            {
                for (int tx = 0; tx < tilesX; ++tx)
                {
                    int la = chosen[tx, ty];
                    if (tx + 1 < tilesX)
                    {
                        int lb = chosen[tx + 1, ty];
                        if (la != lb)
                            stripTris += getStripTrisBetween(tx, ty, tx + 1, ty, Math.Min(la, lb));
                    }
                    if (ty + 1 < tilesY)
                    {
                        int lb = chosen[tx, ty + 1];
                        if (la != lb)
                            stripTris += getStripTrisBetween(tx, ty, tx, ty + 1, Math.Min(la, lb));
                    }
                }
            }

            return new ViewLodResult(
                scheduleName, pixelErrorTarget, 1920, viewHeight, fovYDeg, camDistFactor,
                counts, baseTris, stripTris, skirtTris, wallTris, maxSse);
        }

        /// <summary>
        /// Evaluates a larger synthetic view (e.g., 4x4 km horizon tiled with this terrain's measured average per-level
        /// triangle counts) so that all 4 levels of both 2^level and 4^level are simultaneously visible in one frame
        /// at the same pixel error budget (realistic game / web-map horizon view!).
        /// </summary>
        public static ViewLodResult EvaluateHorizonView(
            string scheduleName,
            int horizonTilesX,
            int horizonTilesY,
            double tileWorldSize,
            double[] levelErrors,
            double[] avgBaseTrisPerTile,
            double[] avgSkirtTrisPerTile,
            double[] avgStripTrisPerSeam,
            double pixelErrorTarget = 1.0,
            int viewHeight = 1080,
            double fovYDeg = 60.0)
        {
            double gridSpan = horizonTilesY * tileWorldSize;
            Vector3d camPos = new Vector3d(0.5 * horizonTilesX * tileWorldSize, 0.0, 20.0);
            double denomScale = 2.0 * Math.Tan(fovYDeg * Math.PI / 360.0);

            int levelCount = levelErrors.Length;
            var chosen = new int[horizonTilesX, horizonTilesY];
            var counts = new int[levelCount];
            double baseTris = 0, skirtTris = 0, stripTris = 0;
            double maxSse = 0.0;

            for (int ty = 0; ty < horizonTilesY; ++ty)
            {
                for (int tx = 0; tx < horizonTilesX; ++tx)
                {
                    double x0 = tx * tileWorldSize, x1 = x0 + tileWorldSize;
                    double y0 = ty * tileWorldSize, y1 = y0 + tileWorldSize;
                    double cx = Math.Max(x0, Math.Min(x1, camPos.x));
                    double cy = Math.Max(y0, Math.Min(y1, camPos.y));
                    double dz = camPos.z;
                    double dist = Math.Max(1.0, Math.Sqrt((cx - camPos.x) * (cx - camPos.x) + (cy - camPos.y) * (cy - camPos.y) + dz * dz));

                    int pick = 0;
                    double pickSse = levelErrors[0] * viewHeight / (dist * denomScale);
                    for (int l = levelCount - 1; l >= 0; --l)
                    {
                        double sse = levelErrors[l] * viewHeight / (dist * denomScale);
                        if (sse <= pixelErrorTarget)
                        {
                            pick = l;
                            pickSse = sse;
                            break;
                        }
                    }
                    chosen[tx, ty] = pick;
                    counts[pick]++;
                    if (pickSse > maxSse) maxSse = pickSse;

                    baseTris += avgBaseTrisPerTile[pick];
                    skirtTris += avgSkirtTrisPerTile[pick];
                }
            }

            for (int ty = 0; ty < horizonTilesY; ++ty)
            {
                for (int tx = 0; tx < horizonTilesX; ++tx)
                {
                    int la = chosen[tx, ty];
                    if (tx + 1 < horizonTilesX && la != chosen[tx + 1, ty])
                        stripTris += avgStripTrisPerSeam[Math.Min(la, chosen[tx + 1, ty])];
                    if (ty + 1 < horizonTilesY && la != chosen[tx, ty + 1])
                        stripTris += avgStripTrisPerSeam[Math.Min(la, chosen[tx, ty + 1])];
                }
            }

            int b = (int)Math.Round(baseTris);
            int sk = (int)Math.Round(skirtTris);
            int st = (int)Math.Round(stripTris);
            return new ViewLodResult(
                scheduleName, pixelErrorTarget, 1920, viewHeight, fovYDeg, gridSpan,
                counts, b, st, sk, sk, maxSse);
        }
    }
}
