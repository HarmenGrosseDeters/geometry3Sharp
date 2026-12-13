using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net.Http;
using System.Numerics;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using g3;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary>
    /// Full 1 m NRW DGM1 tile store: tilesKm x tilesKm tiles of 1000 x 1000 samples, packed into 16 bit (R16_UNORM) for direct GPU upload:
    /// bits 15..1 = height (15 bit over ZMin..ZMax, about 1.5 cm), bit 0 = "cut or dumped" flag (the shader shows that ground as freshly cut material).
    /// World frame: x = east, y = north (metres from the south-west corner of the block), z = metres NHN.
    /// Texel (gx, gy) is centred at (gx + 0.5, gy + 0.5); inside a tile row 0 is the northern row (GeoTIFF layout).
    /// </summary>
    public sealed class DgmTileStore
    {
        public const int TileSize = 1000;

        // material classes of the statistics and their layers (metres below the reference surface; a model assumption for the Rhenish overburden, same table as the shader)
        public static readonly string[] ClassNames = { "Oberboden / Löss", "Kies und Sand", "Ton und Schluff", "Kohle", "Kippe / über Referenz" };
        public const double DipSlopeX = -0.015;  // ~1.5 deg NW regional dip (Lower Rhine Basin)
        public const double DipSlopeY = 0.020;

        public static readonly double[] ClassDensity = { 1.8, 1.9, 2.0, 1.3, 1.8 };   // t per m3 in the bank
        static readonly (double d0, double d1, int cls)[] Layers = {
            (0, 12, 0), (12, 48, 1), (48, 62, 2), (62, 85, 1), (85, 100, 2), (100, 125, 1), (125, 150, 2), (150, 180, 1), (180, 200, 2),
            (200, 235, 1), (235, 260, 2), (260, 380, 1), (380, 405, 3), (405, 409, 2), (409, 445, 3), (445, 1e9, 1)
        };

        internal static IReadOnlyList<(double d0, double d1, int cls)> LayerTable => Layers;

        /// <summary>
        /// Approximated 3D geological horizon reference surface at (x, y):
        /// models the NW regional dip of the Lower Rhine Basin and an Erftsprung-style fault throw.
        /// </summary>
        public double LocalHorizonZRef(double x, double y)
        {
            double cx = WidthMetres * 0.5, cy = HeightMetres * 0.5;
            double faultT = Math.Clamp(((x - cx) * 0.7 - (y - cy) * 0.7 - 1200.0) / 300.0, 0.0, 1.0);
            return ZRef + DipSlopeX * (x - cx) + DipSlopeY * (y - cy) - 25.0 * faultT;
        }

        // copy-on-write tiles: after Clone() both stores share the tile arrays; a store copies a tile (2 MB) the first time it writes to it
        bool[] _shared;

        ushort[] WritableTile(int idx)
        {
            if (_shared != null && _shared[idx]) { Tiles[idx] = (ushort[])Tiles[idx].Clone(); _shared[idx] = false; }
            return Tiles[idx];
        }

        /// <summary> true if tile <paramref name="idx"/> may still be the very array of another store (so it has not been written here since the clone) </summary>
        public bool IsTileShared(int idx) => _shared != null && _shared[idx];

        /// <summary>
        /// A copy for what-if runs (plan evaluation): constant time and memory until a store writes; then only the written tiles are copied. Both stores copy on their
        /// first write, so neither sees the other's changes, also while one of them runs on another thread.
        /// </summary>
        public DgmTileStore Clone()
        {
            var c = new DgmTileStore {
                TilesX = TilesX, TilesY = TilesY, ZMin = ZMin, ZMax = ZMax,
                OriginEasting = OriginEasting, OriginNorthing = OriginNorthing, Summary = Summary,
                ExcavatedM3 = ExcavatedM3, RemovedWithoutBeltM3 = RemovedWithoutBeltM3, SpoilLooseM3 = SpoilLooseM3, SpoilRequestedLooseM3 = SpoilRequestedLooseM3,
                Tiles = (ushort[][])Tiles.Clone(),
                _zRef = ZRef
            };
            Array.Copy(RemovedByClass, c.RemovedByClass, RemovedByClass.Length);
            _shared = new bool[Tiles.Length]; Array.Fill(_shared, true);
            c._shared = new bool[Tiles.Length]; Array.Fill(c._shared, true);
            return c;
        }

        public int TilesX { get; private set; }

        public static DgmTileStore CreateFlatForTest(double zMin = -300.0, double zMax = 150.0, double flatZ = 50.0, int tiles = 1)
        {
            int n = Math.Max(1, tiles);
            ushort q = (ushort)(Math.Clamp((int)Math.Round((flatZ - zMin) / (zMax - zMin) * 32767.0), 0, 32767) << 1);
            var arr = new ushort[n * n][];
            for (int i = 0; i < arr.Length; ++i) {
                arr[i] = new ushort[TileSize * TileSize];
                Array.Fill(arr[i], q);
            }
            return new DgmTileStore {
                TilesX = n,
                TilesY = n,
                ZMin = zMin,
                ZMax = zMax,
                Tiles = arr,
                _zRef = flatZ
            };
        }
        public int TilesY { get; private set; }
        public double WidthMetres => TilesX * (double)TileSize;
        public double HeightMetres => TilesY * (double)TileSize;
        public double ZMin { get; private set; }
        public double ZMax { get; private set; }
        public double OriginEasting { get; private set; }
        public double OriginNorthing { get; private set; }
        public ushort[][] Tiles { get; private set; }
        public string Summary { get; private set; } = "";
        public double ExcavatedM3 { get; private set; }
        /// <summary> removed volume (bank m3) per material class </summary>
        public double[] RemovedByClass { get; } = new double[5];
        /// <summary> loose volume piled up as spoil (m3) </summary>
        /// <summary> bank m3 removed that never goes on a belt: manual carves without the conveyor, and slope-design cuts (see <see cref="NoteRemovedWithoutBelt"/>); part of <see cref="ExcavatedM3"/> </summary>
        public double RemovedWithoutBeltM3 { get; private set; }
        public void NoteRemovedWithoutBelt(double bankM3) { if (bankM3 > 0 && !double.IsNaN(bankM3) && !double.IsInfinity(bankM3)) RemovedWithoutBeltM3 += bankM3; }
        public double SpoilLooseM3 { get; private set; }
        /// <summary> loose volume (m3) that dump calls asked for; <see cref="SpoilLooseM3"/> is what the terrain received, the difference is a reported deviation of the mass balance </summary>
        public double SpoilRequestedLooseM3 { get; private set; }

        double? _zRef;
        /// <summary> reference level of the former surface (90 % percentile of the heights): the material layers are counted in metres below it </summary>
        public double ZRef => _zRef ??= ComputeZRef(0.90);

        double ComputeZRef(double percentile)
        {
            var hist = new long[65536];
            long n = 0;
            foreach (ushort[] t in Tiles)
                for (int i = 0; i < t.Length; i += 17) { hist[t[i]]++; ++n; }
            long target = (long)(n * percentile), acc = 0;
            int q = 65535;
            for (int i = 0; i < hist.Length; ++i) { acc += hist[i]; if (acc >= target) { q = i; break; } }
            return ZMin + (q >> 1) * ((ZMax - ZMin) / 32767.0);
        }

        double Texel(int gx, int gy)
        {
            int maxX = TilesX * TileSize - 1, maxY = TilesY * TileSize - 1;
            gx = gx < 0 ? 0 : (gx > maxX ? maxX : gx);
            gy = gy < 0 ? 0 : (gy > maxY ? maxY : gy);
            int tx = gx / TileSize, ty = gy / TileSize;
            int row = TileSize - 1 - (gy - ty * TileSize);
            ushort q = Tiles[ty * TilesX + tx][row * TileSize + (gx - tx * TileSize)];
            return ZMin + (q >> 1) * ((ZMax - ZMin) / 32767.0);
        }

        /// <summary> bilinear height in metres, identical to the GPU sampling </summary>
        public float SampleHeight(double x, double y)
        {
            if (Tiles == null || TilesX == 0) return 0f;
            double fx = x - 0.5, fy = y - 0.5;
            int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
            double tx = fx - ix, ty = fy - iy;
            double a = Texel(ix, iy), b = Texel(ix + 1, iy), c = Texel(ix, iy + 1), d = Texel(ix + 1, iy + 1);
            return (float)((a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty);
        }

        /// <summary> slope (rise over run) from central differences over +/- <paramref name="d"/> metres </summary>
        public float Gradient(double x, double y, double d = 4.0)
        {
            double gx = (SampleHeight(x + d, y) - SampleHeight(x - d, y)) / (2 * d);
            double gy = (SampleHeight(x, y + d) - SampleHeight(x, y - d)) / (2 * d);
            return (float)Math.Sqrt(gx * gx + gy * gy);
        }

        public bool Raycast(Vector3 origin, Vector3 dir, out Vector3 hit)
        {
            hit = default;
            if (Tiles == null) return false;
            float maxDist = (float)Math.Max(WidthMetres, HeightMetres) * 2.5f;
            float t = 0.5f;
            float step = 2.0f;
            while (t < maxDist) {
                Vector3 p = origin + dir * t;
                if (p.X >= 0 && p.X < WidthMetres && p.Y >= 0 && p.Y < HeightMetres) {
                    float gz = SampleHeight(p.X, p.Y);
                    if (p.Z <= gz) {
                        float lo = Math.Max(0, t - step), hi = t;
                        for (int k = 0; k < 8; ++k) {
                            float mid = 0.5f * (lo + hi);
                            Vector3 mp = origin + dir * mid;
                            if (mp.Z <= SampleHeight(mp.X, mp.Y)) hi = mid; else lo = mid;
                        }
                        hit = origin + dir * hi;
                        hit.Z = SampleHeight(hit.X, hit.Y);
                        return true;
                    }
                }
                t += step;
                if (t > 400f) step = 6.0f;
                if (t > 2500f) step = 20.0f;
            }
            return false;
        }

        static double Wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

        void AddToClasses(double x, double y, double zTop, double zBottom, double[] targetClasses = null, double horizonJitterM = 0.0)
        {
            double zref = LocalHorizonZRef(x, y) + horizonJitterM;
            double dTop = zref - zTop, dBot = zref - zBottom;   // depth below the tilted 3D reference horizon, dTop <= dBot
            double[] dst = targetClasses ?? RemovedByClass;
            if (dTop < 0) {
                double above = Math.Min(0, dBot) - dTop;        // part above the reference: dump, hill, forest
                dst[4] += above;
                dTop = 0;
            }
            if (dBot <= dTop) return;
            foreach (var l in Layers) {
                double a = Math.Max(dTop, l.d0), b = Math.Min(dBot, l.d1);
                if (b > a) dst[l.cls] += b - a;
            }
        }

        /// <summary>
        /// Non-mutating dry-run evaluation of a sector cut for slice/Monte-Carlo optimization.
        /// </summary>
        public double[] EstimateSectorClasses(double px, double py, double axis, double lo, double hi, double rIn, double rOut,
            double floorZ, double maxWindow, double tanBatter, double horizonJitterM = 0.0, int stride = 4)
        {
            var cls = new double[5];
            if (Tiles == null) return cls;
            double rMax = rOut + (tanBatter > 0.05 ? Math.Min(maxWindow / tanBatter, 80.0) : 0);
            int x0 = Math.Max(0, (int)Math.Floor(px - rMax - 1)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(px + rMax + 1));
            int y0 = Math.Max(0, (int)Math.Floor(py - rMax - 1)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(py + rMax + 1));
            double span = Math.Max(1.0, ZMax - ZMin);
            double weight = stride * stride;
            for (int y = y0; y <= y1; y += stride) {
                double dy = (y + 0.5) - py;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; x += stride) {
                    double dx = (x + 0.5) - px;
                    double r = Math.Sqrt(dx * dx + dy * dy);
                    if (r < rIn || r > rMax) continue;
                    double ang = Wrap(Math.Atan2(dy, dx) - axis);
                    if (ang < -lo || ang > hi) continue;
                    int tx = x / TileSize;
                    ushort[] tile = Tiles[ty * TilesX + tx];
                    int cell = row * TileSize + (x - tx * TileSize);
                    double cur = ZMin + (tile[cell] >> 1) * (span / 32767.0);
                    double allowed = r <= rOut ? floorZ : floorZ + (r - rOut) * tanBatter;
                    if (cur <= allowed + 0.02) continue;
                    double nh = Math.Max(allowed, cur - maxWindow);
                    nh = Math.Max(nh, ZMin + 1.0);
                    if (nh >= cur) continue;
                    var tmp = new double[5];
                    AddToClasses(x + 0.5, y + 0.5, cur, nh, tmp, horizonJitterM);
                    for (int k = 0; k < 5; ++k) cls[k] += tmp[k] * weight;
                }
            }
            return cls;
        }

        /// <summary>
        /// Bucket-wheel sickle cut into the 1 m height field. The wheel front edge reaches <paramref name="rOut"/> from the slewing axis, the wheel body starts at
        /// <paramref name="rIn"/>. Inside the sector [axis - lo, axis + hi] everything within rOut is cut down to <paramref name="floorZ"/> (at most
        /// <paramref name="maxWindow"/> metres per column), beyond rOut the face leans back at the batter slope (tan of the angle) - this is what makes the
        /// face a crescent when the sweep radius is fixed and the face is straight. The cut cells get the flag bit.
        /// </summary>
        public List<int> CarveSector(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double maxWindow, double tanBatter, out double removedM3)
        {
            removedM3 = 0;
            var touched = new HashSet<int>();
            if (Tiles == null) return new List<int>();
            double rMax = rOut + (tanBatter > 0.05 ? Math.Min(maxWindow / tanBatter, 80.0) : 0);
            int x0 = Math.Max(0, (int)Math.Floor(px - rMax - 1)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(px + rMax + 1));
            int y0 = Math.Max(0, (int)Math.Floor(py - rMax - 1)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(py + rMax + 1));
            double span = Math.Max(1.0, ZMax - ZMin);
            for (int y = y0; y <= y1; ++y) {
                double dy = (y + 0.5) - py;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; ++x) {
                    double dx = (x + 0.5) - px;
                    double r = Math.Sqrt(dx * dx + dy * dy);
                    if (r < rIn || r > rMax) continue;
                    double ang = Wrap(Math.Atan2(dy, dx) - axis);
                    if (ang < -lo || ang > hi) continue;
                    int tx = x / TileSize;
                    int tileIdx = ty * TilesX + tx;
                    ushort[] tile = WritableTile(tileIdx);
                    int cell = row * TileSize + (x - tx * TileSize);
                    double cur = ZMin + (tile[cell] >> 1) * (span / 32767.0);
                    double allowed = r <= rOut ? floorZ : floorZ + (r - rOut) * tanBatter;
                    if (cur <= allowed + 0.02) continue;
                    double nh = Math.Max(allowed, cur - maxWindow);
                    nh = Math.Max(nh, ZMin + 1.0);
                    if (nh >= cur) continue;
                    removedM3 += cur - nh;
                    AddToClasses(x + 0.5, y + 0.5, cur, nh);
                    tile[cell] = (ushort)((Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767) << 1) | 1);
                    touched.Add(tileIdx);
                }
            }
            ExcavatedM3 += removedM3;
            return new List<int>(touched);
        }

        /// <summary>
        /// Piles <paramref name="volume"/> m3 of loose spoil as a cone (angle of repose) at the given place: what the cut took away reappears as a heap behind the machine
        /// (in reality the Verladebruecke and the belt carry it to the dump). The cells are flagged like freshly cut ground so the new material is shown.
        /// </summary>
        public List<int> DumpHeap(double cx, double cy, double volume, double tanRepose, out double heightM)
            => DumpHeap(cx, cy, volume, tanRepose, out heightM, out _);

        /// <summary> As above; <paramref name="placedLooseM3"/> is the volume the terrain really received (stored heights after quantisation, 1 cell = 1 m2). </summary>
        public List<int> DumpHeap(double cx, double cy, double volume, double tanRepose, out double heightM, out double placedLooseM3)
        {
            heightM = 0;
            placedLooseM3 = 0;
            if (volume > 0) SpoilRequestedLooseM3 += volume;
            var touched = new HashSet<int>();
            if (Tiles == null || volume < 1.0) return new List<int>();
            heightM = Math.Pow(3.0 * volume * tanRepose * tanRepose / Math.PI, 1.0 / 3.0);
            double r = Math.Min(250.0, heightM / tanRepose);
            double span = Math.Max(1.0, ZMax - ZMin);
            int x0 = Math.Max(0, (int)Math.Floor(cx - r - 1)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(cx + r + 1));
            int y0 = Math.Max(0, (int)Math.Floor(cy - r - 1)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(cy + r + 1));
            for (int y = y0; y <= y1; ++y) {
                double dy = (y + 0.5) - cy;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; ++x) {
                    double dx = (x + 0.5) - cx;
                    double d = Math.Sqrt(dx * dx + dy * dy);
                    if (d >= r) continue;
                    int tx = x / TileSize;
                    int tileIdx = ty * TilesX + tx;
                    ushort[] tile = WritableTile(tileIdx);
                    int cell = row * TileSize + (x - tx * TileSize);
                    double cur = ZMin + (tile[cell] >> 1) * (span / 32767.0);
                    double nh = Math.Min(ZMax, cur + (heightM - d * tanRepose));
                    if (nh <= cur) continue;
                    int q = Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767);
                    placedLooseM3 += ZMin + q * (span / 32767.0) - cur;
                    tile[cell] = (ushort)((q << 1) | 1);
                    touched.Add(tileIdx);
                }
            }
            SpoilLooseM3 += placedLooseM3;
            return new List<int>(touched);
        }

        /// <summary>
        /// Deposits <paramref name="volume"/> m3 of loose spoil as an engineered flat-topped dump terrace
        /// capped at <paramref name="targetZ"/> with a <paramref name="tanRepose"/> outer batter slope,
        /// matching real Absetzer Kippenaufbau instead of a pointed cone.
        /// </summary>
        public List<int> DumpTerrace(double cx, double cy, double targetZ, double volume, double tanRepose)
            => DumpTerrace(cx, cy, targetZ, volume, tanRepose, out _);

        /// <summary>
        /// As above. <paramref name="placedLooseM3"/> is the volume the terrain really received (stored heights after quantisation, 1 cell = 1 m2). The radius is only an
        /// estimate from the requested volume, so placed and requested differ; the caller books the difference as a deviation and never counts the request as dumped.
        /// </summary>
        public List<int> DumpTerrace(double cx, double cy, double targetZ, double volume, double tanRepose, out double placedLooseM3)
        {
            placedLooseM3 = 0;
            if (volume > 0) SpoilRequestedLooseM3 += volume;
            var touched = new HashSet<int>();
            if (Tiles == null || volume < 0.5) return new List<int>();
            // Estimate plateau radius needed for this volume given average fill depth at (cx, cy)
            double curC = SampleHeight(cx, cy);
            double avgFill = Math.Max(2.0, targetZ - curC);
            double rTop = Math.Clamp(Math.Sqrt(volume / (Math.PI * avgFill)), 8.0, 55.0);
            double rMax = Math.Min(160.0, rTop + Math.Max(8.0, avgFill / Math.Max(0.2, tanRepose)));
            double span = Math.Max(1.0, ZMax - ZMin);

            int x0 = Math.Max(0, (int)Math.Floor(cx - rMax - 1)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(cx + rMax + 1));
            int y0 = Math.Max(0, (int)Math.Floor(cy - rMax - 1)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(cy + rMax + 1));
            double placed = 0;

            for (int y = y0; y <= y1; ++y) {
                double dy = (y + 0.5) - cy;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; ++x) {
                    double dx = (x + 0.5) - cx;
                    double d = Math.Sqrt(dx * dx + dy * dy);
                    if (d >= rMax) continue;
                    double maxZ = d <= rTop ? targetZ : targetZ - (d - rTop) * tanRepose;
                    int tx = x / TileSize;
                    int tileIdx = ty * TilesX + tx;
                    ushort[] tile = WritableTile(tileIdx);
                    int cell = row * TileSize + (x - tx * TileSize);
                    double cur = ZMin + (tile[cell] >> 1) * (span / 32767.0);
                    if (cur >= maxZ) continue;
                    double nh = Math.Min(ZMax, maxZ);
                    int q = Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767);
                    double stored = ZMin + q * (span / 32767.0);
                    if (stored <= cur) continue;
                    placed += stored - cur;
                    tile[cell] = (ushort)((q << 1) | 1);
                    touched.Add(tileIdx);
                }
            }
            placedLooseM3 = placed;
            SpoilLooseM3 += placed;
            return new List<int>(touched);
        }

        /// <summary>
        /// Samples heights from a certified <c>geometry3Sharp</c> TIN (e.g. <c>TerrainSlopeDesign.Composite</c>)
        /// over its XY footprint using <see cref="TriangleQuadtree2d"/>, updating 1 m grid cells, stratum cut accounting,
        /// and spoil fill volumes. Optionally merges a bench/berm shell (<paramref name="extraShell"/>) using min (cut) or max (fill).
        /// </summary>
        public List<int> ApplyCertifiedTin(DMesh3 composite, out double removedM3, out double filledM3, DMesh3 extraShell = null, bool isCut = true)
        {
            removedM3 = 0.0;
            filledM3 = 0.0;
            var touched = new HashSet<int>();
            if (Tiles == null || composite == null || composite.TriangleCount == 0) return new List<int>();

            var tris = new Triangle3d[composite.TriangleCount];
            int ti = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in composite.TriangleIndices()) {
                composite.GetTriVertices(tid, ref a, ref b, ref c);
                tris[ti++] = new Triangle3d(a, b, c);
            }
            if (ti == 0) return new List<int>();
            var qt = TriangleQuadtree2d.Over(tris, parallelBuild: false);

            TriangleQuadtree2d shellQt = null;
            if (extraShell != null && extraShell.TriangleCount > 0) {
                var sTris = new Triangle3d[extraShell.TriangleCount];
                int si = 0;
                foreach (int tid in extraShell.TriangleIndices()) {
                    extraShell.GetTriVertices(tid, ref a, ref b, ref c);
                    sTris[si++] = new Triangle3d(a, b, c);
                }
                if (si > 0) shellQt = TriangleQuadtree2d.Over(sTris, parallelBuild: false);
            }

            AxisAlignedBox3d box = composite.CachedBounds;
            if (extraShell != null && extraShell.TriangleCount > 0) box.Contain(extraShell.CachedBounds);
            int x0 = Math.Max(0, (int)Math.Floor(box.Min.x));
            int x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(box.Max.x));
            int y0 = Math.Max(0, (int)Math.Floor(box.Min.y));
            int y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(box.Max.y));
            double span = Math.Max(1.0, ZMax - ZMin);

            for (int y = y0; y <= y1; ++y) {
                double py = y + 0.5;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; ++x) {
                    double px = x + 0.5;
                    var pt = new Vector2d(px, py);
                    bool hasH = qt.TryGetHeight(pt, out double nh, tolerance: 0.0);
                    if (shellQt != null && shellQt.TryGetHeight(pt, out double sh, tolerance: 0.0))
                        nh = !hasH ? sh : (isCut ? Math.Min(nh, sh) : Math.Max(nh, sh));
                    else if (!hasH) continue;

                    if (double.IsNaN(nh) || double.IsInfinity(nh)) continue;
                    nh = Math.Clamp(nh, ZMin + 0.5, ZMax - 0.5);

                    int tx = x / TileSize;
                    int tileIdx = ty * TilesX + tx;
                    int cell = row * TileSize + (x - tx * TileSize);
                    double cur = ZMin + (Tiles[tileIdx][cell] >> 1) * (span / 32767.0);
                    if (Math.Abs(nh - cur) <= 0.02) continue;

                    ushort[] tile = WritableTile(tileIdx);
                    if (nh < cur) {
                        removedM3 += cur - nh;
                        AddToClasses(px, py, cur, nh);
                    } else {
                        filledM3 += nh - cur;
                    }
                    tile[cell] = (ushort)((Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767) << 1) | 1);
                    touched.Add(tileIdx);
                }
            }

            ExcavatedM3 += removedM3;
            RemovedWithoutBeltM3 += removedM3;
            SpoilLooseM3 += filledM3;
            return new List<int>(touched);
        }

        public static int? FindLargestCachedKm()
        {
            string cacheDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "nrw_dgm1");
            foreach (int km in new[] { 20, 10, 6 }) {
                if (File.Exists(Path.Combine(cacheDir, $"hambach_{km}km_packed_v2.g3dgm")))
                    return km;
            }
            return null;
        }

        public static async Task<DgmTileStore> DownloadHambach1mAsync(int tilesKm, Action<string> progress = null)
        {
            int e0 = 324 - tilesKm / 2, n0 = 5642 - tilesKm / 2;
            string cacheDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "nrw_dgm1");
            Directory.CreateDirectory(cacheDir);

            // 1. packed cache of the whole block: no GeoTIFF decoding, no network, a few seconds from disk
            string packedPath = Path.Combine(cacheDir, $"hambach_{tilesKm}km_packed_v2.g3dgm");
            if (File.Exists(packedPath)) {
                try {
                    progress?.Invoke($"Reading cached {tilesKm}x{tilesKm} km block from disk ...");
                    var cached = await Task.Run(() => LoadPacked(packedPath, tilesKm, e0, n0));
                    if (cached != null) return cached;
                } catch (Exception) { /* damaged cache: rebuild below */ }
            }

            // 2. tile index: from the server, or from the tiles already on disk when offline
            var tileFiles = new Dictionary<(int e, int n), string>();
            using var http = new HttpClient { Timeout = TimeSpan.FromMinutes(15) };
            try {
                progress?.Invoke("Fetching NRW OpenGeodata DGM1 index ...");
                string indexJson = await http.GetStringAsync("https://www.opengeodata.nrw.de/produkte/geobasis/hm/dgm1_tiff/dgm1_tiff/index.json");
                foreach (Match m in Regex.Matches(indexJson, "\"name\":\"(dgm1_32_(\\d{3})_(\\d{4})_1_nw_[^\"]*\\.tif)\"")) {
                    int e = int.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture);
                    int n = int.Parse(m.Groups[3].Value, CultureInfo.InvariantCulture);
                    tileFiles[(e, n)] = m.Groups[1].Value;
                }
            } catch (Exception) {
                progress?.Invoke("Server not reachable - using the tiles cached on disk ...");
            }
            foreach (string f in Directory.GetFiles(cacheDir, "dgm1_32_*_1_nw_*.tif")) {
                Match m = Regex.Match(Path.GetFileName(f), @"dgm1_32_(\d{3})_(\d{4})_1_nw_");
                if (!m.Success) continue;
                var key = (int.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture), int.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture));
                if (!tileFiles.ContainsKey(key)) tileFiles[key] = Path.GetFileName(f);
            }

            int total = tilesKm * tilesKm, done = 0;
            var rawTiles = new float[total][];
            var gate = new SemaphoreSlim(16);
            var tasks = new List<Task<string>>(total);

            for (int ty = 0; ty < tilesKm; ++ty) {
                for (int tx = 0; tx < tilesKm; ++tx) {
                    int ltx = tx, lty = ty;
                    int e = e0 + ltx, n = n0 + lty;
                    tasks.Add(Task.Run(async () => {
                        await gate.WaitAsync();
                        try {
                            if (!tileFiles.TryGetValue((e, n), out string name))
                                return $"Tile 32_{e}_{n} not found in NRW index";
                            string cachePath = Path.Combine(cacheDir, name);
                            byte[] bytes;
                            if (File.Exists(cachePath)) {
                                bytes = await File.ReadAllBytesAsync(cachePath);
                            } else {
                                string url = "https://www.opengeodata.nrw.de/produkte/geobasis/hm/dgm1_tiff/dgm1_tiff/" + name;
                                bytes = await http.GetByteArrayAsync(url);
                                await File.WriteAllBytesAsync(cachePath, bytes);
                            }
                            float[] raw = DgmTerrainLoader.DecodeTiffFloat32(bytes, out int w, out int h, out string err);
                            if (raw == null || w != TileSize || h != TileSize)
                                return $"Invalid tile {name}: {w}x{h} {err}";
                            rawTiles[lty * tilesKm + ltx] = raw;
                            int cur = Interlocked.Increment(ref done);
                            if (cur == total || cur % 10 == 0 || total <= 25)
                                progress?.Invoke($"Loading 1 m DGM1 tiles: {cur}/{total} ...");
                            return null;
                        } finally {
                            gate.Release();
                        }
                    }));
                }
            }

            string[] errs = await Task.WhenAll(tasks);
            foreach (string e in errs) if (e != null) throw new InvalidOperationException(e);

            progress?.Invoke("Computing elevation range & packing 1 m GPU tiles ...");
            double zMin = double.MaxValue, zMax = double.MinValue;
            foreach (float[] raw in rawTiles) {
                for (int k = 0; k < raw.Length; ++k) {
                    float v = raw[k];
                    if (!float.IsNaN(v) && !float.IsInfinity(v) && v > -1000 && v < 9000) {
                        if (v < zMin) zMin = v;
                        if (v > zMax) zMax = v;
                    }
                }
            }
            if (zMin > zMax) { zMin = 0; zMax = 100; }
            zMin -= 30.0;   // headroom for deep cuts below the pit floor
            zMax += 60.0;   // headroom for spoil heaps
            double span = Math.Max(1.0, zMax - zMin);

            var packed = new ushort[total][];
            Parallel.For(0, total, idx => {
                float[] src = rawTiles[idx];
                var dst = new ushort[src.Length];
                for (int k = 0; k < src.Length; ++k) {
                    float v = src[k];
                    double z = (!float.IsNaN(v) && !float.IsInfinity(v) && v > -1000 && v < 9000) ? v : zMin + 30;
                    dst[k] = (ushort)(Math.Clamp((int)Math.Round((z - zMin) / span * 32767.0), 0, 32767) << 1);
                }
                packed[idx] = dst;
                rawTiles[idx] = null;
            });

            var store = new DgmTileStore {
                TilesX = tilesKm,
                TilesY = tilesKm,
                ZMin = zMin,
                ZMax = zMax,
                OriginEasting = e0 * 1000.0,
                OriginNorthing = n0 * 1000.0,
                Tiles = packed,
                Summary = $"NRW DGM1 Hambach {tilesKm}x{tilesKm} km ({total} tiles, 1.0 m native, {total:N0} Mio. points), {zMin + 30:F1}..{zMax - 60:F1} m NHN"
            };
            progress?.Invoke("Saving packed cache ...");
            try { await Task.Run(() => SavePacked(packedPath, store, tilesKm)); } catch (Exception) { /* cache is optional */ }
            return store;
        }

        static void SavePacked(string path, DgmTileStore s, int tilesKm)
        {
            string tmp = path + ".tmp";
            using (var fs = new FileStream(tmp, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20))
            using (var bw = new BinaryWriter(fs)) {
                bw.Write(0x4D474433); // "3DGM"
                bw.Write(2);
                bw.Write(tilesKm);
                bw.Write(s.ZMin);
                bw.Write(s.ZMax);
                var buf = new byte[TileSize * TileSize * 2];
                foreach (ushort[] t in s.Tiles) {
                    Buffer.BlockCopy(t, 0, buf, 0, buf.Length);
                    fs.Write(buf, 0, buf.Length);
                }
            }
            if (File.Exists(path)) File.Delete(path);
            File.Move(tmp, path);
        }

        static DgmTileStore LoadPacked(string path, int tilesKm, int e0, int n0)
        {
            using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
            using var br = new BinaryReader(fs);
            if (br.ReadInt32() != 0x4D474433 || br.ReadInt32() != 2 || br.ReadInt32() != tilesKm) return null;
            double zMin = br.ReadDouble(), zMax = br.ReadDouble();
            int total = tilesKm * tilesKm;
            var tiles = new ushort[total][];
            var buf = new byte[TileSize * TileSize * 2];
            for (int i = 0; i < total; ++i) {
                int read = 0;
                while (read < buf.Length) {
                    int n = fs.Read(buf, read, buf.Length - read);
                    if (n <= 0) return null;
                    read += n;
                }
                tiles[i] = new ushort[TileSize * TileSize];
                Buffer.BlockCopy(buf, 0, tiles[i], 0, buf.Length);
            }
            return new DgmTileStore {
                TilesX = tilesKm, TilesY = tilesKm, ZMin = zMin, ZMax = zMax,
                OriginEasting = e0 * 1000.0, OriginNorthing = n0 * 1000.0, Tiles = tiles,
                Summary = $"NRW DGM1 Hambach {tilesKm}x{tilesKm} km (from the packed cache, 1.0 m native, {total:N0} Mio. points), {zMin + 30:F1}..{zMax - 60:F1} m NHN"
            };
        }
    }
}
