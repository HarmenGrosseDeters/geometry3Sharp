using System;
using System.Collections.Concurrent;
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
    public sealed partial class DgmTileStore
    {
        public const int TileSize = 1000;

        // material classes of the statistics and their layers (metres below the reference surface; a model assumption for the Rhenish overburden, same table as the shader)
        public static readonly string[] ClassNames = { "Oberboden / Löss", "Kies und Sand", "Ton und Schluff", "Kohle", "Kippe / über Referenz" };
        public const double DipSlopeX = -0.015;  // ~1.5 deg NW regional dip (Lower Rhine Basin)
        public const double DipSlopeY = 0.020;

        public static readonly double[] ClassDensity = { 1.8, 1.9, 2.0, 1.3, 1.8 };   // t per m3 in the bank
        // Hauptfloez (main seam) of the demo, ASSUMED values, metres below the reference horizon (about +92 m NHN on the Hambach block). Published facts only:
        // the main seam is about 70 m thick (Garzweiler and Frimmersdorf seams compact, Morken split off and not workable; Clostermann 2024, feasibility study for
        // NEULAND HAMBACH), up to 100 m (de.wikipedia.org/wiki/Tagebau_Hambach, CC BY-SA), the pit floor lies about -280 m NHN with a minimum of about -325 m (DGM1) and is still
        // in coal. The roof depth is therefore ASSUMED so that the seam (roof about -255 m NHN, base about -325 m NHN) contains the pit floor: this ties the seam to the
        // pit it is compared with, so a stripping-ratio check against it is a plausibility check, not a validation. The 4 m parting is an assumption, the dip of the
        // published layers (3 deg north-east) is not modelled (the horizon dip below is the older demo value).
        public const double SeamRoofDepthM = 347.0, PartingTopDepthM = 372.0, PartingBottomDepthM = 376.0, SeamBaseDepthM = 417.0;
        public const string SeamBasis = "synthetic geology (assumed: main seam 70 m, published ~70 m, up to 100 m; anchored so that the real pit floor is in coal)";

        static readonly (double d0, double d1, int cls)[] Layers = {
            (0, 12, 0), (12, 48, 1), (48, 62, 2), (62, 85, 1), (85, 100, 2), (100, 125, 1), (125, 150, 2), (150, 180, 1), (180, 200, 2),
            (200, 235, 1), (235, 260, 2), (260, SeamRoofDepthM, 1), (SeamRoofDepthM, PartingTopDepthM, 3), (PartingTopDepthM, PartingBottomDepthM, 2), (PartingBottomDepthM, SeamBaseDepthM, 3), (SeamBaseDepthM, 1e9, 1)
        };

        internal static IReadOnlyList<(double d0, double d1, int cls)> LayerTable => Layers;

        /// <summary>
        /// Optional geology model (layer tops and bases as height grids, normally imported from triangle meshes, see <see cref="GeologyModel"/>).
        /// <c>null</c> (default) keeps the depth table <see cref="LayerTable"/> below the tilted reference horizon, so behaviour is unchanged.
        /// </summary>
        public GeologyModel Geology { get; set; }

        /// <summary> material class (0..4) of the point: from <see cref="Geology"/> if set, else from the depth table </summary>
        public int LayerClassAt(double x, double y, double z)
        {
            if (Geology != null) return Geology.ClassAt(x, y, z);
            double depth = Math.Max(0.0, LocalHorizonZRef(x, y) - z);
            foreach (var l in Layers)
                if (depth >= l.d0 && depth < l.d1) return l.cls;
            return 1;
        }

        /// <summary> number of bands of a column: layers of the geology model, or rows of the depth table </summary>
        public int LayerBandCount => Geology != null ? Geology.Layers.Count : Layers.Length;

        /// <summary> band k of the column at x, y: top and bottom elevation and class (unclipped; the bottom of a last band is far below) </summary>
        public (double zTop, double zBot, int cls) LayerBand(int k, double x, double y)
        {
            if (Geology != null) return Geology.Band(k, x, y);
            double zref = LocalHorizonZRef(x, y);
            var l = Layers[k];
            return (zref - l.d0, zref - l.d1, l.cls);
        }

        /// <summary> elevation of the seam roof (top of the highest coal layer) and of the seam base (bottom of the lowest coal layer) at x, y </summary>
        public (double roofZ, double baseZ) SeamZ(double x, double y)
        {
            if (Geology != null) return Geology.SeamZ(x, y);
            double zref = LocalHorizonZRef(x, y);
            return (zref - SeamRoofDepthM, zref - SeamBaseDepthM);
        }

        /// <summary> thickness of coal (class 3) between the elevations <paramref name="zBottom"/> and <paramref name="zTop"/> in the column at x, y </summary>
        public double CoalThicknessBetween(double x, double y, double zTop, double zBottom)
        {
            if (Geology != null) return Geology.CoalThicknessBetween(x, y, zTop, zBottom);
            double zref = LocalHorizonZRef(x, y);
            double d0 = zref - zTop, d1 = zref - zBottom;
            return Math.Max(0.0, Math.Min(d1, PartingTopDepthM) - Math.Max(d0, SeamRoofDepthM))
                 + Math.Max(0.0, Math.Min(d1, SeamBaseDepthM) - Math.Max(d0, PartingBottomDepthM));
        }

        /// <summary>
        /// Approximated 3D geological horizon reference surface at (x, y):
        /// models the NW regional dip of the Lower Rhine Basin and an Erftsprung-style fault throw.
        /// </summary>
        public double LocalHorizonZRef(double x, double y)
            => LocalHorizonZRefUnshifted(x, y) + GeologyHorizonShiftM;

        /// <summary> Raises (+) or lowers (-) the whole geological reference horizon against the terrain, in m; 0 for real data. Lets tests and scenarios put a chosen depth range of the layer table at the surface. </summary>
        public double GeologyHorizonShiftM { get; set; }

        /// <summary>
        /// Canvas coordinates (m) of the world point at which the auto planner's sampling lattices start (pit mask cells, bench/dump candidate scan, step 80 / 120 m): the
        /// planner then sees the same stands whatever the canvas offset. NaN = the canvas corner (the lattices start at 0 and at the scan margin, as before).
        /// Only the phase modulo the lattice step matters.
        /// </summary>
        public double PlanningOriginX { get; set; } = double.NaN;
        /// <summary> see <see cref="PlanningOriginX"/> </summary>
        public double PlanningOriginY { get; set; } = double.NaN;
        /// <summary>
        /// Canvas rectangle (m) that holds the data the planner may use (candidate scan, rim pivot); NaN (default) = the whole canvas. A canvas that holds the same
        /// world as a smaller one plus padding sets the rectangle of the smaller canvas, so the padding does not add candidates at the edge of the data.
        /// </summary>
        public double PlanningExtentMinX { get; set; } = double.NaN;
        /// <summary> see <see cref="PlanningExtentMinX"/> </summary>
        public double PlanningExtentMaxX { get; set; } = double.NaN;
        /// <summary> see <see cref="PlanningExtentMinX"/> </summary>
        public double PlanningExtentMinY { get; set; } = double.NaN;
        /// <summary> see <see cref="PlanningExtentMinX"/> </summary>
        public double PlanningExtentMaxY { get; set; } = double.NaN;
        /// <summary> World point (m, canvas coordinates) about which the tilted, faulted reference horizon is laid out; NaN (default) = the canvas centre. Setting it makes the geology depend on world coordinates only, so a scenario moved on the canvas keeps its geology. </summary>
        public double GeologyAnchorX { get; set; } = double.NaN;
        /// <summary> see <see cref="GeologyAnchorX"/> </summary>
        public double GeologyAnchorY { get; set; } = double.NaN;

        double LocalHorizonZRefUnshifted(double x, double y)
        {
            double cx = double.IsNaN(GeologyAnchorX) ? WidthMetres * 0.5 : GeologyAnchorX;
            double cy = double.IsNaN(GeologyAnchorY) ? HeightMetres * 0.5 : GeologyAnchorY;
            double faultT = Math.Clamp(((x - cx) * 0.7 - (y - cy) * 0.7 - 1200.0) / 300.0, 0.0, 1.0);
            return ZRef + DipSlopeX * (x - cx) + DipSlopeY * (y - cy) - 25.0 * faultT;
        }

        /// <summary>
        /// Immutable, lock-free heightfield snapshot for 60 Hz Ego kinematics & camera reads.
        /// Created in O(tiles) time via copy-on-write sharing (<see cref="DgmTileStore.CaptureHeightSnapshot"/>);
        /// any subsequent tile write on <see cref="DgmTileStore"/> clones that tile array before mutating it,
        /// so readers never observe torn heights and never lock the simulation thread.
        /// </summary>
        public sealed class TerrainHeightSnapshot
        {
            public int TilesX { get; }
            public int TilesY { get; }
            public double WidthMetres => TilesX * (double)TileSize;
            public double HeightMetres => TilesY * (double)TileSize;
            public double ZMin { get; }
            public double ZMax { get; }
            public long Version { get; }
            readonly ushort[][] _tiles;

            internal TerrainHeightSnapshot(int tilesX, int tilesY, double zMin, double zMax, ushort[][] tiles, long version)
            {
                TilesX = tilesX;
                TilesY = tilesY;
                ZMin = zMin;
                ZMax = zMax;
                _tiles = tiles;
                Version = version;
            }

            double Texel(int gx, int gy)
            {
                int maxX = TilesX * TileSize - 1, maxY = TilesY * TileSize - 1;
                gx = gx < 0 ? 0 : (gx > maxX ? maxX : gx);
                gy = gy < 0 ? 0 : (gy > maxY ? maxY : gy);
                int tx = gx / TileSize, ty = gy / TileSize;
                int row = TileSize - 1 - (gy - ty * TileSize);
                ushort q = _tiles[ty * TilesX + tx][row * TileSize + (gx - tx * TileSize)];
                return ZMin + (q >> 1) * ((ZMax - ZMin) / 32767.0);
            }

            /// <summary> Bilinear height in metres, identical to <see cref="DgmTileStore.SampleHeight"/>. </summary>
            public float SampleHeight(double x, double y)
            {
                if (_tiles == null || TilesX == 0) return 0f;
                double fx = x - 0.5, fy = y - 0.5;
                int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
                double tx = fx - ix, ty = fy - iy;
                double a = Texel(ix, iy), b = Texel(ix + 1, iy), c = Texel(ix, iy + 1), d = Texel(ix + 1, iy + 1);
                return (float)((a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty);
            }

            /// <summary> Longitudinal baseline grade (degrees) over <see cref="TerrainPlanner.GradeBaselineM"/>. </summary>
            public double BaselineGradeDegAt(Vector2 pos, Vector2 unitDir)
            {
                float half = (float)(TerrainPlanner.GradeBaselineM * 0.5);
                double zFwd = SampleHeight(pos.X + unitDir.X * half, pos.Y + unitDir.Y * half);
                double zBack = SampleHeight(pos.X - unitDir.X * half, pos.Y - unitDir.Y * half);
                return Math.Atan(Math.Abs(zFwd - zBack) / TerrainPlanner.GradeBaselineM) * 180.0 / Math.PI;
            }

            /// <summary> Cross slope (degrees) across <paramref name="widthM"/> along <paramref name="unitNormal"/>. </summary>
            public double CrossSlopeDegAt(Vector2 pos, Vector2 unitNormal, double widthM)
            {
                if (widthM <= 1e-3) return 0.0;
                float half = (float)(widthM * 0.5);
                double zL = SampleHeight(pos.X - unitNormal.X * half, pos.Y - unitNormal.Y * half);
                double zR = SampleHeight(pos.X + unitNormal.X * half, pos.Y + unitNormal.Y * half);
                return Math.Atan(Math.Abs(zR - zL) / widthM) * 180.0 / Math.PI;
            }

            /// <summary>
            /// Fits an exact least-squares plane z(u, v) = zMean + a*u + b*v across a symmetric 5x5 grid covering
            /// the real crawler undercarriage footprint (<paramref name="footprintM"/> x <paramref name="footprintM"/>),
            /// filtering out 1 m LiDAR micro-noise while measuring true physical pitch, roll, and vertical step.
            /// </summary>
            public void FootprintPlaneSlope(
                Vector2 pos,
                Vector2 unitHeading,
                double footprintM,
                out double longDeg,
                out double crossDeg,
                out double zMean,
                out double maxDeviationM)
            {
                float half = (float)Math.Max(6.0, footprintM * 0.5);
                Vector2 unitRight = new Vector2(unitHeading.Y, -unitHeading.X);
                double sumZ = 0.0, sumUZ = 0.0, sumVZ = 0.0, sumU2 = 0.0, sumV2 = 0.0;
                double zMinLocal = double.MaxValue, zMaxLocal = double.MinValue;
                const int N = 5;
                for (int iy = -2; iy <= 2; ++iy) {
                    float v = iy * (half * 0.5f);
                    for (int ix = -2; ix <= 2; ++ix) {
                        float u = ix * (half * 0.5f);
                        float sx = pos.X + unitHeading.X * u + unitRight.X * v;
                        float sy = pos.Y + unitHeading.Y * u + unitRight.Y * v;
                        double z = SampleHeight(sx, sy);
                        sumZ += z;
                        sumUZ += u * z;
                        sumVZ += v * z;
                        sumU2 += (double)u * u;
                        sumV2 += (double)v * v;
                        if (z < zMinLocal) zMinLocal = z;
                        if (z > zMaxLocal) zMaxLocal = z;
                    }
                }
                zMean = sumZ / (N * N);
                double a = sumU2 > 1e-6 ? sumUZ / sumU2 : 0.0;
                double b = sumV2 > 1e-6 ? sumVZ / sumV2 : 0.0;
                longDeg = Math.Atan(Math.Abs(a)) * 180.0 / Math.PI;
                crossDeg = Math.Atan(Math.Abs(b)) * 180.0 / Math.PI;
                maxDeviationM = zMaxLocal - zMinLocal;
            }
        }

        // copy-on-write tiles: after Clone() or CaptureHeightSnapshot() readers share the tile arrays; a store copies a tile (2 MB) the first time it writes to it
        bool[] _shared;
        long[] _tileExternalWriteGen;
        long[] _tileWriteGen;
        long[] _tileNonBeltWriteGen;
        long _totalTileWriteGen;
        long _totalNonBeltWriteGen;
        internal bool InMaintainBeltGrade { get; set; }
        TerrainHeightSnapshot _latestHeightSnapshot;

        /// <summary> Monotonic per-tile write counter (incremented on every terrain edit to tile <paramref name="idx"/>, including exact Boolean cuts). </summary>
        internal long TileWriteGen(int idx)
            => _tileWriteGen != null && idx >= 0 && idx < _tileWriteGen.Length ? _tileWriteGen[idx] : 0;

        /// <summary> Monotonic per-tile write counter excluding <see cref="ConveyorNetwork.MaintainBeltGrade"/>'s own repairs (prevents two settled belts on the same tile from ping-ponging). </summary>
        internal long TileNonBeltWriteGen(int idx)
            => _tileNonBeltWriteGen != null && idx >= 0 && idx < _tileNonBeltWriteGen.Length ? _tileNonBeltWriteGen[idx] : 0;

        /// <summary> Monotonic global tile write counter across all tiles. </summary>
        internal long TotalTileWriteGen => Volatile.Read(ref _totalTileWriteGen);

        /// <summary> Monotonic global tile write counter excluding <see cref="ConveyorNetwork.MaintainBeltGrade"/>'s own repairs. </summary>
        internal long TotalNonBeltWriteGen => Volatile.Read(ref _totalNonBeltWriteGen);

        /// <summary>
        /// Captures an immutable <see cref="TerrainHeightSnapshot"/> in O(tiles) time via copy-on-write sharing
        /// and publishes it atomically for lock-free 60 Hz Ego reads.
        /// </summary>
        public TerrainHeightSnapshot CaptureHeightSnapshot()
        {
            if (Tiles == null || TilesX <= 0 || TilesY <= 0) return null;
            if (_shared == null || _shared.Length != Tiles.Length) _shared = new bool[Tiles.Length];
            Array.Fill(_shared, true);
            var snap = new TerrainHeightSnapshot(TilesX, TilesY, ZMin, ZMax, (ushort[][])Tiles.Clone(), TotalTileWriteGen);
            Volatile.Write(ref _latestHeightSnapshot, snap);
            return snap;
        }

        /// <summary> Most recently published immutable height snapshot (or captures one if none exists yet). </summary>
        public TerrainHeightSnapshot LatestHeightSnapshot => Volatile.Read(ref _latestHeightSnapshot);

        internal long TileExternalWriteGen(int idx)
            => _tileExternalWriteGen != null && idx >= 0 && idx < _tileExternalWriteGen.Length ? _tileExternalWriteGen[idx] : 0;

        ushort[] WritableTile(int idx, bool fromExactWorld = false)
        {
            if (_shared != null && _shared[idx]) { Tiles[idx] = (ushort[])Tiles[idx].Clone(); _shared[idx] = false; }
            if (Tiles != null) {
                if (_tileWriteGen == null || _tileWriteGen.Length != Tiles.Length)
                    _tileWriteGen = new long[Tiles.Length];
                _tileWriteGen[idx]++;
                Interlocked.Increment(ref _totalTileWriteGen);
                if (!InMaintainBeltGrade) {
                    if (_tileNonBeltWriteGen == null || _tileNonBeltWriteGen.Length != Tiles.Length)
                        _tileNonBeltWriteGen = new long[Tiles.Length];
                    _tileNonBeltWriteGen[idx]++;
                    Interlocked.Increment(ref _totalNonBeltWriteGen);
                }
            }
            if (!fromExactWorld && Tiles != null) {
                if (_tileExternalWriteGen == null || _tileExternalWriteGen.Length != Tiles.Length)
                    _tileExternalWriteGen = new long[Tiles.Length];
                _tileExternalWriteGen[idx]++;
            }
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
                ExcavatedM3 = ExcavatedM3, EarthworkCutM3 = EarthworkCutM3, EarthworkFillM3 = EarthworkFillM3, RemovedWithoutBeltM3 = RemovedWithoutBeltM3, SpoilLooseM3 = SpoilLooseM3, SpoilRequestedLooseM3 = SpoilRequestedLooseM3,
                Tiles = (ushort[][])Tiles.Clone(),
                _tileExternalWriteGen = _tileExternalWriteGen != null ? (long[])_tileExternalWriteGen.Clone() : null,
                _tileWriteGen = _tileWriteGen != null ? (long[])_tileWriteGen.Clone() : null,
                _totalTileWriteGen = _totalTileWriteGen,
                _zRef = ZRef, DigMode = DigMode, Geology = Geology, GeologyHorizonShiftM = GeologyHorizonShiftM, GeologyAnchorX = GeologyAnchorX, GeologyAnchorY = GeologyAnchorY, PlanningOriginX = PlanningOriginX, PlanningOriginY = PlanningOriginY, PlanningExtentMinX = PlanningExtentMinX, PlanningExtentMaxX = PlanningExtentMaxX, PlanningExtentMinY = PlanningExtentMinY, PlanningExtentMaxY = PlanningExtentMaxY
            };
            c.DigLog = new List<DigCutRecord>(DigLog);
            c._digSeq = _digSeq; c.ExactCuts = ExactCuts; c.GridCuts = GridCuts; c.FallbackCuts = FallbackCuts; c.LastFallbackReason = LastFallbackReason;
            c.ExactCutMsTotal = ExactCutMsTotal; c.ExactCutMsMax = ExactCutMsMax; c.UndercutCuts = UndercutCuts; c.UndercutColumns = UndercutColumns;
            c.RefusedCuts = RefusedCuts; c.LastRefusalReason = LastRefusalReason; c.UnreachableStrips = UnreachableStrips;
            // the copy enforces the same belts and keeps the same stands, so a dry run prices the repairs the real edit will make
            foreach (var line in _protectedLines) c._protectedLines.Add(line);
            foreach (var kv in _protectedNames) c._protectedNames[kv.Key] = kv.Value;
            foreach (var kv in _standDiscs) c._standDiscs[kv.Key] = kv.Value;
            c.PulledBackStrips = PulledBackStrips; c.PullbackRetries = PullbackRetries;
            if (ExactWorld != null) c.ExactWorld = ExactWorld.CloneFor(c);
            Array.Copy(RemovedByClass, c.RemovedByClass, RemovedByClass.Length);
            _shared = new bool[Tiles.Length]; Array.Fill(_shared, true);
            ShareLowestWith(c);
            c._shared = new bool[Tiles.Length]; Array.Fill(c._shared, true);
            return c;
        }

        public int TilesX { get; private set; }

        /// <summary>
        /// A flat store for tests. Its dig mode is the height grid unless <paramref name="digMode"/> says otherwise: the planner, belt, water and plan tests
        /// are not about the cut and would take minutes with exact Booleans; the exact dig has its own tests (ExactDigTests) and the real-data benchmark
        /// (benchmarks/TerrainDigBenchmark). The demo's own stores dig exactly by default.
        /// </summary>
        public static DgmTileStore CreateFlatForTest(double zMin = -300.0, double zMax = 150.0, double flatZ = 50.0, int tiles = 1, DigMode digMode = DigMode.HeightGrid)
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
                _zRef = flatZ,
                DigMode = digMode
            };
        }
        /// <summary>
        /// Packs full 1 m tiles (north row first, <see cref="TileSize"/> x <see cref="TileSize"/> floats each, index = ty * tilesX + tx with ty counted from the south)
        /// into a store whose south-west corner is at easting <paramref name="e0Km"/> * 1000, northing <paramref name="n0Km"/> * 1000. Same height range, headroom and packing as the NRW download.
        /// Samples that are NaN, infinite or outside -1000..9000 m are no data and are packed as the lowest height plus the headroom.
        /// </summary>
        internal static DgmTileStore FromRasterTiles(int tilesX, int tilesY, float[][] raw, int e0Km, int n0Km, string description)
        {
            int total = tilesX * tilesY;
            if (tilesX < 1 || tilesY < 1 || raw == null || raw.Length != total) throw new ArgumentException("tile count does not match the rasters");
            double zMin = double.MaxValue, zMax = double.MinValue;
            foreach (float[] r in raw) {
                if (r == null || r.Length != TileSize * TileSize) throw new ArgumentException("every tile must be " + TileSize + " x " + TileSize);
                for (int k = 0; k < r.Length; ++k) {
                    float v = r[k];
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
            for (int idx = 0; idx < total; ++idx) {
                float[] src = raw[idx];
                var dst = new ushort[src.Length];
                for (int k = 0; k < src.Length; ++k) {
                    float v = src[k];
                    double z = (!float.IsNaN(v) && !float.IsInfinity(v) && v > -1000 && v < 9000) ? v : zMin + 30;
                    dst[k] = (ushort)(Math.Clamp((int)Math.Round((z - zMin) / span * 32767.0), 0, 32767) << 1);
                }
                packed[idx] = dst;
            }
            return new DgmTileStore {
                TilesX = tilesX, TilesY = tilesY, ZMin = zMin, ZMax = zMax,
                OriginEasting = e0Km * 1000.0, OriginNorthing = n0Km * 1000.0, Tiles = packed,
                Summary = $"{description}, {zMin + 30:F1}..{zMax - 60:F1} m NHN"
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

        /// <summary> A dump call placed less than it asked for and the caller keeps the rest: takes the unplaced loose volume off the request counter, so that requested minus received stays a true deviation. </summary>
        public void UnbookDumpRequest(double looseM3) { if (looseM3 > 0) SpoilRequestedLooseM3 = Math.Max(SpoilLooseM3, SpoilRequestedLooseM3 - looseM3); }

        double? _zRef;
        /// <summary> reference level of the former surface (90 % percentile of the heights): the material layers are counted in metres below it </summary>
        public double ZRef => _zRef ??= ComputeZRef(0.90);
        /// <summary> Fixes the reference level instead of taking it from the heights of the canvas: the 90 % percentile depends on how much flat ground a canvas holds around the data, so a scenario laid out on another canvas must carry its reference level with it. </summary>
        public void SetZRef(double z)
        {
            if (!double.IsFinite(z)) throw new ArgumentOutOfRangeException(nameof(z), "Reference elevation must be finite.");
            _zRef = z;
        }
        /// <summary> true once <see cref="ZRef"/> was computed (it is taken from the heights at its first use, so its time of first use is part of the run) </summary>
        internal bool ZRefComputed => _zRef.HasValue;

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

        /// <summary> adds the bank volume of the column x, y between zBottom and zTop (1 m x 1 m) to <paramref name="dst"/> per material class </summary>
        public void AccumulateClasses(double x, double y, double zTop, double zBottom, double[] dst) => AddToClasses(x, y, zTop, zBottom, dst);

        void AddToClasses(double x, double y, double zTop, double zBottom, double[] targetClasses = null, double horizonJitterM = 0.0)
        {
            if (Geology != null) { Geology.AccumulateClasses(x, y, zTop + 0.0, zBottom + 0.0, targetClasses ?? RemovedByClass, horizonJitterM); return; }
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
            tanBatter = Math.Min(tanBatter, FaceLimitTan(px, py, floorZ, maxWindow));   // invariant I10, as in CarveSector: the estimate matches the cut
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

        // ---- invariant I2 at the point of change: belt lines are protected; a terrain edit that would leave one above the belt limit is followed by its repair inside the same call ----
        // Level stands under standing machines (invariant I6): a belt that crosses a stand runs level through it (GradeBeltLine pins its profile to the stand level inside the disc).
        // Its corridor and batters then leave the level ground as it is, because the belt is at the same height as the ground there.
        readonly Dictionary<string, (Vector2 c, double r, double z)> _standDiscs = new Dictionary<string, (Vector2 c, double r, double z)>();
        /// <summary> the machine <paramref name="owner"/> stands level on this disc until it registers another; belt grading leaves the disc alone </summary>
        public const double StandPinMarginM = 17.0;
        public void SetStandDisc(string owner, Vector2 centre, double radiusM) { if (owner != null) { _standDiscs[owner] = (centre, radiusM + StandPinMarginM, SampleHeight(centre.X, centre.Y)); StandsChanged?.Invoke(); } }   // a belt vertex spacing (15 m) beyond the footprint and the 26 m stand planum: the belt must stay level out to the first vertex beyond the rim, or its profile pulls the ground at the rim down
        public void ClearStandDisc(string owner) { if (owner != null && _standDiscs.Remove(owner)) StandsChanged?.Invoke(); }
        /// <summary> raised when a stand disc is set or cleared: the belt network plans its heights again (stand levels are pins of the plan) </summary>
        public Action StandsChanged { get; set; }
        bool InStandDisc(double x, double y) => StandLevelAt(x, y, out _);
        /// <summary> true where a machine stands on a level stand; <paramref name="z"/> is the level of that stand (a belt crossing it runs at this height) </summary>
        public bool StandLevelAt(double x, double y, out double z)
        {
            foreach (var d in _standDiscs.Values) { double dx = x - d.c.X, dy = y - d.c.Y; if (dx * dx + dy * dy <= d.r * d.r) { z = d.z; return true; } }
            z = 0.0; return false;
        }

        // Planned heights of belt lines (NetworkPlan): a belt that has a plan is graded to it (and repaired to it), not to the ground clamped from where the neighbours left it.
        sealed class RefEq : IEqualityComparer<IReadOnlyList<Vector2>> { public bool Equals(IReadOnlyList<Vector2> x, IReadOnlyList<Vector2> y) => ReferenceEquals(x, y); public int GetHashCode(IReadOnlyList<Vector2> o) => System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(o); }
        readonly Dictionary<IReadOnlyList<Vector2>, (List<Vector2> pts, List<double> z)> _beltPlans = new Dictionary<IReadOnlyList<Vector2>, (List<Vector2>, List<double>)>(new RefEq());
        /// <summary> the points of this belt line (15 m samples, joint pads, crossings) and their heights as the network plan found them </summary>
        public void SetBeltPlan(IReadOnlyList<Vector2> line, IReadOnlyList<Vector2> pts, IReadOnlyList<double> z) { if (line != null) _beltPlans[line] = (new List<Vector2>(pts), new List<double>(z)); }
        /// <summary> belts that have a plan are graded to the plan (the network height solve); on by default; the belts of a start-up that the ground cannot hold at the limit need it (design note section 16) </summary>
        public bool UseNetworkPlan { get; set; } = true;
        public void ClearBeltPlans() => _beltPlans.Clear();
        /// <summary> how often a belt could not be graded to its plan any more (the ground had outgrown the plan) and was graded from the ground instead, by belt: never silent, reported in the run summary; the network then plans again </summary>
        public int PlanFallbacks { get; private set; }
        public readonly Dictionary<string, int> PlanFallbacksByBelt = new Dictionary<string, int>();
        /// <summary> set by the belt network: can the belts reach a stand at this centre within the belt grade (hard check with the true limit)? Null = no network, nothing is refused </summary>
        public Func<Vector2, double, bool> StandReachable { get; set; }
        public int StandRefusals { get; private set; }
        public readonly Dictionary<string, int> StandRefusalsByMachine = new Dictionary<string, int>();
        internal void NoteStandRefusal(string machine) { ++StandRefusals; string n = machine ?? "?"; StandRefusalsByMachine.TryGetValue(n, out int c); StandRefusalsByMachine[n] = c + 1; }
        /// <summary> times a belt was graded from the ground because the line no longer matches its plan (it moved with its machine): not a fallback </summary>
        public int PlanStale { get; private set; }
        internal void NotePlanStale() { ++PlanStale; }
        internal void NotePlanFallback(IReadOnlyList<Vector2> line)
        {
            ++PlanFallbacks;
            string n = line != null && _protectedNames.TryGetValue(line, out var nm) ? nm : "belt";
            PlanFallbacksByBelt.TryGetValue(n, out int c); PlanFallbacksByBelt[n] = c + 1;
        }
        public bool TryGetBeltPlan(IReadOnlyList<Vector2> line, out List<Vector2> pts, out List<double> z) { pts = null; z = null; if (line == null || !_beltPlans.TryGetValue(line, out var pl)) return false; pts = pl.pts; z = pl.z; return true; }

        readonly List<IReadOnlyList<Vector2>> _protectedLines = new List<IReadOnlyList<Vector2>>();
        bool _enforcing;
        /// <summary> Steepest cut face (degrees from horizontal) a bucket-wheel cut may leave. ASSUMED limit for the demo (to be replaced by the geotech parameters), not a certified value. </summary>
        public static double MaxCutSlopeDeg { get; set; } = 65.0;
        Func<double, double, double, double, double> _stableFaceDegFunc;
        /// <summary>
        /// Steepest stable face (degrees) for a cut of <c>heightM</c> whose toe is at <c>toeZ</c>, at (x, y). Null = the constant <see cref="MaxCutSlopeDeg"/> only. The demo wires the bench-face stability
        /// of the pit design (material strengths of the demo's own layers, pore pressure ratio, target Fs) in here, so a cut can never leave a face the model itself calls unstable.
        /// </summary>
        public Func<double, double, double, double, double> StableFaceDegFunc
        {
            get => _stableFaceDegFunc;
            set { _stableFaceDegFunc = value; _faceLimitTanCache.Clear(); }
        }

        readonly ConcurrentDictionary<(long x, long y, long toeZ, long h, long maxSlope, long shift, long zRef), double> _faceLimitTanCache =
            new ConcurrentDictionary<(long, long, long, long, long, long, long), double>();
        GeologyModel _faceLimitCacheGeology;
        long _faceLimitCacheAnchorX = BitConverter.DoubleToInt64Bits(double.NaN), _faceLimitCacheAnchorY = BitConverter.DoubleToInt64Bits(double.NaN);
        long _faceLimitCacheHits, _faceLimitCacheMisses;
        /// <summary> Cache hit counter for <see cref="FaceLimitTan"/> (diagnostic). </summary>
        public long FaceLimitCacheHits => Volatile.Read(ref _faceLimitCacheHits);
        /// <summary> Cache miss counter for <see cref="FaceLimitTan"/> (diagnostic). </summary>
        public long FaceLimitCacheMisses => Volatile.Read(ref _faceLimitCacheMisses);

        /// <summary> the tangent of the steepest face the exact cut will leave at this place (the planner must plan with it, or the cut meets other ground than planned) </summary>
        public double FaceLimitTan(double x, double y, double toeZ, double heightM)
        {
            double deg = MaxCutSlopeDeg;
            var fn = _stableFaceDegFunc;
            if (fn == null) return Math.Tan(deg * Math.PI / 180.0);

            // Invalidate cache if the geology model reference changed (bit-exact pure memoization).
            var geo = Geology;
            // the geology anchor moves the tilted horizon (master #2990), so a changed anchor also invalidates the cache
            long axBits = BitConverter.DoubleToInt64Bits(GeologyAnchorX), ayBits = BitConverter.DoubleToInt64Bits(GeologyAnchorY);
            if (!ReferenceEquals(Volatile.Read(ref _faceLimitCacheGeology), geo) || Volatile.Read(ref _faceLimitCacheAnchorX) != axBits || Volatile.Read(ref _faceLimitCacheAnchorY) != ayBits) {
                _faceLimitTanCache.Clear();
                Volatile.Write(ref _faceLimitCacheGeology, geo);
                Volatile.Write(ref _faceLimitCacheAnchorX, axBits); Volatile.Write(ref _faceLimitCacheAnchorY, ayBits);
            }

            long zRefBits = _zRef.HasValue ? BitConverter.DoubleToInt64Bits(_zRef.Value) : long.MinValue;
            var key = (
                BitConverter.DoubleToInt64Bits(x),
                BitConverter.DoubleToInt64Bits(y),
                BitConverter.DoubleToInt64Bits(toeZ),
                BitConverter.DoubleToInt64Bits(heightM),
                BitConverter.DoubleToInt64Bits(deg),
                BitConverter.DoubleToInt64Bits(GeologyHorizonShiftM),
                zRefBits);
            if (_faceLimitTanCache.TryGetValue(key, out double cached)) {
                Interlocked.Increment(ref _faceLimitCacheHits);
                return cached;
            }
            Interlocked.Increment(ref _faceLimitCacheMisses);
            double d = fn(x, y, toeZ, heightM);
            if (double.IsFinite(d) && d >= 0.0) deg = Math.Min(deg, Math.Max(d, 10.0));   // 0 = no angle holds: the flattest angle the check searches (10 degrees)
            double tan = Math.Tan(deg * Math.PI / 180.0);
            // Re-key with post-call _zRef in case fn triggered lazy ZRef computation on first call
            long postZRefBits = _zRef.HasValue ? BitConverter.DoubleToInt64Bits(_zRef.Value) : long.MinValue;
            if (_faceLimitTanCache.Count > 4096) _faceLimitTanCache.Clear();
            _faceLimitTanCache[(key.Item1, key.Item2, key.Item3, key.Item4, key.Item5, key.Item6, postZRefBits)] = tan;
            return tan;
        }
        /// <summary> Belt repairs done inside terrain edits (a belt line graded again because the edit would have left it above the limit). </summary>
        public int ProtectedLineRepairs { get; private set; }
        /// <summary> times a belt repair inside an edit ended with the line still above its limit (rounds or grading limits used up) </summary>
        public int RepairGiveUps { get; private set; }

        /// <summary> the name of the first registered belt line that is above the belt limit now (null when none): what an edit left that its repair could not bring down </summary>
        public string FirstUnrepairedLine()
        {
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg;
            foreach (var line in _protectedLines)
                if (line.Count >= 2 && TerrainPlanner.MaxGradeDeg(this, new List<Vector2>(line)) > limit)
                    return (_protectedNames.TryGetValue(line, out var n) ? n : "belt") + $" ({TerrainPlanner.MaxGradeDeg(this, new List<Vector2>(line)):F1} deg)";
            return null;
        }
        /// <summary> I2 at registration: belts are graded one after the other before they are registered, so once all lines are registered every one is repaired to a fixed point (the repair the edits run) </summary>
        public void RepairAllProtectedLines()
        {
            if (Tiles == null || _protectedLines.Count == 0) return;
            var all = new HashSet<int>();
            for (int i = 0; i < Tiles.Length; ++i) if (Tiles[i] != null) all.Add(i);
            EnforceProtectedLines(all, "RegisterProtectedBelts");
        }
        /// <summary> True if another protected belt line starts or ends within 1.5 m of <paramref name="p"/>: a joint, where both belts must share one height (I2) </summary>
        public bool IsProtectedJoint(IReadOnlyList<Vector2> line, Vector2 p)
        {
            foreach (var l in _protectedLines) {
                if (ReferenceEquals(l, line) || l.Count < 2) continue;
                if (Vector2.DistanceSquared(l[0], p) < 2.25f || Vector2.DistanceSquared(l[l.Count - 1], p) < 2.25f) return true;
            }
            return false;
        }
        /// <summary> Registers a belt line (by reference: the line may move later) that no terrain edit may leave above <see cref="TerrainPlanner.BeltMaxGradeDeg"/>. </summary>
        readonly Dictionary<IReadOnlyList<Vector2>, string> _protectedNames = new Dictionary<IReadOnlyList<Vector2>, string>();
        public void ProtectLine(IReadOnlyList<Vector2> line, string name = null)
        {
            if (line == null) return;
            if (name != null) _protectedNames[line] = name;
            foreach (var l in _protectedLines) if (ReferenceEquals(l, line)) return;
            _protectedLines.Add(line);
        }
        /// <summary> Stops protecting a belt line that no longer exists (the belt was moved and got a new line): it must not repair or refuse cuts at its old place. </summary>
        public void UnprotectLine(IReadOnlyList<Vector2> line)
        {
            if (line == null) return;
            for (int i = _protectedLines.Count - 1; i >= 0; --i) if (ReferenceEquals(_protectedLines[i], line)) _protectedLines.RemoveAt(i);
            _protectedNames.Remove(line);
        }
        /// <summary> Returns all tile indices touched by <paramref name="line"/> (exact Liang-Barsky segment test with <paramref name="margin"/> m border). </summary>
        internal List<int> LineTileIndices(IReadOnlyList<Vector2> line, float margin = 8f)
        {
            var result = new List<int>();
            if (line == null || line.Count < 2 || TilesX <= 0 || TilesY <= 0) return result;
            var seen = new HashSet<int>();
            int maxTx = TilesX - 1, maxTy = TilesY - 1;
            for (int i = 0; i + 1 < line.Count; ++i) {
                Vector2 a = line[i], b = line[i + 1];
                int tx0 = Math.Clamp((int)MathF.Floor((MathF.Min(a.X, b.X) - margin) / TileSize), 0, maxTx);
                int tx1 = Math.Clamp((int)MathF.Floor((MathF.Max(a.X, b.X) + margin) / TileSize), 0, maxTx);
                int ty0 = Math.Clamp((int)MathF.Floor((MathF.Min(a.Y, b.Y) - margin) / TileSize), 0, maxTy);
                int ty1 = Math.Clamp((int)MathF.Floor((MathF.Max(a.Y, b.Y) + margin) / TileSize), 0, maxTy);
                for (int ty = ty0; ty <= ty1; ++ty) {
                    for (int tx = tx0; tx <= tx1; ++tx) {
                        int ti = ty * TilesX + tx;
                        if (seen.Contains(ti)) continue;
                        float x0 = tx * TileSize - margin, y0 = ty * TileSize - margin;
                        if (SegmentTouchesRect(a, b, x0, y0, x0 + TileSize + 2 * margin, y0 + TileSize + 2 * margin)) {
                            seen.Add(ti);
                            result.Add(ti);
                        }
                    }
                }
            }
            return result;
        }

        /// <summary> True if a tile under the line (exact segment test, 8 m margin) is among <paramref name="tiles"/>: only then can the edit have changed the line's ground. </summary>
        internal bool LineInTiles(IReadOnlyList<Vector2> line, HashSet<int> tiles)
        {
            if (tiles.Count == 0 || line == null) return false;
            const float margin = 8f;
            foreach (int ti in tiles) {
                float x0 = (ti % TilesX) * TileSize - margin, y0 = (ti / TilesX) * TileSize - margin, x1 = x0 + TileSize + 2 * margin, y1 = y0 + TileSize + 2 * margin;
                for (int i = 0; i + 1 < line.Count; ++i)
                    if (SegmentTouchesRect(line[i], line[i + 1], x0, y0, x1, y1)) return true;
            }
            return false;
        }

        /// <summary> exact test (Liang-Barsky): does the segment a-b touch the rectangle? </summary>
        static bool SegmentTouchesRect(Vector2 a, Vector2 b, float x0, float y0, float x1, float y1)
        {
            float t0 = 0f, t1 = 1f, dx = b.X - a.X, dy = b.Y - a.Y;
            bool Clip(float p, float q) { if (p == 0f) return q >= 0f; float r = q / p; if (p < 0f) { if (r > t1) return false; if (r > t0) t0 = r; } else { if (r < t0) return false; if (r < t1) t1 = r; } return true; }
            return Clip(-dx, a.X - x0) && Clip(dx, x1 - a.X) && Clip(-dy, a.Y - y0) && Clip(dy, y1 - a.Y);
        }

        /// <summary> A cut that would lower the ground under a protected belt line by more than this (m) is refused: digging under a belt is not allowed unless the belt was moved out of the way first (#3060). </summary>
        public const double UndercutToleranceM = 0.5;
        /// <summary> switch of the undercut rule (default on); the tests of the old behaviour and the free-play carve do not use it </summary>
        public bool UndercutGuard { get; set; } = true;
        /// <summary> cuts refused because they would have undercut a belt, and the belts they would have undercut </summary>
        public int UndercutRefusals { get; private set; }
        public readonly Dictionary<string, int> UndercutRefusalsByBelt = new Dictionary<string, int>();
        void NoteUndercutRefusal(string belt) { ++UndercutRefusals; UndercutRefusalsByBelt.TryGetValue(belt, out int c); UndercutRefusalsByBelt[belt] = c + 1; }
        /// <summary> Name of the first protected belt that a cut of this footprint would lower by more than <see cref="UndercutToleranceM"/> (checked on the ground as it is now, the belt line as it is now), else null. </summary>
        // Not thread-safe: NoteUndercutRefusal (called by Carve/CarveSector on a refusal) changes a counter and a Dictionary without a lock, so the guard must only be called from the serial apply path, never from the parallel prepare path of the coordinator.
        public string UndercutBelt(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double maxWindow, double tanBatter)
        {
            if (!UndercutGuard || Tiles == null || _protectedLines.Count == 0 || !double.IsFinite(floorZ) || !double.IsFinite(px) || !double.IsFinite(py) || !double.IsFinite(rOut)) return null;
            tanBatter = Math.Min(tanBatter, FaceLimitTan(px, py, floorZ, maxWindow));
            double rMax = rOut + (tanBatter > 0.05 ? Math.Min(maxWindow / tanBatter, 80.0) : 0);
            foreach (var line in _protectedLines) {
                if (line.Count < 2) continue;
                for (int i = 0; i + 1 < line.Count; ++i) {
                    Vector2 a = line[i], b = line[i + 1];
                    double len = Vector2.Distance(a, b);
                    int n = Math.Max(1, (int)Math.Ceiling(len / 3.0));
                    for (int k = 0; k <= n; ++k) {
                        double t = (double)k / n;
                        double x = a.X + (b.X - a.X) * t, y = a.Y + (b.Y - a.Y) * t;
                        double dx = x - px, dy = y - py, r = Math.Sqrt(dx * dx + dy * dy);
                        if (r < rIn || r > rMax) continue;
                        double ang = Wrap(Math.Atan2(dy, dx) - axis);
                        if (ang < -lo || ang > hi) continue;
                        double allowed = r <= rOut ? floorZ : floorZ + (r - rOut) * tanBatter;
                        double cur = SampleHeight(x, y);
                        if (Math.Min(cur - allowed, maxWindow) > UndercutToleranceM)
                            return _protectedNames.TryGetValue(line, out var nm) ? nm : "belt";
                    }
                }
            }
            return null;
        }

        /// <summary> Grades a belt line again (up to 3 more passes) until its incline is within the belt limit; used after a belt was moved. </summary>
        public void RepairProtectedLine(IReadOnlyList<Vector2> line)
        {
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5;
            string tag = EarthworkTag;
            for (int pass = 0; pass < 3 && line.Count >= 2 && TerrainPlanner.MaxGradeDeg(this, new List<Vector2>(line)) > limit; ++pass) TerrainPlanner.GradeBeltLine(this, line);
            EarthworkTag = tag;
        }
        /// <summary> belt repairs inside terrain edits, by the edit that triggered them (CarveSector, DumpHeap, GradeCorridor ...) </summary>
        public readonly Dictionary<string, int> ProtectedRepairsBySource = new Dictionary<string, int>();
        List<int> EnforceProtectedLines(HashSet<int> touched, [System.Runtime.CompilerServices.CallerMemberName] string source = null)
        {
            var res = new List<int>(touched);
            if (_enforcing || _protectedLines.Count == 0) return res;
            _enforcing = true;
            try {
                string tag = EarthworkTag;
                double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5;
                // to a fixed point: repairing one belt changes the ground under others, so a line whose tiles an earlier repair touched is checked again (a line is only re-checked after another line's repair, so an unfixable line costs one round, not six)
                var dirty = new HashSet<IReadOnlyList<Vector2>>();
                foreach (var line in _protectedLines) if (line.Count >= 2 && LineInTiles(line, touched)) dirty.Add(line);
                for (int round = 0; round < 6 && dirty.Count > 0; ++round) {
                    var next = new HashSet<IReadOnlyList<Vector2>>();
                    foreach (var line in _protectedLines) {
                        if (!dirty.Contains(line) || TerrainPlanner.MaxGradeDeg(this, new List<Vector2>(line)) <= limit) continue;
                        // one grading pass can leave a steep stretch (corridor and batter limits): repeat until the line is within the limit, so no observable state is above it
                        var changed = new HashSet<int>();
                        for (int pass = 0; pass < 4; ++pass) {
                            var t = TerrainPlanner.GradeBeltLine(this, line);
                            res.AddRange(t); foreach (int ti in t) changed.Add(ti);
                            if (TerrainPlanner.MaxGradeDeg(this, new List<Vector2>(line)) <= limit) break;
                        }
                        ++ProtectedLineRepairs;
                        if (TerrainPlanner.MaxGradeDeg(this, new List<Vector2>(line)) > limit) ++RepairGiveUps;   // the grading limits (corridor, batter) did not allow a repair: counted, and reported by FirstUnrepairedLine
                        string key = (source ?? "?") + " -> " + (_protectedNames.TryGetValue(line, out var lname) ? lname : "belt");
                        ProtectedRepairsBySource.TryGetValue(key, out int nrep); ProtectedRepairsBySource[key] = nrep + 1;
                        foreach (var other in _protectedLines) if (!ReferenceEquals(other, line) && other.Count >= 2 && LineInTiles(other, changed)) next.Add(other);
                    }
                    dirty = next;
                }
                EarthworkTag = tag;
            } finally { _enforcing = false; }
            return res.Count == touched.Count ? res : new List<int>(new HashSet<int>(res));
        }

        /// <summary>
        /// Bucket-wheel sickle cut into the 1 m height field. The wheel front edge reaches <paramref name="rOut"/> from the slewing axis, the wheel body starts at
        /// <paramref name="rIn"/>. Inside the sector [axis - lo, axis + hi] everything within rOut is cut down to <paramref name="floorZ"/> (at most
        /// <paramref name="maxWindow"/> metres per column), beyond rOut the face leans back at the batter slope (tan of the angle) - this is what makes the
        /// face a crescent when the sweep radius is fixed and the face is straight. The cut cells get the flag bit.
        /// </summary>
        public List<int> CarveSector(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double maxWindow, double tanBatter, out double removedM3, double maxVolumeM3 = double.PositiveInfinity)
        {
            removedM3 = 0;
            var touched = new HashSet<int>();
            tanBatter = Math.Min(tanBatter, FaceLimitTan(px, py, floorZ, maxWindow));   // invariant I10: no cut face steeper than the stable limit
            { string under = UndercutBelt(px, py, axis, lo, hi, rIn, rOut, floorZ, maxWindow, tanBatter); if (under != null) { NoteUndercutRefusal(under); return new List<int>(); } }   // no digging under a belt (#3060)
            if (Tiles == null || !(maxVolumeM3 > 0.0) || !double.IsFinite(floorZ) || !double.IsFinite(maxWindow) || !double.IsFinite(px) || !double.IsFinite(py) || !double.IsFinite(rOut) || !double.IsFinite(rIn) || !double.IsFinite(axis) || !double.IsFinite(lo) || !double.IsFinite(hi) || double.IsNaN(tanBatter)) return new List<int>();   // invariant I7: no non-finite input reaches the ground or the books
            double rMax = rOut + (tanBatter > 0.05 ? Math.Min(maxWindow / tanBatter, 80.0) : 0);
            int x0 = Math.Max(0, (int)Math.Floor(px - rMax - 1)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(px + rMax + 1));
            int y0 = Math.Max(0, (int)Math.Floor(py - rMax - 1)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(py + rMax + 1));
            double span = Math.Max(1.0, ZMax - ZMin);

            double scaleFrac = 1.0;
            if (!double.IsInfinity(maxVolumeM3)) {
                double rawTotal = 0.0;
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
                        ushort[] tile = Tiles[ty * TilesX + tx];
                        if (tile == null) continue;
                        double cur = ZMin + (tile[row * TileSize + (x - tx * TileSize)] >> 1) * (span / 32767.0);
                        double allowed = r <= rOut ? floorZ : floorZ + (r - rOut) * tanBatter;
                        if (cur <= allowed + 0.02) continue;
                        double nh = Math.Max(Math.Max(allowed, cur - maxWindow), ZMin + 1.0);
                        if (nh < cur) rawTotal += cur - nh;
                    }
                }
                if (rawTotal <= 0.0) return new List<int>();
                if (rawTotal > maxVolumeM3) scaleFrac = maxVolumeM3 / rawTotal;
            }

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
                    double targetNh = Math.Max(Math.Max(allowed, cur - maxWindow), ZMin + 1.0);
                    double nh = scaleFrac < 1.0 ? cur - (cur - targetNh) * scaleFrac : targetNh;
                    if (nh >= cur) continue;
                    int q = Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767);
                    double stored = ZMin + q * (span / 32767.0);
                    if (stored >= cur) continue;
                    removedM3 += cur - stored;
                    AddToClasses(x + 0.5, y + 0.5, cur, stored);
                    tile[cell] = (ushort)((q << 1) | 1);
                    touched.Add(tileIdx);
                }
            }
            ExcavatedM3 += removedM3;
            return EnforceProtectedLines(touched);
        }

        /// <summary>
        /// Opt-in REALLY Fun Mode free-play carve: removes all terrain above <paramref name="floorZ"/> across the swept
        /// wheel arc with zero overhang refusal, zero height-window ceiling, zero face-slope flattening, and zero belt repair.
        /// Never used by Auto Mode or realistic Ego Mode.
        /// </summary>
        public List<int> CarveFreePlay(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double tanBatter, out double removedM3)
        {
            removedM3 = 0;
            var touched = new HashSet<int>();
            if (Tiles == null || !double.IsFinite(floorZ) || !double.IsFinite(px) || !double.IsFinite(py)
                || !double.IsFinite(rOut) || !double.IsFinite(rIn) || !double.IsFinite(axis) || !double.IsFinite(lo) || !double.IsFinite(hi))
                return new List<int>();
            double tb = double.IsFinite(tanBatter) && tanBatter > 0.1 ? tanBatter : 1.05;
            double rMax = rOut + Math.Min(Math.Max(20.0, (ZMax - floorZ) / tb), 65.0);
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
                    double allowed = r <= rOut ? floorZ : floorZ + (r - rOut) * tb;
                    if (cur <= allowed + 0.02) continue;
                    double nh = Math.Max(allowed, ZMin + 1.0);
                    if (nh >= cur) continue;
                    int q = Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767);
                    double stored = ZMin + q * (span / 32767.0);
                    if (stored >= cur) continue;
                    removedM3 += cur - stored;
                    AddToClasses(x + 0.5, y + 0.5, cur, stored);
                    tile[cell] = (ushort)((q << 1) | 1);
                    touched.Add(tileIdx);
                }
            }
            if (removedM3 > 0.0) {
                ExcavatedM3 += removedM3;
                RemovedWithoutBeltM3 += removedM3;
                ++GridCuts;
                ExactWorld?.InvalidateRegion(x0, x1, y0, y1);
            }
            return new List<int>(touched);
        }

        /// <summary>
        /// Cuts the terrain with an arbitrary closed, watertight <see cref="g3.DMesh3"/> cutter derived directly
        /// from <see cref="ExcavatorWheelKinematics"/> (no hand-copied polar sector or extra batter ramp).
        /// In <see cref="DigMode.ExactBoolean"/> runs <see cref="ExactDigWorld.TryCutMesh"/>; in
        /// <see cref="DigMode.HeightGrid"/> (or on Boolean fallback) ray-casts the exact cutter mesh onto the grid.
        /// Enforces I3 overhang refusal cleanly before mutating any cell unless <paramref name="allowOverhang"/> is true
        /// (explicit opt-in REALLY Fun Mode).
        /// </summary>
        public List<int> CarveExactMesh(
            g3.DMesh3 cutter,
            out double removedM3,
            out bool refusedOverhang,
            bool allowOverhang = false,
            bool enforceProtectedLines = true)
        {
            removedM3 = 0.0;
            refusedOverhang = false;
            if (Tiles == null || cutter == null || cutter.TriangleCount < 4)
                return new List<int>();

            var rec = new DigCutRecord {
                Seq = ++_digSeq,
                RequestedMode = DigMode,
                UsedMode = DigMode.HeightGrid,
                CutterTriangles = cutter.TriangleCount
            };
            bool exactTried = false;
            if (DigMode == DigMode.ExactBoolean) {
                exactTried = true;
                ExactWorld ??= new ExactDigWorld(this);
                var set = new HashSet<int>();
                if (ExactWorld.TryCutMesh(cutter, ref rec, set, out double booked, allowOverhang)) {
                    removedM3 = booked;
                    Log(rec);
                    return enforceProtectedLines ? EnforceProtectedLines(set) : new List<int>(set);
                }
                if (rec.Refused) {
                    refusedOverhang = true;
                    rec.UsedMode = DigMode.ExactBoolean;
                    Log(rec);
                    return new List<int>();
                }
                if (rec.Reason == "empty cutter" || rec.Reason == "outside terrain") {
                    return new List<int>();
                }
                rec.FellBack = true;
            }

            var sw = System.Diagnostics.Stopwatch.StartNew();
            var touched = CarveMeshHeightGrid(cutter, allowOverhang, enforceProtectedLines, out removedM3, out refusedOverhang);
            if (!exactTried) rec.Ms = sw.Elapsed.TotalMilliseconds; else rec.Ms += sw.Elapsed.TotalMilliseconds;
            if (refusedOverhang) {
                rec.Refused = true;
                rec.Reason = "the cut would leave ground overhanging the bucket wheel";
                Log(rec);
                return new List<int>();
            }
            rec.UsedMode = DigMode.HeightGrid;
            rec.GridRemovedM3 = removedM3;
            Log(rec);
            return touched;
        }

        List<int> CarveMeshHeightGrid(
            g3.DMesh3 cutter,
            bool allowOverhang,
            bool enforceProtectedLines,
            out double removedM3,
            out bool refusedOverhang)
        {
            removedM3 = 0.0;
            refusedOverhang = false;
            int maxX = (int)WidthMetres - 1, maxY = (int)HeightMetres - 1;
            var foot = ExactDigWorld.MeshFootprint(cutter, maxX, maxY);
            if (foot.Count == 0) return new List<int>();

            var tree = new g3.DMeshAABBTree3(cutter, true);
            var bb = cutter.CachedBounds;
            double zRay = Math.Max(ZMax, bb.Max.z) + 10.0;
            double span = Math.Max(1.0, ZMax - ZMin);
            var scratch = new List<int>(16);
            var hits = new List<double>(16);
            var edits = new List<(int x, int y, double zBot)>(foot.Count);

            // Pass 1: evaluate cutter intervals and check I3 overhangs before mutating any cell
            int minX = int.MaxValue, maxXv = int.MinValue, minY = int.MaxValue, maxYv = int.MinValue;
            for (int i = 0; i < foot.Count; ++i) {
                var (x, y) = foot[i];
                double cx = x + 0.5, cy = y + 0.5;
                var ray = new g3.Ray3d(new g3.Vector3d(cx, cy, zRay), new g3.Vector3d(0, 0, -1));
                scratch.Clear();
                tree.FindAllHitTriangles(ray, scratch);
                if (scratch.Count < 2) continue;
                hits.Clear();
                for (int k = 0; k < scratch.Count; ++k) {
                    var q = g3.MeshQueries.TriangleIntersection(cutter, scratch[k], ray);
                    if (q.Find()) hits.Add(zRay - q.RayParameter);
                }
                if (hits.Count < 2) continue;
                hits.Sort();
                double zBot = hits[0];
                double zTop = hits[hits.Count - 1];
                double cur = CellHeight(x, y);
                if (cur <= zBot + 0.02) continue;
                if (!allowOverhang && cur > zTop + 0.25) {
                    refusedOverhang = true;
                    return new List<int>();
                }
                edits.Add((x, y, zBot));
                if (x < minX) minX = x;
                if (x > maxXv) maxXv = x;
                if (y < minY) minY = y;
                if (y > maxYv) maxYv = y;
            }

            if (edits.Count == 0) return new List<int>();

            // Pass 2: apply height drops and book removed class volumes
            var touched = new HashSet<int>();
            for (int i = 0; i < edits.Count; ++i) {
                var (x, y, zBot) = edits[i];
                if (ApplyCutHeight(x, y, Math.Max(zBot, ZMin + 1.0), span, touched, out double drop, book: true))
                    removedM3 += drop;
            }
            if (removedM3 > 0.0) {
                ExcavatedM3 += removedM3;
                ExactWorld?.InvalidateRegion(minX, maxXv, minY, maxYv);
            }
            return enforceProtectedLines ? EnforceProtectedLines(touched) : new List<int>(touched);
        }


        // ------------------------------------------------------------------ digging mode (exact Boolean or height grid)

        /// <summary> how <see cref="Carve"/> edits the ground; <see cref="Clone"/> keeps it, so a what-if run digs (and refuses) as the live store does </summary>
        public DigMode DigMode { get; set; } = DigMode.ExactBoolean;

        /// <summary> the exact chunk solids (source of truth of the ground in the exact mode); created on the first exact cut </summary>
        public ExactDigWorld ExactWorld { get; private set; }
        /// <summary> the exact world, made now if no exact cut made it yet (tests set its hook before the first cut) </summary>
        internal ExactDigWorld EnsureExactWorld() => ExactWorld ??= new ExactDigWorld(this);

        /// <summary> one record per <see cref="Carve"/> call (cap <see cref="DigLogLimit"/>: the oldest are dropped) </summary>
        public List<DigCutRecord> DigLog { get; private set; } = new List<DigCutRecord>();
        public const int DigLogLimit = 5000;
        int _digSeq;

        /// <summary> running totals over all <see cref="Carve"/> calls (not capped like the log): cuts made by the Boolean, cuts made on the grid by request, and
        /// cuts where the Boolean was refused or not clean and the grid took over (each one is a Boolean failure to look at, never a silent success) </summary>
        public long ExactCuts { get; private set; }
        public long GridCuts { get; private set; }
        public long FallbackCuts { get; private set; }
        public string LastFallbackReason { get; private set; } = "";
        public double ExactCutMsTotal { get; private set; }
        public double ExactCutMsMax { get; private set; }
        /// <summary> committed exact cuts that left a cavity under a column top (must stay 0: the no-overhang check refuses such a cut first; a non-zero count
        /// means the check missed one). Columns: the undercut 1 m2 columns summed over the cuts </summary>
        public long UndercutCuts { get; private set; }
        public long UndercutColumns { get; private set; }
        /// <summary> cuts refused because their result would be physically impossible (ground left overhanging the cut; owner rule 2026-12-15: impossible states
        /// are never applied). Nothing was changed for them and the grid did not take over. </summary>
        public long RefusedCuts { get; private set; }
        /// <summary> strips a planner skipped because ground above the wheel's reach overhangs the cut even at the minimum pulled-back width (<c>rIn</c> + 2 m;
        /// <see cref="ExactDigWorld.CertainlyOverhangs"/>); a strip that a radial pullback can still cut is counted in <see cref="PulledBackStrips"/> instead.
        /// The face above the reach needs a machine on a higher bench </summary>
        public long UnreachableStrips { get; private set; }
        public void NoteUnreachableStrip() => ++UnreachableStrips;
        /// <summary> strips whose outer radius was pulled back radially in front of ground above the wheel's reach so the reachable bench face still cuts cleanly without overhanging </summary>
        public long PulledBackStrips { get; private set; }
        public void NotePulledBackStrip() => ++PulledBackStrips;
        /// <summary> intermediate ExactBoolean overhang refusals that triggered a radial pullback retry (counted separately from final per-strip <see cref="RefusedCuts"/>) </summary>
        public long PullbackRetries { get; private set; }
        public void NotePullbackRetry() => ++PullbackRetries;
        DigCutRecord _pendingRefusal;
        /// <summary> true if the most recent <see cref="Carve"/> call with <c>deferRefusalCount: true</c> was refused </summary>
        internal bool HasPendingRefusal => _pendingRefusal != null;
        /// <summary> commits a deferred strip refusal once all radial pullback retries were exhausted (counts exactly 1 in <see cref="RefusedCuts"/>).
        /// A refusal that a later pullback retry resolved is never committed: the next <see cref="Carve"/> drops it, so it appears neither in <see cref="DigLog"/> nor in <see cref="RefusedCuts"/>
        /// (only <see cref="PullbackRetries"/> counts it) </summary>
        internal void CommitPendingRefusal()
        {
            var rec = _pendingRefusal;
            _pendingRefusal = null;
            if (rec != null) Log(rec);
        }
        public string LastRefusalReason { get; private set; } = "";

        /// <summary> one line for the UI and the logs </summary>
        public string DigSummary()
        {
            string s = $"{DigMode}: {ExactCuts} exact cuts";
            if (ExactCuts > 0) s += $" (mean {ExactCutMsTotal / ExactCuts:F0} ms, max {ExactCutMsMax:F0} ms)";
            if (GridCuts > 0) s += $", {GridCuts} grid cuts";
            if (RefusedCuts > 0) s += $", {RefusedCuts} cuts REFUSED (last: {LastRefusalReason})";
            if (PulledBackStrips > 0) s += $", {PulledBackStrips} strips pulled back (face above reach)";
            if (PullbackRetries > 0) s += $", {PullbackRetries} pullback retries";
            if (UnreachableStrips > 0) s += $", {UnreachableStrips} strips skipped (ground above the reach)";
            if (UndercutCuts > 0) s += $", {UndercutCuts} cuts left an UNDERCUT ({UndercutColumns} columns; the no-overhang check missed them)";
            if (FallbackCuts > 0) s += $", {FallbackCuts} FALL-BACKS to the grid (last: {LastFallbackReason})";
            return s;
        }
        /// <summary> raised after every logged cut </summary>
        public event Action<DigCutRecord> DigLogged;

        internal ushort RawCell(int gx, int gy)
        {
            int tx = gx / TileSize, ty = gy / TileSize;
            return Tiles[ty * TilesX + tx][(TileSize - 1 - (gy - ty * TileSize)) * TileSize + (gx - tx * TileSize)];
        }

        internal double CellHeight(int gx, int gy) => ZMin + (RawCell(gx, gy) >> 1) * ((ZMax - ZMin) / 32767.0);

        internal void AddExcavated(double m3) { ExcavatedM3 += m3; }

        readonly double[] _columnClasses = new double[5];
        /// <summary> books the material between zBottom and zTop of the column at (x, y), which stands for areaM2 of ground, to the classes (an exact cut can remove an interval below the top) </summary>
        internal void BookRemoved(double x, double y, double zTop, double zBottom, double areaM2)
        {
            Array.Clear(_columnClasses, 0, _columnClasses.Length);
            AddToClasses(x, y, zTop, zBottom, _columnClasses);
            for (int c = 0; c < _columnClasses.Length; ++c) RemovedByClass[c] += _columnClasses[c] * areaM2;
        }

        /// <summary> lowers one cell to z (quantised) if that is a real drop; sets the cut flag, books the class volumes. Returns true if written. </summary>
        internal bool ApplyCutHeight(int gx, int gy, double z, double span, HashSet<int> touched, out double drop, bool book = true)
        {
            drop = 0;
            int tx = gx / TileSize, ty = gy / TileSize, tileIdx = ty * TilesX + tx;
            int cell = (TileSize - 1 - (gy - ty * TileSize)) * TileSize + (gx - tx * TileSize);
            double cur = ZMin + (Tiles[tileIdx][cell] >> 1) * (span / 32767.0);
            if (z >= cur - 1e-4) return false;
            int q = Math.Clamp((int)Math.Round((Math.Max(z, ZMin + 1.0) - ZMin) / span * 32767.0), 0, 32767);
            double stored = ZMin + q * (span / 32767.0);
            if (stored >= cur) return false;
            ushort[] tile = WritableTile(tileIdx, fromExactWorld: !book);
            drop = cur - stored;
            if (book) AddToClasses(gx + 0.5, gy + 0.5, cur, stored);
            tile[cell] = (ushort)((q << 1) | 1);
            touched.Add(tileIdx);
            return true;
        }

        /// <summary>
        /// The excavator cut in the store's <see cref="DigMode"/>: an exact Boolean difference of the chunk solids with the wheel's reach envelope (default), or the
        /// height-grid cut <see cref="CarveSector"/>. Same arguments and result as CarveSector. If the Boolean is refused or not clean, nothing of it is kept and the cut is
        /// made on the grid (logged as a fall-back). Every call is logged in <see cref="DigLog"/>. <paramref name="maxVolumeM3"/> limits only the grid cut; the Boolean cut takes the whole envelope.
        /// </summary>
        public List<int> Carve(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double maxWindow, double tanBatter, out double removedM3, double maxVolumeM3 = double.PositiveInfinity, bool deferRefusalCount = false)
        {
            _pendingRefusal = null;
            var rec = new DigCutRecord { Seq = ++_digSeq, RequestedMode = DigMode, UsedMode = DigMode.HeightGrid,
                Px = px, Py = py, Axis = axis, Lo = lo, Hi = hi, RIn = rIn, ROut = rOut, FloorZ = floorZ, Window = maxWindow, TanBatter = tanBatter };
            List<int> touched;
            removedM3 = 0;
            bool exactTried = false;
            {
                string under = UndercutBelt(px, py, axis, lo, hi, rIn, rOut, floorZ, maxWindow, Math.Min(tanBatter, FaceLimitTan(px, py, floorZ, maxWindow)));
                if (under != null) {   // digging under a belt is refused at the cut (#3060); the belt has to be moved out of the footprint first
                    NoteUndercutRefusal(under);
                    rec.Refused = true; rec.Reason = "would undercut " + under; rec.UsedMode = DigMode;
                    if (deferRefusalCount) _pendingRefusal = rec; else Log(rec);
                    return new List<int>();
                }
            }
            if (DigMode == DigMode.ExactBoolean && Tiles != null && double.IsInfinity(maxVolumeM3)) {
                exactTried = true;
                tanBatter = Math.Min(tanBatter, FaceLimitTan(px, py, floorZ, maxWindow));   // invariant I10 on the exact path too: no cut face steeper than the stable limit
                rec.TanBatter = tanBatter;
                ExactWorld ??= new ExactDigWorld(this);
                var set = new HashSet<int>();
                rec.AnalyticSweepM3 = ExactDigWorld.AnalyticSweep(this, px, py, axis, lo, hi, rIn, rOut, floorZ, maxWindow, tanBatter);
                if (ExactWorld.TryCut(px, py, axis, lo, hi, rIn, rOut, floorZ, maxWindow, tanBatter, ref rec, set, out double booked)) {
                    removedM3 = booked;
                    Log(rec);
                    return EnforceProtectedLines(set);   // invariant I2 on the exact path too: a belt beside the cut is graded before the call returns
                }
                if (rec.Refused) {
                    rec.UsedMode = DigMode.ExactBoolean;
                    if (deferRefusalCount) _pendingRefusal = rec;
                    else Log(rec);
                    return new List<int>();
                }   // impossible result: nothing applied, no grid fall-back
                rec.FellBack = rec.Reason != "empty cutter" && rec.Reason != "outside terrain";
                px = rec.Px; py = rec.Py;   // the pivot that the exact cut used (put on a seam plane that it lay beside, #3003): the grid cut is the one that the record states
            }
            var sw = System.Diagnostics.Stopwatch.StartNew();
            touched = CarveSector(px, py, axis, lo, hi, rIn, rOut, floorZ, maxWindow, tanBatter, out removedM3, maxVolumeM3);
            if (!exactTried) rec.Ms = sw.Elapsed.TotalMilliseconds; else rec.Ms += sw.Elapsed.TotalMilliseconds;
            rec.UsedMode = DigMode.HeightGrid;
            rec.GridRemovedM3 = removedM3;
            Log(rec);
            return touched;
        }

        void Log(DigCutRecord rec)
        {
            if (rec.Refused) { ++RefusedCuts; LastRefusalReason = rec.Reason; }
            else if (rec.FellBack) { ++FallbackCuts; LastFallbackReason = rec.Reason; }
            else if (rec.UsedMode == DigMode.ExactBoolean) {
                ++ExactCuts; ExactCutMsTotal += rec.Ms; ExactCutMsMax = Math.Max(ExactCutMsMax, rec.Ms);
                if (rec.OverhangCells > 0) { ++UndercutCuts; UndercutColumns += rec.OverhangCells; }
            }
            else ++GridCuts;
            if (rec.FellBack) System.Diagnostics.Trace.WriteLine("LigniteDesktop: Boolean cut fell back to the grid: " + rec);
            DigLog.Add(rec);
            if (DigLog.Count > DigLogLimit) DigLog.RemoveRange(0, DigLog.Count - DigLogLimit);
            DigLogged?.Invoke(rec);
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
            if (volume > 0 && double.IsFinite(volume)) SpoilRequestedLooseM3 += volume;   // an infinite volume must not reach the request book (I7)
            var touched = new HashSet<int>();
            if (Tiles == null || !(volume >= 1.0) || !double.IsFinite(volume) || !double.IsFinite(cx) || !double.IsFinite(cy)) return new List<int>();   // invariant I7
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
                    NoteFill(tileIdx, cell, tile[cell], q);
                    tile[cell] = (ushort)((q << 1) | 1);
                    touched.Add(tileIdx);
                }
            }
            SpoilLooseM3 += placedLooseM3;
            return EnforceProtectedLines(touched);
        }

        /// <summary> Takes back part of a dump request that the terrain could not place and the caller keeps in its buffer, so the request books count only what is finally dumped </summary>
        public void RetractSpoilRequest(double looseM3)
        {
            if (looseM3 > 0) SpoilRequestedLooseM3 = Math.Max(0.0, SpoilRequestedLooseM3 - looseM3);
        }

        /// <summary>
        /// Deposits <paramref name="volume"/> m3 of loose spoil as an engineered flat-topped dump terrace
        /// capped at <paramref name="targetZ"/> with a <paramref name="tanRepose"/> outer batter slope,
        /// matching real Absetzer Kippenaufbau instead of a pointed cone.
        /// </summary>
        public List<int> DumpTerrace(double cx, double cy, double targetZ, double volume, double tanRepose)
            => DumpTerrace(cx, cy, targetZ, volume, tanRepose, out _);

        /// <summary> half width (m) around a protected belt line where no spoil is dumped: the 6 m corridor of the belt grading plus a margin </summary>
        public const double BeltKeepOutM = 8.0;
        List<(float ax, float ay, float bx, float by)> ProtectedSegmentsNear(double x0, double y0, double x1, double y1)
        {
            List<(float, float, float, float)> res = null;
            foreach (var l in _protectedLines) for (int i = 0; i + 1 < l.Count; ++i) {
                Vector2 a = l[i], b = l[i + 1];
                if (Math.Max(a.X, b.X) < x0 || Math.Min(a.X, b.X) > x1 || Math.Max(a.Y, b.Y) < y0 || Math.Min(a.Y, b.Y) > y1) continue;
                (res ??= new List<(float, float, float, float)>()).Add((a.X, a.Y, b.X, b.Y));
            }
            return res;
        }
        static bool InKeepOut(List<(float ax, float ay, float bx, float by)> segs, double px, double py)
        {
            double r2 = BeltKeepOutM * BeltKeepOutM;
            foreach (var sg in segs) {
                double dx = sg.bx - sg.ax, dy = sg.by - sg.ay, l2 = dx * dx + dy * dy;
                double t = l2 > 1e-9 ? Math.Clamp(((px - sg.ax) * dx + (py - sg.ay) * dy) / l2, 0.0, 1.0) : 0.0;
                double qx = px - (sg.ax + t * dx), qy = py - (sg.ay + t * dy);
                if (qx * qx + qy * qy <= r2) return true;
            }
            return false;
        }

        /// <summary>
        /// Deposits up to <paramref name="volume"/> m3 of loose spoil as an engineered flat-topped dump terrace
        /// capped at <paramref name="targetZ"/> with a <paramref name="tanRepose"/> outer batter slope.
        /// Solves monotonically for the exact fill parameter so <paramref name="placedLooseM3"/> matches
        /// <paramref name="volume"/> (within 16-bit height quantization) whenever void is available, and never overfills.
        /// Any remaining unplaced volume (when the local void below the repose-capped envelope is smaller than
        /// <paramref name="volume"/>) is reported by the caller as a mass-balance deviation.
        /// </summary>
        public List<int> DumpTerrace(double cx, double cy, double targetZ, double volume, double tanRepose, out double placedLooseM3)
        {
            placedLooseM3 = 0;
            if (volume > 0 && double.IsFinite(volume)) SpoilRequestedLooseM3 += volume;   // an infinite volume must not reach the request book (I7)
            var touched = new HashSet<int>();
            if (Tiles == null || !(volume >= 0.5) || !double.IsFinite(volume) || !double.IsFinite(targetZ) || !double.IsFinite(cx) || !double.IsFinite(cy)) return new List<int>();   // invariant I7

            double tanR = Math.Max(0.15, tanRepose);
            double capZ = Math.Min(ZMax, targetZ);
            double span = Math.Max(1.0, ZMax - ZMin);
            double curC = SampleHeight(cx, cy);
            const double rTopMax = 55.0;

            // Probe 8 compass directions to measure the actual downhill pit drop so the repose skirt
            // always lands cleanly on the pit floor instead of being chopped off vertically at rMax.
            double zMinDownhill = curC;
            for (int k = 0; k < 8; ++k) {
                double ang = k * (Math.PI * 0.25);
                double ca = Math.Cos(ang), sa = Math.Sin(ang);
                foreach (double rd in new[] { 25.0, 55.0, 90.0 }) {
                    double px = Math.Clamp(cx + ca * rd, 1.0, WidthMetres - 1.0);
                    double py = Math.Clamp(cy + sa * rd, 1.0, HeightMetres - 1.0);
                    double zh = SampleHeight(px, py);
                    if (zh < zMinDownhill) zMinDownhill = zh;
                }
            }

            double rConeEst = Math.Pow(3.0 * volume / (Math.PI * tanR), 1.0 / 3.0);
            double dropNeeded = Math.Max(6.0, capZ - Math.Min(curC, zMinDownhill));
            double rSkirtNeeded = dropNeeded / tanR;
            double rMax = (curC < capZ - 1.5 && volume < 1500.0 && (curC - zMinDownhill) < 4.0)
                ? Math.Clamp(rConeEst * 2.4 + 10.0, 18.0, 110.0)
                : Math.Clamp(rTopMax + rSkirtNeeded + 10.0, 28.0, 155.0);

            int x0 = Math.Max(0, (int)Math.Floor(cx - rMax - 1)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(cx + rMax + 1));
            int y0 = Math.Max(0, (int)Math.Floor(cy - rMax - 1)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(cy + rMax + 1));
            int nx = x1 - x0 + 1, ny = y1 - y0 + 1;
            if (nx <= 0 || ny <= 0) return new List<int>();

            // Cache active cells (d < rMax && cur < capZ) and track outer-ring minimum height for the zero-cliff boundary cap
            var actX = new List<int>(nx * ny / 2);
            var actY = new List<int>(nx * ny / 2);
            var actCur = new List<double>(nx * ny / 2);
            var actDist = new List<double>(nx * ny / 2);
            double zMinLocal = capZ;
            double zMinBoundary = capZ;
            double[] keepCur = null;   // ground height of the keep-out cells in the box (NaN elsewhere): the heap must fall away to them at the repose angle
            // keep-out: spoil is never dumped onto a belt corridor (invariant I2 at the point of change); what does not fit elsewhere goes back to the caller as unplaced volume
            var keepOut = ProtectedSegmentsNear(x0 - BeltKeepOutM, y0 - BeltKeepOutM, x1 + BeltKeepOutM, y1 + BeltKeepOutM);
            for (int y = y0; y <= y1; ++y) {
                double dy = (y + 0.5) - cy;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; ++x) {
                    double dx = (x + 0.5) - cx;
                    double d = Math.Sqrt(dx * dx + dy * dy);
                    if (d >= rMax) continue;
                    int tx = x / TileSize;
                    ushort[] tile = Tiles[ty * TilesX + tx];
                    if (tile == null) continue;
                    double cur = ZMin + (tile[row * TileSize + (x - tx * TileSize)] >> 1) * (span / 32767.0);
                    if (d >= rMax - 3.0 && cur < zMinBoundary) zMinBoundary = cur;
                    if (cur >= capZ) continue;
                    if (keepOut != null && InKeepOut(keepOut, x + 0.5, y + 0.5)) {
                        if (keepCur == null) { keepCur = new double[nx * ny]; Array.Fill(keepCur, double.NaN); }
                        keepCur[(y - y0) * nx + (x - x0)] = cur;
                        continue;
                    }
                    if (cur < zMinLocal) zMinLocal = cur;
                    actX.Add(x);
                    actY.Add(y);
                    actCur.Add(cur);
                    actDist.Add(d);
                }
            }
            if (actCur.Count == 0) return new List<int>();

            // I10 for made ground at a keep-out: no spoil on a belt corridor, so the heap ends at its edge. Its envelope may not exceed what falls to the ground of the
            // keep-out cells at the repose angle (a chamfer distance transform, its distances overestimated by at most ~8 %, so the slope stays below the repose angle)
            double[] ceil = null;
            if (keepCur != null) {
                ceil = new double[nx * ny];
                for (int i = 0; i < ceil.Length; ++i) ceil[i] = double.IsNaN(keepCur[i]) ? double.PositiveInfinity : keepCur[i];
                double ca = tanR / 1.09, cb = ca * Math.Sqrt(2.0);
                for (int y = 0; y < ny; ++y)
                    for (int x = 0; x < nx; ++x) {
                        int i = y * nx + x; double v = ceil[i];
                        if (x > 0) v = Math.Min(v, ceil[i - 1] + ca);
                        if (y > 0) { v = Math.Min(v, ceil[i - nx] + ca); if (x > 0) v = Math.Min(v, ceil[i - nx - 1] + cb); if (x < nx - 1) v = Math.Min(v, ceil[i - nx + 1] + cb); }
                        ceil[i] = v;
                    }
                for (int y = ny - 1; y >= 0; --y)
                    for (int x = nx - 1; x >= 0; --x) {
                        int i = y * nx + x; double v = ceil[i];
                        if (x < nx - 1) v = Math.Min(v, ceil[i + 1] + ca);
                        if (y < ny - 1) { v = Math.Min(v, ceil[i + nx] + ca); if (x < nx - 1) v = Math.Min(v, ceil[i + nx + 1] + cb); if (x > 0) v = Math.Min(v, ceil[i + nx - 1] + cb); }
                        ceil[i] = v;
                    }
            }
            var actCeil = new double[actCur.Count];
            for (int k = 0; k < actCeil.Length; ++k) actCeil[k] = ceil == null ? double.PositiveInfinity : ceil[(actY[k] - y0) * nx + (actX[k] - x0)];

            double pCone = Math.Max(0.0, capZ - zMinLocal);
            // Zero-cliff invariant: at d = rMax, env(rMax) = zMinLocal + pMax - rMax * tanR <= zMinBoundary so no boundary cell ever forms a vertical drop
            double pBoundaryCap = Math.Max(0.0, (zMinBoundary - zMinLocal) + rMax * tanR);
            double pMax = Math.Min(pCone + rTopMax * tanR, pBoundaryCap);
            if (pMax <= 1e-6) return new List<int>();

            int count = actCur.Count;
            double VolumeAt(double p)
            {
                double sum = 0.0;
                double baseCrown = zMinLocal + p;
                for (int k = 0; k < count; ++k) {
                    double env = baseCrown - actDist[k] * tanR;
                    if (env > capZ) env = capZ;
                    if (env > actCeil[k]) env = actCeil[k];
                    double gain = env - actCur[k];
                    if (gain > 0.0) sum += gain;
                }
                return sum;
            }

            double maxVol = VolumeAt(pMax);
            if (maxVol <= 1e-6) return new List<int>();

            double pBest = pMax;
            if (maxVol > volume) {
                double lo = 0.0, hi = pMax;
                for (int it = 0; it < 16; ++it) {
                    double mid = 0.5 * (lo + hi);
                    if (VolumeAt(mid) < volume) lo = mid; else hi = mid;
                }
                pBest = 0.5 * (lo + hi);
            }

            double finalCrown = zMinLocal + pBest;
            double placed = 0.0;
            for (int k = 0; k < count; ++k) {
                double env = finalCrown - actDist[k] * tanR;
                if (env > capZ) env = capZ;
                if (env > actCeil[k]) env = actCeil[k];
                double cur = actCur[k];
                if (env <= cur) continue;
                int q = Math.Clamp((int)Math.Round((env - ZMin) / span * 32767.0), 0, 32767);
                double stored = ZMin + q * (span / 32767.0);
                if (stored <= cur) continue;
                int x = actX[k], y = actY[k];
                int tx = x / TileSize, ty = y / TileSize;
                int tileIdx = ty * TilesX + tx;
                ushort[] tile = WritableTile(tileIdx);
                int row = TileSize - 1 - (y - ty * TileSize);
                placed += stored - cur;
                NoteFill(tileIdx, row * TileSize + (x - tx * TileSize), tile[row * TileSize + (x - tx * TileSize)], q);
                tile[row * TileSize + (x - tx * TileSize)] = (ushort)((q << 1) | 1);
                touched.Add(tileIdx);
            }
            placedLooseM3 = placed;
            SpoilLooseM3 += placed;
            return EnforceProtectedLines(touched);
        }

        /// <summary> bank m3 cut by access roads and stand planums (<see cref="GradeCorridor"/>); internal earthworks, not part of <see cref="ExcavatedM3"/> and not on the belts </summary>
        public double EarthworkCutM3 { get; private set; }
        /// <summary> Label the callers set while they grade ("belt", "stand", "road", "ramp", "dumpshift"); the books are split by it in <see cref="EarthworkBySource"/>. </summary>
        public string EarthworkTag { get; set; }
        /// <summary> Cut and fill m3 by <see cref="EarthworkTag"/>: where the earthworks come from. </summary>
        public Dictionary<string, (double cut, double fill)> EarthworkBySource { get; } = new Dictionary<string, (double cut, double fill)>();
        /// <summary> m3 filled by access roads and stand planums; the fill is taken from the nearby cuts, so cut and fill are booked as a net volume change of the terrain </summary>
        public double EarthworkFillM3 { get; private set; }

        /// <summary>
        /// Grades a corridor: every cell within <paramref name="halfWidthM"/> of the polyline <paramref name="centre"/> is set to the profile height
        /// <paramref name="zAtVertex"/> (linear between the vertices), and outside it a batter climbs (cut, ground above the level) or descends (fill, ground below it)
        /// with the slopes <paramref name="tanCut"/> / <paramref name="tanFill"/> until it meets the ground. A single vertex grades a disc (a stand planum).
        /// The volumes are booked in <see cref="EarthworkCutM3"/> / <see cref="EarthworkFillM3"/>. Returns the touched tile indices.
        /// </summary>
        public List<int> GradeCorridor(IReadOnlyList<Vector2> centre, IReadOnlyList<double> zAtVertex, double halfWidthM, double tanCut, double tanFill,
            out double cutM3, out double fillM3, double maxBatterM = 90.0)
        {
            if (centre == null || centre.Count == 0 || zAtVertex == null || zAtVertex.Count != centre.Count) {
                cutM3 = 0.0; fillM3 = 0.0;
                return new List<int>();
            }
            return GradeCorridorsJointly(new[] { (centre, zAtVertex) }, halfWidthM, tanCut, tanFill, out cutM3, out fillM3, maxBatterM);
        }

        /// <summary>
        /// Grades multiple corridors in a single Voronoi nearest-centerline pass so an adjacent corridor's
        /// batter slope cannot overwrite another corridor's flat pad. Existing single-corridor behavior of
        /// <see cref="GradeCorridor"/> is unchanged.
        /// </summary>
        public List<int> GradeCorridorsJointly(IReadOnlyList<(IReadOnlyList<Vector2> centre, IReadOnlyList<double> zAtVertex)> corridors,
            double halfWidthM, double tanCut, double tanFill, out double cutM3, out double fillM3, double maxBatterM = 90.0)
        {
            cutM3 = 0.0; fillM3 = 0.0;
            var touched = new HashSet<int>();
            if (Tiles == null || corridors == null || corridors.Count == 0) return new List<int>();
            if (!double.IsFinite(halfWidthM) || !double.IsFinite(tanCut) || !double.IsFinite(tanFill)) return new List<int>();   // invariant I7
            foreach (var (centre, zAtVertex) in corridors) {
                if (centre == null || centre.Count == 0 || zAtVertex == null || zAtVertex.Count != centre.Count) return new List<int>();
                for (int ci = 0; ci < centre.Count; ++ci)
                    if (!double.IsFinite(zAtVertex[ci]) || !float.IsFinite(centre[ci].X) || !float.IsFinite(centre[ci].Y)) return new List<int>();
            }
            double reach = halfWidthM + maxBatterM;
            double span = Math.Max(1.0, ZMax - ZMin);
            double tc = Math.Max(0.05, tanCut), tf = Math.Max(0.05, tanFill);

            // nearest point across all corridor polylines per cell: one pass over each segment's bounding box
            var best = new Dictionary<long, (double d2, double z)>();
            int wMax = (int)WidthMetres - 1, hMax = (int)HeightMetres - 1;
            foreach (var (centre, zAtVertex) in corridors) {
                int nSeg = Math.Max(1, centre.Count - 1);
                for (int i = 0; i < nSeg; ++i) {
                    Vector2 pa = centre[i], pb = centre.Count == 1 ? centre[0] : centre[i + 1];
                    double za = zAtVertex[i], zb = centre.Count == 1 ? za : zAtVertex[i + 1];
                    double ax = pa.X, ay = pa.Y, bx = pb.X - ax, by = pb.Y - ay;
                    double l2 = bx * bx + by * by;
                    int x0 = Math.Max(0, (int)Math.Floor(Math.Min(pa.X, pb.X) - reach)), x1 = Math.Min(wMax, (int)Math.Ceiling(Math.Max(pa.X, pb.X) + reach));
                    int y0 = Math.Max(0, (int)Math.Floor(Math.Min(pa.Y, pb.Y) - reach)), y1 = Math.Min(hMax, (int)Math.Ceiling(Math.Max(pa.Y, pb.Y) + reach));
                    for (int y = y0; y <= y1; ++y) {
                        double py = y + 0.5;
                        for (int x = x0; x <= x1; ++x) {
                            double px = x + 0.5;
                            double t = l2 > 1e-12 ? Math.Clamp(((px - ax) * bx + (py - ay) * by) / l2, 0.0, 1.0) : 0.0;
                            double qx = px - (ax + t * bx), qy = py - (ay + t * by);
                            double d2 = qx * qx + qy * qy;
                            if (d2 > reach * reach) continue;
                            long key = (long)y * 1_000_003L + x;
                            double zc = za + t * (zb - za);
                            if (!best.TryGetValue(key, out var cur0) || d2 < cur0.d2) best[key] = (d2, zc);
                        }
                    }
                }
            }
            foreach (var kv in best) {
                int y = (int)(kv.Key / 1_000_003L), x = (int)(kv.Key % 1_000_003L);
                double d = Math.Sqrt(kv.Value.d2), zc = kv.Value.z;
                int ty = y / TileSize, tx = x / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                int tileIdx = ty * TilesX + tx;
                if (Tiles[tileIdx] == null) continue;
                int cell = row * TileSize + (x - tx * TileSize);
                double cur = ZMin + (Tiles[tileIdx][cell] >> 1) * (span / 32767.0);
                double target;
                if (d <= halfWidthM) target = zc;
                else if (cur > zc) target = Math.Min(cur, zc + (d - halfWidthM) * tc);
                else target = Math.Max(cur, zc - (d - halfWidthM) * tf);
                int q = Math.Clamp((int)Math.Round((target - ZMin) / span * 32767.0), 0, 32767);
                double stored = ZMin + q * (span / 32767.0);
                if (Math.Abs(stored - cur) <= 1e-9) continue;
                ushort[] tile = WritableTile(tileIdx);
                _recording?.Add(tileIdx, cell, tile[cell]);
                if (stored < cur) cutM3 += cur - stored; else fillM3 += stored - cur;
                NoteFill(tileIdx, cell, tile[cell], q);
                tile[cell] = (ushort)((q << 1) | 1);
                touched.Add(tileIdx);
            }
            EarthworkCutM3 += cutM3;
            EarthworkFillM3 += fillM3;
            var tag = EarthworkTag ?? "other";
            EarthworkBySource.TryGetValue(tag, out var acc);
            EarthworkBySource[tag] = (acc.cut + cutM3, acc.fill + fillM3);
            return EnforceProtectedLines(touched);   // stands, roads and ramps can also change the ground under a belt (invariant I2)
        }

        // ---- terrain edits with undo and the original surface (for the cut/fill difference map) ----

        /// <summary> the terrain as it was loaded (copy-on-write clone, constant time); null until <see cref="CaptureOriginal"/> </summary>
        public DgmTileStore Original { get; private set; }

        /// <summary> remember the current terrain as the original surface of the difference map (call once after loading) </summary>
        public void CaptureOriginal() { Original = Clone(); ShownBase = null; }

        /// <summary> the ground the picture takes as already there: <see cref="Original"/> plus the site preparation of a start; null while that is <see cref="Original"/> itself </summary>
        public DgmTileStore ShownBase { get; private set; }
        /// <summary> true while the difference view is shown: <see cref="ComputeDeltaTile"/> then measures from <see cref="Original"/>, site preparation included </summary>
        public bool DeltaFromOriginal { get; set; }

        /// <summary>
        /// Takes every cell that changed since <paramref name="before"/> (a clone taken before the change) into <see cref="ShownBase"/>: stand planums and belt trenches
        /// that exist when operation starts are drawn as ground, not as freshly dug. Heights, volumes and the difference view are not changed. No-op without an original.
        /// </summary>
        public void AdoptAsExisting(DgmTileStore before)
        {
            if (Original == null || before == null) return;
            for (int idx = 0; idx < Tiles.Length; ++idx) {
                ushort[] now = Tiles[idx], then = before.Tiles[idx];
                if (ReferenceEquals(now, then)) continue;
                ShownBase ??= Original.Clone();
                ushort[] shown = ShownBase.WritableTile(idx);
                for (int i = 0; i < now.Length; ++i) {
                    // shift by the start's own change only: what was dug before this start keeps showing as dug
                    int d = (now[i] >> 1) - (then[i] >> 1);
                    if (d != 0) shown[i] = (ushort)((Math.Clamp((shown[i] >> 1) + d, 0, 32767) << 1) | (shown[i] & 1));
                }
            }
        }

        TerrainEdit _recording;
        /// <summary> true while an edit is recording (<see cref="BeginEdit"/> .. <see cref="EndEdit"/>) </summary>
        public bool Recording => _recording != null;

        /// <summary> the books of the earthwork (m3, by source) at one moment; <see cref="RestoreEarthwork"/> puts them back after an edit was undone </summary>
        public (double cut, double fill, Dictionary<string, (double cut, double fill)> bySource) SnapshotEarthwork()
            => (EarthworkCutM3, EarthworkFillM3, new Dictionary<string, (double cut, double fill)>(EarthworkBySource));

        public void RestoreEarthwork((double cut, double fill, Dictionary<string, (double cut, double fill)> bySource) snap)
        {
            EarthworkCutM3 = snap.cut; EarthworkFillM3 = snap.fill;
            EarthworkBySource.Clear();
            foreach (var kv in snap.bySource) EarthworkBySource[kv.Key] = kv.Value;
        }

        /// <summary> start recording the cell writes of the next terrain operations; <see cref="EndEdit"/> returns the undo record </summary>
        public void BeginEdit(string label)
        {
            if (_recording != null) throw new InvalidOperationException("an edit is already recording");
            _recording = new TerrainEdit(this, label) {
                ExcavatedBefore = ExcavatedM3, SpoilBefore = SpoilLooseM3, RemovedBefore = (double[])RemovedByClass.Clone()
            };
        }

        /// <summary> the undo record of the edit since <see cref="BeginEdit"/>; null when no cell changed </summary>
        public TerrainEdit EndEdit()
        {
            var e = _recording;
            _recording = null;
            if (e == null || e.CellCount == 0) return null;
            e.ExcavatedDelta = ExcavatedM3 - e.ExcavatedBefore;
            e.SpoilDelta = SpoilLooseM3 - e.SpoilBefore;
            e.RemovedDelta = new double[RemovedByClass.Length];
            for (int i = 0; i < e.RemovedDelta.Length; ++i) e.RemovedDelta[i] = RemovedByClass[i] - e.RemovedBefore[i];
            e.RemovedBefore = null;
            return e;
        }

        /// <summary>
        /// Undo one edit: puts back the cells it wrote (and only those, so later work elsewhere stays) and takes its volumes off the statistics.
        /// Returns the tiles that changed (for the viewport). The edit must be the latest one over its cells (the history undoes last in, first out).
        /// </summary>
        public List<int> Undo(TerrainEdit e)
        {
            if (e == null || !ReferenceEquals(e.Store, this)) throw new ArgumentException("edit belongs to another store");
            if (e.Undone) return new List<int>();
            var touched = new HashSet<int>();
            for (int i = e.CellCount - 1; i >= 0; --i) {
                ushort[] t = WritableTile(e.Tile[i]);
                t[e.Cell[i]] = e.Old[i];
                if (LowestRaw(e.Tile[i], e.Cell[i]) != e.OldLowest[i]) SetLowest(e.Tile[i], e.Cell[i], e.OldLowest[i]);
                touched.Add(e.Tile[i]);
            }
            ExcavatedM3 -= e.ExcavatedDelta;
            SpoilLooseM3 -= e.SpoilDelta;
            for (int i = 0; i < RemovedByClass.Length; ++i) RemovedByClass[i] -= e.RemovedDelta[i];
            e.Undone = true;
            return EnforceProtectedLines(touched);   // invariant I2: restoring old ground beside a belt that has been moved since must not leave it above its limit
        }

        /// <summary>
        /// Fills <paramref name="dst"/> (TileSize^2, same layout as the tile) with the height change since <see cref="Original"/> (or <see cref="ShownBase"/>) in quantisation steps
        /// (current minus original; one step is (ZMax - ZMin) / 32767 m). Returns false and leaves zeros when the tile is untouched.
        /// </summary>
        public bool ComputeDeltaTile(int idx, short[] dst)
        {
            Array.Clear(dst, 0, dst.Length);
            DgmTileStore baseline = DeltaFromOriginal || ShownBase == null ? Original : ShownBase;
            if (baseline == null || ReferenceEquals(Tiles[idx], baseline.Tiles[idx])) return false;
            ushort[] cur = Tiles[idx], org = baseline.Tiles[idx];
            bool any = false;
            for (int i = 0; i < cur.Length; ++i) {
                int d = (cur[i] >> 1) - (org[i] >> 1);
                if (d != 0) { dst[i] = (short)d; any = true; }
            }
            return any;
        }

        /// <summary> height difference (m) below which a design cell counts as equal to the design terrain </summary>
        public const double DesignTerrainEps = 0.01;

        /// <summary>
        /// Sets the cells whose centre lies inside <paramref name="polygon"/> (XY, metres) to the level <paramref name="z"/>: a pit floor or a dump platform
        /// (the region inside the toe of a TerrainSlopeDesign is the caller's design, so the design's surface does not contain it).
        /// <paramref name="mode"/> -1 only lowers (cut), +1 only raises (fill), 0 sets exactly. Books the volumes like <see cref="ApplyCertifiedTin"/>.
        /// </summary>
        public List<int> ApplyPlatform(IReadOnlyList<Vector2> polygon, double z, int mode, out double removedM3, out double filledM3)
        {
            removedM3 = 0.0; filledM3 = 0.0;
            var touched = new HashSet<int>();
            if (Tiles == null || polygon == null || polygon.Count < 3) return new List<int>();
            double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
            foreach (var p in polygon) { minX = Math.Min(minX, p.X); maxX = Math.Max(maxX, p.X); minY = Math.Min(minY, p.Y); maxY = Math.Max(maxY, p.Y); }
            int x0 = Math.Max(0, (int)Math.Floor(minX)), x1 = Math.Min((int)WidthMetres - 1, (int)Math.Ceiling(maxX));
            int y0 = Math.Max(0, (int)Math.Floor(minY)), y1 = Math.Min((int)HeightMetres - 1, (int)Math.Ceiling(maxY));
            double span = Math.Max(1.0, ZMax - ZMin);
            z = Math.Clamp(z, ZMin + 0.5, ZMax - 0.5);
            ushort q = (ushort)((Math.Clamp((int)Math.Round((z - ZMin) / span * 32767.0), 0, 32767) << 1) | 1);
            double zq = ZMin + (q >> 1) * (span / 32767.0);
            int n = polygon.Count;
            for (int y = y0; y <= y1; ++y) {
                double py = y + 0.5;
                int ty = y / TileSize;
                int row = TileSize - 1 - (y - ty * TileSize);
                for (int x = x0; x <= x1; ++x) {
                    double px = x + 0.5;
                    bool inside = false;
                    for (int i = 0, j = n - 1; i < n; j = i++) {
                        Vector2 a = polygon[i], b = polygon[j];
                        if ((a.Y > py) != (b.Y > py) && px < (b.X - a.X) * (py - a.Y) / (b.Y - a.Y) + a.X) inside = !inside;
                    }
                    if (!inside) continue;
                    int tx = x / TileSize;
                    int tileIdx = ty * TilesX + tx;
                    int cell = row * TileSize + (x - tx * TileSize);
                    double cur = ZMin + (Tiles[tileIdx][cell] >> 1) * (span / 32767.0);
                    if (mode < 0 && zq >= cur) continue;
                    if (mode > 0 && zq <= cur) continue;
                    if (Math.Abs(zq - cur) <= 0.02) continue;
                    ushort[] tile = WritableTile(tileIdx);
                    _recording?.Add(tileIdx, cell, tile[cell]);
                    if (zq < cur) { removedM3 += cur - zq; AddToClasses(px, py, cur, zq); } else filledM3 += zq - cur;
                    NoteFill(tileIdx, cell, tile[cell], q >> 1);
                    tile[cell] = q;
                    touched.Add(tileIdx);
                }
            }
            ExcavatedM3 += removedM3;
            SpoilLooseM3 += filledM3;
            return EnforceProtectedLines(touched);
        }

        /// <summary>
        /// Samples heights from a certified <c>geometry3Sharp</c> TIN (e.g. <c>TerrainSlopeDesign.Composite</c>)
        /// over its XY footprint using <see cref="TriangleQuadtree2d"/>, updating 1 m grid cells, stratum cut accounting,
        /// and spoil fill volumes. Optionally merges a bench/berm shell (<paramref name="extraShell"/>) using min (cut) or max (fill).
        /// With <paramref name="designTerrain"/> (the TIN the design was made on) the TIN is only the surface of the design, not of the ground:
        /// a cell where the design lies below that TIN is cut (the lower of the DEM and the design stays), where it lies above it is filled (the higher stays),
        /// and where it equals it the 1 m DEM is left alone. So <paramref name="composite"/> may be just the replaced patch (CompositeKinds.Replacement)
        /// and a mixed (Auto) design cuts and fills in one apply.
        /// </summary>
        public List<int> ApplyCertifiedTin(DMesh3 composite, out double removedM3, out double filledM3, DMesh3 extraShell = null, bool isCut = true, DMesh3 designTerrain = null)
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

            TriangleQuadtree2d refQt = null;
            if (designTerrain != null && designTerrain.TriangleCount > 0) {
                var rTris = new Triangle3d[designTerrain.TriangleCount];
                int ri = 0;
                foreach (int tid in designTerrain.TriangleIndices()) {
                    designTerrain.GetTriVertices(tid, ref a, ref b, ref c);
                    rTris[ri++] = new Triangle3d(a, b, c);
                }
                refQt = TriangleQuadtree2d.Over(rTris, parallelBuild: false);
            }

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
                    if (refQt != null && refQt.TryGetHeight(pt, out double rh, tolerance: 0.0)) {
                        if (nh < rh - DesignTerrainEps) nh = Math.Min(nh, cur);
                        else if (nh > rh + DesignTerrainEps) nh = Math.Max(nh, cur);
                        else continue;
                    }
                    if (Math.Abs(nh - cur) <= 0.02) continue;

                    ushort[] tile = WritableTile(tileIdx);
                    _recording?.Add(tileIdx, cell, tile[cell]);
                    if (nh < cur) {
                        removedM3 += cur - nh;
                        AddToClasses(px, py, cur, nh);
                    } else {
                        filledM3 += nh - cur;
                    }
                    int stored = Math.Clamp((int)Math.Round((nh - ZMin) / span * 32767.0), 0, 32767);
                    NoteFill(tileIdx, cell, tile[cell], stored);
                    tile[cell] = (ushort)((stored << 1) | 1);
                    touched.Add(tileIdx);
                }
            }

            ExcavatedM3 += removedM3;
            RemovedWithoutBeltM3 += removedM3;
            SpoilLooseM3 += filledM3;
            return EnforceProtectedLines(touched);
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

        public static async Task<DgmTileStore> DownloadHambach1mAsync(int tilesKm, Action<string> progress = null, int centreEastingKm = 324, int centreNorthingKm = 5642)
        {
            // the centre defaults to the Hambach pit; another pit (a second terrain block for checks) is a different centre, with its own cache file
            int e0 = centreEastingKm - tilesKm / 2, n0 = centreNorthingKm - tilesKm / 2;
            string cacheDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "nrw_dgm1");
            Directory.CreateDirectory(cacheDir);

            // 1. packed cache of the whole block: no GeoTIFF decoding, no network, a few seconds from disk
            string packedPath = Path.Combine(cacheDir, (centreEastingKm == 324 && centreNorthingKm == 5642 ? $"hambach_{tilesKm}km_packed_v2.g3dgm" : $"block_{centreEastingKm}_{centreNorthingKm}_{tilesKm}km_packed_v2.g3dgm"));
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

    /// <summary>
    /// The cells one terrain edit wrote (tile, cell, old raw value) and the volumes it booked, so that the edit can be undone
    /// (<see cref="DgmTileStore.Undo"/>) without touching what was done elsewhere afterwards.
    /// </summary>
    public sealed class TerrainEdit
    {
        public DgmTileStore Store { get; }
        public string Label { get; }
        internal int[] Tile = new int[1024];
        internal int[] Cell = new int[1024];
        internal ushort[] Old = new ushort[1024];
        internal ushort[] OldLowest = new ushort[1024];
        public int CellCount { get; private set; }
        public bool Undone { get; internal set; }
        internal double ExcavatedBefore, SpoilBefore, ExcavatedDelta, SpoilDelta;
        internal double[] RemovedBefore, RemovedDelta;

        internal TerrainEdit(DgmTileStore store, string label) { Store = store; Label = label ?? ""; }

        internal void Add(int tile, int cell, ushort old)
        {
            if (CellCount == Tile.Length) {
                Array.Resize(ref Tile, CellCount * 2);
                Array.Resize(ref Cell, CellCount * 2);
                Array.Resize(ref Old, CellCount * 2);
                Array.Resize(ref OldLowest, CellCount * 2);
            }
            Tile[CellCount] = tile; Cell[CellCount] = cell; Old[CellCount] = old; OldLowest[CellCount] = Store.LowestRaw(tile, cell);
            ++CellCount;
        }
    }

    /// <summary> Last-in-first-out undo of terrain edits (bounded). </summary>
    public sealed class TerrainEditHistory
    {
        readonly List<TerrainEdit> _edits = new List<TerrainEdit>();
        public int Capacity { get; }
        public TerrainEditHistory(int capacity = 16) { Capacity = Math.Max(1, capacity); }
        public int Count => _edits.Count;
        public string TopLabel => _edits.Count > 0 ? _edits[_edits.Count - 1].Label : null;

        public void Push(TerrainEdit e)
        {
            if (e == null) return;
            _edits.Add(e);
            if (_edits.Count > Capacity) _edits.RemoveAt(0);
        }

        public void Clear() => _edits.Clear();

        /// <summary> undoes the latest edit; the changed tiles, or null when there is nothing to undo </summary>
        public List<int> UndoLast(DgmTileStore store, out string label)
        {
            label = null;
            while (_edits.Count > 0) {
                var e = _edits[_edits.Count - 1];
                _edits.RemoveAt(_edits.Count - 1);
                if (!ReferenceEquals(e.Store, store)) continue;   // an edit of a terrain that was replaced
                label = e.Label;
                return store.Undo(e);
            }
            return null;
        }
    }

    /// <summary> What <see cref="TerrainBake.Bake"/> did: the changed tiles (for the viewport), the volumes and the undo record. </summary>
    public sealed class BakeResult
    {
        public List<int> Tiles = new List<int>();
        public double RemovedM3, FilledM3;
        /// <summary> the part of the volumes that is the floor / platform inside the toe </summary>
        public double FloorRemovedM3, FloorFilledM3;
        /// <summary> null when no cell changed </summary>
        public TerrainEdit Edit;
        /// <summary> one line for the user; says so when the bake changed nothing </summary>
        public string Summary() => Edit == null || Tiles.Count == 0
            ? "Nothing changed: the terrain already matches the design."
            : $"Baked into the 1 m DEM: excavated {RemovedM3:N0} m³ (floor {FloorRemovedM3:N0}), filled {FilledM3:N0} m³ (platform {FloorFilledM3:N0}). Undo is available.";
    }

    /// <summary> Geometry helpers of baking a certified design into the DEM (no DirectX). </summary>
    public static class TerrainBake
    {
        /// <summary> test hook (per thread): behave as if <see cref="JoinReplacement"/> returned null </summary>
        [ThreadStatic] internal static bool ForceJoinFailure;

        /// <summary>
        /// Bakes a certified design into the 1 m DEM: a single-stage design writes only its patch (CompositeKinds.Replacement) against the TIN it was made on
        /// (cut where it is below, fill where it is above, the DEM elsewhere untouched); a multi-bench design writes its composite. Returns the undo record.
        /// </summary>
        public static BakeResult Bake(DgmTileStore store, CertifiedSlopeReport rep, string label = "certified slope")
        {
            var res = new BakeResult();
            if (store == null || rep == null || !rep.Ok || rep.CompositeTin == null) return res;
            store.BeginEdit(label);
            try {
                if (rep.PatchTin != null && rep.BaseTin != null) {
                    res.Tiles = store.ApplyCertifiedTin(rep.PatchTin, out res.RemovedM3, out res.FilledM3, designTerrain: rep.BaseTin);
                    // the region inside the toe is not part of the design: the floor (cut), the platform (fill) or both (mixed)
                    var floor = store.ApplyPlatform(rep.ToePolygon, rep.ToeZ, rep.IsMixed ? 0 : (rep.IsCut ? -1 : 1), out double fr, out double ff);
                    res.RemovedM3 += fr; res.FilledM3 += ff;
                    res.FloorRemovedM3 = fr; res.FloorFilledM3 = ff;
                    foreach (int t in floor) if (!res.Tiles.Contains(t)) res.Tiles.Add(t);
                } else
                    res.Tiles = store.ApplyCertifiedTin(rep.CompositeTin, out res.RemovedM3, out res.FilledM3, rep.ShellTin, rep.IsCut);
            } finally {
                res.Edit = store.EndEdit();
            }
            return res;
        }

        /// <summary>
        /// The full composite of a <c>CompositeKinds.Replacement</c> design: the terrain triangles that were not replaced plus the replacement,
        /// joined at the vertices <paramref name="terrainCompositeVertices"/> names. Null when the join is not a manifold mesh (the caller then
        /// builds the design with CompositeKinds.Full).
        /// </summary>
        public static DMesh3 JoinReplacement(DMesh3 terrain, DMesh3 replacement, IReadOnlyCollection<int> replacedTerrainTriangles, int[] terrainCompositeVertices)
        {
            if (terrain == null || replacement == null || terrainCompositeVertices == null) return null;
            var res = new DMesh3();
            var rmap = new Dictionary<int, int>();
            foreach (int v in replacement.VertexIndices()) rmap[v] = res.AppendVertex(replacement.GetVertex(v));
            var tmap = new int[terrain.MaxVertexID];
            Array.Fill(tmap, -1);
            var replaced = new HashSet<int>(replacedTerrainTriangles);
            int Map(int v)
            {
                if (tmap[v] >= 0) return tmap[v];
                int cv = v < terrainCompositeVertices.Length ? terrainCompositeVertices[v] : -1;
                return tmap[v] = cv >= 0 ? rmap[cv] : res.AppendVertex(terrain.GetVertex(v));
            }
            foreach (int t in terrain.TriangleIndices()) {
                if (replaced.Contains(t)) continue;
                Index3i tv = terrain.GetTriangle(t);
                if (res.AppendTriangle(Map(tv.a), Map(tv.b), Map(tv.c)) < 0) return null;
            }
            foreach (int t in replacement.TriangleIndices()) {
                Index3i tv = replacement.GetTriangle(t);
                if (res.AppendTriangle(rmap[tv.a], rmap[tv.b], rmap[tv.c]) < 0) return null;
            }
            return res;
        }
    }

    /// <summary>
    /// The lowest the ground has been, so that material filled back into a dug hole can be told from the ground that was never moved.
    /// Kept per cell, and only where ground was raised: digging needs no record, the current height says it.
    /// </summary>
    public sealed partial class DgmTileStore
    {
        const ushort NoLowest = ushort.MaxValue;
        ushort[][] _lowest;        // per tile, in quantisation steps; null = no cell of the tile was ever raised
        bool[] _lowestShared;      // copy on write, as for the heights

        /// <summary> call where a cell is raised from <paramref name="old"/> (a tile value) to <paramref name="q"/> steps </summary>
        void NoteFill(int tileIdx, int cell, ushort old, int q)
        {
            int before = old >> 1;
            if (q > before && before < LowestRaw(tileIdx, cell)) SetLowest(tileIdx, cell, (ushort)before);
        }

        internal ushort LowestRaw(int tileIdx, int cell) => _lowest?[tileIdx] is ushort[] t ? t[cell] : NoLowest;

        void SetLowest(int tileIdx, int cell, ushort value)
        {
            if (_lowest == null) { _lowest = new ushort[Tiles.Length][]; _lowestShared = new bool[Tiles.Length]; }
            if (_lowest[tileIdx] == null) {
                _lowest[tileIdx] = new ushort[TileSize * TileSize];
                Array.Fill(_lowest[tileIdx], NoLowest);
                _lowestShared[tileIdx] = false;
            } else if (_lowestShared[tileIdx]) {
                _lowest[tileIdx] = (ushort[])_lowest[tileIdx].Clone();
                _lowestShared[tileIdx] = false;
            }
            _lowest[tileIdx][cell] = value;
        }

        /// <summary> gives <paramref name="copy"/> the same records; both copy a tile before they next write it </summary>
        void ShareLowestWith(DgmTileStore copy)
        {
            if (_lowest == null) return;
            copy._lowest = (ushort[][])_lowest.Clone();
            Array.Fill(_lowestShared, true);
            copy._lowestShared = (bool[])_lowestShared.Clone();
        }

        /// <summary>
        /// Height up to which the ground at x, y was never moved: per cell the lowest of the ground now, of the ground before anything was filled on it, and of
        /// <paramref name="original"/> (the terrain as loaded, may be null); bilinear like <see cref="SampleHeight"/>. Everything above is fill.
        /// </summary>
        public float SampleUnmovedHeight(double x, double y, DgmTileStore original)
        {
            if (Tiles == null || TilesX == 0) return 0f;
            double fx = x - 0.5, fy = y - 0.5;
            int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
            double tx = fx - ix, ty = fy - iy;
            double Unmoved(int gx, int gy)
            {
                gx = Math.Clamp(gx, 0, TilesX * TileSize - 1);
                gy = Math.Clamp(gy, 0, TilesY * TileSize - 1);
                int tile = gy / TileSize * TilesX + gx / TileSize, cell = (TileSize - 1 - gy % TileSize) * TileSize + gx % TileSize;
                int q = Math.Min(Tiles[tile][cell] >> 1, LowestRaw(tile, cell));
                double z = ZMin + q * ((ZMax - ZMin) / 32767.0);
                return original != null ? Math.Min(z, original.Texel(gx, gy)) : z;
            }
            double a = Unmoved(ix, iy), b = Unmoved(ix + 1, iy), c = Unmoved(ix, iy + 1), d = Unmoved(ix + 1, iy + 1);
            return (float)((a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty);
        }
    }
}
