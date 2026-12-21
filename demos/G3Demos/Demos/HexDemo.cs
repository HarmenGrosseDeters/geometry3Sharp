using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class HexParams
    {
        public string Scene = "cube4";     // cube3 | cube4 | cube5 | slab
        public double Tangle = 0.6;        // interior vertices are moved by up to this fraction of a cell (pseudo-random, fixed seed)
        public double CutHeight = 1.0;     // cutaway: hexes with a center below this fraction of the height are drawn
    }

    /// <summary>
    /// VolumetricMeshUntangler and HexMeshQuality on a hexahedral grid whose interior vertices are shaken until hexes invert.
    /// The boundary is pinned; the untangler moves the interior until every hex passes the exact validity test, and the
    /// Verdict scaled Jacobian statistics show the quality before and after.
    /// </summary>
    public static class HexDemo
    {
        static int Mix(int x)
        {
            unchecked {
                uint h = (uint)x * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; h *= 3266489917u; h ^= h >> 16;
                return (int)(h & 0x7fffffff);
            }
        }
        static double Rand(int a) => (Mix(a) % 2000001) / 1000000.0 - 1.0;   // [-1, 1], integer arithmetic only: the same bits in the browser

        static (int nx, int ny, int nz) Dims(string scene) => scene switch { "cube3" => (3, 3, 3), "cube5" => (5, 5, 5), "slab" => (6, 6, 2), _ => (4, 4, 4) };

        public static DemoResult Compute(HexParams p)
        {
            var (nx, ny, nz) = Dims(p.Scene);
            int Id(int i, int j, int k) => (k * (ny + 1) + j) * (nx + 1) + i;
            double h = 1.0 / Math.Max(nx, Math.Max(ny, nz));
            var rest = new List<Vector3d>(); var pinned = new List<bool>();
            double amp = Math.Max(0.05, Math.Min(0.95, p.Tangle)) * h;
            for (int k = 0; k <= nz; k++) for (int j = 0; j <= ny; j++) for (int i = 0; i <= nx; i++) {
                var v = new Vector3d(i * h - 0.5 * nx * h, j * h - 0.5 * ny * h, k * h - 0.5 * nz * h);
                bool boundary = i == 0 || j == 0 || k == 0 || i == nx || j == ny || k == nz;
                int vid = Id(i, j, k);
                if (!boundary) v += new Vector3d(Rand(vid * 3 + 1), Rand(vid * 3 + 2), Rand(vid * 3 + 3)) * amp;
                rest.Add(v); pinned.Add(boundary);
            }
            var hexes = new List<int[]>();
            for (int k = 0; k < nz; k++) for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
                hexes.Add(new[] { Id(i, j, k), Id(i + 1, j, k), Id(i + 1, j + 1, k), Id(i, j + 1, k), Id(i, j, k + 1), Id(i + 1, j, k + 1), Id(i + 1, j + 1, k + 1), Id(i, j + 1, k + 1) });

            HexQualityStatistics before = HexMeshQuality.Measure(rest, hexes);
            var op = new VolumetricMeshUntangler(rest, hexes) { PinnedVertices = pinned, EnableParallel = false };
            var sw = Stopwatch.StartNew();
            VolumetricUntangleResult r = op.Compute();
            sw.Stop();
            var result = new DemoResult { FitKey = "hex:" + p.Scene, InputHash = "" };
            var g = new StatusGroup("VolumetricMeshUntangler");
            g.Check("Status", r.Ok, "Success", $"{r.Status}: {r.Error}");
            g.Add("hexes / vertices", $"{hexes.Count} / {rest.Count}");
            g.Add("tangle (cell fractions)", p.Tangle.ToString("F2", CultureInfo.InvariantCulture));
            g.Add("invalid hexes before", before.Invalid.ToString(), before.Invalid > 0 ? RowState.Warn : RowState.Info);
            g.Add("stages / sweeps", $"{r.StagesUsed} / {r.SweepsUsed}");
            g.Add("time", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            if (r.Vertices == null) {
                result.Headline = $"Untangle: {r.Status}: {r.Error}";
                result.HeadlineState = RowState.Bad;
                return result;
            }
            HexQualityStatistics after = HexMeshQuality.Measure(r.Vertices, hexes);
            string reason = HexMeshQuality.NotValidReason(r.Vertices, hexes);
            bool pinnedKept = true;
            for (int v = 0; v < rest.Count; v++) if (pinned[v] && (r.Vertices[v].x != rest[v].x || r.Vertices[v].y != rest[v].y || r.Vertices[v].z != rest[v].z)) { pinnedKept = false; break; }
            var q = new StatusGroup("HexMeshQuality (before / after)");
            q.Check("invalid hexes after (exact test)", after.Invalid == 0, "0", after.Invalid.ToString());
            q.Check("NotValidReason", reason == null, "null (valid)", reason ?? "");
            q.Check("boundary vertices unchanged", pinnedKept, "yes", "NO");
            q.Add("min scaled Jacobian (-1: an invalid hex)", $"{MeshCheck.F(before.MinScaledJacobian)} -> {MeshCheck.F(after.MinScaledJacobian)}");
            q.Add("mean scaled Jacobian", $"{MeshCheck.F(before.AverageScaledJacobian)} -> {MeshCheck.F(after.AverageScaledJacobian)}");
            double vrel = Math.Abs(after.TotalVolume - 1.0 * nx * ny * nz * h * h * h) / (nx * ny * nz * h * h * h);
            q.Add("total volume vs the cube grid", $"{MeshCheck.F(after.TotalVolume)} (rel. {vrel:E2}; the pinned boundary fixes the volume up to the 5-tetrahedron decomposition of warped hexes, tolerance 1e-3)", vrel < 1e-3 ? RowState.Good : RowState.Bad);
            result.Groups.Add(q);

            double top = -0.5 * nz * h + Math.Max(0.1, Math.Min(1.0, p.CutHeight)) * nz * h;
            DMesh3 Build(IReadOnlyList<Vector3d> pos, double dx, Func<int, double> quality, out List<double> qs)
            {
                var m = new DMesh3(); qs = new List<double>();
                for (int hid = 0; hid < hexes.Count; hid++) {
                    int[] hx = hexes[hid];
                    double cz = 0; foreach (int vi in hx) cz += pos[vi].z / 8;
                    if (cz > top) continue;
                    var ids = new int[8];
                    for (int c = 0; c < 8; c++) ids[c] = m.AppendVertex(pos[hx[c]] + new Vector3d(dx, 0, 0));
                    double sj = quality(hid);
                    foreach (var f in new[] { new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 }, new[] { 1, 2, 6, 5 }, new[] { 2, 3, 7, 6 }, new[] { 3, 0, 4, 7 } }) {
                        m.AppendTriangle(ids[f[0]], ids[f[1]], ids[f[2]]); qs.Add(sj);
                        m.AppendTriangle(ids[f[0]], ids[f[2]], ids[f[3]]); qs.Add(sj);
                    }
                }
                return m;
            }
            double SJ(IReadOnlyList<Vector3d> pos, int hid)
            {
                var hx = hexes[hid];
                var one = HexMeshQuality.Measure(pos, new List<int[]> { hx });
                return one.Invalid > 0 ? -1 : one.MinScaledJacobian;
            }
            (float, float, float) Col(double sj) => sj <= 0 ? (0.9f, 0.1f, 0.1f) : ColorMap.Viridis(Math.Min(1, sj));
            DMesh3 mb = Build(rest, -1.4, hid => SJ(rest, hid), out var qb);
            DMesh3 ma = Build(r.Vertices, 0.0, hid => SJ(r.Vertices, hid), out var qa);
            result.Meshes.Add(RenderMesh.OfFaceColored(mb, tid => Col(qb[tid]), 1, 1, true));
            result.Meshes.Add(RenderMesh.OfFaceColored(ma, tid => Col(qa[tid]), 1, 1, true));
            result.ColorLegend = "Left: the tangled grid; right: after untangling. Colour: scaled Jacobian of the hex (viridis, 1 = perfect cube); red: inverted hex. The cutaway slider hides the upper hexes.";
            bool good = r.Ok && after.Invalid == 0 && reason == null && pinnedKept && vrel < 1e-3;
            result.Headline = good && before.Invalid == 0 ? "Nothing to untangle at this tangle (0 invalid hexes before): raise the tangle" : good ? $"Untangled: {before.Invalid} invalid hexes -> 0, min scaled Jacobian {MeshCheck.F(before.MinScaledJacobian)} -> {MeshCheck.F(after.MinScaledJacobian)}" : $"Untangle: {r.Status}, {after.Invalid} invalid hexes left";
            result.HeadlineState = !good ? RowState.Bad : before.Invalid == 0 ? RowState.Warn : RowState.Good;
            return result;
        }
    }
}
