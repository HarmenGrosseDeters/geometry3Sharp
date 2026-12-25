using System.Diagnostics;
using System.Text;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class DigParams
    {
        public string Mode = "tunnel";          // tunnel: overlapping pipe segments along a wiggling path; blobs: spheres at dyadic positions
        public int Digs = 48;
        public int Sides = 12;                  // cutter cross-section n-gon (tunnel) or sphere resolution (blobs)
        public string Engine = "boolean";       // boolean: ExactMeshBoolean; pipeline: SolidBooleanPipeline
    }

    /// <summary>
    /// Upper-bound spike for the tunnel digger game idea (docs/internal/design/TUNNEL_DIGGER_GAME.md): one exact Boolean difference per
    /// dig on a growing mesh, timed per dig, with a hash chain over the result bits. Same code natively and in the browser,
    /// so that latency per dig and bit identity can be compared (e2e/cases.json, case demo "dig").
    /// </summary>
    public static class DigSpike
    {
        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<DigParams>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new DigParams();
            if (p.Digs < 4)
                return "dig: Digs must be at least 4";
            DMesh3 world = Shapes.Box(Vector3d.Zero, new Vector3d(6.5, 2, 2), 2);
            var ms = new List<long>();
            var tris = new List<int>();
            ulong chain = 14695981039346656037UL;
            uint rng = 12345;
            double y = 0, z = 0;
            int failed = 0;
            string firstFail = "";
            var total = Stopwatch.StartNew();
            for (int i = 0; i < p.Digs; ++i) {
                rng = rng * 1664525u + 1013904223u;
                int dy = (int)((rng >> 16) % 3) - 1;
                rng = rng * 1664525u + 1013904223u;
                int dz = (int)((rng >> 16) % 3) - 1;
                y = Math.Max(-1.0, Math.Min(1.0, y + dy * 0.0625));
                z = Math.Max(-1.0, Math.Min(1.0, z + dz * 0.0625));
                DMesh3 cutter;
                if (p.Mode == "blobs") {
                    double cx = -5.0 + 10.0 * ((rng >> 8) % 1024) / 1024.0;
                    cutter = Shapes.Sphere(new Vector3d(Math.Round(cx * 64) / 64, y * 1.5, z * 1.5), 0.5, p.Sides);
                } else {
                    // pipe segment along +x: a prism along z, rotated by the cyclic axis permutation (x,y,z) -> (z,x,y) (no mirroring)
                    double x0 = -6.6 + 0.25 * i;
                    cutter = ComplexShapes.PrismZ(0, 0, 0.5, p.Sides, 0, 0.5);
                    Shapes.Transform(cutter, v => new Vector3d(v.z + x0, v.x + y, v.y + z));
                }
                var sw = Stopwatch.StartNew();
                DMesh3 result = null;
                string err = null;
                if (p.Engine == "pipeline") {
                    var pipe = new SolidBooleanPipeline(world, cutter, ExactMeshBoolean.Operations.Difference);
                    if (pipe.Compute()) result = pipe.Result; else err = pipe.Status + " " + pipe.Error;
                } else {
                    var eb = new ExactMeshBoolean(world, cutter, ExactMeshBoolean.Operations.Difference);
                    if (eb.Compute()) result = eb.Result; else err = eb.Status + " " + eb.Error;
                }
                ms.Add(sw.ElapsedMilliseconds);
                if (result == null) {
                    if (failed++ == 0) firstFail = $"dig {i}: {err}";
                    tris.Add(world.TriangleCount);
                    continue;
                }
                world = result;
                tris.Add(world.TriangleCount);
                foreach (int vid in world.VertexIndices()) {
                    Vector3d v = world.GetVertex(vid);
                    foreach (double d in new[] { v.x, v.y, v.z }) { chain ^= (ulong)BitConverter.DoubleToInt64Bits(d); chain *= 1099511628211UL; }
                }
            }
            long totalMs = total.ElapsedMilliseconds;
            var sorted = ms.OrderBy(x => x).ToList();
            var sb = new StringBuilder();
            sb.Append($"dig {p.Mode}/{p.Engine} n={p.Digs} sides={p.Sides} | total={totalMs} ms median={sorted[sorted.Count / 2]} p95={sorted[Math.Min(sorted.Count - 1, sorted.Count * 95 / 100)]} max={sorted[sorted.Count - 1]}");
            sb.Append($" | failed={failed}").Append(firstFail.Length > 0 ? " (" + firstFail + ")" : "");
            MeshCheck chk = MeshCheck.Of(world, false);
            sb.Append($" | tris end={world.TriangleCount} at25/50/75%={tris[p.Digs / 4]}/{tris[p.Digs / 2]}/{tris[p.Digs * 3 / 4]}");
            sb.Append($" | closed={chk.Closed} windingClosed={chk.WindingClosed} manifold={chk.Manifold} components={chk.Components} vol={chk.Volume:G10} | chain={chain:x16} out={Shapes.Hash(world)}");
            sb.Append(" | ms/dig=").Append(string.Join(",", ms));
            return sb.ToString();
        }
    }
}
