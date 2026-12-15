using System;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> TEMPORARY probe (#2665, branch claude/probe-winding-platform, never merged): which step of the plain solidify gives another verdict on Windows than on Linux for scene 4 of the seeded thin-box sweep. Fails on purpose so that the log shows the numbers. </summary>
    public class CoreMathWindingPlatformProbe
    {
        static DMesh3 Box(Vector3d c, Vector3d h, Quaterniond q)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, h) }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) m.SetVertex(v, q * m.GetVertex(v) + c);
            return m;
        }
        static DMesh3 Scene(int index)
        {
            var rng = new Random(7);
            DMesh3 m = null;
            for (int it = 0; it <= index; it++) {
                m = new DMesh3();
                int k = 2 + rng.Next(4);
                double cellw = 2.0 / 64;
                for (int i = 0; i < k; i++) {
                    double t = cellw * (0.15 + rng.NextDouble() * 1.2) / 2;
                    var q = new Quaterniond(new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized, rng.NextDouble() * 360);
                    var c = new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5) * (i * 1.5);
                    MeshEditor.Append(m, Box(c, new Vector3d(0.5 + rng.NextDouble() * 0.5, 0.5 + rng.NextDouble() * 0.5, t), q));
                }
            }
            return m;
        }
        static string Hash(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); foreach (double d in new[] { p.x, p.y, p.z }) { h ^= (ulong)BitConverter.DoubleToInt64Bits(d); h *= 1099511628211UL; } }
            return $"tris={m.TriangleCount} verts={m.VertexCount} hash={h:x16}";
        }

        [Fact]
        public void Probe()
        {
            var sb = new StringBuilder();
            foreach (int index in new[] { 4, 86 }) {
                DMesh3 scene = Scene(index);
                sb.AppendLine($"scene {index}: input {Hash(scene)}");
                foreach (var (name, cleanup, reduce) in new[] { ("raw", false, 0.0), ("cleanup", true, 0.0), ("reduce", false, 0.05), ("both", true, 0.05) }) {
                    var s = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 64, CleanupResult = cleanup, ReduceTolerance = reduce, RetryOnSelfIntersections = false };
                    bool ok = s.Compute();
                    sb.AppendLine($"  {name}: ok={ok} {(ok ? Hash(s.Result) : "")} si={(ok ? MeshRepairMetrics.SelfIntersections(s.Result) : -1)} cell={s.UsedCellSize:R} nonmanifold={s.NonManifoldTriangles}");
                }
            }
            Assert.True(false, "PROBE\n" + sb);
        }
    }
}
