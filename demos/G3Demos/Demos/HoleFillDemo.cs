using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class HoleFillParams
    {
        public string Scene = "sphere";   // sphere | torus | box | sphere-big
        public string Method = "auto";    // minimal | liepa | biharmonic | smoothed | auto
        public double Size = 0.15;        // hole radius as a fraction of the model size
    }

    /// <summary>
    /// The hole fillers side by side (MinimalHoleFill, LiepaHoleFill, BiharmonicHoleFill, SmoothedHoleFill, AutoHoleFill): a patch is cut out
    /// of a surface whose shape is known analytically, the hole is filled, and the fill is measured against the true surface.
    /// </summary>
    public static class HoleFillDemo
    {
        // distance of a point from the known true surface of the scene, relative to the model size
        static Func<Vector3d, double> Truth(string scene, out DMesh3 mesh, out Vector3d center, out double size)
        {
            switch (scene) {
                case "torus": {
                    mesh = Shapes.Torus(0.4, 0.17, 40, 20); center = new Vector3d(0.57, 0, 0); size = 0.6;
                    return v => { double rr = Math.Sqrt(v.x * v.x + v.z * v.z); return Math.Abs(Math.Sqrt((rr - 0.4) * (rr - 0.4) + v.y * v.y) - 0.17); };
                }
                case "box": {
                    mesh = Shapes.Box(Vector3d.Zero, new Vector3d(0.4, 0.4, 0.2), 14); center = new Vector3d(0, 0, 0.2); size = 0.8;
                    return v => Math.Abs(v.z - 0.2);
                }
                default: {
                    mesh = Shapes.Sphere(Vector3d.Zero, 0.5, scene == "sphere-big" ? 20 : 12); center = new Vector3d(0.5, 0, 0); size = 1.0;
                    return v => Math.Abs(v.Length - 0.5);
                }
            }
        }

        public static DemoResult Compute(HoleFillParams p)
        {
            var truth = Truth(p.Scene, out DMesh3 mesh, out Vector3d center, out double size);
            double v0 = Shapes.Volume(mesh);
            double rho = Math.Max(0.05, Math.Min(0.6, p.Size)) * size;
            foreach (int tid in mesh.TriangleIndices().ToList())
                if ((mesh.GetTriCentroid(tid) - center).Length < rho) mesh.RemoveTriangle(tid);
            var result = new DemoResult { FitKey = "holefill:" + p.Scene, InputHash = Shapes.Hash(mesh) };
            var loops = new MeshBoundaryLoops(mesh);
            var g = new StatusGroup("Hole filler: " + p.Method);
            if (loops.Count != 1) {
                g.Check("one hole", false, "", $"{loops.Count} boundary loops (the cut patch touches itself: use a smaller hole)");
                result.Groups.Add(g);
                result.Meshes.Add(RenderMesh.Of(mesh, "#94a3b8", 1, edges: true));
                result.Headline = "Hole fill: the cut does not leave exactly one hole";
                result.HeadlineState = RowState.Warn;
                return result;
            }
            EdgeLoop loop = loops[0];
            double edge = 0; for (int i = 0; i < loop.Vertices.Length; i++) edge += mesh.GetVertex(loop.Vertices[i]).Distance(mesh.GetVertex(loop.Vertices[(i + 1) % loop.Vertices.Length]));
            edge /= loop.Vertices.Length;
            // the fill triangles are the ones that were not there before (AutoHoleFill does not report them, and freed triangle ids are reused)
            static (int, int, int) Key(Index3i t) { int a = t.a, b = t.b, c = t.c, x; if (a > b) { x = a; a = b; b = x; } if (b > c) { x = b; b = c; c = x; } if (a > b) { x = a; a = b; b = x; } return (a, b, c); }
            var before = new HashSet<(int, int, int)>(mesh.TriangleIndices().Select(t => Key(mesh.GetTriangle(t))));
            int[] fill; bool ok; string failure = "";
            var sw = Stopwatch.StartNew();
            switch (p.Method) {
                case "minimal": { var f = new MinimalHoleFill(mesh, loop); ok = f.Apply(); fill = f.FillTriangles; failure = f.FailureReason; break; }
                case "liepa": { var f = new LiepaHoleFill(mesh, loop); ok = f.Apply(); fill = f.FillTriangles; failure = f.FailureReason; break; }
                case "biharmonic": { var f = new BiharmonicHoleFill(mesh, loop) { TargetEdgeLength = edge }; ok = f.Apply(); fill = f.FillTriangles; failure = f.FailureReason; break; }
                case "smoothed": { var f = new SmoothedHoleFill(mesh, loop) { TargetEdgeLength = edge, ConstrainToHoleInterior = true }; ok = f.Apply(); fill = f.FillTriangles; failure = "SmoothedHoleFill reports no reason"; break; }
                default: { var f = new AutoHoleFill(mesh, loop) { TargetEdgeLength = edge }; ok = f.Apply(); fill = f.FillTriangles; failure = f.UsedFill.Length > 0 ? "used: " + f.UsedFill : "no filler of the chain succeeded"; break; }
            }
            sw.Stop();
            fill = mesh.TriangleIndices().Where(t => !before.Contains(Key(mesh.GetTriangle(t)))).ToArray();
            g.Check("Apply", ok, "filled", "failed: " + failure);
            g.Add("hole radius (fraction of the model size)", p.Size.ToString("F2", CultureInfo.InvariantCulture));
            g.Add("hole boundary vertices / mean boundary edge", $"{loop.Vertices.Length} / {MeshCheck.F(edge)}");
            g.Add("fill triangles", (fill?.Length ?? 0).ToString());
            if (ok && failure.StartsWith("used")) g.Add("AutoHoleFill used", failure.Substring(6));
            g.Check("fill is not empty", fill.Length > 0, fill.Length + " triangles", "NO (the checks below would be vacuous)");
            g.Add("time", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            MeshCheck chk = MeshCheck.Of(mesh, selfIntersections: true);
            var cg = chk.ToGroup("Result checks");
            result.Groups.Add(cg);
            double dev = 0;
            foreach (int tid in fill) if (mesh.IsTriangle(tid)) dev = Math.Max(dev, truth(mesh.GetTriCentroid(tid)));
            double devRel = dev / size;
            double vrel = Math.Abs(chk.Volume - v0) / Math.Abs(v0);
            var tg = new StatusGroup("Against the true surface");
            tg.Add("max distance of a fill triangle center from it (relative to the model size)", devRel.ToString("E2", CultureInfo.InvariantCulture), devRel < 0.02 ? RowState.Good : RowState.Warn);
            tg.Add("volume change vs the unbroken surface", vrel.ToString("E2", CultureInfo.InvariantCulture), vrel < 0.02 ? RowState.Good : RowState.Warn);
            result.Groups.Add(tg);
            var fillSet = new HashSet<int>(fill ?? new int[0]);
            result.Meshes.Add(RenderMesh.OfFaceColored(mesh, tid => fillSet.Contains(tid) ? (0.96f, 0.62f, 0.04f) : (0.58f, 0.64f, 0.72f), 1, 1, true));
            result.ExportMesh = mesh;
            result.OutputHash = Shapes.Hash(mesh);
            result.ColorLegend = "Orange: the triangles that are new (the fill); grey: the original surface";
            bool sound = ok && fill.Length > 0 && chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite;
            result.Headline = !sound ? $"Hole fill ({p.Method}): " + (ok ? "result failed checks" : "failed: " + failure)
                : $"Hole filled ({p.Method}): {fill?.Length ?? 0} triangles, {devRel:E1} from the true surface";
            result.HeadlineState = !sound ? RowState.Bad : (chk.Clean && devRel < 0.02) ? RowState.Good : RowState.Warn;
            return result;
        }
    }
}
