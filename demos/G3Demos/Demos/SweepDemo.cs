using System.Diagnostics;
using System.Numerics;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class SweepParams
    {
        public string Scene = "mink-box";   // mink-box | mink-lshape | mink-octa | sweep-line | sweep-zigzag | sweep-ramp
        public double ToolSize = 0.1;       // half extent (Minkowski) or half width (sweep) of the tool
    }

    /// <summary>
    /// Exact Minkowski sum (<see cref="ExactMeshMinkowskiSum"/>) and exact swept volume (<see cref="ExactMeshSweptVolume"/>).
    /// The Minkowski scenes grow a solid by a convex tool (the keep-out zone of a robot or cutter); the sweep scenes move a tool
    /// along a polyline and subtract the swept volume from a block. Every result shows its checks and an independent volume check.
    /// </summary>
    public static class SweepDemo
    {
        static DMesh3 Octahedron(double r)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(r, 0, 0)); m.AppendVertex(new Vector3d(-r, 0, 0));
            m.AppendVertex(new Vector3d(0, r, 0)); m.AppendVertex(new Vector3d(0, -r, 0));
            m.AppendVertex(new Vector3d(0, 0, r)); m.AppendVertex(new Vector3d(0, 0, -r));
            // outward oriented: (+x,+y,+z) octant is 0,2,4; the other seven by mirroring (flip the winding on an odd number of mirrors)
            foreach (var (sx, sy, sz) in new[] { (0, 2, 4), (1, 2, 4), (0, 3, 4), (1, 3, 4), (0, 2, 5), (1, 2, 5), (0, 3, 5), (1, 3, 5) }) {
                int mirrors = (sx == 1 ? 1 : 0) + (sy == 3 ? 1 : 0) + (sz == 5 ? 1 : 0);
                if (mirrors % 2 == 0) m.AppendTriangle(sx, sy, sz); else m.AppendTriangle(sx, sz, sy);
            }
            return m;
        }

        static DMesh3 LShape()
        {
            var poly = new List<Vector2d> {
                new Vector2d(-0.5, -0.5), new Vector2d(0.5, -0.5), new Vector2d(0.5, -0.2),
                new Vector2d(-0.2, -0.2), new Vector2d(-0.2, 0.5), new Vector2d(-0.5, 0.5)
            };
            return ComplexShapes.ExtrudePolygonZ(poly, -0.15, 0.15);
        }

        static string[] ExactVolumeText(ExactMeshMinkowskiSum s) =>
            new[] { s.ExactVolumeNumerator.ToString() + " / " + s.ExactVolumeDenominator.ToString() };

        public static DemoResult Compute(SweepParams p, UploadedMesh uploaded = null)
        {
            double t = Math.Max(0.02, Math.Min(0.25, p.ToolSize));
            return p.Scene.StartsWith("sweep") ? Sweep(p, t) : Minkowski(p, t, uploaded);
        }

        /// <summary> the largest uploaded mesh the Minkowski scene runs </summary>
        const int MaxUploadTriangles = 5000;

        static DemoResult Minkowski(SweepParams p, double t, UploadedMesh uploaded)
        {
            DMesh3 a; DMesh3 b; string what; double analytic = double.NaN;
            if (p.Scene == "uploaded" && (uploaded == null || !uploaded.IsValid || uploaded.IsPointCloud)) throw new InvalidOperationException("no valid uploaded mesh (a closed mesh is needed)");
            switch (p.Scene) {
                case "uploaded" when uploaded != null && uploaded.IsValid && !uploaded.IsPointCloud: {
                    a = uploaded.CloneMesh();
                    double h = p.ToolSize * a.GetBounds().MaxDim;   // the tool half size is a fraction of the model size
                    b = Shapes.Box(Vector3d.Zero, new Vector3d(h, h, h), 2);
                    what = "your mesh (closed, outward oriented) grown by a cube of " + MeshCheck.F(h) + " half size";
                    break;
                }
                case "mink-lshape":
                    a = LShape(); b = Shapes.Box(Vector3d.Zero, new Vector3d(t, t, t), 2);
                    what = "L-shaped solid (non-convex) grown by a cube: the keep-out zone of a cube-shaped tool";
                    break;
                case "mink-octa":
                    a = Shapes.Box(new Vector3d(0, 0, 0), new Vector3d(0.5, 0.3, 0.2), 2); b = Octahedron(t);
                    what = "box grown by an octahedron (a faceted ball): chamfered edges and corners";
                    break;
                default:
                    a = Shapes.Box(new Vector3d(0, 0, 0), new Vector3d(0.5, 0.3, 0.2), 2); b = Shapes.Box(Vector3d.Zero, new Vector3d(t, t, t), 2);
                    analytic = 8 * (0.5 + t) * (0.3 + t) * (0.2 + t);
                    what = "box grown by a cube (both convex): volume known in closed form";
                    break;
            }
            var result = new DemoResult { FitKey = "sweep:" + p.Scene, InputHash = Shapes.Hash(a, b) };
            if (p.Scene == "uploaded" && a.TriangleCount > MaxUploadTriangles) {
                // the browser runs one thread and does not respond during a run, and even a refusal by the work budget can take minutes
                result.Meshes.Add(RenderMesh.Of(a, "#94a3b8", 0.5, edges: true));
                result.Headline = $"Mesh too large for the exact Minkowski sum in the browser ({a.TriangleCount} triangles, limit {MaxUploadTriangles})";
                result.HeadlineState = RowState.Warn;
                return result;
            }
            // the browser runs one thread: the library's default work limits are for a desktop, and an upload within them can block the page for minutes
            var op = new ExactMeshMinkowskiSum(a, b) { MaxPatchHulls = 3000, MaxArrangementPieces = 900000 };
            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            sw.Stop();
            var g = new StatusGroup("ExactMeshMinkowskiSum");
            g.Add("scene", what);
            g.Add("tool half size", p.ToolSize.ToString("F2", System.Globalization.CultureInfo.InvariantCulture));
            if (!ok || op.Result == null) {
                g.Check("Status", false, "", $"{op.Status}: {op.Error}");
                result.Groups.Add(g);
                result.Meshes.Add(RenderMesh.Of(a, "#94a3b8", 0.5, edges: true));
                result.Headline = $"Minkowski sum: {op.Status}: {op.Error}";
                result.HeadlineState = RowState.Bad;
                if (op.Status == ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded) {
                    // a refusal by the work budget, not a fault: say so in words
                    result.Headline = $"Mesh too large for the exact Minkowski sum ({a.TriangleCount} triangles): {op.Error}";
                    result.HeadlineState = RowState.Warn;
                }
                return result;
            }
            g.Add("execution path", op.ExecutionPath.ToString());
            g.Add("exact volume (before rounding)", ExactVolumeText(op)[0]);
            g.Add("exact volume (decimal)", MeshCheck.F(op.ExactVolume));
            g.Add("rounded volume", MeshCheck.F(op.RoundedVolume));
            g.Add("rounding volume change (relative)", op.RoundingVolumeRelativeDifference.ToString("E2", System.Globalization.CultureInfo.InvariantCulture));
            g.Check("rounding clean", op.RoundingClean, "yes", "NO");
            if (!double.IsNaN(analytic)) {
                double rel = Math.Abs(op.ExactVolume - analytic) / analytic;
                g.Add("closed-form volume", $"{MeshCheck.F(analytic)} (rel. error {rel:E2})", rel < 1e-9 ? RowState.Good : RowState.Bad);
            }
            g.Add("time", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            MeshCheck chk = MeshCheck.Of(op.Result);
            bool sound = chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite;
            result.Groups.Add(chk.ToGroup("Result checks"));
            result.Meshes.Add(RenderMesh.Of(op.Result, "#60a5fa", 0.45, edges: true));
            result.Meshes.Add(RenderMesh.Of(a, "#166534", 1, edges: true));
            result.ExportMesh = op.Result;
            result.OutputHash = Shapes.Hash(op.Result);
            result.ColorLegend = "Green: the solid; translucent blue: the solid grown by the tool (Minkowski sum)";
            bool volOk = double.IsNaN(analytic) || Math.Abs(op.ExactVolume - analytic) / analytic < 1e-9;
            bool good = sound && volOk;
            result.Headline = good ? $"Minkowski sum, exact volume {MeshCheck.F(op.ExactVolume)} ({op.ExecutionPath})" : "Minkowski sum: result failed checks";
            result.HeadlineState = good ? RowState.Good : RowState.Bad;
            return result;
        }

        static DemoResult Sweep(SweepParams p, double t)
        {
            DMesh3 tool; Vector3d[] way; string what; double analytic = double.NaN;
            var block = Shapes.Box(new Vector3d(0, 0, 0), new Vector3d(0.6, 0.4, 0.2), 2);
            switch (p.Scene) {
                case "sweep-zigzag":
                    tool = ComplexShapes.PrismZ(0, 0, t, 6, -t, t);
                    way = new[] { new Vector3d(-0.4, -0.2, 0), new Vector3d(-0.1, 0.2, 0), new Vector3d(0.2, -0.2, 0), new Vector3d(0.45, 0.2, 0) };
                    what = "hexagonal tool along a zigzag path (self-overlapping corners are resolved exactly)";
                    break;
                case "sweep-ramp":
                    tool = Shapes.Box(Vector3d.Zero, new Vector3d(t, t, t), 2);
                    way = new[] { new Vector3d(-0.45, -0.1, 0.1), new Vector3d(-0.1, 0.0, 0.0), new Vector3d(0.15, 0.1, -0.05), new Vector3d(0.45, 0.0, 0.1) };
                    what = "cube tool along a 3D polyline that dips through the block";
                    break;
                default:
                    tool = Shapes.Box(Vector3d.Zero, new Vector3d(t, t, t), 2);
                    way = new[] { new Vector3d(-0.4, 0, 0), new Vector3d(0.4, 0, 0) };
                    analytic = (2 * t) * (2 * t) * (2 * t + 0.8);
                    what = "cube tool along one straight segment: swept volume known in closed form";
                    break;
            }
            var result = new DemoResult { FitKey = "sweep:" + p.Scene, InputHash = Shapes.Hash(block, tool) };
            var op = new ExactMeshSweptVolume(tool, way);
            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            sw.Stop();
            var g = new StatusGroup("ExactMeshSweptVolume");
            g.Add("scene", what);
            g.Add("tool half size", p.ToolSize.ToString("F2", System.Globalization.CultureInfo.InvariantCulture));
            if (!ok || op.Result == null) {
                g.Check("Status", false, "", $"{op.Status}: {op.Error}");
                result.Groups.Add(g);
                result.Meshes.Add(RenderMesh.Of(block, "#94a3b8", 0.4, edges: true));
                result.Headline = $"Swept volume: {op.Status}: {op.Error}";
                result.HeadlineState = RowState.Bad;
                return result;
            }
            g.Add("segments / contacts", $"{op.SegmentCount} / {op.Contacts}");
            g.Check("rounding clean", op.RoundingClean, "yes", "NO");
            g.Add("time", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            MeshCheck sweepChk = MeshCheck.Of(op.Result);
            result.Groups.Add(sweepChk.ToGroup("Swept volume checks", analytic));

            // the cut: block minus the swept volume, and an independent check: difference + intersection = block
            var diff = new ExactMeshBoolean(block, op.Result, ExactMeshBoolean.Operations.Difference);
            var inter = new ExactMeshBoolean(block, op.Result, ExactMeshBoolean.Operations.Intersection);
            bool cutOk = diff.Compute() && diff.Result != null;
            bool interOk = inter.Compute();
            bool cutSound = false, partition = false;
            var cg = new StatusGroup("Block minus swept volume");
            if (cutOk) {
                MeshCheck cc = MeshCheck.Of(diff.Result);
                cutSound = cc.Closed && cc.WindingClosed && cc.Manifold && cc.Finite;
                double blockVol = Shapes.Volume(block);
                double interVol = interOk && inter.Result != null ? Shapes.Volume(inter.Result) : double.NaN;
                partition = interOk && Math.Abs(cc.Volume + interVol - blockVol) <= 1e-9 * blockVol;
                cg.Check("closed / manifold / finite", cutSound, "yes", "NO");
                cg.Add("volume remaining", MeshCheck.F(cc.Volume));
                cg.Add("difference + intersection = block", partition ? "yes (1e-9)" : "NO", partition ? RowState.Good : RowState.Bad);
                result.Meshes.Add(RenderMesh.Of(diff.Result, "#166534", 1, edges: true));
                result.ExportMesh = diff.Result;
                result.OutputHash = Shapes.Hash(diff.Result);
            } else
                cg.Check("Difference", false, "", $"{diff.Status}: {diff.Error}");
            result.Groups.Add(cg);
            result.Meshes.Add(RenderMesh.Of(op.Result, "#f59e0b", 0.3, edges: true));
            result.Meshes.Add(RenderMesh.Polyline(way, "#ef4444"));
            result.ColorLegend = "Green: the block after the cut; translucent orange: the swept volume; red: the tool path";
            bool volOk = double.IsNaN(analytic) || Math.Abs(sweepChk.Volume - analytic) / analytic < 1e-9;
            bool good = sweepChk.Closed && sweepChk.WindingClosed && sweepChk.Manifold && sweepChk.Finite && volOk && cutSound && partition;
            result.Headline = good ? $"Swept volume {MeshCheck.F(sweepChk.Volume)}, cut checked" : "Swept volume: result failed checks";
            result.HeadlineState = good ? RowState.Good : RowState.Bad;
            return result;
        }
    }
}
