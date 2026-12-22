using System.Diagnostics;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class DecompParams
    {
        public string Shape = "lbracket";   // lbracket | flange | torus | tblock | ublock | uploaded (gear and genus-2 exhaust MaxHulls and take about 5 s: not offered)
        public bool Merge = true;            // MergeHulls: the slowest step on large concave meshes
        public const int SlowUploadTriangles = 8000;   // above this an uploaded mesh runs only on the Run button
        public double Concavity = 0.1;     // ConcavityThreshold (relative to the model size)
        public int MaxHulls = 16;
        public bool ShowHulls = false;      // draw the strictly convex hulls instead of the cut parts
    }

    /// <summary>
    /// MeshConvexDecomposition: cut a closed solid into watertight parts whose convex hulls fit within a concavity threshold
    /// (the input of a physics engine or a collision check). The checks are the library's own: every part is clean and every hull
    /// is strictly convex and clean; the parts add up to the input volume.
    /// </summary>
    public static class DecompDemo
    {
        static DMesh3 Input(DecompParams p, UploadedMesh uploaded)
        {
            switch (p.Shape) {
                case "flange": return ComplexShapes.Flange();
                case "torus": return Shapes.Torus(0.4, 0.17, 20, 10);
                case "tblock": return ComplexShapes.ExtrudePolygonZ(new List<Vector2d> {
                    new Vector2d(-0.15, 0.1), new Vector2d(-0.15, -0.45), new Vector2d(0.15, -0.45), new Vector2d(0.15, 0.1),
                    new Vector2d(0.5, 0.1), new Vector2d(0.5, 0.4), new Vector2d(-0.5, 0.4), new Vector2d(-0.5, 0.1) }, -0.15, 0.15);
                case "ublock": return ComplexShapes.ExtrudePolygonZ(new List<Vector2d> {
                    new Vector2d(-0.5, -0.4), new Vector2d(0.5, -0.4), new Vector2d(0.5, 0.4), new Vector2d(0.25, 0.4), new Vector2d(0.25, -0.15),
                    new Vector2d(-0.25, -0.15), new Vector2d(-0.25, 0.4), new Vector2d(-0.5, 0.4) }, -0.15, 0.15);
                case "uploaded":
                    if (uploaded == null || !uploaded.IsValid || uploaded.IsPointCloud) throw new InvalidOperationException("no valid uploaded mesh (a closed mesh is needed)");
                    return uploaded.CloneMesh();
                default: return ComplexShapes.LBracket();
            }
        }

        public static DemoResult Compute(DecompParams p, UploadedMesh uploaded = null)
        {
            DMesh3 input = Input(p, uploaded);
            var op = new MeshConvexDecomposition(input) {
                MergeHulls = p.Merge,
                ConcavityThreshold = Math.Max(0.01, Math.Min(0.3, p.Concavity)),
                MaxHulls = Math.Max(2, Math.Min(16, p.MaxHulls)),
                MctsIterations = 30,
                MaxThreads = 1   // the browser runs one thread
            };
            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            sw.Stop();
            var result = new DemoResult { FitKey = "decomp:" + p.Shape, InputHash = Shapes.Hash(input) };
            var g = new StatusGroup("MeshConvexDecomposition");
            g.Check("Status", ok, "Success", $"{op.Status}: {op.Error}");
            g.Add("concavity threshold / max pieces", p.Concavity.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + " / " + p.MaxHulls);
            g.Add("pieces", op.Pieces.Count.ToString());
            double relativeConcavity = op.ReferenceScale > 0 ? op.MaxConcavity / op.ReferenceScale : op.MaxConcavity;
            g.Add("max concavity (relative to model size)", MeshCheck.F(relativeConcavity));
            g.Check("every part clean and watertight", op.AllPartsClean, "yes", "NO");
            g.Check("every hull strictly convex and clean", op.AllHullsConvexAndClean, "yes", "NO");
            double vrel = Math.Abs(op.TotalPartVolume - op.InputVolume) / Math.Max(Math.Abs(op.InputVolume), 1e-300);
            g.Add("parts volume vs input volume", $"{MeshCheck.F(op.TotalPartVolume)} vs {MeshCheck.F(op.InputVolume)} (rel. {vrel:E2})", vrel < 1e-6 ? RowState.Good : RowState.Bad);
            g.Add("hulls volume / input volume", MeshCheck.F(op.TotalHullVolume / Math.Max(op.InputVolume, 1e-300)) + " (1 = no slack)");
            g.Add("time", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            int i = 0;
            foreach (var piece in op.Pieces) {
                double hue = (i * 0.61803398875) % 1.0; i++;
                var rgb = ColorMap.Viridis(hue);
                string hex = $"#{(int)(rgb.r * 255):x2}{(int)(rgb.g * 255):x2}{(int)(rgb.b * 255):x2}";
                DMesh3 m = p.ShowHulls ? piece.Hull : piece.Part;
                if (m != null && m.TriangleCount > 0) result.Meshes.Add(RenderMesh.Of(m, hex, p.ShowHulls ? 0.5 : 1, edges: true));
            }
            result.ColorLegend = p.ShowHulls ? "One colour per piece: its strictly convex hull" : "One colour per piece: the watertight part cut from the input";
            bool good = ok && op.AllPartsClean && op.AllHullsConvexAndClean && vrel < 1e-6;
            result.Headline = good ? $"{op.Pieces.Count} convex pieces, max concavity {MeshCheck.F(relativeConcavity)}" : $"Convex decomposition: {op.Status}";
            result.HeadlineState = good ? RowState.Good : op.Pieces.Count > 0 ? RowState.Warn : RowState.Bad;
            return result;
        }
    }
}
