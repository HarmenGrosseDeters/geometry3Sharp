using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class CutOffsetParams
    {
        public string Scene = "cut-lbracket";   // cut-lbracket | cut-flange | cut-gear | off-out-box | off-out-lbracket | off-in-flange | off-sheet
        public double Value = 0.3;              // cut: plane position as a fraction of the model height; offset: distance as a fraction of 0.1
    }

    /// <summary>
    /// MeshPlaneCut (cut and cap, both halves must add up to the input volume) and MeshMiteredOffset (feature-preserving offset with
    /// sharp creases: outward, inward and the double-sided thickening of an open sheet).
    /// </summary>
    public static class CutOffsetDemo
    {
        static DMesh3 Base(string name) => name switch {
            "lbracket" => ComplexShapes.LBracket(),
            "flange" => ComplexShapes.Flange(),
            "gear" => ComplexShapes.SpurGear(),
            _ => Shapes.Box(Vector3d.Zero, new Vector3d(0.4, 0.3, 0.2), 2)
        };

        public static DemoResult Compute(CutOffsetParams p, UploadedMesh uploaded = null)
        {
            return p.Scene.StartsWith("cut-") || p.Scene == "uploaded" ? Cut(p, uploaded) : Offset(p);
        }

        /// <summary>
        /// The quick fan fill (MeshPlaneCut.FillHoles); where its cap is not clean (nested loops, eg a ring-shaped section), the
        /// planar filler is tried on a second copy and kept only if it succeeds and is clean.
        /// </summary>
        static (DMesh3 mesh, MeshPlaneCut cut, bool ok) CutAndCap(DMesh3 input, Vector3d origin, Vector3d normal)
        {
            var mesh = new DMesh3(input);
            var cut = new MeshPlaneCut(mesh, origin, normal);
            if (!cut.Cut()) return (mesh, cut, false);
            bool ok = cut.FillHoles();
            if (ok && MeshCheck.Of(mesh).Clean) return (mesh, cut, true);
            var other = new DMesh3(input);
            var otherCut = new MeshPlaneCut(other, origin, normal);
            if (otherCut.Cut() && new PlanarHoleFiller(otherCut).Fill() && MeshCheck.Of(other).Clean) return (other, otherCut, true);
            return (mesh, cut, ok);
        }

        static DemoResult Cut(CutOffsetParams p, UploadedMesh uploaded)
        {
            if (p.Scene == "uploaded" && (uploaded == null || !uploaded.IsValid || uploaded.IsPointCloud)) throw new InvalidOperationException("no valid uploaded mesh (a closed mesh is needed)");
            DMesh3 input = p.Scene == "uploaded" ? uploaded.CloneMesh() : Base(p.Scene.Substring(4));
            AxisAlignedBox3d bb = input.GetBounds();
            double z = bb.Min.z + Math.Max(0.05, Math.Min(0.95, p.Value)) * (bb.Max.z - bb.Min.z);
            var origin = new Vector3d(bb.Center.x, bb.Center.y, z);
            var sw = Stopwatch.StartNew();
            var (lower, cutLow, okLow) = CutAndCap(input, origin, new Vector3d(0, 0, 1));   // the side the normal points to is removed
            var (upper, cutUp, okUp) = CutAndCap(input, origin, new Vector3d(0, 0, -1));
            sw.Stop();
            var result = new DemoResult { FitKey = "cutoffset:" + p.Scene, InputHash = Shapes.Hash(input) };
            var g = new StatusGroup("MeshPlaneCut");
            g.Check("Cut", okLow && okUp, "both halves cut", "Cut failed");
            g.Add("plane height", MeshCheck.F(z) + " (" + p.Value.ToString("0.0", CultureInfo.InvariantCulture) + " of the height)");
            g.Add("cut loops (lower / upper)", $"{cutLow.CutLoops?.Count ?? 0} / {cutUp.CutLoops?.Count ?? 0}");
            g.Check("no open spans or failed loops", !cutLow.FoundOpenSpans && !cutUp.FoundOpenSpans && !cutLow.CutLoopsFailed && !cutUp.CutLoopsFailed, "yes", "NO");
            MeshCheck cl = MeshCheck.Of(lower), cu = MeshCheck.Of(upper);
            double v0 = Shapes.Volume(input);
            // independent oracle: each half against the exact Intersection of the input with a half-space box (the cap geometry does not enter)
            double big = 4 * bb.MaxDim;
            DMesh3 slabLow = Shapes.Box(new Vector3d(bb.Center.x, bb.Center.y, z - big), new Vector3d(big, big, big), 2);
            var iLow = new ExactMeshBoolean(input, slabLow, ExactMeshBoolean.Operations.Intersection);
            double exactLow = iLow.Compute() && iLow.Result != null ? Shapes.Volume(iLow.Result) : double.NaN;
            double relLow = Math.Abs(cl.Volume - exactLow) / Math.Max(Math.Abs(exactLow), 1e-300);
            bool cleanHalves = cl.Clean && cu.Clean;
            double rel = Math.Abs(cl.Volume + cu.Volume - v0) / Math.Max(Math.Abs(v0), 1e-300);
            bool sound = cl.Closed && cu.Closed && cl.Manifold && cu.Manifold && cl.Finite && cu.Finite;
            g.Check("both halves closed, manifold, finite", sound, "yes", "NO");
            g.Add("halves add up to the input volume", $"{MeshCheck.F(cl.Volume)} + {MeshCheck.F(cu.Volume)} vs {MeshCheck.F(v0)} (rel. {rel:E2})", rel < 1e-9 ? RowState.Good : RowState.Bad);
            g.Add("lower half vs exact Intersection with a half-space", $"{MeshCheck.F(cl.Volume)} vs {MeshCheck.F(exactLow)} (rel. {relLow:E2})", relLow < 1e-9 ? RowState.Good : RowState.Bad);
            g.Add("halves clean (MeshRobustRepair.NotCleanReasons)", cleanHalves ? "yes" : "no: \"" + (cl.Clean ? cu.NotCleanReasons : cl.NotCleanReasons) + "\"", cleanHalves ? RowState.Good : RowState.Warn);
            g.Add("time (cut, cap and cap checks)", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            DMesh3 shifted = new DMesh3(upper);
            double gap = 0.15 * (bb.Max.z - bb.Min.z);
            Shapes.Transform(shifted, v => new Vector3d(v.x, v.y, v.z + gap));
            result.Meshes.Add(RenderMesh.Of(lower, "#60a5fa", 1, edges: true));
            result.Meshes.Add(RenderMesh.Of(shifted, "#f59e0b", 1, edges: true));
            var both = new DMesh3(lower); new MeshEditor(both).AppendMesh(shifted);
            result.ExportMesh = both;
            result.OutputHash = Shapes.Hash(lower, upper);
            result.ColorLegend = "Blue: the part below the plane; orange: the part above, lifted to show the caps (the export holds both)";
            bool good = okLow && okUp && sound && rel < 1e-9 && relLow < 1e-9;
            result.Headline = !good ? "Plane cut: result failed checks" : cleanHalves ? "Plane cut: both halves closed and clean, volumes match the exact slab" : "Plane cut: closed, volumes match the exact slab, but a half is not clean";
            result.HeadlineState = !good ? RowState.Bad : cleanHalves ? RowState.Good : RowState.Warn;
            return result;
        }

        static DemoResult Offset(CutOffsetParams p)
        {
            double d = Math.Max(0.005, Math.Min(0.2, p.Value * 0.1));
            DMesh3 input; MeshMiteredOffset.OffsetModes mode; string what; double analytic = double.NaN;
            switch (p.Scene) {
                case "off-in-flange": input = ComplexShapes.Flange(); mode = MeshMiteredOffset.OffsetModes.Inward; what = "flange, inset (inward) with sharp reflex creases"; break;
                case "off-out-lbracket": input = ComplexShapes.LBracket(); mode = MeshMiteredOffset.OffsetModes.Outward; what = "L-bracket, outward with mitered creases (no rounded edges)"; break;
                case "off-sheet": {
                    input = Shapes.Box(Vector3d.Zero, new Vector3d(0.4, 0.3, 0.2), 2);
                    foreach (int tid in input.TriangleIndices().ToList()) if (input.GetTriCentroid(tid).z > 0.19) input.RemoveTriangle(tid);   // the lid: an open box
                    mode = MeshMiteredOffset.OffsetModes.DoubleSided; what = "an open box (no lid), thickened to a closed solid of wall thickness 2 x distance"; break;
                }
                default:
                    input = Shapes.Box(Vector3d.Zero, new Vector3d(0.4, 0.3, 0.2), 2); mode = MeshMiteredOffset.OffsetModes.Outward;
                    analytic = 8 * (0.4 + d) * (0.3 + d) * (0.2 + d);
                    what = "box, outward: the mitered offset of a box is the box with half extents + d, so the volume has a closed form";
                    break;
            }
            var result = new DemoResult { FitKey = "cutoffset:" + p.Scene, InputHash = Shapes.Hash(input) };
            var op = new MeshMiteredOffset { Mesh = input, Mode = mode, Distance = d };
            var sw = Stopwatch.StartNew(); bool ok = op.Compute(); sw.Stop();
            var g = new StatusGroup("MeshMiteredOffset");
            g.Add("scene", what);
            g.Add("mode / distance", mode + " / " + d.ToString("F3", CultureInfo.InvariantCulture));
            if (!ok || op.Result == null) {
                g.Check("Status", false, "", $"{op.Status}: {op.Error}");
                result.Groups.Add(g);
                result.Meshes.Add(RenderMesh.Of(input, "#94a3b8", 0.5, edges: true));
                result.Headline = $"Mitered offset: {op.Status}: {op.Error}";
                result.HeadlineState = RowState.Bad;
                return result;
            }
            g.Check("rounding clean", op.RoundingClean, "yes", "NO");
            g.Add("time", $"{sw.ElapsedMilliseconds} ms");
            result.Groups.Add(g);
            MeshCheck chk = MeshCheck.Of(op.Result);
            result.Groups.Add(chk.ToGroup("Result checks"));
            double v0 = input.IsClosed() ? Shapes.Volume(input) : double.NaN;
            double area = Shapes.Area(input);
            double expect = !double.IsNaN(analytic) ? analytic : mode == MeshMiteredOffset.OffsetModes.DoubleSided ? area * 2 * d : double.NaN;
            double tol = mode == MeshMiteredOffset.OffsetModes.DoubleSided ? 0.05 : 1e-9;   // a sheet: area x thickness, up to the edge and corner terms
            bool oracle = double.IsNaN(expect) || Math.Abs(chk.Volume - expect) / expect < tol;
            if (!double.IsNaN(expect)) g.Add(mode == MeshMiteredOffset.OffsetModes.DoubleSided ? "volume vs area x 2d" : "closed-form volume", $"{MeshCheck.F(chk.Volume)} vs {MeshCheck.F(expect)}", oracle ? RowState.Good : RowState.Bad);
            bool order = mode switch {
                MeshMiteredOffset.OffsetModes.Outward => chk.Volume > v0,
                MeshMiteredOffset.OffsetModes.Inward => chk.Volume < v0 && chk.Volume > 0,
                _ => chk.Volume > 0
            };
            if (!double.IsNaN(v0)) g.Add("volume vs input", $"{MeshCheck.F(chk.Volume)} vs {MeshCheck.F(v0)}", order ? RowState.Good : RowState.Bad);
            bool sound = chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite && chk.Clean;
            result.Meshes.Add(RenderMesh.Of(op.Result, "#166534", mode == MeshMiteredOffset.OffsetModes.Inward ? 1 : 0.55, edges: true));
            result.Meshes.Add(RenderMesh.Of(input, "#94a3b8", mode == MeshMiteredOffset.OffsetModes.Inward ? 0.25 : 1, edges: true));
            result.ExportMesh = op.Result;
            result.OutputHash = Shapes.Hash(op.Result);
            result.ColorLegend = "Green: the offset result; grey: the input";
            bool good = sound && order && oracle;
            result.Headline = good ? $"Mitered offset {mode} {d.ToString("F3", CultureInfo.InvariantCulture)}: closed, clean" : "Mitered offset: result failed checks";
            result.HeadlineState = good ? RowState.Good : RowState.Bad;
            return result;
        }
    }
}
