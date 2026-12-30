using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using Xunit;
using static gs.MeshTetrahedralization;

namespace geometry3Sharp.Tests
{
    // which of its two ways MeshTetrahedralization takes: without a wrap for a closed input, with the wrap for all the rest and where the first refuses (#4466)
    public class TetDefaultMethodTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
        static DMesh3 And(params DMesh3[] parts) { var m = new DMesh3(); foreach (DMesh3 p in parts) MeshEditor.Append(m, p); return m; }
        static DMesh3 Turned(DMesh3 m) { var r = new DMesh3(m); r.ReverseOrientation(); return r; }
        static DMesh3 Crossing() => And(Box(0, 0, 0, 10, 10, 10), Box(5, 3, 4, 16, 7, 8));
        // (a loose triangle inside the box: open, and the wrap takes one try)
        static DMesh3 Open() { DMesh3 m = Box(0, 0, 0, 10, 10, 10); m.AppendTriangle(m.AppendVertex(new Vector3d(4, 4, 5)), m.AppendVertex(new Vector3d(6, 4, 5)), m.AppendVertex(new Vector3d(5, 6, 5))); return m; }
        // (coarse edges, for the time of the tests)
        static void Coarse(MeshEnvelopeTetrahedralization e) { e.EdgeLength = 0.15; }
        static MeshTetrahedralization Tets(DMesh3 m, Action<MeshTetrahedralization> set = null) { var t = new MeshTetrahedralization(m) { EnvelopeForTest = Coarse }; set?.Invoke(t); t.Compute(); return t; }
        static MeshTetrahedralization Wrapped(DMesh3 m, Action<MeshTetrahedralization> set = null) => Tets(m, t => { t.Method = TetMethod.AlphaWrap; t.EnvelopeForTest = e => Assert.Fail("not asked for"); set?.Invoke(t); });
        static void AssertSame(TetMesh3 a, TetMesh3 b) { Assert.Equal(a.Vertices, b.Vertices); Assert.Equal(a.Tets, b.Tets); Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles); }
        static void AssertWithoutWrap(MeshTetrahedralization t)
        {
            Assert.True(t.Status == TetStatus.Success, t.Status + ": " + t.Error); Assert.Null(t.Error); Assert.Null(t.EnvelopeRefusal); Assert.Equal(1, t.Counts["envelope"]); Assert.False(t.Counts.ContainsKey("envelope_fallback"));
            Assert.Null(t.Wrap); Assert.False(t.UsedWrap); Assert.Equal((0.0, 0.0, 0.0), (t.UsedAlpha, t.UsedOffset, t.UsedFloor)); Assert.Null(TetMeshQuality.NotValidReason(t.Result)); Assert.True(t.Result.ToSurfaceMesh().IsClosed()); Assert.NotNull(t.Fidelity);
            TetQualityStatistics q = TetMeshQuality.Measure(t.Result); Assert.Equal(q.MinDihedral.Worst, t.Targets.WorstMinDihedral);
        }
        static void AssertOfTheWrap(MeshTetrahedralization expected, MeshTetrahedralization t)
        {
            Assert.Equal((expected.Status, expected.Error, expected.UsedAlpha, expected.UsedOffset), (t.Status, t.Error, t.UsedAlpha, t.UsedOffset)); AssertSame(expected.Result, t.Result); Assert.Equal(expected.Counts, t.Counts); Assert.NotNull(t.Wrap); Assert.True(t.UsedWrap); Assert.Null(t.SmallPartsKept);
        }

        [Fact]
        public void AClosedInput_GetsTheTetsOfTheMesherWithoutAWrap()
        {
            DMesh3 input = Crossing(); var e = new MeshEnvelopeTetrahedralization(input); Assert.True(e.Compute());
            var t = new MeshTetrahedralization(input); Assert.Equal(TetMethod.Automatic, t.Method); Assert.True(t.Compute());
            AssertWithoutWrap(t); AssertSame(e.Result, t.Result); Assert.True(t.SmallPartsKept); Assert.Equal((e.Fidelity.VolumeError, e.Fidelity.WholeSurfaceDistance, e.Fidelity.SolidTopology), (t.Fidelity.VolumeError, t.Fidelity.WholeSurfaceDistance, t.Fidelity.SolidTopology));
            Assert.Equal(e.Counts.Append(new KeyValuePair<string, long>("envelope", 1)).OrderBy(c => c.Key), t.Counts.OrderBy(c => c.Key));
            // the wrap is there by name, encloses the input and has more tets
            MeshTetrahedralization w = Wrapped(input); Assert.Equal(TetStatus.Success, w.Status); Assert.NotNull(w.Wrap); Assert.Null(w.EnvelopeRefusal); Assert.False(w.Counts.ContainsKey("envelope")); Assert.True(w.Result.Tets.Count > 4 * t.Result.Tets.Count, w.Result.Tets.Count + " " + t.Result.Tets.Count);
            Assert.True(w.Result.ToSurfaceMesh().GetBounds().Contains(input.GetBounds())); Assert.True(w.Fidelity.VolumeError > t.Fidelity.VolumeError);
        }

        // the limits on the shape, the threads and the cancel function get through; the rest selects the wrap. A new option fails here until it is put on one of the sides
        [Fact]
        public void EveryOption_IsOfBothWays_OrSelectsTheWrap()
        {
            string[] results = { "Mesh", "Status", "Error", "WrapStatus", "Wrap", "Result", "Targets", "Counts", "UsedAlpha", "UsedOffset", "UsedFloor", "InvalidSizeSamples" };
            // (those of the last line do nothing without KeepInputSurface or SurfaceTolerance)
            string[] ofBoth = { "MaxVolumeError", "RequireSameTopology", "RequireSameSolid", "MaxWholeDistance", "CheckCrossingInput", "MeasureDistance", "MaxThreads", "CancelF",
                "KeepSurfaceMaxVertices", "FinishSurfaceTolerance", "SurfaceToleranceMaxTriangles" };
            var options = typeof(MeshTetrahedralization).GetFields(BindingFlags.Public | BindingFlags.Instance).Select(f => (f.Name, Type: f.FieldType, Set: (Action<object, object>)f.SetValue, Get: (Func<object, object>)f.GetValue))
                .Concat(typeof(MeshTetrahedralization).GetProperties(BindingFlags.Public | BindingFlags.Instance).Where(p => p.GetSetMethod() != null).Select(p => (p.Name, Type: p.PropertyType, Set: (Action<object, object>)p.SetValue, Get: (Func<object, object>)p.GetValue)))
                .Where(o => !results.Contains(o.Name)).ToList();
            Assert.True(options.Count > 35, options.Count.ToString()); Assert.All(ofBoth, n => Assert.Contains(options, o => o.Name == n));
            var wrong = new List<string>();
            foreach (var (name, type, set, get) in options) {
                // (both ways stop at once: only the choice counts)
                bool asked = false; var t = new MeshTetrahedralization(Box(0, 0, 0, 1, 1, 1)) { CancelF = () => true, EnvelopeForTest = e => asked = true };
                object now = get(t), other = type == typeof(bool) ? !(bool)now : type == typeof(int) ? (int)now + 1 : type == typeof(double) ? (double)now + 0.01 : type.IsEnum ? Enum.ToObject(type, 1) : name == "SizeFunction" ? (Func<Vector3d, double>)(p => 1) : now;
                if (name != "CancelF") Assert.NotEqual(now, other); set(t, other); t.Compute(); Assert.Equal(TetStatus.Cancelled, t.Status);
                if (asked != ofBoth.Contains(name)) wrong.Add(name);
            }
            Assert.Empty(wrong);
        }

        [Fact]
        public void TheOptionsOfBothWays_ArriveThere()
        {
            Func<bool> cancel = () => false; MeshEnvelopeTetrahedralization seen = null;
            var t = new MeshTetrahedralization(Box(0, 0, 0, 1, 1, 1)) { MaxVolumeError = 0.03, RequireSameTopology = false, RequireSameSolid = true, MaxWholeDistance = 0.01, MaxThreads = 2, CancelF = cancel, EnvelopeForTest = e => { seen = e; Coarse(e); } };
            Assert.True(t.Compute()); AssertWithoutWrap(t); Assert.Equal((0.03, false, true, 0.01, 2), (seen.MaxVolumeError, seen.RequireSameTopology, seen.RequireSameSolid, seen.MaxWholeDistance, seen.MaxThreads)); Assert.Same(cancel, seen.CancelF);
            t = new MeshTetrahedralization(Box(0, 0, 0, 1, 1, 1)) { RequireSameSolid = false, EnvelopeForTest = e => { seen = e; Coarse(e); } }; Assert.True(t.Compute());
            Assert.Equal((0.05, true, false, 0.02, 0), (seen.MaxVolumeError, seen.RequireSameTopology, seen.RequireSameSolid, seen.MaxWholeDistance, seen.MaxThreads)); Assert.NotSame(cancel, seen.CancelF);
        }

        [Fact]
        public void AnOpenInput_AndOneWithoutLimits_GetTheWrap_AsBefore()
        {
            MeshTetrahedralization t = Tets(Open()); AssertOfTheWrap(Wrapped(Open()), t); Assert.Contains("open", t.EnvelopeRefusal);
            Action<MeshTetrahedralization> off = x => { x.MaxVolumeError = 0; x.RequireSameTopology = false; };
            DMesh3 box = Box(0, 0, 0, 10, 10, 10); t = Tets(box, x => { off(x); x.EnvelopeForTest = e => Assert.Fail("not asked for"); }); AssertOfTheWrap(Wrapped(box, off), t); Assert.Null(t.EnvelopeRefusal);
        }

        [Theory, InlineData(null), InlineData("")]
        public void NoInput_IsTheAnswerOfTheWrap(string empty)
        {
            DMesh3 m = empty == null ? null : new DMesh3(); MeshTetrahedralization t = Tets(m), w = Wrapped(m);
            Assert.Equal((w.Status, w.WrapStatus, empty == null ? w.Error : w.Error + ". Without a wrap: " + t.EnvelopeRefusal), (t.Status, t.WrapStatus, t.Error)); Assert.Null(t.Result); Assert.NotEqual(TetStatus.Success, t.Status);
        }

        // whatever the first way refuses, the wrap answers as if it had been asked alone
        [Theory, InlineData("work"), InlineData("flat"), InlineData("lost part")]
        public void ARefusal_GoesToTheWrap(string why)
        {
            DMesh3 input = why == "lost part" ? And(Box(0, 0, 0, 10, 10, 10), Box(20, 0, 0, 30, 10, 10)) : Box(0, 0, 0, 10, 10, 10);
            MeshTetrahedralization t = Tets(input, x => x.EnvelopeForTest = e => {
                Coarse(e); if (why == "work") e.MaxTets = 10;
                if (why == "flat") e.TamperForTest = r => { var f = new TetMesh3(); f.Vertices.AddRange(r.Vertices.Select(p => new Vector3d(p.x, p.y, p.z / 1000))); f.Tets.AddRange(r.Tets); f.BoundaryTriangles.AddRange(r.BoundaryTriangles); return f; };
                if (why == "lost part") e.TamperForTest = r => { var one = new MeshEnvelopeTetrahedralization(Box(0, 0, 0, 10, 10, 10)) { EdgeLength = 0.15 }; one.Compute(); return one.Result; };
            });
            MeshTetrahedralization w = Wrapped(input); Assert.Equal(TetStatus.Success, w.Status); Assert.Equal(1, t.Counts["envelope_fallback"]); t.Counts.Remove("envelope_fallback"); AssertOfTheWrap(w, t);
            Assert.Contains(why == "work" ? "tets" : why == "flat" ? "do not follow" : "part", t.EnvelopeRefusal);
        }

        [Fact]
        public void IfBothRefuse_TheErrorHasBothReasons()
        {
            // (the wrap cannot keep the space inside empty, whatever its size)
            DMesh3 input = And(Box(0, 0, 0, 10, 10, 10), Turned(Box(3, 3, 3, 7, 7, 7)));
            MeshTetrahedralization w = Wrapped(input), t = Tets(input, x => x.EnvelopeForTest = e => { Coarse(e); e.MaxTets = 10; });
            Assert.Equal((TetStatus.CavityInput, TetStatus.CavityInput), (w.Status, t.Status)); Assert.StartsWith(w.Error, t.Error); Assert.EndsWith(t.EnvelopeRefusal, t.Error); Assert.Null(t.Result); Assert.Equal(1, t.Counts["envelope_fallback"]);
        }

        [Fact]
        public void AHollowSpace_StaysEmpty()
        {
            DMesh3 input = And(Box(0, 0, 0, 10, 10, 10), Turned(Box(3, 3, 3, 7, 7, 7))); MeshTetrahedralization t = Tets(input);
            AssertWithoutWrap(t); Assert.InRange(t.Fidelity.VolumeError, 0, 0.01); Assert.Equal(TetStatus.CavityInput, Wrapped(input).Status);
        }

        [Fact]
        public void ATinyPartThatIsLost_IsReported()
        {
            DMesh3 input = And(Box(0, 0, 0, 10, 10, 10), Box(10.1, 5, 5, 10.1001, 5.0001, 5.0001)); MeshTetrahedralization t = Tets(input);
            AssertWithoutWrap(t); Assert.False(t.SmallPartsKept); t.Mesh = Box(0, 0, 0, 10, 10, 10); Assert.True(t.Compute()); Assert.True(t.SmallPartsKept);
        }

        // closed, open, closed again and refused on one instance: each as on a new one
        [Fact]
        public void NothingStaysOfTheRunBefore()
        {
            DMesh3 box = Box(0, 0, 0, 10, 10, 10); var t = new MeshTetrahedralization(box) { EnvelopeForTest = Coarse }; MeshTetrahedralization once = Tets(box), wrapped = Wrapped(Open());
            Assert.True(t.Compute()); AssertSame(once.Result, t.Result); Assert.Equal(once.Counts, t.Counts);
            t.Mesh = Open(); Assert.Equal(wrapped.Status == TetStatus.Success, t.Compute()); AssertOfTheWrap(wrapped, t);
            t.Mesh = box; Assert.True(t.Compute()); AssertWithoutWrap(t); AssertSame(once.Result, t.Result); Assert.Equal(once.Counts, t.Counts); Assert.Equal(MeshAlphaWrap.WrapStatus.Success, t.WrapStatus);
            t.SurfaceTolerance = 0.01; t.Compute(); Assert.Null(t.EnvelopeRefusal); Assert.Null(t.SmallPartsKept); Assert.False(t.Counts.ContainsKey("envelope"));
        }

        [Theory, InlineData(true), InlineData(false)]
        public void ACancel_EndsBothWays(bool late)
        {
            // (late: the mesher without a wrap is done, and the distance is measured that only MeasureDistance asks for)
            MeshEnvelopeTetrahedralization first = null; var t = new MeshTetrahedralization(Crossing()) { MeasureDistance = true, MaxWholeDistance = 0 };
            t.EnvelopeForTest = e => { Coarse(e); first = e; }; t.CancelF = () => !late || first?.Result != null;
            Assert.False(t.Compute()); Assert.Equal(TetStatus.Cancelled, t.Status); Assert.Null(t.Result); Assert.Null(t.EnvelopeRefusal); Assert.Null(t.SmallPartsKept);
            t.CancelF = () => false; t.Method = TetMethod.AlphaWrap; Assert.True(t.Compute(), t.Error); Assert.NotNull(t.Wrap); t.Method = TetMethod.Automatic; Assert.True(t.Compute()); AssertWithoutWrap(t); Assert.True(t.Fidelity.WholeSurfaceDistance >= 0);
        }

        [Theory, MemberData(nameof(SimilarityNames))]
        public void SameUnderSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name); MeshTetrahedralization a = Reference.Value, b = Tets(Invariance.Transformed(Crossing(), s)); AssertWithoutWrap(b);
            if (s.IsExact) { Assert.Equal(a.Result.Tets, b.Result.Tets); Assert.Equal(a.Result.Vertices.Select(p => s.Scale * p), b.Result.Vertices); Assert.Equal(a.Counts, b.Counts); }
            else Assert.InRange(b.Fidelity.VolumeError, 0, 0.02);
        }
        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();
        static readonly Lazy<MeshTetrahedralization> Reference = new Lazy<MeshTetrahedralization>(() => Tets(Crossing()));

        [Fact]
        public void AnyNumberOfThreads_GivesTheSame()
        {
            foreach (int threads in new[] { 1, 2, 4 }) { MeshTetrahedralization t = Tets(Crossing(), x => x.MaxThreads = threads); AssertSame(Reference.Value.Result, t.Result); Assert.Equal(Reference.Value.Counts, t.Counts); }
        }

        [Fact]
        public void UsedWrap_MatchesEveryWayToResult()
        {
            DMesh3 box = Box(0, 0, 0, 10, 10, 10);

            // 1. Default Automatic on closed box -> wrap-free envelope
            MeshTetrahedralization env = Tets(box);
            Assert.True(env.Status == TetStatus.Success && env.Result != null);
            Assert.Equal(1, env.Counts["envelope"]);
            Assert.False(env.UsedWrap);

            // 2. KeepInputSurface -> wrap-free input surface
            var keep = new MeshTetrahedralization(box) { KeepInputSurface = true };
            Assert.True(keep.Compute(), keep.Error);
            Assert.NotNull(keep.Result);
            Assert.Null(keep.Wrap);
            Assert.False(keep.UsedWrap);

            // 3. SurfaceTolerance succeeding -> wrap-free tolerance envelope
            var tolOk = new MeshTetrahedralization(box) { SurfaceTolerance = 0.01 };
            Assert.True(tolOk.Compute(), tolOk.Error);
            Assert.Equal(1, tolOk.Counts["surface_tolerance"]);
            Assert.False(tolOk.UsedWrap);

            // 4. SurfaceTolerance falling back to wrap
            var tolFb = new MeshTetrahedralization(box) { SurfaceTolerance = 0.01, SurfaceToleranceMaxTriangles = 1 };
            Assert.True(tolFb.Compute(), tolFb.Error);
            Assert.Equal(1, tolFb.Counts["surface_tolerance_fallback"]);
            Assert.NotNull(tolFb.Result);
            Assert.True(tolFb.UsedWrap);

            // 5. Explicit Method = AlphaWrap
            MeshTetrahedralization explicitWrap = Wrapped(box);
            Assert.NotNull(explicitWrap.Result);
            Assert.True(explicitWrap.UsedWrap);

            // 6. Automatic falling back from envelope refusal
            MeshTetrahedralization envFb = Tets(box, x => x.EnvelopeForTest = e => { Coarse(e); e.MaxTets = 10; });
            Assert.Equal(1, envFb.Counts["envelope_fallback"]);
            Assert.NotNull(envFb.Result);
            Assert.True(envFb.UsedWrap);

            // 7. Automatic on open input -> wrap
            MeshTetrahedralization openWrap = Tets(Open());
            Assert.NotNull(openWrap.Result);
            Assert.True(openWrap.UsedWrap);

            // 8. Automatic with a size setting -> switches to wrap
            MeshTetrahedralization sized = Tets(box, x => x.TargetEdgeLength = 2.0);
            Assert.NotNull(sized.Result);
            Assert.False(sized.Counts.ContainsKey("envelope"));
            Assert.True(sized.UsedWrap);

            // 9. Automatic with shape limits turned off -> wrap
            MeshTetrahedralization noLimits = Tets(box, x => { x.MaxVolumeError = 0; x.RequireSameTopology = false; });
            Assert.NotNull(noLimits.Result);
            Assert.True(noLimits.UsedWrap);

            // 10. Reuse after a wrap run when refused (CavityInput) or cancelled -> Result is null, UsedWrap is false
            sized.Mesh = And(Box(0, 0, 0, 10, 10, 10), Turned(Box(3, 3, 3, 7, 7, 7)));
            Assert.False(sized.Compute());
            Assert.Equal(TetStatus.CavityInput, sized.Status);
            Assert.Null(sized.Result);
            Assert.False(sized.UsedWrap);

            var cancelled = new MeshTetrahedralization(box) { Method = TetMethod.AlphaWrap, CancelF = () => true };
            Assert.False(cancelled.Compute());
            Assert.Equal(TetStatus.Cancelled, cancelled.Status);
            Assert.Null(cancelled.Result);
            Assert.False(cancelled.UsedWrap);

            // 11. Empty input: Wrap is set while Result is null -> UsedWrap must be false (kills mutant: Wrap != null)
            var empty = new MeshTetrahedralization(new DMesh3());
            Assert.False(empty.Compute());
            Assert.Equal(TetStatus.WrapFailed, empty.Status);
            Assert.NotNull(empty.Wrap);
            Assert.Null(empty.Result);
            Assert.False(empty.UsedWrap);

            // 12. Wrap producing a Result with non-Success status (InputNotFollowed) -> UsedWrap must be true (kills mutant: Result != null && Wrap != null && Status == Success)
            var notFollowed = new MeshTetrahedralization(box) { Method = TetMethod.AlphaWrap, MaxRelativeDistance = 1e-9, FidelityRetries = 0 };
            Assert.False(notFollowed.Compute());
            Assert.Equal(TetStatus.InputNotFollowed, notFollowed.Status);
            Assert.NotNull(notFollowed.Wrap);
            Assert.NotNull(notFollowed.Result);
            Assert.True(notFollowed.UsedWrap);
        }
    }
}
