using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;
using Modes = gs.MeshMiteredOffset.OffsetModes;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// (#1806) A further run of MeshMiteredOffset.Compute that changes only the rounding uses the exact result of the run before (run_boolean, ExactMeshBoolean.ComputeFrom). Every test compares
    /// with the same offset where each run computes its booleans (NoExactReuseForTests): mesh, status, error text and every counter are the same, bit for bit.
    /// </summary>
    public class MeshMiteredOffsetExactReuseTests
    {
        const BindingFlags Fields = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;

        // ---- the inputs, one or more for each kind of further run ----

        static DMesh3 Box(double hx, double hy, double hz, double x = 0, double y = 0)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, y, 0), new Vector3d(hx, hy, hz)) }.Generate().MakeDMesh();
            Assert.True(new MergeCoincidentEdges(m).Apply());
            return m;
        }

        // not convex, so that every mode goes through its booleans
        static DMesh3 LShape()
        {
            var u = new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return u.Result;
        }

        // refused for a degenerate triangle: the conflict run solves it
        static MeshMiteredOffset Terrain()
        {
            DMesh3 m = MeshMiteredOffsetDegenerateLeftTests.Block(22300);
            return new MeshMiteredOffset { Mesh = m, Mode = Modes.Inward, Distance = 0.005 * m.CachedBounds.DiagonalLength };
        }

        // refused for a contact made by the rounding: the conflict run solves it
        static MeshMiteredOffset Contact()
        {
            const int seed = 1040110;
            DMesh3 m = MetamorphicGapHelpers.SeededSolid(seed, allowSlivers: false);
            return new MeshMiteredOffset { Mesh = m, Mode = Modes.Outward, Distance = (0.03 + 0.03 * new Random(unchecked(seed * 3571 + 19)).NextDouble()) * MetamorphicGapHelpers.TriBounds(m).DiagonalLength, MiterLimit = 4 };
        }

        static MeshMiteredOffset Make(string name)
        {
            MeshMiteredOffset op;
            switch (name) {
                case "terrain": return Terrain();
                case "contact": return Contact();
                case "contact, short edge":       // (the needle run between: its own operands, then the conflict run on those of the first)
                    op = Contact();
                    op.Mesh = new DMesh3(op.Mesh);
                    Assert.Equal(MeshResult.Ok, op.Mesh.SplitEdge(7, out _, 1e-9));
                    return op;
                case "small distance": {
                    DMesh3 m = Box(3, 3, 3);
                    return new MeshMiteredOffset { Mesh = m, Mode = Modes.Outward, Distance = 1e-6 * m.CachedBounds.DiagonalLength };
                }
                case "small distance, tiny box": {
                    DMesh3 m = MeshMiteredOffsetSmallDistanceTests.BoxWithTinyBox(3e-5);
                    return new MeshMiteredOffset { Mesh = m, Mode = Modes.Outward, Distance = 1e-6 * m.CachedBounds.DiagonalLength };
                }
                case "small distance and slivers":
                    return new MeshMiteredOffset { Mesh = LShape(), Mode = Modes.Outward, Distance = 5e-5, ForceRefusedRunsForTests = 2 };
                case "slivers, Outward": case "slivers, Inward": case "slivers, DoubleSided":
                    return new MeshMiteredOffset { Mesh = LShape(), Mode = (Modes)Enum.Parse(typeof(Modes), name.Substring(9)), Distance = 0.02, ForceRefusedRunsForTests = 1 };
                case "slivers, covered lines, two surfaces":
                    // (the two surfaces of the shell come from two booleans of their own, #3278)
                    return new MeshMiteredOffset { Mesh = CoveredCutLinesTests.Part("pinSmallTurned"), Mode = Modes.DoubleSided, Distance = 0.05, MinBoxOverlaps = 0, MinCrossings = 0, ForceRefusedRunsForTests = 1 };
                case "slivers, covered lines":
                    return new MeshMiteredOffset { Mesh = CoveredCutLinesTests.Part("pinTurned"), Mode = Modes.Inward, Distance = 0.05, MinBoxOverlaps = 0, MinCrossings = 0, ForceRefusedRunsForTests = 1 };
                default: throw new ArgumentException(name);
            }
        }

        public static readonly object[][] Cases = {
            // name, booleans rounded again
            new object[] { "terrain", 1 }, new object[] { "contact", 1 }, new object[] { "contact, short edge", 1 }, new object[] { "small distance", 1 }, new object[] { "small distance, tiny box", 1 },
            new object[] { "small distance and slivers", 2 }, new object[] { "slivers, Outward", 1 }, new object[] { "slivers, Inward", 1 }, new object[] { "slivers, DoubleSided", 1 },
            new object[] { "slivers, covered lines", 1 }, new object[] { "slivers, covered lines, two surfaces", 2 } };

        // ---- the comparison ----

        static string Text(object value)
        {
            switch (value) {
                case null: return "null";
                case double d: return BitConverter.DoubleToInt64Bits(d).ToString("x", CultureInfo.InvariantCulture);
                case string s: return s;
                case DMesh3 m: return "mesh " + m.TriangleCount;
                case IDictionary d: return string.Join(",", d.Keys.Cast<object>().Select(k => k + "=" + Text(d[k])).OrderBy(x => x, StringComparer.Ordinal));
                case IEnumerable e: return "[" + string.Join(",", e.Cast<object>().Select(Text)) + "]";
                default: return Convert.ToString(value, CultureInfo.InvariantCulture);
            }
        }

        static bool Plain(Type t) => t.IsPrimitive || t.IsEnum || t == typeof(string) || t == typeof(bool[]) || t == typeof(int[]) || t == typeof(List<int>) || t == typeof(Dictionary<string, long>);

        // every field of a value type, every text, list and dictionary of counts
        static List<string> State(object op, params string[] except) =>
            op.GetType().GetFields(Fields).Where(f => Plain(f.FieldType) && !except.Contains(f.Name)).OrderBy(f => f.Name, StringComparer.Ordinal).Select(f => f.Name + ": " + Text(f.Name == "resultPointId" ? Renumbered((int[])f.GetValue(op)) : f.GetValue(op))).ToList();

        // the ids of the points follow the order in which the threads found them, in every run: only which vertices share one matters
        static int[] Renumbered(int[] ids)
        {
            var first = new Dictionary<int, int>();
            return ids?.Select(id => { if (first.TryGetValue(id, out int k) == false) first[id] = k = id < 0 ? id : first.Count; return k; }).ToArray();
        }

        static string Differences(List<string> expected, List<string> actual) =>
            string.Join("\n", expected.Except(actual).Select(x => "expected " + x).Concat(actual.Except(expected).Select(x => "actual " + x)));

        static void AssertSame(MeshMiteredOffset expected, MeshMiteredOffset actual, string what)
        {
            string[] own = { "NoExactReuseForTests", "ReusedExactSolids" };
            Assert.Equal(State(expected, own), State(actual, own));
            Assert.True((expected.Result == null) == (actual.Result == null), what);
            if (expected.Result != null)
                Assert.True(ExactMeshBoolean.same_bits(expected.Result, actual.Result), what);
        }

        static MeshMiteredOffset Run(Func<MeshMiteredOffset> make, bool reuse, Action<MeshMiteredOffset> set = null)
        {
            MeshMiteredOffset op = make();
            op.NoExactReuseForTests = !reuse;
            set?.Invoke(op);
            op.Compute();
            return op;
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void EveryKindOfRun_SameOutputsAsComputedAgain(string name, int reused)
        {
            List<ExactMeshBoolean> again = new List<ExactMeshBoolean>(), used = new List<ExactMeshBoolean>();
            MeshMiteredOffset expected = Run(() => Make(name), false, o => o.BooleanCreatedHook = again.Add), actual = Run(() => Make(name), true, o => o.BooleanCreatedHook = used.Add);
            if (name != "terrain")      // (1 s each)
                Assert.True(expected.Compute() == actual.Compute());      // (each instance twice: nothing is left of the call before)
            AssertSame(expected, actual, name);
            Assert.Equal(0, expected.ReusedExactSolids);
            Assert.Equal(reused, actual.ReusedExactSolids);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, actual.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(actual.Result, checkSelfIntersections: true));

            // the booleans themselves: every field that a reader could ask, the rounding's included; not the times, and not what only the steps before the rounding use
            Assert.Equal(again.Count, used.Count);
            for (int i = 0; i < again.Count; ++i) {
                Assert.Equal("", Differences(State(again[i], NotTaken), State(used[i], NotTaken)));
                Assert.Equal(again[i].Result == null, used[i].Result == null);
                if (again[i].Rounding != null)
                    Assert.Equal(State(again[i].Rounding), State(used[i].Rounding));
            }
        }

        static readonly string[] NotTaken = {
            "KeepExactResult", "PhaseMilliseconds", "PhaseAllocatedBytes",
            // private, read by the classification alone; the public Counts have them
            "windingSides", "windingExactSides", "coplanarTests", "antipodalPrepared" };

        // a kept boolean is not changed by the one that starts from it: the next run starts from it again
        [Fact]
        public void ComputeFrom_TheKeptBooleanStays()
        {
            ExactMeshBoolean make(bool keep, double area) => new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union) {
                SafeRounding = true, StrictRounding = true, RoundingDegenerateArea = area, KeepExactResult = keep };
            ExactMeshBoolean kept = make(true, 1e-12), plain = make(false, 1e-3);
            Assert.True(kept.Compute() && kept.HasExactResult);
            Assert.NotNull(kept.Arrangement);
            List<string> before = State(kept);
            var first = new DMesh3(kept.Result);
            plain.Compute();
            Assert.False(plain.HasExactResult);
            for (int run = 0; run < 2; ++run) {
                ExactMeshBoolean op = make(false, 1e-3);
                Assert.True(kept.SameBeforeRounding(op));
                Assert.Equal(plain.Status == ExactMeshBoolean.BooleanStatus.Success, op.ComputeFrom(kept));
                Assert.Equal("", Differences(State(plain, NotTaken), State(op, NotTaken)));
                Assert.True(ExactMeshBoolean.same_bits(plain.Result, op.Result));
                Nudge(op.Result);
            }
            Assert.Equal(before, State(kept));
            // (the counts it hands on are those from before a rounding)
            object exact = typeof(ExactMeshBoolean).GetField("exactResult", Fields).GetValue(kept);
            Assert.DoesNotContain(((Dictionary<string, long>)exact.GetType().GetField("Counts").GetValue(exact)).Keys, k => k.StartsWith("rounding") || k == "contacts");
            Assert.True(ExactMeshBoolean.same_bits(first, kept.Result));
            Assert.Throws<InvalidOperationException>(() => make(false, 1e-12).ComputeFrom(plain));
            // no copy where the rounding rewrites more than the mesh, or without the rounding
            foreach (Action<ExactMeshBoolean> set in new Action<ExactMeshBoolean>[] { b => b.SafeRounding = b.StrictRounding = false, b => b.TrackFaceProvenance = true, b => b.PreserveTriangleGroups = true,
                    b => b.ComputeExactVertices = true, b => b.RecordCertificate = true }) {
                ExactMeshBoolean op = make(true, 1e-12);
                set(op);
                Assert.True(op.Compute(), op.Error);
                Assert.False(op.HasExactResult);
            }
        }

        // a finding that the inputs above do not have (its value is 0 or false in all of them) is handed on as well
        [Theory]
        [InlineData("IntersectingPairs")] [InlineData("SelfIntersectingPairs")] [InlineData("NonManifoldEdges")] [InlineData("NonManifoldTriangles")] [InlineData("DroppedTriangles")]
        [InlineData("SplitNonManifoldEdges")] [InlineData("ConflictEdges")] [InlineData("SplitBowtieVertices")] [InlineData("Patches")] [InlineData("RemovedVertices")] [InlineData("ReorientedTriangles")]
        [InlineData("InsideOutCells")] [InlineData("InsideOutUndecided")] [InlineData("CoverCrossings")] [InlineData("CoverDeepCrossings")] [InlineData("UsedCovers")] [InlineData("UsedCore")]
        [InlineData("CoreFellBack")] [InlineData("CoreCulled")] [InlineData("CullDropped")] [InlineData("UsedCellGraph")] [InlineData("CellGraphRadialFallbacks")] [InlineData("SimplifyKernelFallbacks")]
        public void ComputeFrom_HandsOnEveryFinding(string name)
        {
            ExactMeshBoolean make() => new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union) { SafeRounding = true, KeepExactResult = true };
            ExactMeshBoolean kept = make(), op = make();
            Assert.True(kept.Compute());
            FieldInfo field = typeof(ExactMeshBoolean).GetField(name, Fields);
            object planted = field.FieldType == typeof(bool) ? !(bool)field.GetValue(kept) : Convert.ChangeType(4711, field.FieldType, CultureInfo.InvariantCulture);
            field.SetValue(kept, planted);
            kept.Counts["rounding_accepted_removed"] = 3;       // (what the rounding of the kept boolean did is not a finding of this one)
            Assert.True(op.ComputeFrom(kept));
            Assert.Equal(planted, field.GetValue(op));
            Assert.DoesNotContain("rounding_accepted_removed", op.Counts.Keys);
        }

        // a refused Compute leaves no exact result of the call before
        [Fact]
        public void HasExactResult_NotAfterARefusal()
        {
            var op = new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union) { SafeRounding = true, KeepExactResult = true };
            Assert.True(op.Compute() && op.HasExactResult);
            op.MaxPieces = 1;
            Assert.False(op.Compute() || op.HasExactResult);
        }

        [Fact]
        public void ComputeFrom_Cancelled_NoResult()
        {
            var kept = new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union) { SafeRounding = true, KeepExactResult = true };
            Assert.True(kept.Compute());
            using (var source = new CancellationTokenSource()) {
                source.Cancel();
                var op = new ExactMeshBoolean(kept.MeshA, kept.MeshB, ExactMeshBoolean.Operations.Union) { SafeRounding = true, Cancellation = source.Token };
                Assert.False(op.ComputeFrom(kept));
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
                Assert.Null(op.Rounding);
            }
        }

        // each setting before the rounding, and each bit of the operands, makes it another boolean; a setting of the rounding does not
        [Fact]
        public void SameBeforeRounding_EverySettingAndBitCounts()
        {
            ExactMeshBoolean make() => new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union) { CoverMesh = Box(0.5, 0.5, 0.5) };
            ExactMeshBoolean kept = make();
            Assert.True(kept.SameBeforeRounding(make()));
            var other = new Action<ExactMeshBoolean>[] {
                b => b.Operation = ExactMeshBoolean.Operations.Difference, b => b.SafeRounding = !b.SafeRounding, b => b.AllowOpenMeshes = !b.AllowOpenMeshes, b => b.RefuseInsideOutInputs = !b.RefuseInsideOutInputs, b => b.CountInsideOutCells = !b.CountInsideOutCells, b => b.MaxPieces = 7,
                b => b.CellGraphMinMeshes++, b => b.CellGraphMinPatches++, b => b.CullOutsideA = !b.CullOutsideA, b => b.OnlyAskCovers = true, b => b.CoverMinCrossings++, b => b.CoverMaxCrossings = 5,
                b => b.CoversMayBeNegative = true, b => b.CoverCore = _ => null, b => b.CoreAgrees = _ => true, b => b.CoverMesh = null, b => b.MeshB = new DMesh3(), b => b.Meshes = new List<DMesh3> { b.MeshA, b.MeshB },
                b => b.WindingPredicate = w => w[0] > 0, b => Nudge(b.MeshA), b => Nudge(b.MeshB), b => Nudge(b.CoverMesh)
            };
            for (int i = 0; i < other.Length; ++i) {
                ExactMeshBoolean op = make();
                other[i](op);
                Assert.False(kept.SameBeforeRounding(op), "setting " + i);
                Assert.False(op.SameBeforeRounding(kept), "setting " + i);
            }
            ExactMeshBoolean rounding = make();
            rounding.StrictRounding = true; rounding.RoundingDegenerateArea = 1e-9; rounding.RoundingLastOrders = 3; rounding.RoundingConflictSearch = true; rounding.AcceptThinRemovedThickness = 1e-3;
            Assert.True(kept.SameBeforeRounding(rounding));
        }

        static void Nudge(DMesh3 m)
        {
            int v = m.MaxVertexID - 1;
            Vector3d p = m.GetVertex(v);
            m.SetVertex(v, new Vector3d(p.x, p.y, BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(p.z) + 1)));
        }

        [Fact]
        public void SameBits_ZeroSigns_Order_AndHoles()
        {
            DMesh3 tetra(double zero, bool turned, int extra)
            {
                var m = new DMesh3();
                foreach (var p in new[] { new Vector3d(zero, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) })
                    m.AppendVertex(p);
                m.AppendTriangle(turned ? 2 : 0, turned ? 0 : 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(2, 0, 3);
                for (int i = 0; i < extra; ++i)
                    m.AppendVertex(Vector3d.One);
                return m;
            }
            DMesh3 a = tetra(0.0, false, 0), hole = tetra(0.0, false, 0), otherHole = tetra(0.0, false, 0);
            Assert.True(ExactMeshBoolean.same_bits(a, tetra(0.0, false, 0)));
            Assert.True(ExactMeshBoolean.same_bits(null, null));
            Assert.False(ExactMeshBoolean.same_bits(a, null) || ExactMeshBoolean.same_bits(null, a));
            Assert.False(ExactMeshBoolean.same_bits(a, tetra(-0.0, false, 0)));
            Assert.False(ExactMeshBoolean.same_bits(a, tetra(0.0, false, 1)));
            // the same triangle from another corner on: another order of the edges
            var turned = new DMesh3(a);
            Assert.Equal(MeshResult.Ok, turned.SetTriangle(0, new Index3i(2, 1, 0)));
            Assert.False(ExactMeshBoolean.same_bits(a, turned));
            hole.RemoveTriangle(1, false);
            otherHole.RemoveTriangle(2, false);
            Assert.False(ExactMeshBoolean.same_bits(hole, otherHole));
            Assert.False(ExactMeshBoolean.same_bits(a, hole));
        }

        // a further run whose operands changed after all computes them: here the distance, set before the last run
        [Fact]
        public void OtherOperandsInTheLastRun_AreComputed()
        {
            Action<MeshMiteredOffset> set = o => o.ConflictRunSetupForTests = () => o.Distance *= 1.25;
            MeshMiteredOffset expected = Run(Contact, false, set), actual = Run(Contact, true, set);
            Assert.Equal(1, actual.ConflictRuns);
            Assert.Equal(0, actual.ReusedExactSolids);
            AssertSame(expected, actual, "distance");
        }

        // two boxes that overlap: the input is united and rounded first, by a boolean that every run computes. What the runs make of it is compared, not assumed to be the same
        [Fact]
        public void AnInputThatOverlapsItself_SameOutputs()
        {
            MeshMiteredOffset make()
            {
                DMesh3 m = Box(1, 0.5, 0.25);
                MeshEditor.Append(m, Box(0.5, 0.75, 0.125, 0.8, 0.3));
                return new MeshMiteredOffset { Mesh = m, Mode = Modes.Outward, Distance = 0.02, ForceRefusedRunsForTests = 1 };
            }
            MeshMiteredOffset expected = Run(make, false), actual = Run(make, true);
            AssertSame(expected, actual, "overlap");
            Assert.Equal(1, actual.ReusedExactSolids);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, actual.Status);
        }

        // the core of a boolean is made of the work mesh and the distance, which the operands need not show
        [Fact]
        public void TheDistanceAndTheWorkMeshCount()
        {
            ExactMeshBoolean make() => new ExactMeshBoolean(Box(1, 0.5, 0.25), Box(0.25, 0.5, 0.25, 0.75, 0.75), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            var op = new MeshMiteredOffset();
            Assert.True(op.run_boolean(make(), Box(1, 1, 1), 0.1));
            foreach ((DMesh3 work, double d, int reused) in new[] { (Box(1, 1, 1), 0.2, 0), (Box(1, 1, 1), 0.10000000000000002, 0), (Box(1, 1, 2), 0.1, 0), (Box(1, 1, 1), 0.1, 1), (Box(1, 1, 2), 0.1, 2) }) {
                Assert.True(op.run_boolean(make(), work, d));
                Assert.Equal(reused, op.ReusedExactSolids);
            }
        }

        // the snapshot of the provenance hook reads the arrangement: with it every run computes its own
        [Fact]
        public void WithTheProvenanceHook_EveryRunHasItsArrangement()
        {
            int seen = 0;
            MeshMiteredOffset op = Run(() => Make("slivers, Outward"), true, o => o.ArrangementProvenanceHook = s => { Assert.NotNull(s.Boolean.Arrangement); ++seen; });
            Assert.Equal((2, 0), (seen, op.ReusedExactSolids));
        }

        // a run that succeeds at once has nothing to reuse, and no boolean is held after Compute. Between the runs only the exact results are held, and those of the needle run are let go
        [Fact]
        public void WhatIsHeld()
        {
            foreach (string name in new[] { "contact", "contact, short edge", "slivers, Outward" }) {
                bool further = false;
                MeshMiteredOffset op = Run(() => Make(name), true, o => {
                    o.ConflictRunSetupForTests = () => { Assert.Single(o.keptBooleans); Assert.False(o.keptBooleans[0].NeedleRun); };
                    o.BooleanCreatedHook = b => {
                        foreach (MeshMiteredOffset.KeptBoolean k in o.keptBooleans) {
                            Assert.Null(k.Boolean.Arrangement);
                            Assert.True(k.Boolean.HasExactResult);
                            further = true;
                        }
                    };
                });
                Assert.True(further);
                Assert.Empty(op.keptBooleans);
                op.ForceRefusedRunsForTests = 0;
                op.Mesh = LShape();
                op.Distance = 0.02;
                op.Mode = Modes.Outward;
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(0, op.ReusedExactSolids);
                Assert.Empty(op.keptBooleans);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllFrames_SameOutputsAsComputedAgain(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            MeshMiteredOffset make()
            {
                MeshMiteredOffset op = Contact();
                op.Mesh = Invariance.Transformed(op.Mesh, s);
                op.Distance = s.ApplyLength(op.Distance);
                return op;
            }
            MeshMiteredOffset expected = Run(make, false), actual = Run(make, true);
            AssertSame(expected, actual, frame);
            Assert.Equal(actual.ConflictRuns, actual.ReusedExactSolids);
            if (s.IsExact) {
                Assert.Equal(1, actual.ReusedExactSolids);
                Assert.Equal("", Invariance.Difference(Invariance.Transformed(Run(Contact, true).Result, s), actual.Result));
            }
        }

        [Fact]
        public void SerialEqualsParallel_AndRepeated()
        {
            MeshMiteredOffset parallel = Run(Contact, true), repeated = Run(Contact, true), serial;
            bool before = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                serial = Run(Contact, true);
            } finally {
                gParallel.SerialOnThisThread = before;
            }
            AssertSame(parallel, repeated, "repeated");
            AssertSame(parallel, serial, "serial");
            Assert.Equal(1, serial.ReusedExactSolids);
        }
    }
}
