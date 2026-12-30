using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Edit = g3.MeshRoundingRepair.ScriptEdit;
using Kind = g3.MeshRoundingRepair.ScriptKind;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The measured drift of MeshRoundingRepair (#2641, docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md section 9): where defects are left, the
    /// distance to the surface at the start is measured around them and replaces the carried bounds. A rounded box with noise and
    /// its triangles in a shuffled order: its mitered offset was refused with one degenerate triangle left, because the vertices next to
    /// it had slid along a flat crease. The scripted cases check the measured records against the distance of the surfaces.
    /// </summary>
    public class MeshRoundingRepairMeasuredDriftTests
    {
        // a cube grid blended towards the sphere by 0.1 with noise 1e-3, its triangles shuffled and rotated
        static DMesh3 RoundedBox(int order)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 6 }.Generate().MakeDMesh();
            var rng = new Random(2);
            foreach (int v in m.VertexIndices().ToList()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, Vector3d.Lerp(p, p.Normalized * Math.Sqrt(3), 0.1) + 1e-3 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
            }
            var r = new DMesh3();
            foreach (int v in m.VertexIndices())
                r.AppendVertex(m.GetVertex(v));
            List<Index3i> tris = m.TriangleIndices().Select(t => m.GetTriangle(t)).ToList();
            rng = new Random(order * 7919 + 1);
            for (int i = tris.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (tris[i], tris[j]) = (tris[j], tris[i]);
            }
            foreach (Index3i f in tris) {
                int k = rng.Next(3);
                r.AppendTriangle(f[k], f[(k + 1) % 3], f[(k + 2) % 3]);
            }
            return r;
        }

        static MeshMiteredOffset Offset(DMesh3 m, bool measured, int maxPasses = -1)
        {
            var op = new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.005 * m.CachedBounds.DiagonalLength, MiterLimit = 4,
                CanonicalInputOrderEnabled = false
            };
            // (without it nor the other edit orders of the last run, #2764, and the cure of leftovers, #4491: they may repair the same case)
            op.BooleanCreatedHook = b => {
                if (maxPasses >= 0)
                    b.FirstRepairMaxPassesForTests = maxPasses;
                if (measured == false) {
                    b.RoundingLastOrders = 0;
                    b.RoundingLeftoverCure = false;
                }
            };
            Exec(measured, () => op.Compute());
            return op;
        }

        static void Exec(bool measured, Action run)
        {
            // (without it, nor the joint sample stage after it, which repairs some of the states it leaves)
            MeshRoundingRepair.NoMeasuredDriftOnThisThread = MeshRoundingRepair.NoJointSampleOnThisThread = !measured;
            try {
                run();
            } finally {
                MeshRoundingRepair.NoMeasuredDriftOnThisThread = MeshRoundingRepair.NoJointSampleOnThisThread = false;
            }
        }

        // the repair of the offset's exact result alone: the rounded mesh as the boolean hands it over, and the repair's settings
        sealed class Case
        {
            public DMesh3 Start;
            MeshRoundingRepair settings;

            public static Case Of(int order)
            {
                MeshRoundingRepair s = null;
                var op = new MeshMiteredOffset {
                    Mesh = RoundedBox(order), Mode = MeshMiteredOffset.OffsetModes.Outward, MiterLimit = 4, CanonicalInputOrderEnabled = false
                };
                op.Distance = 0.005 * op.Mesh.CachedBounds.DiagonalLength;
                ExactMeshBoolean boolean = null;
                op.BooleanCreatedHook = b => { b.FirstRepairMaxPassesForTests = 0; b.RoundingLeftoverCure = false; boolean = b; };
                op.Compute();
                s = boolean.Rounding;
                return new Case { Start = new DMesh3(s.Mesh), settings = s };
            }

            // the cluster of MeshRoundingRepairTestsJointMove.RunCluster
            public static Case OfCluster(int k)
            {
                DMesh3 m = DegenerateFamilies.Make(DegenerateFamilies.Family.Cluster, k, 1, 8);
                var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { FirstRepairMaxPassesForTests = 0, RoundingLeftoverCure = false };
                op.Compute();
                return new Case { Start = new DMesh3(op.Rounding.Mesh), settings = op.Rounding };
            }

            public MeshRoundingRepair Repair(double scale = 1)
            {
                var m = new DMesh3(Start);
                foreach (int v in m.VertexIndices().ToList())
                    m.SetVertex(v, scale * m.GetVertex(v));
                return new MeshRoundingRepair(m) {
                    SharedPositionsTouch = true, FixedVertexF = settings.FixedVertexF, FixedWhereCoarse = false, PointIdF = settings.PointIdF,
                    ExactVertexF = settings.ExactVertexF, MaxDisplacement = settings.MaxDisplacement, DegenerateArea = settings.DegenerateArea,
                    MaxPairTests = settings.MaxPairTests, UlpFactor = settings.UlpFactor, AbsoluteTolerance = settings.AbsoluteTolerance
                };
            }
        }

        static readonly Lazy<Case> Refused = new Lazy<Case>(() => Case.Of(2));

        static double OneSided(DMesh3 from, DMesh3 to, int samples)
        {
            var tree = new DMeshAABBTree3(to, true);
            var rng = new Random(5);
            double most = 0;
            foreach (int t in from.TriangleIndices()) {
                Index3i f = from.GetTriangle(t);
                Vector3d a = from.GetVertex(f.a), b = from.GetVertex(f.b), c = from.GetVertex(f.c);
                for (int i = 0; i < samples; ++i) {
                    double u = i == 1 ? 1 : i == 0 || i == 2 ? 0 : rng.NextDouble(), v = i == 2 ? 1 : i <= 1 ? 0 : rng.NextDouble();
                    if (u + v > 1) { u = 1 - u; v = 1 - v; }
                    Vector3d p = a + u * (b - a) + v * (c - a);
                    Index3i n = to.GetTriangle(tree.FindNearestTriangle(p));
                    most = Math.Max(most, new DistPoint3Triangle3(p, new Triangle3d(to.GetVertex(n.a), to.GetVertex(n.b), to.GetVertex(n.c))).Get());
                }
            }
            return most;
        }

        [Fact]
        public void RefusedOffset_IsRepaired_AndItsVolumeIsThatOfAnotherOrder()
        {
            var before = Offset(RoundedBox(2), false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, before.Status);
            Assert.Contains("0 intersecting pairs, 1 degenerate triangles, 0 contacts", before.Error);
            var after = Offset(RoundedBox(2), true);
            Assert.True(after.Status == MeshMiteredOffset.OffsetStatus.Success, after.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(after.Result));
            var other = Offset(RoundedBox(0), true);
            Assert.True(other.Status == MeshMiteredOffset.OffsetStatus.Success, other.Error);
            double v0 = Volume(after.Result), v1 = Volume(other.Result);
            Assert.True(Math.Abs(v0 - v1) <= 1e-8 * v1, $"{v0:R} {v1:R}");
        }

        // the last run of a refused offset tries the other edit orders (#2764): the same refusal, with the two stages that repair it switched off. The same
        // result again, and in another 2^k frame. (Slow: each case makes two whole offsets of four repairs, 3 s each)
        [Theory]
        [Trait("Category", "Slow")]
        [InlineData(1)]
        [InlineData(4096)]
        public void TheLastRun_TriesTheOtherOrders(double scale)
        {
            DMesh3 one = LastRun.Value, other = OtherOrders(scale);
            foreach (int v in other.VertexIndices().ToList())
                other.SetVertex(v, other.GetVertex(v) / scale);
            Assert.Equal("", Invariance.Difference(one, other));
        }

        static readonly Lazy<DMesh3> LastRun = new Lazy<DMesh3>(() => OtherOrders(1));

        static DMesh3 OtherOrders(double scale)
        {
            DMesh3 m = RoundedBox(2);
            foreach (int v in m.VertexIndices().ToList())
                m.SetVertex(v, scale * m.GetVertex(v));
            var op = new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.005 * m.CachedBounds.DiagonalLength, MiterLimit = 4,
                CanonicalInputOrderEnabled = false
            };
            var orders = new List<int>();
            op.BooleanCreatedHook = b => { orders.Add(b.RoundingLastOrders); Assert.Equal(0, b.RoundingRetryOrders); };
            Exec(false, () => op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal(1, op.ConflictRuns);
            Assert.Equal(new[] { 0, 3 }, orders);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            return op.Result;
        }

        // the first repair of the last run has the joint sample and the conflict search; with 6 to 20 flat triangles left the orders follow, with the search too
        [Theory]
        [Trait("Category", "Slow")]     // (whole offsets, 3 s each)
        [InlineData(5e-7, true)]
        [InlineData(4e-7, false)]
        public void TheLastRun_HasEveryStage_AndTakesUpTo20FlatTriangles(double firstBound, bool solved)
        {
            DMesh3 m = RoundedBox(0);
            ExactMeshBoolean firstRun = null, lastRun = null;
            var op = new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.005 * m.CachedBounds.DiagonalLength, MiterLimit = 4,
                CanonicalInputOrderEnabled = false,
                BooleanCreatedHook = b => { b.FirstRepairMaxDisplacementForTests = firstBound; b.RetryMaxDisplacementForTests = 1e-5; firstRun = firstRun ?? b; lastRun = b; }
            };
            Assert.Equal(solved, op.Compute());
            Assert.Equal(1, op.ConflictRuns);
            // (11 flat triangles left by the first repair, and 22, which are too many)
            Assert.Equal(solved ? new[] { 1 } : new int[0], lastRun.RetryOrdersForTests);
            Assert.True(lastRun.Rounding.ConflictSearch);
            Assert.True(lastRun.Rounding.JointSampleDegenerateOnly);
            Assert.True(lastRun.Rounding.JointSampleLong);
            Assert.False(firstRun.Rounding.JointSampleLong);
            if (solved)
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        [Fact]
        public void Repair_IsClean_WithinTheSameBound_BothWays()
        {
            MeshRoundingRepair without = Refused.Value.Repair(), with = Refused.Value.Repair();
            Exec(false, () => Assert.False(without.Apply()));
            Assert.Equal(1, without.RemainingDegenerate);
            Assert.Equal(0, without.MeasuredDriftRounds);
            Assert.True(with.Apply());
            Assert.Equal(1, with.MeasuredDriftRounds);
            Assert.Equal(without.MaxLength, with.MaxLength);
            Assert.True(with.MaxDrift <= with.MaxLength);
            double slack = 1e-14;
            Assert.True(OneSided(with.Mesh, Refused.Value.Start, 12) <= with.MaxDrift + slack);
            Assert.True(OneSided(Refused.Value.Start, with.Mesh, 12) <= with.MaxDrift + slack);
            // (the measurement stays small: it cuts along the sides of the triangles, 172 parts here; halving alone needs over 1e4)
            Assert.InRange(with.MeasuredDriftParts, 1, 2000);
        }

        [Fact]
        public void Repair_Pow2ScalesBitIdentical_ReuseSameAsFresh_CheckModeAgrees()
        {
            MeshRoundingRepair r0 = Refused.Value.Repair();
            Assert.True(r0.Apply());
            foreach (double scale in new[] { 1024.0, 1.0 / 4096 }) {
                MeshRoundingRepair r = Refused.Value.Repair(scale);
                Assert.True(r.Apply());
                Assert.Equal(r0.MeasuredDriftParts, r.MeasuredDriftParts);
                foreach (int v in r.Mesh.VertexIndices().ToList())
                    r.Mesh.SetVertex(v, r.Mesh.GetVertex(v) / scale);
                Assert.Equal("", Invariance.Difference(r0.Mesh, r.Mesh));
            }
            DMesh3 first = r0.Mesh;
            r0.Mesh = Refused.Value.Repair().Mesh;
            Assert.True(r0.Apply());
            Assert.Equal(1, r0.MeasuredDriftRounds);
            Assert.Equal("", Invariance.Difference(first, r0.Mesh));
        }

        [Fact]
        public void CleanWithoutTheStage_SameBits()
        {
            Case clean = Case.Of(0);
            MeshRoundingRepair without = clean.Repair(), with = clean.Repair();
            Exec(false, () => Assert.True(without.Apply()));
            Assert.True(with.Apply());
            Assert.Equal(0, with.MeasuredDriftRounds);
            Assert.Equal(0, with.MeasuredDriftParts);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        // ---- the measured records against the distance of the surfaces, on scripted edits of the tent (MeshRoundingRepairTestsDriftReference) ----

        static Edit Measure(int v) => new Edit { Kind = Kind.Measure, A = v };

        static MeshRoundingRepair Run(DMesh3 m, List<Edit> script)
        {
            var r = new MeshRoundingRepair(m) {
                MaxDisplacement = 1, SharedPositionsTouch = true, RemoveTinyComponents = false, Script = script, MeasuredTarget = 1e-3
            };
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                r.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.True(r.ScriptAccepted.Count == script.Count && r.ScriptAccepted.All(ok => ok), string.Join(",", r.ScriptAccepted));
            return r;
        }

        public static IEnumerable<object[]> CaseNames() => MeshRoundingRepairTestsDriftReference.CaseNames();

        [Theory]
        [MemberData(nameof(CaseNames))]
        public void Script_MeasuredRecordsBoundTheDistance_AndAreTight(string name)
        {
            DMesh3 start = MeshRoundingRepairTestsDriftReference.TentCase(name, out List<Edit> script, out int far, out Vector3d step);
            DMesh3 carried = new DMesh3(start), m = new DMesh3(start);
            double sum = Run(carried, script).LargestBound();
            MeshRoundingRepair r = Run(m, script.Append(Measure(far)).ToList());
            Assert.Equal("", Invariance.Difference(carried, m));
            double distance = Math.Max(OneSided(m, start, 200), OneSided(start, m, 200)), bound = r.LargestBound();
            Assert.True(distance <= bound + 1e-12, $"{name}: distance {distance:R}, records {bound:R}");
            Assert.True(bound <= sum + 1e-12, $"{name}: measured {bound:R}, carried {sum:R}");
            Assert.True(bound <= 1.25 * distance + 0.005, $"{name}: distance {distance:R}, records {bound:R}");
            // and an edit after the measurement adds to what was measured
            DMesh3 later = new DMesh3(start);
            script = script.Append(Measure(far)).Append(new Edit { Kind = Kind.Move, A = far, P = m.GetVertex(far) + step }).ToList();
            r = Run(later, script);
            distance = Math.Max(OneSided(later, start, 200), OneSided(start, later, 200));
            Assert.True(distance <= r.LargestBound() + 1e-12, $"{name}, moved: distance {distance:R}, records {r.LargestBound():R}");
        }

        // a vertex moved within its flat surroundings and back in: the carried bound is the length of the slide, the measured one 0
        [Fact]
        public void Script_SlideInAPlane_CostsNothingAfterTheMeasurement()
        {
            DMesh3 start = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 6 }.Generate().MakeDMesh();
            int v = start.VertexIndices().First(i => { Vector3d p = start.GetVertex(i); return p.z == 1 && Math.Abs(p.x) < 0.3 && Math.Abs(p.y) < 0.3; });
            var slide = new Edit { Kind = Kind.Move, A = v, P = start.GetVertex(v) + new Vector3d(0.1, 0.05, 0) };
            Assert.Equal(new Vector3d(0.1, 0.05, 0).Length, Run(new DMesh3(start), new List<Edit> { slide }).LargestBound(), 12);
            // (at most the target 1e-3 of the diagonal sqrt(12))
            Assert.InRange(Run(new DMesh3(start), new List<Edit> { slide, Measure(v) }).LargestBound(), 0, 1e-3 * 3.4642);
        }

        // ---- what the records vouch for, not only the largest one ----

        static DMesh3 Grid(int edgeVertices) =>
            new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = edgeVertices }.Generate().MakeDMesh();

        // The distance of p from a triangle, good to a few ulps of the coordinates also on a needle: to its sides, and in a frame along its
        // longest side where p is over its inside. (DistPoint3Triangle3 is up to 6e-7 too large over the inside of a triangle of 0.2 by 1e-6)
        static double Distance(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            double side(Vector3d u, Vector3d v)
            {
                Vector3d e = v - u;
                double l = e.LengthSquared;
                return p.Distance(u + (l > 0 ? MathUtil.Clamp((p - u).Dot(e) / l, 0, 1) : 0) * e);
            }
            double d = Math.Min(side(a, b), Math.Min(side(b, c), side(c, a)));
            double ab = a.Distance(b), bc = b.Distance(c), ca = c.Distance(a);
            if (bc >= ab && bc >= ca)
                (a, b, c) = (b, c, a);
            else if (ca >= ab && ca >= bc)
                (a, b, c) = (c, a, b);
            double length = a.Distance(b);
            if (length == 0)
                return d;
            Vector3d x = (b - a) / length;
            bool nearA = c.DistanceSquared(a) < c.DistanceSquared(b);
            Vector3d h = nearA ? c - a : c - b;
            double along = h.Dot(x) + (nearA ? 0 : length);
            h -= h.Dot(x) * x;
            h -= h.Dot(x) * x;
            double height = h.Length;
            if (height < 1e-15)
                return d;
            Vector3d y = h / height;
            double px = (p - a).Dot(x), py = (p - a).Dot(y), f = py / height;
            if (f >= 0 && f <= 1 && px >= f * along && px <= length + f * (along - length))
                d = Math.Min(d, (p - a - px * x - py * y).Length);
            return d;
        }

        static List<Vector3d> Samples(Vector3d a, Vector3d b, Vector3d c, int n)
        {
            var list = new List<Vector3d>();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n - i; ++j)
                    list.Add((i * a + j * b + (n - i - j) * c) / n);
            return list;
        }

        // the two halves of the invariant (section 9): every point of a record's anchors is within its carried bound of the surface at the
        // start, and every point of that surface is within the carried bound of the anchors of some record. The largest excess of each
        static (double anchors, double start) Excess(MeshRoundingRepair r, DMesh3 start)
        {
            List<(Vector3d a, Vector3d b, Vector3d c)> s0 = start.TriangleIndices().Select(t => {
                Index3i f = start.GetTriangle(t);
                return (start.GetVertex(f.a), start.GetVertex(f.b), start.GetVertex(f.c));
            }).ToList();
            var records = r.Records();
            double e1 = 0, e2 = 0;
            foreach (var g in records)
                foreach (Vector3d p in Samples(g.a, g.b, g.c, 3))
                    e1 = Math.Max(e1, s0.Min(t => Distance(p, t.a, t.b, t.c)) - g.carry);
            foreach (var t in s0)
                foreach (Vector3d p in Samples(t.a, t.b, t.c, 5))
                    e2 = Math.Max(e2, records.Min(g => Distance(p, g.a, g.b, g.c) - g.carry));
            return (e1, e2);
        }

        // random moves (some in the plane of the vertex' first triangle), contractions and flips with measurements between them. The bound
        // is a few hundredths of the box, so a measurement replaces the records of a neighbourhood only
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        [InlineData(6)]
        // (flat boxes that miss the start by an ulp where the records are widened by their bound only, without the margin for the rounding)
        [InlineData(19)]
        [InlineData(27)]
        public void Script_RandomEditsAndMeasurements_EveryRecordHolds(int seed)
        {
            DMesh3 start = Grid(5);
            var rng = new Random(seed);
            double bound = 0.06;
            Vector3d random(double size) => size * new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1);
            if (seed % 2 == 0)
                foreach (int v in start.VertexIndices().ToList())
                    start.SetVertex(v, start.GetVertex(v) + random(0.03));
            List<int> ids = start.VertexIndices().ToList();
            var script = new List<Edit>();
            for (int i = 0; i < 60; ++i) {
                int v = ids[rng.Next(ids.Count)], n = start.VtxVerticesItr(v).First();
                Vector3d p = start.GetVertex(v), q = start.GetVertex(n);
                double kind = rng.NextDouble();
                if (kind < 0.35)
                    script.Add(new Edit { Kind = Kind.Move, A = v, P = p + random(0.03) });
                else if (kind < 0.55)
                    script.Add(new Edit { Kind = Kind.Move, A = v, P = p + 0.1 * rng.NextDouble() * (q - p) });
                else if (kind < 0.7)
                    script.Add(new Edit { Kind = Kind.Collapse, A = v, B = n, P = q });
                else
                    script.Add(Measure(v));
            }
            DMesh3 m = new DMesh3(start);
            var r = new MeshRoundingRepair(m) {
                MaxDisplacement = bound / start.CachedBounds.DiagonalLength, SharedPositionsTouch = true, RemoveTinyComponents = false,
                Script = script, MeasuredTarget = 0.05
            };
            r.Apply();
            int measured = script.Zip(r.ScriptAccepted, (e, ok) => ok && e.Kind == Kind.Measure).Count(x => x);
            int moved = script.Zip(r.ScriptAccepted, (e, ok) => ok && e.Kind != Kind.Measure).Count(x => x);
            Assert.True(measured >= 3 && moved >= 15, $"{measured} measurements, {moved} edits");
            (double anchors, double back) = Excess(r, start);
            Assert.True(anchors <= 1e-12 && back <= 1e-12, $"excess {anchors:R}, {back:R}");
        }

        // a spike of 0.2 on a flat face is removed and leaves a ghost: a measurement at a short edge next to it has to look where that
        // ghost vouched for the spike, or nothing says any more that the spike was there
        // (with a second box 0.05 above the spike: that one is near to where the spike was, but does not count)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Script_RemovedSpike_StaysMeasuredWhenItsGhostIsDropped(bool boxAbove)
        {
            DMesh3 start = Grid(4);
            int t = start.TriangleIndices().First(i => start.GetTriVertex(i, 0).z == 1 && start.GetTriVertex(i, 1).z == 1 && start.GetTriVertex(i, 2).z == 1);
            Index3i f = start.GetTriangle(t);
            // (the triangle at a short edge a-x is split by the spike's tip. Without the tip it carries the 0.2, and the contraction of x
            // makes it a ghost: nothing else knows of the spike then)
            Assert.Equal(MeshResult.Ok, start.SplitEdge(f.a, f.b, out DMesh3.EdgeSplitInfo split));
            int x = split.vNew;
            start.SetVertex(x, start.GetVertex(f.a) + (start.GetVertex(f.b) - start.GetVertex(f.a)) / 32);
            Assert.Equal(MeshResult.Ok, start.PokeTriangle(start.FindTriangle(f.a, x, f.c), out DMesh3.PokeTriangleInfo poke));
            int tip = poke.new_vid;
            start.SetVertex(tip, start.GetVertex(tip) + 0.2 * Vector3d.AxisZ);
            var script = new List<Edit> {
                new Edit { Kind = Kind.RemoveVertex, A = tip },
                new Edit { Kind = Kind.Collapse, A = x, B = f.a, P = start.GetVertex(f.a) },
                Measure(f.a)
            };
            if (boxAbove) {
                DMesh3 above = Grid(4);
                MeshTransforms.Translate(above, 0, 0, 2.25);
                new MeshEditor(start).AppendMesh(above);
            }
            DMesh3 m = new DMesh3(start);
            MeshRoundingRepair r = Run(m, script);
            Assert.True(r.LargestBound() >= 0.2 - 1e-12, $"{r.LargestBound():R}");
            (double anchors, double back) = Excess(r, start);
            Assert.True(anchors <= 1e-12 && back <= 1e-12, $"excess {anchors:R}, {back:R}");
        }

        // two boxes 0.05 apart: a vertex moved by 0.045 towards the other box is close to that one, but not to where its own was
        [Fact]
        public void Script_AnotherComponentDoesNotCount()
        {
            DMesh3 start = Grid(5);
            int v = start.VertexIndices().First(i => start.GetVertex(i).x == 1 && Math.Abs(start.GetVertex(i).y) < 0.1 && Math.Abs(start.GetVertex(i).z) < 0.1);
            DMesh3 other = Grid(5);
            MeshTransforms.Translate(other, 2.05, 0, 0);
            new MeshEditor(start).AppendMesh(other);
            var script = new List<Edit> { new Edit { Kind = Kind.Move, A = v, P = start.GetVertex(v) + 0.045 * Vector3d.AxisX }, Measure(v) };
            double bound = Run(new DMesh3(start), script).LargestBound();
            Assert.InRange(bound, 0.045 - 1e-12, 0.045 + 0.005);
        }

        // ---- the stage's place in Apply: its snapshot, its limits, its cost ----

        // the refused case and a thin box with an edge split at its middle: far from the offset, or inside it with one vertex shared (so
        // the box of the component, and the bound, stay)
        static MeshRoundingRepair WithThinBox(bool shared)
        {
            MeshRoundingRepair r = Refused.Value.Repair();
            DMesh3 m = r.Mesh;
            int n = m.MaxVertexID, at = m.VertexIndices().OrderByDescending(v => m.GetVertex(v).x).First();
            DMesh3 thin = new GridBox3Generator { Box = new Box3d(new Vector3d(5, 0, 0), new Vector3d(0.1, 0.1, 1e-13)), EdgeVertices = 2 }.Generate().MakeDMesh();
            Assert.Equal(MeshResult.Ok, thin.SplitEdge(thin.EdgeIndices().First(), out DMesh3.EdgeSplitInfo _));
            Vector3d outward = m.GetVertex(at);
            int corner = thin.VertexIndices().OrderByDescending(v => thin.GetVertex(v).x * outward.x + thin.GetVertex(v).y * outward.y).First();
            Vector3d shift = shared ? m.GetVertex(at) - thin.GetVertex(corner) : Vector3d.Zero;
            var to = new Dictionary<int, int>();
            foreach (int v in thin.VertexIndices())
                to[v] = shared && v == corner ? at : m.AppendVertex(thin.GetVertex(v) + shift);
            foreach (Index3i t in thin.Triangles())
                Assert.True(m.AppendTriangle(to[t.a], to[t.b], to[t.c]) >= 0);
            Func<int, bool> fixedF = r.FixedVertexF, exactF = r.ExactVertexF;
            Func<int, int> pointF = r.PointIdF;
            if (fixedF != null)
                r.FixedVertexF = v => v < n && fixedF(v);
            if (exactF != null)
                r.ExactVertexF = v => v < n && exactF(v);
            if (pointF != null)
                r.PointIdF = v => v < n ? pointF(v) : -1 - v;
            return r;
        }

        // the offset is one component (by its vertices) with the thin box then, and the surface at the start holds the box that is gone: it is
        // not measured against
        [Fact]
        public void RemovedShellThatSharedAVertex_LeavesTheComponentUnmeasured()
        {
            MeshRoundingRepair r = WithThinBox(true);
            bool clean = r.Apply();
            Assert.False(clean, $"{r.RemovedComponents} {r.MeasuredDriftRounds}");
            Assert.Equal(1, r.RemovedComponents);
            Assert.Equal(1, r.RemainingDegenerate);
            Assert.Equal(0, r.MeasuredDriftRounds);
            // (and the next Apply starts without that)
            r.Mesh = Refused.Value.Repair().Mesh;
            Assert.True(r.Apply());
            Assert.Equal(1, r.MeasuredDriftRounds);
        }

        // the thin box is edited and then removed before the stage, which asks for its
        // measures at the start. That measurement must not drop the snapshot the stage needs
        [Fact]
        public void ComponentRemovedBeforeTheStage_TheSnapshotIsStillThere()
        {
            MeshRoundingRepair r = WithThinBox(false);
            DMesh3 start = new DMesh3(r.Mesh);
            Assert.True(r.Apply());
            Assert.Equal(1, r.RemovedComponents);
            Assert.Equal(1, r.MeasuredBefore);
            Assert.Equal(1, r.MeasuredDriftRounds);
            // (a snapshot taken again at a later edit would be of an edited mesh, and the measured distances too small)
            var tree = new DMeshAABBTree3(start, true);
            double excess = 0;
            foreach (var g in r.Records())
                foreach (Vector3d p in Samples(g.a, g.b, g.c, 2)) {
                    var box = new AxisAlignedBox3d(p, 2 * r.MaxLength);
                    double nearest = double.MaxValue;
                    tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                        NextBoxF = (b, depth) => new AxisAlignedBox3d(b.Min, b.Max).Intersects(box),
                        NextTriangleF = t => {
                            Index3i f = start.GetTriangle(t);
                            nearest = Math.Min(nearest, Distance(p, start.GetVertex(f.a), start.GetVertex(f.b), start.GetVertex(f.c)));
                        }
                    });
                    excess = Math.Max(excess, nearest - g.carry);
                }
            Assert.True(excess <= 1e-13, $"{excess:R}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        // cluster k36 (13 defects that no edit repairs): the repair ends at its evaluation limit by the joint stage, which does not count
        // as reaching it. The measured stage has a budget of its own after that, and where it is used up only MeasuredDriftStopped says so
        [Fact]
        public void Limits_TheStageHasItsOwn_AndReportsThemApart()
        {
            Case cluster = Case.OfCluster(36);
            MeshRoundingRepair without = cluster.Repair(), with = cluster.Repair(), little = cluster.Repair();
            Exec(false, () => without.Apply());
            Assert.True(without.MaxEvaluations - without.Evaluations < 1024);
            with.CollectDiagnostics = little.CollectDiagnostics = true;
            with.Apply();
            little.MeasuredEffortDivisor = 100;
            little.Apply();
            foreach (MeshRoundingRepair r in new[] { with, little }) {
                Assert.Equal(1, r.MeasuredDriftRounds);
                Assert.False(r.EvaluationLimitReached);
                Assert.False(r.StoppedByPairTests);
                Assert.Equal(without.RemainingDegenerate, r.RemainingDegenerate);
                Assert.Equal(without.RemainingIntersections, r.RemainingIntersections);
                Assert.Equal(without.MaxEvaluations, r.MaxEvaluations);
            }
            Assert.False(with.MeasuredDriftStopped);
            Assert.True(with.Evaluations > with.MaxEvaluations + 1024, $"{with.Evaluations} of {with.MaxEvaluations}");
            Assert.True(little.MeasuredDriftStopped);
            Assert.Contains("measured_rounds=1 measured_stopped=0", with.Diagnostics.Summary());
            Assert.Contains("measured_rounds=1 measured_stopped=1", little.Diagnostics.Summary());
        }

        // cluster k30 with a pair budget that the repair nearly uses up (92 %; 90 000 until #3384): the stage's own pair tests come after it
        [Fact]
        public void Limits_ThePairTestsOfTheStageAreItsOwn()
        {
            MeshRoundingRepair without = Case.OfCluster(30).Repair(), with = Case.OfCluster(30).Repair();
            without.MaxPairTests = with.MaxPairTests = 24000;
            Exec(false, () => without.Apply());
            Assert.InRange(without.PairTests, 16000, 24000);
            with.Apply();
            Assert.Equal(1, with.MeasuredDriftRounds);
            Assert.False(with.MeasuredDriftStopped);
            Assert.False(with.EvaluationLimitReached);
            Assert.Equal(without.PairBudget, with.PairBudget);
            Assert.True(with.PairTests > 24000, $"{with.PairTests}");
        }

        // Boxes 4 apart. A triangle at a box edge is split by a vertex at the middle of that edge: a cap that needs that vertex moved or the
        // box edge flipped; its corners are fixed and the box edge is locked, so it stays. At a corner of it an edge of 1e-13 is contracted, so there is a
        // record to measure
        internal static MeshRoundingRepair BoxesWithAFixedCap(int copies, int caps = 1)
        {
            var m = new DMesh3();
            var fixedV = new HashSet<int>();
            var locked = new HashSet<(int, int)>();
            for (int i = 0; i < copies; ++i) {
                int first = m.MaxVertexID;
                DMesh3 one = Grid(caps == 1 ? 4 : 13);
                MeshTransforms.Translate(one, 4 * i, 0, 0);
                new MeshEditor(m).AppendMesh(one);
                bool rim(int v) => v >= first && (m.GetVertex(v).y == 1 ? 1 : 0) + (Math.Abs(m.GetVertex(v).x - 4 * i) == 1 ? 1 : 0) + (Math.Abs(m.GetVertex(v).z) == 1 ? 1 : 0) >= 2
                    && m.GetVertex(v).y == 1;
                List<int> edges = m.EdgeIndices().Where(k => {
                    Index2i v = m.GetEdgeV(k);
                    Vector3d p = m.GetVertex(v.a), q = m.GetVertex(v.b);
                    return rim(v.a) && rim(v.b) && ((p.z == q.z && Math.Abs(p.z) == 1) || (p.x == q.x && Math.Abs(p.x - 4 * i) == 1));
                }).Reverse().Take(caps).ToList();
                Assert.Equal(caps, edges.Count);
                bool needle = true;
                foreach (int e in edges) {
                    Index2i ab = m.GetEdgeV(e);
                    Vector3d pa = m.GetVertex(ab.a), pb = m.GetVertex(ab.b);
                    Assert.Equal(MeshResult.Ok, m.PokeTriangle(m.GetEdgeT(e).a, out DMesh3.PokeTriangleInfo poke));
                    m.SetVertex(poke.new_vid, 0.5 * (pa + pb));
                    locked.Add((Math.Min(ab.a, ab.b), Math.Max(ab.a, ab.b)));
                    foreach (int v in new[] { ab.a, ab.b, poke.new_vid })
                        fixedV.Add(v);
                    if (needle == false)
                        continue;
                    needle = false;
                    int w = m.VtxVerticesItr(ab.a).First(v => v != ab.b && v != poke.new_vid && rim(v) == false);
                    Assert.Equal(MeshResult.Ok, m.SplitEdge(ab.a, w, out DMesh3.EdgeSplitInfo split));
                    m.SetVertex(split.vNew, pa + 1e-13 * (m.GetVertex(w) - pa));
                }
            }
            return new MeshRoundingRepair(m) {
                SharedPositionsTouch = true, MaxDisplacement = 1e-3, FixedVertexF = fixedV.Contains, FixedHard = true,
                LockedEdgeF = (a, b) => locked.Contains((Math.Min(a, b), Math.Max(a, b)))
            };
        }

        // each box is left with its cap: the stage passes over the mesh once per round, not once per box
        [Theory]
        [InlineData(1)]
        [InlineData(20)]
        public void ManyComponentsWithDefects_OnePassOverTheMeshPerRound(int copies)
        {
            MeshRoundingRepair r = BoxesWithAFixedCap(copies);
            int size = r.Mesh.VertexCount + 2 * r.Mesh.TriangleCount;
            r.Apply();
            Assert.Equal(copies, r.RemainingDegenerate);
            Assert.InRange(r.MeasuredDriftRounds, 1, 4);
            Assert.InRange(r.MeasuredDriftScanned, 1, (long)r.MeasuredDriftRounds * size);
        }

        // vertices of a flat face raised by a part of the bound, then measured. No split gets below that, so a measurement that goes on to a
        // quarter of the bound takes all its parts at the first triangles and has none for the others
        static MeshRoundingRepair Raised(int count, double lift, long parts, double target, out DMesh3 start)
        {
            start = Grid(6);
            double bound = 0.06;
            DMesh3 g = start;
            List<int> top = g.VertexIndices().Where(v => g.GetVertex(v).z == 1 && Math.Abs(g.GetVertex(v).x) < 0.9 && Math.Abs(g.GetVertex(v).y) < 0.9).ToList();
            var script = top.Take(count).Select(v => new Edit { Kind = Kind.Move, A = v, P = g.GetVertex(v) + lift * bound * Vector3d.AxisZ }).ToList();
            script.AddRange(top.Take(count).Select(Measure));
            var r = new MeshRoundingRepair(new DMesh3(start)) {
                MaxDisplacement = bound / start.CachedBounds.DiagonalLength, SharedPositionsTouch = true, RemoveTinyComponents = false, Script = script,
                MeasuredPartsPerRound = parts, MeasuredTarget = target
            };
            r.Apply();
            return r;
        }

        [Theory]
        [InlineData(1, 0.4)]
        [InlineData(2, 0.4)]
        [InlineData(6, 0.4)]
        // (near the bound: what is close enough stays below the bound, or the measurement is refused)
        [InlineData(1, 0.95)]
        [InlineData(6, 0.95)]
        public void Script_RealDrift_DoesNotUseUpTheParts(int count, double lift)
        {
            MeshRoundingRepair r = Raised(count, lift, 1 << 16, 0.25, out DMesh3 start);
            Assert.True(r.ScriptAccepted.All(ok => ok), string.Join(",", r.ScriptAccepted));
            Assert.False(r.MeasuredDriftStopped);
            Assert.InRange(r.MeasuredDriftParts, 0, 500);
            (double anchors, double back) = Excess(r, start);
            Assert.True(anchors <= 1e-12 && back <= 1e-12, $"excess {anchors:R}, {back:R}");
        }

        [Fact]
        public void Script_PartsRunOut_IsReported_AndTheRecordsHold()
        {
            MeshRoundingRepair r = Raised(6, 0.4, 4, 1e-3, out DMesh3 start);
            Assert.True(r.MeasuredDriftStopped);
            (double anchors, double back) = Excess(r, start);
            Assert.True(anchors <= 1e-12 && back <= 1e-12, $"excess {anchors:R}, {back:R}");
        }

        // a flat diagonal is flipped and one of its vertices raised by 0.4 of the bound: without parts the start triangles over both keep a
        // distance above the bound, so the measurement is refused, says so, and leaves the records as they were
        [Theory]
        [InlineData(0, false)]
        [InlineData(2, false)]
        [InlineData(1 << 16, true)]
        public void Script_PartsRunOut_AboveTheBound_IsRefusedAndReported(int parts, bool accepted)
        {
            const double bound = 0.06;
            DMesh3 start = Grid(4);
            bool inside(int v) => start.GetVertex(v).z == 1 && Math.Abs(start.GetVertex(v).x) < 0.9 && Math.Abs(start.GetVertex(v).y) < 0.9;
            int e = start.EdgeIndices().First(k => {
                Index2i v = start.GetEdgeV(k);
                Vector3d d = start.GetVertex(v.a) - start.GetVertex(v.b);
                return inside(v.a) && inside(v.b) && d.x != 0 && d.y != 0;
            });
            Index2i ab = start.GetEdgeV(e), cd = start.GetEdgeOpposingV(e);
            int c = cd.a;
            var script = new List<Edit> {
                new Edit { Kind = Kind.Flip, A = ab.a, B = ab.b },
                new Edit { Kind = Kind.Move, A = c, P = start.GetVertex(c) + 0.4 * bound * Vector3d.AxisZ }
            };
            MeshRoundingRepair repair(List<Edit> edits)
            {
                var r = new MeshRoundingRepair(new DMesh3(start)) {
                    MaxDisplacement = bound / start.CachedBounds.DiagonalLength, SharedPositionsTouch = true, RemoveTinyComponents = false, Script = edits,
                    MeasuredPartsPerRound = parts
                };
                r.Apply();
                Assert.True(r.ScriptAccepted[0] && r.ScriptAccepted[1]);
                return r;
            }
            MeshRoundingRepair unmeasured = repair(script), measured = repair(script.Append(Measure(c)).ToList());
            Assert.Equal(accepted, measured.ScriptAccepted[2]);
            Assert.Equal(accepted == false, measured.MeasuredDriftStopped);
            if (accepted == false)
                Assert.Equal(unmeasured.Records(), measured.Records());
        }

        // a wide spike is removed: the corners of the triangle that is left are on the surface at the start, its inside is up to 0.13 away.
        // With hardly any parts the record has to keep the large bound, not the distance found at corners
        [Theory]
        [InlineData(2)]
        [InlineData(6)]
        public void Script_PartsRunOut_OverAWideSpike_TheRecordsHold(int parts)
        {
            DMesh3 start = Grid(4);
            int t = start.TriangleIndices().First(i => start.GetTriVertex(i, 0).z == 1 && start.GetTriVertex(i, 1).z == 1 && start.GetTriVertex(i, 2).z == 1);
            int a = start.GetTriangle(t).a;
            Assert.Equal(MeshResult.Ok, start.PokeTriangle(t, out DMesh3.PokeTriangleInfo poke));
            start.SetVertex(poke.new_vid, start.GetVertex(poke.new_vid) + 0.2 * Vector3d.AxisZ);
            var r = new MeshRoundingRepair(new DMesh3(start)) {
                MaxDisplacement = 1, SharedPositionsTouch = true, RemoveTinyComponents = false, MeasuredTarget = 1e-3, MeasuredPartsPerRound = parts,
                Script = new List<Edit> { new Edit { Kind = Kind.RemoveVertex, A = poke.new_vid }, Measure(a) }
            };
            r.Apply();
            Assert.True(r.ScriptAccepted.All(ok => ok));
            Assert.True(r.MeasuredDriftStopped);
            (double anchors, double back) = Excess(r, start);
            Assert.True(anchors <= 1e-12 && back <= 1e-12, $"excess {anchors:R}, {back:R}");
        }

        // one box with a cap at each of n edges of its rim: up to 64 triangles with a defect are measured, more are left out and reported
        [Theory]
        [InlineData(14, true)]
        [InlineData(40, false)]
        public void ManyDefectsInOneComponent_AreLeftOut_AndReported(int caps, bool measured)
        {
            MeshRoundingRepair r = BoxesWithAFixedCap(1, caps);
            r.MaxEvaluationsPerDefect = 400;
            r.Apply();
            Assert.Equal(caps, r.RemainingDegenerate);
            Assert.False(r.EvaluationLimitReached);
            Assert.Equal(measured ? 1 : 0, r.MeasuredDriftRounds);
            Assert.Equal(measured == false, r.MeasuredDriftStopped);
        }

        // the distance of a triangle from a grid over it whose corner is lifted to just below the limit: the value is an upper bound of the
        // sampled distance, and what counts as close to the largest distance at a corner stays below the limit
        [Theory]
        [InlineData(0.5)]
        [InlineData(0.8)]
        [InlineData(0.95)]
        [InlineData(0.99)]
        public void NearSurface_ALiftedCorner_StaysBelowTheLimit(double lift)
        {
            const double limit = 0.06;
            var all = new MeshRoundingRepair.NearList();
            all.Add(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 2);
            var grid = new List<(Vector3d a, Vector3d b, Vector3d c)>();
            Vector3d at(int i, int j) => new Vector3d(i / 6.0, j / 6.0, i == 0 && j == 0 ? lift * limit : 0);
            for (int i = 0; i < 6; ++i)
                for (int j = 0; i + j < 6; ++j) {
                    grid.Add((at(i, j), at(i + 1, j), at(i, j + 1)));
                    if (i + j < 5)
                        grid.Add((at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)));
                }
            var surface = new MeshRoundingRepair.NearSurface();
            for (int t = 0; t < grid.Count; ++t)
                surface.AddIfNear(all, t, grid[t].a, grid[t].b, grid[t].c);
            surface.Build();
            long parts = 1 << 16;
            double far = surface.Distance(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, limit / 4, limit, null, null, ref parts);
            double sampled = Samples(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 60).Max(p => grid.Min(t => Distance(p, t.a, t.b, t.c)));
            Assert.InRange(far, sampled - 1e-15, limit);
            Assert.False(surface.Stopped);
        }

        // a noisy thin sheet, repaired with the conflict search on
        static MeshRoundingRepair NoisySheet(int seed)
        {
            var rng = new Random(seed);
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0.003)), EdgeVertices = 5 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices().ToList())
                if (rng.Next(3) == 0)
                    m.SetVertex(v, m.GetVertex(v) + 0.003 * new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1));
            return new MeshRoundingRepair(m) { SharedPositionsTouch = true, UlpFactor = 0, RemoveTinyComponents = false, MaxDisplacement = 1e-3, ConflictSearch = true };
        }

        // a round that ends at its own limit but leaves fewer defects is followed by the next one, with a budget of its own (#2764); the limits are not the repair's
        [Theory]
        [InlineData(390, 2, 2)]
        [InlineData(3667, 3, 2)]
        public void ARoundThatEndsAtItsLimit_IsFollowedByTheNext(int seed, int rounds, int left)
        {
            MeshRoundingRepair r = NoisySheet(seed);
            r.ConflictSearch = false;
            r.MeasuredEffortDivisor = 10;
            r.Apply();
            Assert.Equal((rounds, left, true), (r.MeasuredDriftRounds, r.RemainingIntersections, r.MeasuredDriftStopped));
            Assert.False(r.EvaluationLimitReached || r.StoppedByPairTests);
        }

        // the conflict stage removes a part of the crossings and the measured stage the rest; neither does it alone
        [Theory]
        [InlineData(620, 3, 5)]
        [InlineData(1944, 3, 5)]
        [InlineData(2668, 3, 5)]
        public void ConflictStageThenMeasured_BothNeeded(int seed, int withoutMeasured, int withoutConflict)
        {
            MeshRoundingRepair r = NoisySheet(seed), a = NoisySheet(seed), b = NoisySheet(seed);
            var start = new DMesh3(r.Mesh);
            Exec(false, () => a.Apply());
            Assert.Equal(withoutMeasured, a.RemainingIntersections);
            Assert.Equal(1, a.ConflictMoves);
            b.ConflictSearch = false;
            b.Apply();
            Assert.Equal(withoutConflict, b.RemainingIntersections);

            Assert.True(r.Apply());
            Assert.Equal(1, r.ConflictMoves);
            Assert.Equal(1, r.MeasuredDriftRounds);
            Assert.True(r.MaxDrift <= r.MaxLength && r.Mesh.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            (double anchors, double back) = Excess(r, start);
            Assert.True(anchors <= 1e-12 && back <= 1e-12, $"excess {anchors:R}, {back:R}");
        }

        // what the conflict stage makes clean, the measured stage leaves alone
        [Theory]
        [InlineData(164)]
        [InlineData(612)]
        [InlineData(747)]
        public void CleanByTheConflictStage_SameBits(int seed)
        {
            MeshRoundingRepair r = NoisySheet(seed), a = NoisySheet(seed);
            Exec(false, () => Assert.True(a.Apply()));
            Assert.Equal(1, a.ConflictMoves);
            Assert.True(r.Apply());
            Assert.Equal(0, r.MeasuredDriftRounds);
            Assert.Equal("", Invariance.Difference(a.Mesh, r.Mesh));
        }
    }
}
