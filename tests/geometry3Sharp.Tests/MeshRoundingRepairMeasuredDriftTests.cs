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
    /// The measured drift of MeshRoundingRepair (#2641, docs/design/SAFE_ROUNDING_D1_DRIFT.md section 9): where defects are left, the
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
            if (maxPasses >= 0)
                op.BooleanCreatedHook = b => b.FirstRepairMaxPassesForTests = maxPasses;
            Exec(measured, () => op.Compute());
            return op;
        }

        static void Exec(bool measured, Action run)
        {
            MeshRoundingRepair.NoMeasuredDriftOnThisThread = !measured;
            try {
                run();
            } finally {
                MeshRoundingRepair.NoMeasuredDriftOnThisThread = false;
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
                op.BooleanCreatedHook = b => { b.FirstRepairMaxPassesForTests = 0; boolean = b; };
                op.Compute();
                s = boolean.Rounding;
                return new Case { Start = new DMesh3(s.Mesh), settings = s };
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
    }
}
