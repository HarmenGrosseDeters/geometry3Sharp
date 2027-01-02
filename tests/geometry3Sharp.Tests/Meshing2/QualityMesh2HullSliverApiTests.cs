using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the new <see cref="ConstrainedMesh2.PeeledHullTriangleCount"/> and <see cref="ConstrainedMesh2.PeeledHullArea"/>
    /// members, exact <see cref="QualityMesh2.Refiner.IsHullSliver"/> predicate, independent <see cref="Oracle"/> peeled-hull
    /// verification, and caller unaffectedness (<see cref="ContourLoft"/>, <see cref="ContourLoftStack"/>).
    /// Kept separate from <see cref="QualityMesh2HullSliverTests"/> so the defect tests compile and fail against <c>origin/master</c>.
    /// </summary>
    public class QualityMesh2HullSliverApiTests
    {
        static Mesh2Input ToOracleInput(ConstrainedMesh2Input input, double minAngle = 20, int? steinerLimit = 4000, bool conforming = false)
        {
            var m = new Mesh2Input {
                X = input.Points.Select(p => p.x).ToArray(),
                Y = input.Points.Select(p => p.y).ToArray(),
                MinAngleDeg = minAngle,
                SteinerLimit = steinerLimit,
                Conforming = conforming,
                ConstrainedQuality = !conforming
            };
            foreach (var s in input.Segments) m.Segments.Add(new SegmentInput(s.A, s.B, s.Marker, s.Locked));
            foreach (var r in input.Rings) m.Rings.Add(new RingInput(r.Vertices, r.Hole, r.Marker, r.Locked));
            return m;
        }

        [Fact]
        public void PeeledMembers_AndOracle_VerifyAllPatterns_FastAndReference()
        {
            var cases = new (string name, ConstrainedMesh2Input input, int expectedMinPeeled, double expectedArea, double areaTol)[] {
                ("jittered_flat_side", QualityMesh2HullSliverTests.JitteredFlatSideInput(), 3, 0.01, 1e-12),
                ("bridge_across_fork", QualityMesh2HullSliverTests.BridgeAcrossForkInput(), 4, 0.014, 1e-6),
                ("curved_rim", QualityMesh2HullSliverTests.CurvedRimInput(), 12, 0.0, -1.0),
                ("open_outline", QualityMesh2HullSliverTests.OpenOutlineWithStripInput(), 3, 0.01, 1e-12),
            };

            foreach (var (name, input, minPeeled, expectedArea, areaTol) in cases) {
                var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 5000 }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.True(res.Mesh.PeeledHullTriangleCount >= minPeeled, $"{name}: peeled={res.Mesh.PeeledHullTriangleCount}");
                Assert.True(res.Mesh.PeeledHullArea > 0, $"{name}: peeledArea={res.Mesh.PeeledHullArea}");
                if (areaTol >= 0)
                    Assert.True(Math.Abs(res.Mesh.PeeledHullArea - expectedArea) <= areaTol, $"{name}: got {res.Mesh.PeeledHullArea}, expected {expectedArea}");

                var raw = ToOracleInput(input, minAngle: 20, steinerLimit: 5000);
                var o = new QualityMesh2Candidate().Run(raw);
                Assert.Equal(res.Mesh.PeeledHullTriangleCount, o.PeeledHullTriangleCount);
                Assert.Equal(res.Mesh.PeeledHullArea, o.PeeledHullArea);

                var fastRep = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
                Assert.True(fastRep.Ok, name + " (fast): " + fastRep);
                var refRep = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3, Reference = true });
                Assert.True(refRep.Ok, name + " (ref): " + refRep);
            }
        }

        [Fact]
        public void RightAngledExteriorNotch_PeeledCleanly_AndNeverDropsCornerVertex()
        {
            // Inset rectangular exterior notch along bottom edge: (10,0)-(10,1e-4)-(90,1e-4)-(90,0) has two right-angled slivers (L/h = 8e5)
            // whose vertices and wall segments remain attached to the domain after peeling.
            var inset = new ConstrainedMesh2Input();
            inset.Points.Add(new Vector2d(0, 0));
            inset.Points.Add(new Vector2d(10, 0));
            inset.Points.Add(new Vector2d(10, 1e-4));
            inset.Points.Add(new Vector2d(90, 1e-4));
            inset.Points.Add(new Vector2d(90, 0));
            inset.Points.Add(new Vector2d(100, 0));
            inset.Points.Add(new Vector2d(100, 100));
            inset.Points.Add(new Vector2d(0, 100));
            for (int i = 0; i < inset.Points.Count; ++i)
                inset.Segments.Add(new Mesh2Segment(i, (i + 1) % inset.Points.Count));

            var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(inset);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.Equal(2, res.Mesh.PeeledHullTriangleCount);
            Assert.True(Math.Abs(res.Mesh.PeeledHullArea - 0.008) <= 1e-12, "area=" + res.Mesh.PeeledHullArea);

            var raw = ToOracleInput(inset, minAngle: 20, steinerLimit: 4000);
            var o = new QualityMesh2Candidate().Run(raw);
            var rep = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(rep.Ok, rep.ToString());

            // Full-width flush notch where peeling would drop corner input vertices (0,0)/(100,0) and vertical input segments: must NOT peel them.
            var flush = new ConstrainedMesh2Input();
            flush.Points.Add(new Vector2d(0, 0));
            flush.Points.Add(new Vector2d(0, 1e-4));
            flush.Points.Add(new Vector2d(100, 1e-4));
            flush.Points.Add(new Vector2d(100, 0));
            flush.Points.Add(new Vector2d(100, 100));
            flush.Points.Add(new Vector2d(0, 100));
            for (int i = 0; i < flush.Points.Count; ++i)
                flush.Segments.Add(new Mesh2Segment(i, (i + 1) % flush.Points.Count));
            var rFlush = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(flush);
            Assert.Equal(Triangulation2Status.PointLimit, rFlush.Status);
            Assert.Equal(0, rFlush.Mesh.PeeledHullTriangleCount);
        }

        [Fact]
        public void UnpeeledAndSecondLimitRuns_ReportZeroPeeledMembers_AndReturnFirstUnchanged()
        {
            // Normal working hull input (moderate dent L/h = 20 << 2000) -> 0 peeled
            var work = new ConstrainedMesh2Input();
            work.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(50, 5), new Vector2d(100, 0), new Vector2d(100, 100), new Vector2d(0, 100) });
            for (int i = 0; i < 5; ++i) work.Segments.Add(new Mesh2Segment(i, (i + 1) % 5));
            var rWork = new QualityMesh2 { MinAngle = 20 }.Compute(work);
            Assert.Equal(Triangulation2Status.Success, rWork.Status);
            Assert.Equal(0, rWork.Mesh.PeeledHullTriangleCount);
            Assert.Equal(0.0, rWork.Mesh.PeeledHullArea);

            // Hull input with an L/h = 5,000 exterior V-dent whose shared-endpoint corners finish cleanly on pass 1 -> MUST NOT peel
            var workSliver = new ConstrainedMesh2Input();
            workSliver.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(50, 0.01), new Vector2d(100, 0), new Vector2d(100, 100), new Vector2d(0, 100) });
            for (int i = 0; i < 5; ++i) workSliver.Segments.Add(new Mesh2Segment(i, (i + 1) % 5));
            var rWorkSliver = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(workSliver);
            Assert.Equal(Triangulation2Status.Success, rWorkSliver.Status);
            Assert.Equal(0, rWorkSliver.Mesh.PeeledHullTriangleCount);
            Assert.Equal(0.0, rWorkSliver.Mesh.PeeledHullArea);
            Assert.True(rWorkSliver.Mesh.TryLocate(new Vector2d(50, 0.005), out int triInV) && triInV >= 0);

            // Second run also hits PointLimit (exterior sliver + internal thin double wall) -> returns first result unchanged, 0 peeled
            var both = QualityMesh2HullSliverTests.ThinDoubleWallInsideInput(alsoWithExteriorSliver: true);
            var rBoth = new QualityMesh2 { MinAngle = 20, SteinerLimit = 1500 }.Compute(both);
            Assert.Equal(Triangulation2Status.PointLimit, rBoth.Status);
            Assert.True(rBoth.Mesh.SteinerLimitReached);
            Assert.Equal(0, rBoth.Mesh.PeeledHullTriangleCount);
            Assert.Equal(0.0, rBoth.Mesh.PeeledHullArea);
            // The unpeeled exterior sliver (0,0)-(100,0)-(50,1e-4) must still be covered because first result was returned unchanged.
            Assert.True(rBoth.Mesh.TryLocate(new Vector2d(50, 5e-5), out int triInSliver) && triInSliver >= 0);

            // Refine on unrefined CDT reports peeled members too, and reusing the same instance on a normal mesh resets peeled members to zero
            var mesher = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 };
            var cdt = new ConstrainedDelaunayMesh2().Compute(QualityMesh2HullSliverTests.JitteredFlatSideInput());
            var rRef = mesher.Refine(cdt.Mesh);
            Assert.Equal(Triangulation2Status.Success, rRef.Status);
            Assert.True(rRef.Mesh.PeeledHullTriangleCount >= 3);
            Assert.True(Math.Abs(rRef.Mesh.PeeledHullArea - 0.01) <= 1e-12);
            var rReuse = mesher.Compute(work);
            Assert.Equal(Triangulation2Status.Success, rReuse.Status);
            Assert.Equal(0, rReuse.Mesh.PeeledHullTriangleCount);
            Assert.Equal(0.0, rReuse.Mesh.PeeledHullArea);

            // Refine on a hull domain that also contains an interior hole + per-triangle MaxArea peels only the exterior strip and keeps the hole intact
            var withHole = QualityMesh2HullSliverTests.JitteredFlatSideInput();
            int hb = withHole.Points.Count;
            withHole.Points.Add(new Vector2d(30, 30));
            withHole.Points.Add(new Vector2d(70, 30));
            withHole.Points.Add(new Vector2d(70, 70));
            withHole.Points.Add(new Vector2d(30, 70));
            withHole.Rings.Add(new Mesh2Ring(new[] { hb, hb + 1, hb + 2, hb + 3 }, hole: true));
            var cdtHole = new ConstrainedDelaunayMesh2().Compute(withHole);
            Assert.Equal(Triangulation2Status.Success, cdtHole.Status);
            var triAreas = Enumerable.Repeat<double?>(100.0, cdtHole.Mesh.TriangleCount).ToArray();
            var rRefHole = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Refine(cdtHole.Mesh, triAreas);
            Assert.Equal(Triangulation2Status.Success, rRefHole.Status);
            Assert.True(rRefHole.Mesh.PeeledHullTriangleCount >= 3);
            Assert.True(Math.Abs(rRefHole.Mesh.PeeledHullArea - 0.01) <= 1e-12);
            Assert.False(rRefHole.Mesh.TryLocate(new Vector2d(50, 50), out _), "interior hole must stay empty");
            Assert.True(rRefHole.Mesh.TryLocate(new Vector2d(15, 50), out int domTri) && domTri >= 0);

            // WedgeTolerance > 0 preserves PeeledHullTriangleCount / PeeledHullArea across WithInputCount
            var rWedge = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000, WedgeTolerance = 1e-6 }.Compute(QualityMesh2HullSliverTests.JitteredFlatSideInput());
            Assert.Equal(Triangulation2Status.Success, rWedge.Status);
            Assert.True(rWedge.Mesh.PeeledHullTriangleCount >= 3);
            Assert.True(Math.Abs(rWedge.Mesh.PeeledHullArea - 0.01) <= 1e-12);
        }

        [Fact]
        public void PeeledMembers_ExactPow2ScaleInvariance()
        {
            // Scale large enough (L=1000, h=0.025, L/h=40,000) that even under scale 1e-3 + UTM offset, h_utm=2.5e-5 stays well above auto-tolerance (2.6e-6).
            var baseInput = new ConstrainedMesh2Input();
            baseInput.Points.Add(new Vector2d(0, 0));
            baseInput.Points.Add(new Vector2d(250, 0.025));
            baseInput.Points.Add(new Vector2d(500, 0.04));
            baseInput.Points.Add(new Vector2d(750, 0.025));
            baseInput.Points.Add(new Vector2d(1000, 0));
            baseInput.Points.Add(new Vector2d(1000, 1000));
            baseInput.Points.Add(new Vector2d(0, 1000));
            for (int i = 0; i < baseInput.Points.Count; ++i)
                baseInput.Segments.Add(new Mesh2Segment(i, (i + 1) % baseInput.Points.Count));

            var mesher = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 };
            var r0 = mesher.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, r0.Status);
            Assert.True(r0.Mesh.PeeledHullTriangleCount >= 3);
            Assert.True(r0.Mesh.PeeledHullArea > 0);

            foreach (var sim in Similarity.All2D()) {
                var moved = new ConstrainedMesh2Input();
                foreach (var p in baseInput.Points) moved.Points.Add(sim.Apply2d(p));
                moved.Segments.AddRange(baseInput.Segments);
                var rs = mesher.Compute(moved);
                Assert.Equal(Triangulation2Status.Success, rs.Status);
                Assert.True(rs.Mesh.PeeledHullTriangleCount >= 3, sim.Name);
                if (sim.IsExact) {
                    Assert.Equal(r0.Mesh.PeeledHullTriangleCount, rs.Mesh.PeeledHullTriangleCount);
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(r0.Mesh.PeeledHullArea * sim.Scale * sim.Scale),
                        BitConverter.DoubleToInt64Bits(rs.Mesh.PeeledHullArea));
                }
            }
        }

        [Fact]
        public void IsHullSliver_ExactThreshold_AndExtremeScaleInvariance()
        {
            // Exact threshold L/h == 2000 (u=(0,0), w=(2000,0), v=(1000,1)) -> true
            Assert.True(QualityMesh2.Refiner.IsHullSliver(new Vector2d(0, 0), new Vector2d(2000, 0), new Vector2d(1000, 1)));
            // Strictly below 2000 -> false
            Assert.False(QualityMesh2.Refiner.IsHullSliver(new Vector2d(0, 0), new Vector2d(1999, 0), new Vector2d(1000, 1)));
            Assert.False(QualityMesh2.Refiner.IsHullSliver(new Vector2d(0, 0), new Vector2d(2000, 0), new Vector2d(1000, 1.0 + 1e-12)));
            // Right-angled corner (foot at u) -> true
            Assert.True(QualityMesh2.Refiner.IsHullSliver(new Vector2d(0, 0), new Vector2d(2000, 0), new Vector2d(0, 1)));
            // Foot outside [u, w] (far apex off a short hull edge) -> false
            Assert.False(QualityMesh2.Refiner.IsHullSliver(new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10000, 0.001)));
            // Deep narrow slot (short mouth, deep apex) -> false
            Assert.False(QualityMesh2.Refiner.IsHullSliver(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0.5, 10000)));

            // Rotated 45 deg extreme cancellation at UTM offset (forces BigInteger fallback)
            double ox = 500000.0, oy = 5700000.0;
            Assert.True(QualityMesh2.Refiner.IsHullSliver(
                new Vector2d(ox, oy),
                new Vector2d(ox + 100.0, oy + 100.0),
                new Vector2d(ox + 50.0 - 1e-9, oy + 50.0 + 1e-9)));

            // Extreme 2^k scales (2^-500 and 2^200)
            foreach (int exp in new[] { -500, -100, 0, 100, 200 }) {
                Vector2d S(double x, double y) => new Vector2d(ExactPoint3.ScaleB(x, exp), ExactPoint3.ScaleB(y, exp));
                Assert.True(QualityMesh2.Refiner.IsHullSliver(S(0, 0), S(2000, 0), S(1000, 1)), "exp=" + exp);
                Assert.False(QualityMesh2.Refiner.IsHullSliver(S(0, 0), S(1999, 0), S(1000, 1)), "exp=" + exp);
            }
        }

        [Fact]
        public void Callers_ContourLoft_And_ContourLoftStack_StayClean()
        {
            // Contour with a jittered flat side: both ContourLoft and ContourLoftStack pass Mesh2Ring (not a hull domain) and stay clean.
            List<Vector3d> Ring(double z) => new List<Vector3d> {
                new Vector3d(0, 0, z),
                new Vector3d(5, 1e-4, z),
                new Vector3d(10, 0, z),
                new Vector3d(10, 10, z),
                new Vector3d(0, 10, z)
            };

            var loft = new ContourLoft { Caps = true, CapMesher = new QualityMesh2 { MinAngle = 20 } }.Compute(Ring(0), Ring(5));
            Assert.Equal(ContourLoftStatus.Success, loft.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(loft.Mesh));

            var slices = new List<IList<IList<Vector3d>>> {
                new List<IList<Vector3d>> { Ring(0) },
                new List<IList<Vector3d>> { Ring(5) }
            };
            var stack = new ContourLoftStack { CapEnds = true, CapMesher = new QualityMesh2 { MinAngle = 20 } }.Compute(slices);
            Assert.Equal(ContourLoftStackStatus.Success, stack.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(stack.Mesh));
        }

        [Fact]
        public void SteppedShelfFan_DoesNotCascadePastOriginalHullStrip()
        {
            // Closed outline combining a jittered bottom side (forces PointLimit retry) with a 160 x 2.6 (61:1) stepped top shelf
            // discretized into 80 segments: each fan triangle from peak (0, 90) to a shelf segment has L/h > 30,000 against its own
            // moving fan ray, so unanchored recursive peeling unzips the whole 61:1 bay (>1% of hull area). Anchoring to the original
            // hull edge stops peeling at h <= L_hull / 2000 (< 0.1% of hull area) while still reaching the angle goal cleanly.
            var input = new ConstrainedMesh2Input();
            // Bottom jittered side (y = 1e-4, 2e-4, 1e-4 -> forces retry)
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(40, 1e-4));
            input.Points.Add(new Vector2d(80, 2e-4));
            input.Points.Add(new Vector2d(120, 1e-4));
            input.Points.Add(new Vector2d(160, 0));
            // Right wall up to shelf height y = 87.4
            input.Points.Add(new Vector2d(160, 87.4));
            // 80 finely sampled shelf points along y = 87.4 from x = 158 down to x = 2
            for (int i = 1; i <= 79; ++i)
                input.Points.Add(new Vector2d(160.0 - 2.0 * i, 87.4));
            // Step up to left peak (0, 90)
            input.Points.Add(new Vector2d(0, 87.4));
            input.Points.Add(new Vector2d(0, 90.0));
            int n = input.Points.Count;
            for (int i = 0; i < n; ++i)
                input.Segments.Add(new Mesh2Segment(i, (i + 1) % n));

            var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.False(res.Mesh.SteinerLimitReached);
            Assert.True(res.Mesh.PeeledHullTriangleCount >= 3);
            double hullArea = 160.0 * 87.4 + 0.5 * 160.0 * 2.6; // 14,192
            Assert.True(res.Mesh.PeeledHullArea < 0.001 * hullArea,
                $"peeled share {res.Mesh.PeeledHullArea / hullArea * 100:F4}% exceeded 0.1% (cascaded into 61:1 shelf bay)");
            // Point inside the 61:1 shelf bay well past L_hull / 2000 = 0.08 must remain covered
            Assert.True(res.Mesh.TryLocate(new Vector2d(40, 88.5), out int bayTri) && bayTri >= 0);

            var raw = ToOracleInput(input, minAngle: 20, steinerLimit: 4000);
            var o = new QualityMesh2Candidate().Run(raw);
            var rep = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(rep.Ok, rep.ToString());
        }
    }
}
