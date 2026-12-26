using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T10.Confirmed
{
    /// <summary>
    /// Independently doubter-confirmed RED regression tests for Wave T10.
    /// Every test asserts a documented contract or mathematical invariant that currently fails on origin/master.
    /// Ordered by how easily ordinary everyday input encounters each defect.
    /// </summary>
    [Trait("Category", "BugHuntG6_T10_Confirmed")]
    public class T10ConfirmedRedTests
    {
        readonly ITestOutputHelper _out;
        public T10ConfirmedRedTests(ITestOutputHelper output) { _out = output; }

        static Polygon2d MakePoly(params (double x, double y)[] pts) =>
            new Polygon2d(pts.Select(p => new Vector2d(p.x, p.y)).ToArray());

        // F01: Arrangement2d misses ~30% of exact integer-midpoint T-junctions because IntervalThreshold = double.Epsilon (4.94e-324) is a no-op.
        [Fact]
        public void F01_Arrangement2d_ExactIntegerMidpointTJunction_FailsToSplitEdge()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-10, -10, 10, 10));
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(2, 4);
            Vector2d mid = new Vector2d(1, 2); // exact integer midpoint of (0,0)->(2,4)!
            Vector2d c = new Vector2d(3, 1);
            arr.Insert(a, b);
            arr.Insert(mid, c);
            string err = T10IndependentChecker.CheckArrangement2d(new[] { (a, b), (mid, c) }, arr.VertexSnapTol, arr);
            _out.WriteLine($"Exact integer T-junction (0,0)-(2,4) + (1,2)-(3,1): V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // F02: TriangulatedPolygonGenerator.Generate() completely ignores inherited MeshGenerator.Clockwise = true.
        [Fact]
        public void F02_TriangulatedPolygonGenerator_ClockwiseTrue_SilentlyIgnored()
        {
            var gp = new GeneralPolygon2d(MakePoly((0, 0), (4, 0), (4, 3), (0, 3)));
            var gen = new TriangulatedPolygonGenerator { Polygon = gp, Clockwise = true };
            var mesh = gen.Generate().MakeDMesh();
            Assert.True(mesh.TriangleCount > 0);
            Index3i tv = mesh.GetTriangle(0);
            int orient = T10IndependentChecker.ExactOrient2d(mesh.GetVertex(tv.a).xy, mesh.GetVertex(tv.b).xy, mesh.GetVertex(tv.c).xy);
            _out.WriteLine($"Clockwise=true: tri[0] exact orient2d={orient} (expected -1 CW)");
            Assert.Equal(-1, orient);
        }

        // F03: TriangulatedPolygonGenerator.ComputeResult ignores FixedNormal (= AxisZ) and writes in-plane AxisY normals on XY mesh.
        [Fact]
        public void F03_TriangulatedPolygonGenerator_ComputeResult_IgnoresFixedNormal()
        {
            var gp = new GeneralPolygon2d(MakePoly((0, 0), (4, 0), (4, 3), (0, 3)));
            var gen = new TriangulatedPolygonGenerator { Polygon = gp, FixedNormal = Vector3f.AxisZ };
            DMesh3 mesh = gen.ComputeResult(out _);
            Vector3f n0 = mesh.GetVertexNormal(0);
            _out.WriteLine($"FixedNormal={gen.FixedNormal}, ComputeResult normal[0]={n0}");
            Assert.Equal(Vector3f.AxisZ, n0);
        }

        // F04: Arrangement2d searches intersections with unsnapped endpoints but inserts edges using snapped vertex IDs -> proper crossing!
        [Fact]
        public void F04_Arrangement2d_UnsnappedSearchVsSnappedEndpoint_CreatesProperCrossing()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -12, 12, 2));
            var segs = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(0, -1)),
                (new Vector2d(1, 1e-6), new Vector2d(1, -10)),
                (new Vector2d(0, 5e-6), new Vector2d(10, 5e-6))
            };
            foreach (var (a, b) in segs) arr.Insert(a, b);
            string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            _out.WriteLine($"Unsnapped search crossing: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // F05: Arrangement2d with VertexSnapTol = 0 explodes an exact integer 2x2 square into duplicate vertices & zero-length edges.
        [Fact]
        public void F05_Arrangement2d_VertexSnapTolZero_CorruptsIntegerSquare()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 4, 4)) { VertexSnapTol = 0 };
            var sq = MakePoly((0, 0), (2, 0), (2, 2), (0, 2));
            arr.Insert(sq);
            var segs = Enumerable.Range(0, 4).Select(k => (sq[k], sq[(k + 1) % 4])).ToList();
            string err = T10IndependentChecker.CheckArrangement2d(segs, 0, arr);
            _out.WriteLine($"VertexSnapTol=0 square: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // F06: Arrangement2d sub-tolerance (or zero-length) segment injects an orphan degree-0 vertex into Graph and PointHash.
        [Fact]
        public void F06_Arrangement2d_SubToleranceSegment_InjectsOrphanDegree0Vertex()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-5, -5, 5, 5));
            arr.Insert(new Vector2d(1.0, 1.0), new Vector2d(1.0 + 1e-6, 1.0)); // length 1e-6 < VertexSnapTol (1e-5)
            _out.WriteLine($"Sub-tolerance segment: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}");
            Assert.Equal(0, arr.Graph.VertexCount);
        }

        // F07: StraightSkeleton2d.VerifyRoundedResult checks loops individually -> returns Status=Success with properly crossing arcs near collision MaxTime.
        [Fact]
        public void F07_StraightSkeleton2d_NearCollisionMaxTime_ReturnsSuccessWithCrossingArcs()
        {
            // Tilted outer polygon (CCW) + diamond hole (CW): exact hole-outer collision time t* = 21 / (sqrt(26) + 5*sqrt(2)) ~ 1.72554226
            var outer = MakePoly((0, 0), (10, 2), (8, 12), (-2, 10));
            var hole = MakePoly((4, 7), (5, 6), (4, 5), (3, 6));
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: false);

            var full = StraightSkeleton2d.Compute(gp);
            Assert.True(full.Ok);
            // Step 1 ULP below the collision event time
            double tCollision = full.Nodes.Where(nd => !nd.IsInputVertex && nd.Time > 1.5 && nd.Time < 1.8)
                .Select(nd => nd.Time).First();
            double mt = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(tCollision) - 1);

            var opts = new StraightSkeleton2dOptions { MaxTime = mt };
            var res = StraightSkeleton2d.Compute(gp, opts);
            Assert.True(res.Ok, $"Expected refusal or clean skeleton, got {res.Status}: {res.FailureReason}");
            string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
            _out.WriteLine($"MaxTime={mt:R} (1 ULP below t*={tCollision:R}): Status={res.Status}, err={err}");
            Assert.Equal("", err);
        }

        // F08: SnapRounding2.Swept() skips collinearly-snapping segments -> fails to drop HoleSeed covered by the snapped segment.
        [Fact]
        public void F08_SnapRounding2_CollinearSweptSeed_FailsToDropCoveredSeed()
        {
            var inp = new ConstrainedMesh2Input {
                Points = new List<Vector2d> { new Vector2d(0.4, 0.0), new Vector2d(1.6, 0.0) },
                Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1, 1) },
                HoleSeeds = new List<Vector2d> { new Vector2d(0.2, 0.0) }
            };
            var sr = SnapRounding2.Apply(inp, 1.0);
            _out.WriteLine($"DroppedSeeds={sr.DroppedSeeds}, SurvivingHoleSeeds={sr.Result.HoleSeeds.Count}, OutSeg=({sr.Result.Points[sr.Result.Segments[0].A]}->{sr.Result.Points[sr.Result.Segments[0].B]})");
            Assert.Equal(1, sr.DroppedSeeds);
            Assert.Empty(sr.Result.HoleSeeds);
        }
    }
}
