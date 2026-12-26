using System;
using System.Collections.Generic;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T10.OpenContract
{
    /// <summary>
    /// Open-contract RED tests from Wave T10 (real unexpected behavior where architectural limits or upstream
    /// tolerance/validation contracts apply, as classified by fresh adversarial doubters).
    /// </summary>
    [Trait("Category", "BugHuntG6_T10_OpenContract")]
    public class T10OpenContractRedTests
    {
        readonly ITestOutputHelper _out;
        public T10OpenContractRedTests(ITestOutputHelper output) { _out = output; }

        // OC1: Arrangement2d split_segment_at_t endpoint snap bends segment across another edge 3+ units away from every vertex.
        [Fact]
        public void OC1_Arrangement2d_SplitSnapDetour_CrossesUnrelatedEdge()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 12, 12));
            var segs = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(10, 0)),
                (new Vector2d(2e-6, 1), new Vector2d(2e-6, 9)),
                (new Vector2d(5e-6, -1), new Vector2d(5e-6, 10))
            };
            foreach (var (a, b) in segs) arr.Insert(a, b);
            string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            _out.WriteLine($"Split-snap detour: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // OC2: Arrangement2d shallow crossing (< DotThreshold = 1e-8 rad) missed or misclassified collinear into Z-detour.
        [Fact]
        public void OC2_Arrangement2d_ShallowCrossing_MissedAndZDetour()
        {
            var arr1 = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 1.1e6, 1));
            var segs1 = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(1e6, 0)),
                (new Vector2d(0, -0.001), new Vector2d(1.02e6, 0.003))
            };
            foreach (var (a, b) in segs1) arr1.Insert(a, b);
            string err1 = T10IndependentChecker.CheckArrangement2d(segs1, arr1.VertexSnapTol, arr1);

            var arr2 = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 1.1e6, 1));
            var segs2 = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(1e6, 0)),
                (new Vector2d(0, -0.002), new Vector2d(1e6, 0.002))
            };
            foreach (var (a, b) in segs2) arr2.Insert(a, b);
            string err2 = T10IndependentChecker.CheckArrangement2d(segs2, arr2.VertexSnapTol, arr2);

            _out.WriteLine($"Shallow missed: {err1}");
            _out.WriteLine($"Shallow Z-detour: {err2}");
            Assert.Equal("", err1);
            Assert.Equal("", err2);
        }

        // OC3: PlanarComplex.FindSolidRegions accepts a degenerate 2-vertex Polygon2d as a hole of a valid outer solid.
        [Fact]
        public void OC3_PlanarComplex_DegenerateTwoVertexPolygon_AcceptedAsHole()
        {
            var outer = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) });
            var segLoop = new Polygon2d(new[] { new Vector2d(2, 5), new Vector2d(8, 5) });
            var pc = new PlanarComplex(); pc.Add(outer); pc.Add(segLoop);
            var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
            var info = pc.FindSolidRegions(opts);
            _out.WriteLine($"Solids={info.Polygons.Count}, Holes={info.Polygons[0].Holes.Count}, Hole0Verts={(info.Polygons[0].Holes.Count > 0 ? info.Polygons[0].Holes[0].VertexCount : -1)}");
            Assert.Empty(info.Polygons[0].Holes);
        }
    }
}
