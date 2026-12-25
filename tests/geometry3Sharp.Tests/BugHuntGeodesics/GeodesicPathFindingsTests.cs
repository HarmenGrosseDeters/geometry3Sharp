using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntGeodesics
{
    /// <summary>
    /// Findings of the search for silent errors in the exact geodesics (#3930): <see cref="PolyhedralGeodesicDistance.TracePath(int)"/> answers Ok, but the path breaks what its
    /// documentation promises. The distances themselves are right. Red until fixed; not for merging as they are.
    /// </summary>
    public class GeodesicPathFindingsTests
    {
        static DMesh3 Mesh(IEnumerable<Vector3d> points, params int[] triangles)
        {
            var m = new DMesh3(false);
            foreach (Vector3d p in points) m.AppendVertex(p);
            for (int i = 0; i < triangles.Length; i += 3) Assert.True(m.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]) >= 0);
            return m;
        }

        // whether the point is a corner of the triangle, on one of its edges, or in it
        static bool IsOf(DMesh3 m, SurfacePathPoint p, int t)
        {
            Index3i tri = m.GetTriangle(t);
            bool Has(int v) => tri.a == v || tri.b == v || tri.c == v;
            if (p.Vertex >= 0) return Has(p.Vertex);
            if (p.Edge >= 0) { Index2i e = m.GetEdgeV(p.Edge); return Has(e.a) && Has(e.b); }
            return p.Face == t;
        }

        /// <summary>
        /// "Between two consecutive points the path is a straight segment inside one triangle: Faces[i] is that triangle". An open sheet of 15 vertices, all edges longer than 1e-3; the triangle 10, 3, 1
        /// is a needle, because vertex 10 lies within rounding of the edge between 1 and 3 (as at the T-junctions of real files). A path across it leaves out the crossing of
        /// that edge, so the segment ends on an edge that is not one of the named triangle. Cause: TraceLeg takes a height of exactly 0 (the rounded needle) as
        /// "the last point is already on this edge".
        /// </summary>
        [Fact]
        public void EverySegmentLiesInTheTriangleThatFacesNames()
        {
            DMesh3 m = Mesh(new[] {
                new Vector3d(0.2, 1, -0.06228308585691215), new Vector3d(0.2, 0.4, 0.011729774434906472), new Vector3d(0, 0.6000000000000001, 0.07028795067132754),
                new Vector3d(0, 0.2, -0.20573691805413227), new Vector3d(0, 1, 0.10156224299123463), new Vector3d(0.2, 0, -0.173785798725923),
                new Vector3d(0.02167918044437293, 0.02173930782136193, 0.17245637656781365), new Vector3d(0.2, 0.6000000000000001, -0.01686739790986796), new Vector3d(0.2, 0.2, -0.1560208584186331),
                new Vector3d(0.2, 0.8, -0.1123165126727621), new Vector3d(0.0007818673774680576, 0.20078186737746806, -0.204886767491417), new Vector3d(0, 0.4, -0.05988791233475857),
                new Vector3d(0, 0, 0.21253171192431128), new Vector3d(0, 0.8, -0.15112091689511145), new Vector3d(0.10907225842942597, 0.20000000082815322, -0.17862370283623655) },
                10, 1, 11, 4, 9, 0, 8, 6, 12, 7, 11, 1, 14, 1, 3, 7, 2, 11, 2, 9, 4, 10, 3, 1, 12, 5, 8, 2, 4, 13, 2, 7, 9, 11, 3, 10, 3, 8, 14, 12, 6, 3, 6, 8, 3);
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 6 }));
            int paths = 0; var wrong = new List<string>();
            foreach (int v in m.VertexIndices()) {
                PolyhedralGeodesicPath path = g.TracePath(v);
                if (path.Status != PolyhedralGeodesicPathStatus.Ok) continue;
                ++paths;
                for (int i = 0; i < path.Faces.Count; ++i)
                    if (!IsOf(m, path.Points[i], path.Faces[i]) || !IsOf(m, path.Points[i + 1], path.Faces[i])) { wrong.Add($"to {v}: segment {i} is not in triangle {path.Faces[i]}"); break; }
            }
            Assert.True(paths > 0);
            Assert.True(wrong.Count == 0, $"{wrong.Count} of {paths} paths name a triangle that the segment is not in; {string.Join(", ", wrong)}");
        }

        /// <summary>
        /// "Points is the shortest path from Source to the target". A closed mesh of narrow triangles (all edges at least 2.6e-5 of the extent): the path between two neighbouring vertices is
        /// longer than the edge between them, 6e-5 of its length and 50 times MaxErrorBound, although Distance is right. Cause: a narrow triangle turns the unfolded image by about
        /// rounding / width, the ray then misses the source and passes beside it; Finish accepts any length within 1e-6 of the extent of the distance (GEODESICS_PROOFS.md A.8), which
        /// the class documentation does not say ("equals the distance of the run to 1e-14 relative on the tested families").
        /// </summary>
        [Fact]
        public void ThePathToANeighbourIsNotLongerThanTheEdge()
        {
            DMesh3 m = Mesh(new[] {
                new Vector3d(-0.6376566150141619, -0.7688232059953806, 0.9547614802867576), new Vector3d(1.0658805764341843, -0.01819916683433331, 0.6972148342173254),
                new Vector3d(-8.998408602536944E-05, 0.0002538629740416262, 0.0001443343359505871), new Vector3d(2.0412241772143247, -0.815356964731326, 2.7064343904447865),
                new Vector3d(0.4282505918619076, -0.7870975025940499, 1.6519335993161497), new Vector3d(0, 0, 0),
                new Vector3d(-0.6377752488951008, -0.7684885162611452, 0.9549517688498013), new Vector3d(1.065983218455049, -0.018488740355933737, 0.6970501965733096),
                new Vector3d(0.4283266034408869, -0.7873119463513143, 1.6518116768600672), new Vector3d(1.6765921535718142, -0.376171751660368, 1.707340266758207),
                new Vector3d(2.678880792228487, -0.046533758735945424, 1.7516729101580288), new Vector3d(2.0411316916132427, -0.8150960444866056, 2.706582737207051),
                new Vector3d(0.4282256249098244, -0.7870270658647509, 1.651973646268992), new Vector3d(2.6788079228702415, -0.04632817980729464, 1.7517897924968744) },
                13, 9, 11, 12, 4, 11, 7, 8, 0, 8, 12, 0, 6, 12, 1, 3, 10, 13, 4, 8, 11, 6, 5, 0, 12, 8, 4, 12, 9, 1, 13, 1, 9, 1, 10, 7, 7, 5, 2, 11, 8, 3, 12, 11, 9, 10, 1, 13, 7, 10, 8, 12, 6, 0, 6, 7, 2, 6, 1, 7, 10, 3, 8, 11, 3, 13, 6, 2, 5, 5, 7, 0);
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 12 }));
            PolyhedralGeodesicPath path = g.TracePath(8);
            Assert.Equal(PolyhedralGeodesicPathStatus.Ok, path.Status);
            double edge = (m.GetVertex(8) - m.GetVertex(12)).Length;
            Assert.True(m.FindEdge(8, 12) >= 0);
            Assert.True(path.Length <= edge + g.MaxErrorBound + 1e-12, $"the path is {path.Length:R} long, the edge {edge:R}, the distance {g.Distance[8]:R}, MaxErrorBound {g.MaxErrorBound:E2}");
        }
    }
}
