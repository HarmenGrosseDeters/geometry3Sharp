using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2492: the two levers of the linear coplanar path for a mesh with a hub among its leaves (the same-mesh self-join by the
    /// hub-star join of #2230, proxy_self_pairs_hubs) and for the leaves of a mesh against its proxy (the query by the box of the
    /// leaf's contact with the proxy's plane, plane_contact_box) give the candidate pairs, the needed triangles and the booleans of
    /// the path without them (DisableHubJoinOnThisThread with NoProxyContactBoxOnThisThread, the code before #2492) bit for bit, and
    /// the booleans of the legacy path. The class name starts with ExactMeshArrangementRegionTests (the Stryker shard of
    /// ExactMeshArrangementRegions.cs).
    /// </summary>
    public class ExactMeshArrangementRegionTestsHubConeIdentity
    {
        static DMesh3 Cone(int v) => ExactMeshArrangementRegionTestsHubCone.Cone(v);
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => ExactMeshArrangementRegionTestsHubCone.Box(x0, y0, z0, x1, y1, z1);

        static void AddTriangle(DMesh3 m, Vector3d a, Vector3d b, Vector3d c)
        {
            Assert.True(m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c)) >= 0);
        }

        // (x, y, z) -> (x, y, z + x / 2): exact for the base (z = 0: z' = x / 2), so the base stays one plane, now tilted; a box
        // of a leaf then overlaps the base's box without the leaf touching the plane (contact 0)
        static DMesh3 Sheared(DMesh3 m)
        {
            var o = new DMesh3(m);
            foreach (int vid in o.VertexIndices()) {
                Vector3d p = o.GetVertex(vid);
                o.SetVertex(vid, new Vector3d(p.x, p.y, p.z + 0.5 * p.x));
            }
            return o;
        }

        // the cone with leaves of its own mesh against its base: one with a corner in the base plane inside a base triangle (a
        // single point, no shared point id; contact 1), one crossing the base (contact 2), one inside the cone just above the base
        // (contact 0 once sheared), one with an edge in the base plane from outside the disk into a base triangle (contact 1 by two
        // corners); and a tilted fan of 512 triangles that crosses the base and the side (a second proxy of the mesh where the path
        // choice is off: proxy pairs of one mesh)
        static DMesh3 ConeWithContacts(int v)
        {
            DMesh3 m = Cone(v);
            AddTriangle(m, new Vector3d(0.5, 0.0625, 0), new Vector3d(0.4375, 0.125, 0.25), new Vector3d(0.5625, -0.0625, 0.25));
            AddTriangle(m, new Vector3d(0.3125, -0.4375, -0.25), new Vector3d(0.4375, -0.3125, 0.25), new Vector3d(0.1875, -0.5625, 0.25));
            AddTriangle(m, new Vector3d(-0.875, 0.125, 0.0625), new Vector3d(-0.75, 0.375, 0.0625), new Vector3d(-0.8125, 0.25, 0.125));
            // (an edge in the base plane from outside the disk to a point inside it: the contact box must hold both corners)
            AddTriangle(m, new Vector3d(1.125, 0.25, 0), new Vector3d(0.75, 0.25, 0), new Vector3d(0.9375, 0.25, 0.25));
            AddFan(m, new Vector3d(-0.25, -0.25, 0.2), 0.5, 512);
            return m;
        }

        // a fan of n triangles around c in the plane z - c.z = (x - c.x) / 2 (rim radius r in x, y)
        static void AddFan(DMesh3 m, Vector3d c, double r, int n)
        {
            int ci = m.AppendVertex(c);
            var rim = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n, dx = r * PortableMath.Cos(a);
                rim[i] = m.AppendVertex(new Vector3d(c.x + dx, c.y + r * PortableMath.Sin(a), c.z + 0.5 * dx));
            }
            for (int i = 0; i < n; ++i)
                Assert.True(m.AppendTriangle(ci, rim[i], rim[(i + 1) % n]) >= 0);
        }

        // the box around the apex and, in its mesh (another mesh than the base's), a triangle in the vertical plane y = (x - 1.125) / 2
        // that touches the base plane only at (1.125, 0, 0), outside the disk; its plane cuts the disk near the rim, so the base
        // triangles there are not separated from it by a plane (separated), though they do not meet it: the leaf is needed by the
        // query by its whole box (the contact box is for one mesh only)
        static DMesh3 BoxWithOuterTouch()
        {
            DMesh3 b = Box(-0.1, -0.1, 0.9, 0.1, 0.1, 1.1);
            AddTriangle(b, new Vector3d(1.125, 0, 0), new Vector3d(0.875, -0.125, 0.5), new Vector3d(1.125, 0, 0.5));
            return b;
        }

        static DMesh3 Sphere(double r, Vector3d c)
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = r, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(s, c);
            return s;
        }

        static List<DMesh3> Case(string name)
        {
            switch (name) {
                case "box": return new List<DMesh3> { Cone(512), Box(-0.1, -0.1, 0.9, 0.1, 0.1, 1.1) };
                case "sphere": return new List<DMesh3> { Cone(512), Sphere(0.1, new Vector3d(0, 0, 1)) };
                case "contacts": return new List<DMesh3> { ConeWithContacts(512), BoxWithOuterTouch() };
                case "sheared": return new List<DMesh3> { Sheared(ConeWithContacts(512)), Sheared(BoxWithOuterTouch()) };
                default: throw new ArgumentException(name);
            }
        }

        public static IEnumerable<object[]> Cases() => new[] { "box", "sphere", "contacts", "sheared" }.Select(x => new object[] { x });

        static ExactMeshArrangement Arrange(List<DMesh3> meshes, bool levers, int smallProxyPairExpand = 0, int costRatio = -1)
        {
            ExactMeshArrangement.DisableHubJoinOnThisThread = levers == false;
            ExactMeshArrangement.NoProxyContactBoxOnThisThread = levers == false;
            try {
                if (smallProxyPairExpand > 0) {
                    var arr = new ExactMeshArrangement(meshes.Select(x => new DMesh3(x)).ToList()) {
                        SelfIntersections = true, RegionClipping = true, KeepCandidatePairs = true, SmallProxyPairExpand = smallProxyPairExpand };
                    if (costRatio >= 0)
                        arr.LinearProxyCostRatio = costRatio;
                    arr.Compute();
                    return arr;
                }
                return ExactMeshArrangementRegionTestsHubCone.Arrange(meshes.Select(x => new DMesh3(x)).ToList());
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                ExactMeshArrangement.NoProxyContactBoxOnThisThread = false;
            }
        }

        static string Boolean(List<DMesh3> meshes, ExactMeshBoolean.Operations op, bool levers, bool linear = true)
        {
            ExactMeshArrangement.DisableHubJoinOnThisThread = levers == false;
            ExactMeshArrangement.NoProxyContactBoxOnThisThread = levers == false;
            try {
                var eb = new ExactMeshBoolean(new DMesh3(meshes[0]), new DMesh3(meshes[1]), op) { ArrangementLinearCoplanarPairs = linear, AllowOpenMeshes = true };
                Assert.True(eb.Compute(), eb.Error);
                return RoundingDirtyTreeTests.Print(eb.Result);
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                ExactMeshArrangement.NoProxyContactBoxOnThisThread = false;
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void PairsAndNeeded_AreThoseWithoutTheLevers(string name)
        {
            List<DMesh3> meshes = Case(name);
            ExactMeshArrangement got = Arrange(meshes, true), old = Arrange(meshes, false);
            Assert.True(got.UsedLinearCoplanarPairs && old.UsedLinearCoplanarPairs);
            Assert.True(got.ProxySelfJoinHubMeshes >= 1, $"{got.ProxySelfJoinHubMeshes} meshes joined by their hubs");
            Assert.Equal(0, old.ProxySelfJoinHubMeshes);
            Assert.Equal(got.CandidatePairList.Count, got.CandidatePairList.Distinct().Count());
            Assert.Equal(old.CandidatePairList.OrderBy(x => x), got.CandidatePairList.OrderBy(x => x));
            Assert.Equal(old.NeededList, got.NeededList);
            Assert.Equal(old.NeededExtraList, got.NeededExtraList);
            Assert.Equal(old.SelfIntersectingPairs, got.SelfIntersectingPairs);
            Assert.Equal(old.IntersectingPairs, got.IntersectingPairs);
            Assert.True(got.ProxyNeededHits < old.ProxyNeededHits, $"{got.ProxyNeededHits} hits, {old.ProxyNeededHits} without the levers");
            if (name == "contacts" || name == "sheared") {
                // the leaves against the base: the one with a corner in its interior and the crossing one need their planes, by the
                // proxy query itself (as by their pairs with the base from the walks); the one above the base does not
                int nBase = 2 * 512;
                Assert.Contains(nBase, got.NeededExtraList);
                Assert.Contains(nBase + 1, got.NeededExtraList);
                Assert.DoesNotContain(nBase + 2, got.NeededExtraList);
                Assert.Contains(nBase + 3, got.NeededExtraList);
                if (name == "contacts")
                    Assert.Contains(meshes[0].TriangleCount + 12, got.NeededExtraList);   // (the outer touch, in the box's mesh)
                Assert.True(got.SelfIntersectingPairs > 0);
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void Booleans_AreThoseWithoutTheLevers_AndOfTheLegacyPath(string name)
        {
            List<DMesh3> meshes = Case(name);
            foreach (ExactMeshBoolean.Operations op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference }) {
                string got = Boolean(meshes, op, true);
                Assert.Equal(Boolean(meshes, op, false), got);
                if (name == "box" || name == "sphere")
                    Assert.Equal(Boolean(meshes, op, true, linear: false), got);
            }
        }

        // the base and the fan of the contacts case as two proxies of one mesh (without the path choice, LinearProxyCostRatio 0, the
        // fan's plane is certified too), their boxes overlap, expanded into their leaf pairs (SmallProxyPairExpand above 512 x 512)
        // instead of a walk: each pair of proxies once
        [Fact]
        public void ExpandedProxyPairs_AreThoseWithoutTheLevers()
        {
            List<DMesh3> meshes = Case("contacts");
            ExactMeshArrangement got = Arrange(meshes, true, 1 << 20, 0), old = Arrange(meshes, false, 1 << 20, 0);
            Assert.True(got.UsedLinearCoplanarPairs);
            Assert.Equal(2, got.Stage5EntriesCertified);
            Assert.Equal(1, got.SmallProxyPairsExpanded);
            Assert.Equal(1, got.ProxySelfJoinHubMeshes);
            Assert.Equal(got.CandidatePairList.Count, got.CandidatePairList.Distinct().Count());
            Assert.Equal(old.CandidatePairList.OrderBy(x => x), got.CandidatePairList.OrderBy(x => x));
            Assert.Equal(old.NeededList, got.NeededList);
            Assert.Equal(old.NeededExtraList, got.NeededExtraList);
        }

        // culled leaves (CullOutsideOf: outside the box of the second mesh) stay out of the hub join: two crossing triangles of the
        // cone's mesh near its rim, far from the box, give no pair
        [Fact]
        public void CulledLeaves_StayOutOfTheHubJoin()
        {
            DMesh3 cone = Cone(512);
            AddTriangle(cone, new Vector3d(0.6875, 0, 0.0625), new Vector3d(0.8125, 0, 0.0625), new Vector3d(0.75, 0, 0.1875));
            AddTriangle(cone, new Vector3d(0.75, -0.0625, 0.09375), new Vector3d(0.75, 0.0625, 0.09375), new Vector3d(0.75, 0, 0.0));
            var meshes = new List<DMesh3> { cone, Box(-1.1, -1.1, -0.1, 0.25, 1.1, 1.1) };
            ExactMeshArrangement run(bool levers)
            {
                ExactMeshArrangement.DisableHubJoinOnThisThread = levers == false;
                ExactMeshArrangement.NoProxyContactBoxOnThisThread = levers == false;
                try {
                    var arr = new ExactMeshArrangement(meshes.Select(x => new DMesh3(x)).ToList()) {
                        SelfIntersections = true, RegionClipping = true, KeepCandidatePairs = true, CullOutsideOf = new[] { 1 }, CullTest = (mi, ti) => true };
                    arr.Compute();
                    return arr;
                } finally {
                    ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                    ExactMeshArrangement.NoProxyContactBoxOnThisThread = false;
                }
            }
            ExactMeshArrangement got = run(true), old = run(false);
            Assert.True(got.UsedLinearCoplanarPairs);
            Assert.Equal(1, got.ProxySelfJoinHubMeshes);
            Assert.True(got.CulledCount > 0);
            Assert.True(got.Culled[2 * 512] && got.Culled[2 * 512 + 1]);
            Assert.Equal(old.CandidatePairList.OrderBy(x => x), got.CandidatePairList.OrderBy(x => x));
            Assert.Equal(old.NeededList, got.NeededList);
            Assert.Equal(old.NeededExtraList, got.NeededExtraList);
            Assert.DoesNotContain(got.CandidatePairList, e => (int)(e >> 32) >= 2 * 512 && (int)(e >> 32) < 2 * 512 + 2);
        }

        // culled leaves of a mesh without a proxy: the cone's base culled (outside the box of the second mesh, a fan in the plane
        // z = 1/2 that crosses the side: its plane is the proxy), so the cone's leaves are its whole mesh (the tree of its own
        // triangles, culled ones too) and its hub join must leave the culled ones out: two crossing triangles at the base give no pair
        [Fact]
        public void CulledLeavesOfAMeshWithoutProxies_StayOutOfTheHubJoin()
        {
            DMesh3 cone = Cone(512);
            AddTriangle(cone, new Vector3d(0.6875, 0, 0.0625), new Vector3d(0.8125, 0, 0.0625), new Vector3d(0.75, 0, 0.1875));
            AddTriangle(cone, new Vector3d(0.75, -0.0625, 0.09375), new Vector3d(0.75, 0.0625, 0.09375), new Vector3d(0.75, 0, 0.0));
            var fan = new DMesh3();
            AddFan(fan, new Vector3d(0, 0, 0.5), 0.75, 64);
            // (the plane z = 1/2 + x / 2: AddFan's tilt; the fan crosses the side of the cone)
            var meshes = new List<DMesh3> { cone, fan };
            ExactMeshArrangement run(bool levers)
            {
                ExactMeshArrangement.DisableHubJoinOnThisThread = levers == false;
                ExactMeshArrangement.NoProxyContactBoxOnThisThread = levers == false;
                try {
                    var arr = new ExactMeshArrangement(meshes.Select(x => new DMesh3(x)).ToList()) {
                        SelfIntersections = true, RegionClipping = true, KeepCandidatePairs = true, LinearProxyCostRatio = 0,
                        CullOutsideOf = new[] { 1 }, CullTest = (mi, ti) => true };
                    arr.Compute();
                    return arr;
                } finally {
                    ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                    ExactMeshArrangement.NoProxyContactBoxOnThisThread = false;
                }
            }
            ExactMeshArrangement got = run(true), old = run(false);
            Assert.True(got.UsedLinearCoplanarPairs);
            Assert.Equal(1, got.ProxySelfJoinHubMeshes);
            Assert.True(got.Culled[2 * 512] && got.Culled[2 * 512 + 1] && got.Culled[1]);
            Assert.Equal(old.CandidatePairList.OrderBy(x => x), got.CandidatePairList.OrderBy(x => x));
            Assert.Equal(old.NeededExtraList, got.NeededExtraList);
            Assert.DoesNotContain(got.CandidatePairList, e => (int)(e >> 32) == 2 * 512);
        }

        // the work: the triangles of the base the needed queries find, 6 per side triangle (those at its rim edge, its contact with
        // the base plane) instead of all v base triangles (every side triangle's box holds the axis, as every base triangle's box):
        // 24586 at v = 4096, about 16.8 M without the lever
        [Fact]
        public void TheProxyQueries_FindAFewTrianglesPerSideTriangle()
        {
            const int v = 4096;
            ExactMeshArrangement got = ExactMeshArrangementRegionTestsHubCone.Arrange(new List<DMesh3> { Cone(v), Box(-0.1, -0.1, 0.9, 0.1, 0.1, 1.1) });
            Assert.True(got.UsedLinearCoplanarPairs);
            Assert.Equal(1, got.ProxySelfJoinHubMeshes);
            Assert.True(got.ProxyNeededHits <= 8L * v, $"{got.ProxyNeededHits} hits for {v} side triangles");
        }

        // every frame of Similarity.All: the levers give what the path without them gives; the 2^k scales give the pairs and the
        // needed triangles of the identity frame
        [Fact]
        public void SimilarityAll_AsWithoutTheLevers_AndThe2kScalesAsTheIdentity()
        {
            List<DMesh3> meshes = Case("contacts");
            ExactMeshArrangement identity = Arrange(meshes, true);
            foreach (Similarity s in Similarity.All()) {
                List<DMesh3> t = meshes.Select(x => Invariance.Transformed(x, s)).ToList();
                ExactMeshArrangement got = Arrange(t, true), old = Arrange(t, false);
                Assert.Equal(old.CandidatePairList.OrderBy(x => x), got.CandidatePairList.OrderBy(x => x));
                Assert.Equal(old.NeededList, got.NeededList);
                Assert.Equal(old.NeededExtraList, got.NeededExtraList);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                    Assert.True(got.UsedLinearCoplanarPairs && got.ProxySelfJoinHubMeshes == 1);   // (the levers ran: the frames whose base stays one plane)
                    Assert.Equal(identity.CandidatePairList, got.CandidatePairList);
                    Assert.Equal(identity.NeededList, got.NeededList);
                    Assert.Equal(identity.NeededExtraList, got.NeededExtraList);
                }
            }
        }

        // serial equals parallel (and the reverse serial order), the same instance twice (reuse)
        [Fact]
        public void SerialEqualsParallel_AndReuse()
        {
            List<DMesh3> meshes = Case("contacts");
            List<long> par, ser, rev;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try { par = Arrange(meshes, true).CandidatePairList; }
            finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
            gParallel.SerialOnThisThread = true;
            try { ser = Arrange(meshes, true).CandidatePairList; }
            finally { gParallel.SerialOnThisThread = false; }
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try { rev = Arrange(meshes, true).CandidatePairList; }
            finally { gParallel.SerialOrderOnThisThread = 0; gParallel.SerialOnThisThread = false; }
            Assert.Equal(ser, par);
            Assert.Equal(ser, rev);

            var arr = new ExactMeshArrangement(meshes.Select(x => new DMesh3(x)).ToList()) { SelfIntersections = true, RegionClipping = true, KeepCandidatePairs = true };
            arr.Compute();
            List<long> first = arr.CandidatePairList;
            List<int> firstNeeded = arr.NeededList;
            long firstHits = arr.ProxyNeededHits;
            arr.Compute();
            Assert.Equal(first, arr.CandidatePairList);
            Assert.Equal(firstNeeded, arr.NeededList);
            Assert.Equal(firstHits, arr.ProxyNeededHits);
            Assert.Equal(1, arr.ProxySelfJoinHubMeshes);
        }
    }
}
