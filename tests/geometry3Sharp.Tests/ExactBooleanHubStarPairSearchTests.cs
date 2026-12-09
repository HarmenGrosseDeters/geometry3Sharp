using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2230 Step 1: hub-star self-pair decomposition in ExactMeshArrangement.self_pairs.
    /// Verifies bit-identical candidate pair sets and boolean outputs against DisableHubJoinOnThisThread,
    /// multi-hub / shared-hub-edge / fallback all-pairs / sparse point IDs / culled & degenerate triangles /
    /// unwelded coincident hubs, composition with OutlierBoxPartition (#2448), determinism (serial vs parallel
    /// vs reverse serial), reuse, similarity invariance, and cancellation.
    /// </summary>
    public class ExactBooleanHubStarPairSearchTests
    {
        static DMesh3 MakeFanCylinder(double cx, double cy, double z0, double z1, double r, int slices, bool addSelfIntersections = false)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(cx, cy, z0));
            int tc = m.AppendVertex(new Vector3d(cx, cy, z1));
            var lo = new int[slices];
            var hi = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                lo[i] = m.AppendVertex(new Vector3d(cx + r * Math.Cos(a), cy + r * Math.Sin(a), z0));
                hi[i] = m.AppendVertex(new Vector3d(cx + r * Math.Cos(a), cy + r * Math.Sin(a), z1));
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bc, lo[j], lo[i]);
                m.AppendTriangle(tc, hi[i], hi[j]);
                m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(lo[i], hi[j], hi[i]);
            }
            if (addSelfIntersections) {
                // Within-star cap overlap (shares bc): a wedge cutting across several sectors of bottom cap
                int p1 = m.AppendVertex(new Vector3d(cx + r * 0.9, cy + r * 0.2, z0 + 0.1));
                int p2 = m.AppendVertex(new Vector3d(cx + r * 0.9, cy - r * 0.2, z0 - 0.1));
                m.AppendTriangle(bc, p1, p2);
                // Cross-hub overlap (shares tc, cuts into bottom cap group)
                int q1 = m.AppendVertex(new Vector3d(cx - r * 0.5, cy + r * 0.3, z0 - 0.5));
                int q2 = m.AppendVertex(new Vector3d(cx - r * 0.5, cy - r * 0.3, z0 - 0.5));
                m.AppendTriangle(tc, q1, q2);
                // Hub-to-withoutHub overlap (two wall-cutting tris with no hub)
                int w0 = m.AppendVertex(new Vector3d(cx + r * 0.5, cy - r * 0.4, z0 + 0.2 * (z1 - z0)));
                int w1 = m.AppendVertex(new Vector3d(cx + r * 1.2, cy + r * 0.1, z0 + 0.5 * (z1 - z0)));
                int w2 = m.AppendVertex(new Vector3d(cx + r * 0.5, cy + r * 0.4, z0 + 0.8 * (z1 - z0)));
                m.AppendTriangle(w0, w1, w2);
                // Two intersecting coplanar triangles sharing BOTH hubs (bc and tc) and slicing through top cap (members[1]):
                // exercises BOTH Kind 2 shared_hub >= 0 skip (kills M1) AND Kind 3 shared_hub != it.A dedup (kills M2).
                int m0 = m.AppendVertex(new Vector3d(cx + r * 0.6, cy + r * 0.15, z1 + 1.0));
                int m1 = m.AppendVertex(new Vector3d(cx + r * 0.8, cy + r * 0.20, z1 + 1.0));
                Assert.True(m.AppendTriangle(bc, tc, m0) >= 0);
                Assert.True(m.AppendTriangle(tc, bc, m1) >= 0);
                // Degenerate triangle incident to hub (collinear)
                int d1 = m.AppendVertex(new Vector3d(cx + r * 0.25, cy, z0));
                int d2 = m.AppendVertex(new Vector3d(cx + r * 0.50, cy, z0));
                m.AppendTriangle(bc, d1, d2);
            }
            return m;
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1) =>
            new TrivialBox3Generator() {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)))
            }.Generate().MakeDMesh();

        static DMesh3 Rotated(DMesh3 m, Vector3d axis, double deg)
        {
            Matrix3d R = Matrix3d.AxisAngleD(axis.Normalized, deg);
            var o = new DMesh3(m);
            foreach (int v in o.VertexIndices())
                o.SetVertex(v, R * o.GetVertex(v));
            return o;
        }

        static ExactMeshArrangement RunArr(List<DMesh3> meshes, bool selfJoin = true)
        {
            var arr = new ExactMeshArrangement(meshes) {
                SelfIntersections = true,
                SelfJoin = selfJoin,
                KeepCandidatePairs = true,
                LinearCoplanarPairs = false
            };
            arr.Compute();
            return arr;
        }

        static DMesh3 MakeThreeTouchingHubs(int slices)
        {
            // 3 mutually overlapping fan caps (3 hubs -> gids.Count = 3, touching.Count = 3: (0,1), (0,2), (1,2))
            // with pairwise cross-group intersections so touching.Sort exercises both u.a != v.a and u.a == v.a.
            var m = new DMesh3();
            double r = 20.0;
            Vector3d[] centers = { new Vector3d(0, 0, 0), new Vector3d(3, 0, 2), new Vector3d(1.5, 3, 4) };
            int[] hubs = new int[3];
            for (int c = 0; c < 3; ++c) {
                Vector3d ctr = centers[c];
                hubs[c] = m.AppendVertex(ctr);
                var rim = new int[slices];
                for (int i = 0; i < slices; ++i) {
                    double a = 2.0 * Math.PI * i / slices;
                    rim[i] = m.AppendVertex(new Vector3d(ctr.x + r * Math.Cos(a), ctr.y + r * Math.Sin(a), ctr.z));
                }
                for (int i = 0; i < slices; ++i)
                    m.AppendTriangle(hubs[c], rim[i], rim[(i + 1) % slices]);
            }
            // Cross-group intersecting wedges linking hub 0 -> hub 1/2, hub 1 -> hub 2, and hub 2 -> hub 0
            int a1 = m.AppendVertex(new Vector3d(10, 4, 5)), a2 = m.AppendVertex(new Vector3d(10, -4, 5));
            m.AppendTriangle(hubs[0], a1, a2);
            int b1 = m.AppendVertex(new Vector3d(-6, 4, 5)), b2 = m.AppendVertex(new Vector3d(-6, -4, -1));
            m.AppendTriangle(hubs[1], b1, b2);
            int c1 = m.AppendVertex(new Vector3d(0, -10, -1)), c2 = m.AppendVertex(new Vector3d(8, -10, -1));
            m.AppendTriangle(hubs[2], c1, c2);
            return Rotated(m, new Vector3d(1, 2, 3), 31);
        }

        internal static DMesh3 MakeTwoFansTouchingOnlyViaFirstMember(int slices, bool firstGroupReaches)
        {
            // Two hub fans centered at (0,0,0) and (30,0,0) with radius 5 (disjoint x in [-5,5] vs [25,35]).
            // ONLY the very first triangle of the reaching group (members[g][0]) extends across to slice the
            // opposite fan; dropping members[g][0] from boxG[g] makes boxG[0] and boxG[1] disjoint.
            var m = new DMesh3();
            int h0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int h1 = m.AppendVertex(new Vector3d(30, 0, 0));
            if (firstGroupReaches) {
                int r1 = m.AppendVertex(new Vector3d(31, 1, 1));
                int r2 = m.AppendVertex(new Vector3d(31, -1, -1));
                Assert.True(m.AppendTriangle(h0, r1, r2) >= 0);
            }
            var rim0 = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                rim0[i] = m.AppendVertex(new Vector3d(5 * Math.Cos(a), 5 * Math.Sin(a), 0));
            }
            for (int i = 0; i < slices; ++i)
                Assert.True(m.AppendTriangle(h0, rim0[i], rim0[(i + 1) % slices]) >= 0);

            if (!firstGroupReaches) {
                int r1 = m.AppendVertex(new Vector3d(-1, 1, 1));
                int r2 = m.AppendVertex(new Vector3d(-1, -1, -1));
                Assert.True(m.AppendTriangle(h1, r1, r2) >= 0);
            }
            var rim1 = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                rim1[i] = m.AppendVertex(new Vector3d(30 + 5 * Math.Cos(a), 5 * Math.Sin(a), 0));
            }
            for (int i = 0; i < slices; ++i)
                Assert.True(m.AppendTriangle(h1, rim1[i], rim1[(i + 1) % slices]) >= 0);
            return m;
        }

        static DMesh3 MakeSingleHubFan(int slices)
        {
            var m = new DMesh3();
            int h = m.AppendVertex(Vector3d.Zero);
            var rim = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                rim[i] = m.AppendVertex(new Vector3d(10 * Math.Cos(a), 10 * Math.Sin(a), 0));
            }
            for (int i = 0; i < slices; ++i)
                m.AppendTriangle(h, rim[i], rim[(i + 1) % slices]);
            return m;
        }

        sealed class CancelAtLap : IEqualityComparer<string>
        {
            readonly string name;
            readonly CancellationTokenSource cts;
            public int Hits;
            public CancelAtLap(string name, CancellationTokenSource cts) { this.name = name; this.cts = cts; }
            public bool Equals(string x, string y) => x == y;
            public int GetHashCode(string s)
            {
                if (s == name) {
                    Hits++;
                    cts.Cancel();
                }
                return s.GetHashCode();
            }
        }

        static string MeshDigest(DMesh3 m) => RoundingDirtyTreeTests.Print(m);

        [Fact]
        public void HubStar_BitIdenticalPairLists_AndBooleanOutput()
        {
            // 1) Rotated self-intersecting fan cylinder: within-star, hub-vs-hub, hub-vs-withoutHub, dual-hub triangle, degenerate
            DMesh3 cyl = Rotated(MakeFanCylinder(0, 0, 0, 10, 20, 96, addSelfIntersections: true), new Vector3d(1, 2, 3), 37);

            List<long> refPairs;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                refPairs = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }

            ExactMeshArrangement got = RunArr(new List<DMesh3> { new DMesh3(cyl) });
            Assert.True(got.SelfJoinHubs >= 2, $"expected >= 2 hubs, got {got.SelfJoinHubs}");
            Assert.Equal(0, got.SelfJoinStarsAllPairs);
            Assert.True(refPairs.Count >= 20, $"expected self-intersections, got {refPairs.Count}");
            Assert.Equal(got.CandidatePairList.Count, got.CandidatePairList.Distinct().Count());
            Assert.Equal(refPairs, got.CandidatePairList.OrderBy(x => x).ToList());

            // 2) Boolean difference (rotated fan cylinder - rotated rim box) bit-identical with and without hub-star
            DMesh3 solid = Rotated(MakeFanCylinder(0, 0, 0, 10, 50, 96, addSelfIntersections: false), new Vector3d(1, 2, 3), 37);
            DMesh3 box = Rotated(MakeBox(30, -20, -2, 60, 20, 12), new Vector3d(1, 2, 3), 37);

            DMesh3 refBool, gotBool;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                var ebRef = new ExactMeshBoolean(new DMesh3(solid), new DMesh3(box), ExactMeshBoolean.Operations.Difference);
                ebRef.Compute();
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, ebRef.Status);
                refBool = ebRef.Result;
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }

            var ebGot = new ExactMeshBoolean(new DMesh3(solid), new DMesh3(box), ExactMeshBoolean.Operations.Difference);
            ebGot.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, ebGot.Status);
            gotBool = ebGot.Result;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(gotBool, checkSelfIntersections: true));
            Assert.Equal(MeshDigest(refBool), MeshDigest(gotBool));

            // 3) Unwelded coincident hub vertices: two separate vertex IDs at the same exact position share one point ID in ExactMeshArrangement
            var unwelded = new DMesh3(cyl);
            int dupHub = unwelded.AppendVertex(unwelded.GetVertex(0));
            int u1 = unwelded.AppendVertex(unwelded.GetVertex(0) + new Vector3d(5, 3, 1));
            int u2 = unwelded.AppendVertex(unwelded.GetVertex(0) + new Vector3d(5, -3, -1));
            unwelded.AppendTriangle(dupHub, u1, u2);
            List<long> refUnw;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                refUnw = RunArr(new List<DMesh3> { new DMesh3(unwelded) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }
            ExactMeshArrangement gotUnw = RunArr(new List<DMesh3> { new DMesh3(unwelded) });
            Assert.Equal(gotUnw.CandidatePairList.Count, gotUnw.CandidatePairList.Distinct().Count());
            Assert.Equal(refUnw, gotUnw.CandidatePairList.OrderBy(x => x).ToList());

            // 4) 3 mutually touching hubs (touching.Count == 3 -> exercises both u.a != v.a and u.a == v.a in touching.Sort)
            DMesh3 three = MakeThreeTouchingHubs(72);
            List<long> refThree;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                refThree = RunArr(new List<DMesh3> { new DMesh3(three) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }
            ExactMeshArrangement gotThree = RunArr(new List<DMesh3> { new DMesh3(three) });
            Assert.Equal(3, gotThree.SelfJoinHubs);
            Assert.True(refThree.Count >= 10);
            Assert.Equal(gotThree.CandidatePairList.Count, gotThree.CandidatePairList.Distinct().Count());
            Assert.Equal(refThree, gotThree.CandidatePairList.OrderBy(x => x).ToList());

            // 5) DefaultHubDegree == 64 pin and exact boundary degree 63 (inactive) vs 64 (active)
            Assert.Equal(64, ExactMeshArrangement.DefaultHubDegree);
            ExactMeshArrangement fan63 = RunArr(new List<DMesh3> { MakeSingleHubFan(63) });
            ExactMeshArrangement fan64 = RunArr(new List<DMesh3> { MakeSingleHubFan(64) });
            Assert.Equal(0, fan63.SelfJoinHubs);
            Assert.Equal(1, fan64.SelfJoinHubs);
        }

        [Fact]
        public void HubStar_Determinism_SerialEqualsParallel_Reuse_AndSimilarityAll()
        {
            DMesh3 cyl = Rotated(MakeFanCylinder(0, 0, 0, 10, 20, 96, addSelfIntersections: true), new Vector3d(1, 2, 3), 37);

            List<long> parPairs, serPairs, revPairs;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try {
                parPairs = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList;
            } finally {
                gParallel.SmallLoopBudgetTicksOnThisThread = 0;
            }

            gParallel.SerialOnThisThread = true;
            try {
                serPairs = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList;
            } finally {
                gParallel.SerialOnThisThread = false;
            }

            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try {
                revPairs = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList;
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }

            Assert.Equal(serPairs, parPairs);
            Assert.Equal(serPairs, revPairs);

            // Reuse: calling Compute() twice on the same ExactMeshArrangement gives bit-identical pairs and counters
            var reuse = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(cyl) }) {
                SelfIntersections = true,
                SelfJoin = true,
                KeepCandidatePairs = true,
                LinearCoplanarPairs = false
            };
            reuse.Compute();
            var firstPairs = new List<long>(reuse.CandidatePairList);
            int firstHubs = reuse.SelfJoinHubs;
            reuse.Compute();
            Assert.Equal(firstPairs, reuse.CandidatePairList);
            Assert.Equal(firstHubs, reuse.SelfJoinHubs);

            // 3 mutually touching hubs: exact un-resorted order determinism across parallel, serial, and reverse-serial
            DMesh3 three = MakeThreeTouchingHubs(72);
            List<long> par3, ser3, rev3;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try { par3 = RunArr(new List<DMesh3> { new DMesh3(three) }).CandidatePairList; }
            finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
            gParallel.SerialOnThisThread = true;
            try { ser3 = RunArr(new List<DMesh3> { new DMesh3(three) }).CandidatePairList; }
            finally { gParallel.SerialOnThisThread = false; }
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try { rev3 = RunArr(new List<DMesh3> { new DMesh3(three) }).CandidatePairList; }
            finally { gParallel.SerialOrderOnThisThread = 0; gParallel.SerialOnThisThread = false; }
            Assert.Equal(ser3, par3);
            Assert.Equal(ser3, rev3);

            // Similarity.All(): all frames match DisableHubJoinOnThisThread reference bit-identically
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(cyl, s);
                List<long> refSim, gotSim;
                ExactMeshArrangement.DisableHubJoinOnThisThread = true;
                try {
                    refSim = RunArr(new List<DMesh3> { new DMesh3(transformed) }).CandidatePairList.OrderBy(x => x).ToList();
                } finally {
                    ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                }
                gotSim = RunArr(new List<DMesh3> { new DMesh3(transformed) }).CandidatePairList.OrderBy(x => x).ToList();
                Assert.Equal(refSim, gotSim);
            }

            // Extreme power-of-2 scale (2^400 > MeshStarIntersections.MaxComponent 1e100 -> Kind 4 fallback) stays exact
            var huge = new DMesh3(cyl);
            double scaleHuge = Math.Pow(2.0, 400);
            foreach (int v in huge.VertexIndices())
                huge.SetVertex(v, huge.GetVertex(v) * scaleHuge);
            List<long> refHuge;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                refHuge = RunArr(new List<DMesh3> { new DMesh3(huge) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }
            ExactMeshArrangement gotHuge = RunArr(new List<DMesh3> { new DMesh3(huge) });
            Assert.True(gotHuge.SelfJoinStarsAllPairs >= 2, $"expected extreme-scale fallback stars, got {gotHuge.SelfJoinStarsAllPairs}");
            Assert.Equal(refHuge, gotHuge.CandidatePairList.OrderBy(x => x).ToList());
        }

        [Fact]
        public void HubStar_SparsePointIds_AndMultiHub_AndFallbackAllPairs()
        {
            // 1) Sparse point IDs: mesh 0 has 5000 distinct points, mesh 1 is a small hub fan whose corner point IDs
            //    span > 4 * activeCount (mix of a shared low point ID 0 from mesh 0 and high point IDs >= 5000).
            var big = new DMesh3();
            var sharedCorner = new Vector3d(0, 0, 0);
            int v0 = big.AppendVertex(sharedCorner);
            for (int i = 0; i < 4500; ++i) {
                double x = 200.0 + (i % 100);
                double y = 200.0 + (i / 100);
                int a = big.AppendVertex(new Vector3d(x, y, 0));
                int b = big.AppendVertex(new Vector3d(x + 0.5, y, 0));
                int c = big.AppendVertex(new Vector3d(x, y + 0.5, 0));
                big.AppendTriangle(a, b, c);
            }
            // Small hub fan (mesh 1) with one corner at sharedCorner (point ID 0) and hub at point ID > 13500 -> span > 4 * activeCount
            DMesh3 fan = MakeFanCylinder(0, 0, 10, 20, 5, 20, addSelfIntersections: true);
            int lowV = fan.AppendVertex(sharedCorner);
            int s1 = fan.AppendVertex(new Vector3d(3, 1, 10));
            int s2 = fan.AppendVertex(new Vector3d(3, -1, 10));
            fan.AppendTriangle(lowV, s1, s2);

            // 2) Fallback all-pairs star: 140 stacked wedges all overlapping in azimuth -> 140*139/2 = 9730 > budget (64*140) -> Candidates returns null (Kind 4)
            var wideMesh = new DMesh3();
            int hub = wideMesh.AppendVertex(new Vector3d(0, 0, 0));
            for (int i = 0; i < 140; ++i) {
                double z = 0.01 * i;
                int p = wideMesh.AppendVertex(new Vector3d(1.0, 0.0005 * i, z));
                int q = wideMesh.AppendVertex(new Vector3d(0.0005 * i, 1.0, z));
                Assert.True(wideMesh.AppendTriangle(hub, p, q) >= 0);
            }
            // Add a wedge cutting diagonally across the stack
            int cut1 = wideMesh.AppendVertex(new Vector3d(0.8, 0.2, -0.5));
            int cut2 = wideMesh.AppendVertex(new Vector3d(0.2, 0.8, 2.0));
            Assert.True(wideMesh.AppendTriangle(hub, cut1, cut2) >= 0);

            ExactMeshArrangement.HubDegreeOverrideOnThisThread = 12;
            try {
                // Sparse path
                List<long> refSparse;
                ExactMeshArrangement.DisableHubJoinOnThisThread = true;
                try {
                    refSparse = RunArr(new List<DMesh3> { new DMesh3(big), new DMesh3(fan) }).CandidatePairList.OrderBy(x => x).ToList();
                } finally {
                    ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                }
                ExactMeshArrangement gotSparse = RunArr(new List<DMesh3> { new DMesh3(big), new DMesh3(fan) });
                Assert.True(gotSparse.SelfJoinHubs >= 2);
                Assert.Equal(gotSparse.CandidatePairList.Count, gotSparse.CandidatePairList.Distinct().Count());
                Assert.Equal(refSparse, gotSparse.CandidatePairList.OrderBy(x => x).ToList());

                // Fallback Kind 4 path
                List<long> refWide;
                ExactMeshArrangement.DisableHubJoinOnThisThread = true;
                try {
                    refWide = RunArr(new List<DMesh3> { new DMesh3(wideMesh) }).CandidatePairList.OrderBy(x => x).ToList();
                } finally {
                    ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                }
                ExactMeshArrangement gotWide = RunArr(new List<DMesh3> { new DMesh3(wideMesh) });
                Assert.True(gotWide.SelfJoinStarsAllPairs >= 1, $"expected Kind 4 fallback star, got {gotWide.SelfJoinStarsAllPairs}");
                Assert.Equal(gotWide.CandidatePairList.Count, gotWide.CandidatePairList.Distinct().Count());
                Assert.Equal(refWide, gotWide.CandidatePairList.OrderBy(x => x).ToList());
            } finally {
                ExactMeshArrangement.HubDegreeOverrideOnThisThread = 0;
            }
        }

        [Fact]
        public void HubStar_ComposesWithOutlierBoxPartition_AndCulledTriangles()
        {
            // MakeRotatedThinCylinder(320) has 2 hub caps (degree 320 >= 64) AND 640 side-strip outliers (> 512 ESC)
            DMesh3 cyl = ExactBooleanPairSearchTests.MakeRotatedThinCylinder(320, addCrossStrip: true);
            List<long> refPairs;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                refPairs = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }

            long actBefore = OutlierBoxPartition.LastActivations;
            ExactMeshArrangement got = RunArr(new List<DMesh3> { new DMesh3(cyl) });
            Assert.True(got.SelfJoinHubs >= 2, $"expected hubs on MakeRotatedThinCylinder, got {got.SelfJoinHubs}");
            Assert.True(OutlierBoxPartition.LastActivations > actBefore, "withoutHub must still activate OutlierBoxPartition");
            Assert.True(OutlierBoxPartition.LastOutlierCount > OutlierBoxPartition.EscSplitFrom);
            Assert.Equal(got.CandidatePairList.Count, got.CandidatePairList.Distinct().Count());
            Assert.Equal(refPairs, got.CandidatePairList.OrderBy(x => x).ToList());

            // N1 (E5): Kind 1 with partN != null — add hub triangles intersecting BOTH partN.NormTree (top grid)
            // and partN.OutTree (rotated side strips), and assert pair-list identity + partN activation.
            DMesh3 cylKind1 = ExactBooleanPairSearchTests.MakeRotatedThinCylinder(320, addCrossStrip: true);
            int cb = 640, ct = 641;
            Vector3d vCb = cylKind1.GetVertex(cb), vCt = cylKind1.GetVertex(ct);
            Vector3d axis = (vCt - vCb).Normalized;
            Vector3d uDir = (cylKind1.GetVertex(0) - vCb);
            uDir = (uDir - uDir.Dot(axis) * axis).Normalized;
            // Hub ct triangle slicing through the NormTree fine grid patch at ct + 0.5*axis
            int hNorm1 = cylKind1.AppendVertex(vCt + 0.8 * axis + 0.3 * uDir);
            int hNorm2 = cylKind1.AppendVertex(vCt + 0.8 * axis - 0.3 * uDir);
            Assert.True(cylKind1.AppendTriangle(ct, hNorm1, hNorm2) >= 0);
            // Hub cb triangle slicing through the OutTree side strips at mid-height (R = 1.0)
            int hOut1 = cylKind1.AppendVertex(vCb + 10.0 * axis + 1.4 * uDir);
            int hOut2 = cylKind1.AppendVertex(vCb + 10.0 * axis - 1.4 * uDir);
            Assert.True(cylKind1.AppendTriangle(cb, hOut1, hOut2) >= 0);

            List<long> refKind1;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                refKind1 = RunArr(new List<DMesh3> { new DMesh3(cylKind1) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }
            long actKind1 = OutlierBoxPartition.LastActivations;
            ExactMeshArrangement gotKind1 = RunArr(new List<DMesh3> { new DMesh3(cylKind1) });
            Assert.True(gotKind1.SelfJoinHubs >= 2);
            Assert.True(OutlierBoxPartition.LastActivations > actKind1, "N1: partN must activate on withoutHub");
            Assert.True(refKind1.Count > refPairs.Count, "N1: hub-to-withoutHub crossings must produce new pairs");
            Assert.Equal(gotKind1.CandidatePairList.Count, gotKind1.CandidatePairList.Distinct().Count());
            Assert.Equal(refKind1, gotKind1.CandidatePairList.OrderBy(x => x).ToList());

            // N4 (E6): two hub groups whose union boxes boxG[0] and boxG[1] touch ONLY via the very first member
            // (members[g][0]) of either group 0 or group 1.
            foreach (bool firstGroupReaches in new[] { true, false }) {
                DMesh3 touchFirst = MakeTwoFansTouchingOnlyViaFirstMember(70, firstGroupReaches);
                List<long> refTouch;
                ExactMeshArrangement.DisableHubJoinOnThisThread = true;
                try {
                    refTouch = RunArr(new List<DMesh3> { new DMesh3(touchFirst) }).CandidatePairList.OrderBy(x => x).ToList();
                } finally {
                    ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                }
                ExactMeshArrangement gotTouch = RunArr(new List<DMesh3> { new DMesh3(touchFirst) });
                Assert.Equal(2, gotTouch.SelfJoinHubs);
                Assert.True(refTouch.Count >= 2, $"N4 (firstGroupReaches={firstGroupReaches}): expected cross-group intersections, got {refTouch.Count}");
                Assert.Equal(gotTouch.CandidatePairList.Count, gotTouch.CandidatePairList.Distinct().Count());
                Assert.Equal(refTouch, gotTouch.CandidatePairList.OrderBy(x => x).ToList());
            }

            // Culled mesh path (Intersection of two overlapping fan cylinders triggers CullOutsideOf)
            DMesh3 a = Rotated(MakeFanCylinder(0, 0, 0, 10, 30, 80, addSelfIntersections: false), new Vector3d(1, 2, 3), 25);
            DMesh3 b = Rotated(MakeBox(15, -10, -2, 40, 10, 12), new Vector3d(1, 2, 3), 25);
            DMesh3 refInter, gotInter;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                var eb = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Intersection);
                eb.Compute();
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, eb.Status);
                refInter = eb.Result;
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }
            var eb2 = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Intersection);
            eb2.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, eb2.Status);
            gotInter = eb2.Result;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(gotInter, checkSelfIntersections: true));
            Assert.Equal(MeshDigest(refInter), MeshDigest(gotInter));
        }

        [Fact]
        public void HubStar_Cancellation_StopsCleanly()
        {
            // Cancel in-flight at "intersections.cull" (immediately before self_pairs -> self_pairs_hubs) so
            // self_pairs_hubs actually executes with Cancellation.IsCancellationRequested == true, then verify
            // the same ExactMeshArrangement instance can be reused cleanly after resetting Cancellation.
            DMesh3 cyl = Rotated(MakeFanCylinder(0, 0, 0, 10, 20, 96, addSelfIntersections: true), new Vector3d(1, 2, 3), 37);
            ExactMeshArrangement fresh = RunArr(new List<DMesh3> { new DMesh3(cyl) });

            using (var cts = new CancellationTokenSource()) {
                var hook = new CancelAtLap("intersections.cull", cts);
                var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(cyl) }) {
                    SelfIntersections = true,
                    SelfJoin = true,
                    KeepCandidatePairs = true,
                    LinearCoplanarPairs = false,
                    Cancellation = cts.Token,
                    PhaseMilliseconds = new Dictionary<string, long>(hook)
                };
                arr.Compute();
                Assert.Equal(1, hook.Hits);
                Assert.Equal(ExactMeshArrangement.StopReason.Cancelled, arr.Stopped);
                Assert.Empty(arr.Output);
                Assert.False(arr.PhaseMilliseconds.ContainsKey("intersections.planes"));

                // Reuse the same instance after clearing Cancellation
                arr.Cancellation = CancellationToken.None;
                arr.PhaseMilliseconds = new Dictionary<string, long>();
                arr.Compute();
                Assert.Equal(ExactMeshArrangement.StopReason.None, arr.Stopped);
                Assert.Equal(fresh.CandidatePairList, arr.CandidatePairList);
                Assert.Equal(fresh.Output.Count, arr.Output.Count);
                Assert.Equal(fresh.SelfJoinHubs, arr.SelfJoinHubs);
            }
        }

        [Fact]
        public void HubStar_PartNNull_Kind1And2_SkipAxes_BitIdenticalAndDeterministic()
        {
            // Rotated fan-capped cylinder with genuine intersecting Kind 1 (hub vs withoutHub) AND Kind 2 (hub vs hub)
            // pairs, where all cap triangles are slanted-thin and OutlierBoxPartition.TryBuild returns null.
            DMesh3 baseCyl = MakeFanCylinder(0, 0, 0, 10, 50, 96, addSelfIntersections: true);
            DMesh3 cylUnrot = new DMesh3(baseCyl);
            // Add a hubless triangle piercing BOTH bottom cap (z=0, hub 0) and top cap (z=10, hub 1) -> genuine Kind 1 pairs
            int k1a = cylUnrot.AppendVertex(new Vector3d(15, 0, -2));
            int k1b = cylUnrot.AppendVertex(new Vector3d(35, 5, 12));
            int k1c = cylUnrot.AppendVertex(new Vector3d(35, -5, 12));
            Assert.True(cylUnrot.AppendTriangle(k1a, k1b, k1c) >= 0);

            DMesh3 baseRot = Rotated(baseCyl, new Vector3d(1, 2, 3), 37);
            DMesh3 cyl = Rotated(cylUnrot, new Vector3d(1, 2, 3), 37);

            // 1) MeshRepairMetrics.hub_join: exact pair-list identity vs DisableOnThisThread and vs non-hub join,
            //    genuine Kind 1 pair contribution, and identical LastJoinWork with DisableOnThisThread false vs true.
            List<Index2i> mrrBase = MeshRepairMetrics.SelfIntersectionPairsAtMost(baseRot, int.MaxValue);
            List<Index2i> mrrRefNoHub;
            MeshRepairMetrics.HubDegree = int.MaxValue;
            try {
                mrrRefNoHub = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
            } finally {
                MeshRepairMetrics.HubDegree = 0;
            }
            List<Index2i> mrrOff;
            long workOff;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                mrrOff = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                workOff = MeshRepairMetrics.LastJoinWork;
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }
            long actBefore = OutlierBoxPartition.LastActivations;
            List<Index2i> mrrOn = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
            long workOn = MeshRepairMetrics.LastJoinWork;
            Assert.Equal(actBefore, OutlierBoxPartition.LastActivations);
            Assert.True(MeshRepairMetrics.LastJoinHubs >= 2);
            Assert.True(mrrOn.Count > mrrBase.Count, $"expected genuine Kind 1 pairs ({mrrOn.Count} > {mrrBase.Count})");
            Assert.Equal(mrrRefNoHub, mrrOn);
            Assert.Equal(mrrOff, mrrOn);
            Assert.Equal(workOff, workOn);

            // MeshRepairMetrics determinism (parallel == serial == reverse-serial, including unsorted order & LastJoinWork)
            List<Index2i> mrrPar, mrrSer, mrrRev, unsPar, unsSer, unsRev;
            long wPar, wSer, wRev;
            MeshRepairMetrics.RecordUnsorted = true;
            try {
                gParallel.SmallLoopBudgetTicksOnThisThread = 1;
                try {
                    mrrPar = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                    unsPar = new List<Index2i>(MeshRepairMetrics.LastJoinUnsorted);
                    wPar = MeshRepairMetrics.LastJoinWork;
                } finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
                gParallel.SerialOnThisThread = true;
                try {
                    mrrSer = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                    unsSer = new List<Index2i>(MeshRepairMetrics.LastJoinUnsorted);
                    wSer = MeshRepairMetrics.LastJoinWork;
                } finally { gParallel.SerialOnThisThread = false; }
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                try {
                    mrrRev = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                    unsRev = new List<Index2i>(MeshRepairMetrics.LastJoinUnsorted);
                    wRev = MeshRepairMetrics.LastJoinWork;
                } finally { gParallel.SerialOrderOnThisThread = 0; gParallel.SerialOnThisThread = false; }
            } finally {
                MeshRepairMetrics.RecordUnsorted = false;
            }
            Assert.Equal(mrrSer, mrrPar);
            Assert.Equal(mrrSer, mrrRev);
            Assert.Equal(unsSer, unsPar);
            Assert.Equal(unsSer, unsRev);
            Assert.Equal(wSer, wPar);
            Assert.Equal(wSer, wRev);

            // 2) ExactMeshArrangement.self_pairs_hubs: exact pair-list identity (both order and set) vs DisableOnThisThread
            //    and set identity vs non-hub reference, genuine Kind 1 pairs, plus parallel == serial == reverse-serial.
            int baseArrCount = RunArr(new List<DMesh3> { new DMesh3(baseRot) }).CandidatePairList.Count;
            List<long> arrRefNoHub;
            ExactMeshArrangement.DisableHubJoinOnThisThread = true;
            try {
                arrRefNoHub = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
            }
            List<long> arrOff;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                arrOff = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList;
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }
            long actArr = OutlierBoxPartition.LastActivations;
            ExactMeshArrangement arrOn = RunArr(new List<DMesh3> { new DMesh3(cyl) });
            Assert.Equal(actArr, OutlierBoxPartition.LastActivations);
            Assert.True(arrOn.SelfJoinHubs >= 2);
            Assert.True(arrOn.CandidatePairList.Count > baseArrCount, $"expected genuine Kind 1 pairs ({arrOn.CandidatePairList.Count} > {baseArrCount})");
            Assert.Equal(arrOff, arrOn.CandidatePairList);
            Assert.Equal(arrRefNoHub, arrOn.CandidatePairList.OrderBy(x => x).ToList());

            List<long> arrPar, arrSer, arrRev;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try { arrPar = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList; }
            finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
            gParallel.SerialOnThisThread = true;
            try { arrSer = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList; }
            finally { gParallel.SerialOnThisThread = false; }
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try { arrRev = RunArr(new List<DMesh3> { new DMesh3(cyl) }).CandidatePairList; }
            finally { gParallel.SerialOrderOnThisThread = 0; gParallel.SerialOnThisThread = false; }
            Assert.Equal(arrSer, arrPar);
            Assert.Equal(arrSer, arrRev);

            // 3) End-to-end ExactMeshBoolean on rotated fan cylinder - box (partN == null): clean, closed, manifold, bit-identical
            DMesh3 solid = Rotated(MakeFanCylinder(0, 0, 0, 10, 50, 96, addSelfIntersections: false), new Vector3d(1, 2, 3), 37);
            DMesh3 box = Rotated(MakeBox(30, -20, -2, 60, 20, 12), new Vector3d(1, 2, 3), 37);
            DMesh3 boolOff, boolOn;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                var eb = new ExactMeshBoolean(new DMesh3(solid), new DMesh3(box), ExactMeshBoolean.Operations.Difference);
                eb.Compute();
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, eb.Status);
                boolOff = eb.Result;
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }
            var ebOn = new ExactMeshBoolean(new DMesh3(solid), new DMesh3(box), ExactMeshBoolean.Operations.Difference);
            ebOn.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, ebOn.Status);
            boolOn = ebOn.Result;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(boolOn, checkSelfIntersections: true));
            Assert.Equal(MeshDigest(boolOff), MeshDigest(boolOn));
        }
    }
}
