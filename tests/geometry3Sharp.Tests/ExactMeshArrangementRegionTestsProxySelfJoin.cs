using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2313: the same-mesh self-join over the proxy tree of ExactMeshArrangement.find_intersections_linear runs its work items in
    /// parallel (proxy_self_pairs_parallel) and merges them serially in item order. The candidate pairs, their order, the counts and
    /// the arrangement must be those of the serial loop (ParallelProxySelfJoin = false) bit for bit. (The class name starts with
    /// ExactMeshArrangementRegionTests, so that the Stryker shard of ExactMeshArrangementRegions.cs runs it.)
    /// </summary>
    public class ExactMeshArrangementRegionTestsProxySelfJoin
    {
        // a cylinder with fan caps (4 n triangles, a hub of degree n per cap: the caps become proxies); the trigonometry is PortableMath's
        static DMesh3 FanCylinder(int n, double r, double h, Vector3d c)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(c), tc = m.AppendVertex(c + new Vector3d(0, 0, h));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                var p = new Vector3d(r * PortableMath.Cos(a), r * PortableMath.Sin(a), 0);
                lo[i] = m.AppendVertex(c + p);
                hi[i] = m.AppendVertex(c + p + new Vector3d(0, 0, h));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
            }
            return m;
        }

        static DMesh3 Blob(int ev, double radius, Vector3d centre)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = ev, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1 + 0.3 * PortableMath.Sin(4 * p.x + 0.3) * PortableMath.Sin(7 * p.y + 0.7) * PortableMath.Sin(5 * p.z + 1.1);
                m.SetVertex(v, centre + p * (radius * s));
            }
            return m;
        }

        // the cases: (1) a fan cylinder and a ball on its top cap (proxies and leaves of one mesh); (2) the same with a blob appended to
        // the cylinder's mesh that crosses its side (a self-intersecting mesh: the merge commits kept leaf pairs); (3) two blobs (no proxy)
        // (4) the fan cylinder and, as the second mesh (no proxy: its leaves are mapped through MeshTriangles), a ball crossed by a blob
        // of the same mesh and a degenerate triangle through it
        public static IEnumerable<object[]> Cases() => new[] { new object[] { "fan" }, new object[] { "fanSelf" }, new object[] { "ballSelf" }, new object[] { "plateSelf" }, new object[] { "blobs" } };

        static List<DMesh3> Inputs(string name)
        {
            switch (name) {
                case "fan": {
                    DMesh3 ball = Blob(6, 6, new Vector3d(0, 0, 10));
                    return new List<DMesh3> { FanCylinder(600, 50, 10, Vector3d.Zero), ball };
                }
                case "fanSelf": {
                    DMesh3 cyl = FanCylinder(600, 50, 10, Vector3d.Zero);
                    MeshEditor.Append(cyl, Blob(10, 8, new Vector3d(50, 0, 5)));
                    return new List<DMesh3> { cyl, Blob(6, 6, new Vector3d(0, 0, 10)) };
                }
                case "ballSelf": {
                    DMesh3 ball = Blob(8, 6, new Vector3d(0, 0, 10));
                    MeshEditor.Append(ball, Blob(6, 4, new Vector3d(4, 1, 12)));
                    int a = ball.AppendVertex(new Vector3d(-9, 0.3, 11)), b = ball.AppendVertex(new Vector3d(9, 0.3, 11)), c = ball.AppendVertex(new Vector3d(0, 0.3, 11));
                    ball.AppendTriangle(a, b, c);
                    return new List<DMesh3> { FanCylinder(600, 50, 10, Vector3d.Zero), ball };
                }
                case "plateSelf": {
                    // a small plate in the top cap's plane (z = 10), outside the cap, as part of the cylinder's mesh, and a blob of the same
                    // mesh through the plate and the cap; the ball makes the plane active
                    DMesh3 cyl = FanCylinder(600, 50, 10, Vector3d.Zero);
                    int p0 = cyl.AppendVertex(new Vector3d(60, -5, 10)), p1 = cyl.AppendVertex(new Vector3d(70, -5, 10)), p2 = cyl.AppendVertex(new Vector3d(70, 5, 10)), p3 = cyl.AppendVertex(new Vector3d(60, 5, 10));
                    cyl.AppendTriangle(p0, p1, p2); cyl.AppendTriangle(p0, p2, p3);
                    cyl.AppendTriangle(p0, p2, p1); cyl.AppendTriangle(p0, p3, p2);
                    MeshEditor.Append(cyl, Blob(10, 9, new Vector3d(55, 0.5, 10.3)));
                    return new List<DMesh3> { cyl, Blob(6, 6, new Vector3d(0, 0, 10)) };
                }
                default:
                    return new List<DMesh3> { Blob(12, 1, Vector3d.Zero), Blob(10, 0.8, new Vector3d(0.21, -0.13, 0.07)) };
            }
        }

        static ExactMeshArrangement Run(List<DMesh3> inputs, bool parallel)
        {
            var arr = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, ParallelProxySelfJoin = parallel, KeepCandidatePairs = true };
            arr.Compute();
            return arr;
        }

        // the output pieces: mesh, source and the exact corners, in output order
        static string Hash(ExactMeshArrangement arr)
        {
            var buf = new List<byte>();
            void Int(int v) { buf.AddRange(BitConverter.GetBytes(v)); }
            void Pt(int pid)
            {
                ExactPoint3 p = arr.Exact(pid);
                foreach (var part in new[] { p.X, p.Y, p.Z, p.W }) {
                    byte[] b = part.ToByteArray();
                    Int(b.Length);
                    buf.AddRange(b);
                }
            }
            Int(arr.Output.Count);
            foreach (var o in arr.Output) {
                Int(o.Mesh); Int(o.Source);
                Pt(o.A); Pt(o.B); Pt(o.C);
            }
            Int(arr.CandidatePairs);
            Int(arr.SelfIntersectingPairs);
            foreach (long pr in arr.CandidatePairList) {
                buf.AddRange(BitConverter.GetBytes(pr));
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
        }

        [Theory, MemberData(nameof(Cases))]
        public void ParallelEqualsTheSerialLoop(string name)
        {
            List<DMesh3> inputs = Inputs(name);
            ExactMeshArrangement par = Run(inputs, true), ser = Run(inputs, false);
            if (name != "blobs")
                Assert.True(par.UsedLinearCoplanarPairs, "the case must take the linear path");
            if (name == "fanSelf" || name == "ballSelf" || name == "plateSelf")
                Assert.True(par.SelfIntersectingPairs > 0, "the self-intersecting mesh must keep same-mesh pairs");
            // the candidate pairs in their order, the counts and the arrangement
            Assert.Equal(ser.CandidatePairList, par.CandidatePairList);
            AssertSameMeshPairsCanonical(par);
            Assert.Equal(ser.SelfIntersectingPairs, par.SelfIntersectingPairs);
            Assert.Equal(Hash(ser), Hash(par));
        }

        // a pair of two triangles of one mesh is recorded as (lower id, higher id): serial and parallel share commit_self_leaf, so
        // comparing them cannot see a swap there (#2320 review, mutant G9)
        static void AssertSameMeshPairsCanonical(ExactMeshArrangement arr)
        {
            int same = 0;
            foreach (long e in arr.CandidatePairList) {
                int a = (int)(e >> 32), b = (int)(e & 0xFFFFFFFF);
                if (arr.Triangles[a].Mesh != arr.Triangles[b].Mesh)
                    continue;
                same++;
                Assert.True(a < b, $"same-mesh pair ({a}, {b}) not in canonical order");
            }
            if (arr.SelfIntersectingPairs > 0)
                Assert.True(same > 0, "the case has same-mesh pairs");
        }

        // the arrangement (output pieces only) equals the legacy pair path's, whose self-join is its own code (self_pairs): this checks
        // what the parallel and the serial loop share (commit_self_leaf, handle_pair)
        [Theory, MemberData(nameof(Cases))]
        public void TheArrangement_EqualsTheLegacyPath(string name)
        {
            List<DMesh3> inputs = Inputs(name);
            var legacy = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            legacy.Compute();
            Assert.Equal(OutputHash(legacy), OutputHash(Run(inputs, true)));
        }

        static string OutputHash(ExactMeshArrangement arr)
        {
            var buf = new List<byte>();
            foreach (var o in arr.Output) {
                buf.AddRange(BitConverter.GetBytes(o.Mesh)); buf.AddRange(BitConverter.GetBytes(o.Source));
                foreach (int pid in new[] { o.A, o.B, o.C }) {
                    ExactPoint3 p = arr.Exact(pid);
                    foreach (var part in new[] { p.X, p.Y, p.Z, p.W })
                        buf.AddRange(part.ToByteArray());
                }
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
        }

        [Fact]
        public void SerialOrders_EqualParallel()
        {
            List<DMesh3> inputs = Inputs("fanSelf");
            string par = Hash(Run(inputs, true));
            Assert.Equal(par, Hash(Run(inputs, true)));
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    Assert.Equal(par, Hash(Run(inputs, true)));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        // the boolean on the self-intersecting case, twice on one instance: the same result
        [Fact]
        public void ComputeTwice_SameResult()
        {
            List<DMesh3> inputs = Inputs("fanSelf");
            var b = new ExactMeshBoolean(inputs[0], inputs[1], ExactMeshBoolean.Operations.Union);
            Assert.True(b.Compute(), b.Error);
            string first = ScenarioHash(b.Result);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(first, ScenarioHash(b.Result));
            ResultChecks.AssertClean(b.Result);
        }

        // every frame: the parallel and the serial loop give the same boolean, with kept same-mesh leaf pairs (fanSelf; fan has none,
        // #2320 review), on the linear path in the exact frames; the 2^k frames give the identity's result bit for bit
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarities_SameResult(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            List<DMesh3> inputs = Inputs("fanSelf").Select(m => Invariance.Transformed(m, s)).ToList();
            DMesh3 Bool(bool parallel)
            {
                var b = new ExactMeshBoolean(inputs[0], inputs[1], ExactMeshBoolean.Operations.Union) { ArrangementParallelProxySelfJoin = parallel };
                Assert.True(b.Compute(), $"{frame}: {b.Error}");
                // (the exact frames keep the caps' planes and take the linear path; in the rotated frames the path choice may not)
                if (s.IsExact)
                    Assert.True(b.Counts["used_linear_coplanar_pairs"] == 1, $"{frame}: the linear path");
                return b.Result;
            }
            DMesh3 par = Bool(true);
            Assert.Equal(ScenarioHash(Bool(false)), ScenarioHash(par));
            ResultChecks.AssertClean(par);
            if (s.IsExact) {
                var id = new ExactMeshBoolean(Inputs("fanSelf")[0], Inputs("fanSelf")[1], ExactMeshBoolean.Operations.Union);
                Assert.True(id.Compute(), id.Error);
                Assert.Equal(ScenarioHash(id.Result), ScenarioHash(Invariance.MappedBack(par, s)));
            }
        }

        // ExactMeshPartition forwards the setting to its arrangement (#2320 review), and both settings give the same partition
        [Fact]
        public void Partition_ForwardsTheSetting_SameResult()
        {
            List<DMesh3> inputs = Inputs("fan");
            var on = new ExactMeshPartition(inputs);
            Assert.True(on.Compute(), on.Error);
            Assert.True(on.Arrangement.ParallelProxySelfJoin);
            Assert.True(on.Arrangement.UsedLinearCoplanarPairs, "the linear path");
            var off = new ExactMeshPartition(inputs) { ArrangementParallelProxySelfJoin = false };
            Assert.True(off.Compute(), off.Error);
            Assert.False(off.Arrangement.ParallelProxySelfJoin);
            Assert.Equal(on.MaterialIds, off.MaterialIds);
            Assert.Equal(OutputHash(on.Arrangement), OutputHash(off.Arrangement));
        }

        // #2314: commit_self_leaf records non-coplanar cuts via record_cut(pa, idB) and record_cut(pb, idA) for kept
        // same-mesh leaf pairs on different plane groups. Construct two disjoint active planes on Mesh 0 (z = 10 and x = 65,
        // each proxied by a 600-tri fan cap activated by Mesh 1 / Mesh 2) plus two small leaf plates P1 (on z = 10) and P2
        // (on x = 65) belonging to Mesh 0 that cross each other strictly outside both cap proxies and both other meshes, plus
        // a small Mesh 0 leaf triangle W (not on any active plane) crossing a third leaf plate P3 on z = 10.
        // Because P1, P2, P3, and W are leaves of Mesh 0 completely disjoint from every proxy and every other mesh, only
        // commit_self_leaf can record P2 and W in ActivePlaneCutLists[z=10] and P1 in ActivePlaneCutLists[x=65].
        // Kills M6 (both record_cut dropped), M6a/M6b (either dropped), M9 (both swapped to record_cut(pa, idA)/record_cut(pb, idB)),
        // and M9a/M9b (either swapped).
        [Fact]
        public void SelfLeafCuts_OnActivePlanes_AppearInActivePlaneCutLists_AndMatchExpectation()
        {
            // Mesh 0: FanCylinder A with top cap on z = 10 (x,y in [-50, 50]), plus FanCylinder B rotated so its top cap
            // lies on x = 65 (y in [40, 140], z in [-50, 50]), strictly disjoint from A's caps and from the leaf plates.
            DMesh3 m0 = FanCylinder(600, 50, 10, Vector3d.Zero);
            DMesh3 cylB = FanCylinder(600, 50, 10, Vector3d.Zero);
            foreach (int v in cylB.VertexIndices()) {
                Vector3d q = cylB.GetVertex(v);
                // map local z = 10 (top cap) -> x = 65, local z = 0 (bottom cap) -> x = 75, local (x, y) -> (y + 90, z)
                cylB.SetVertex(v, new Vector3d(75.0 - q.z, q.x + 90.0, q.y));
            }
            MeshEditor.Append(m0, cylB);

            // Clean 2-tri leaf plate P2 on x = 65 (x = 65, y in [-3, 3], z in [8, 12]), appended before P1 so (P2, P1)
            // has pa = pX65 (> 0), pb = pZ10 (== 0), while (P3, W) below has pa = pZ10 (== 0), pb = -1 — covering both
            // pa == 0 and pb == 0 boundary guards in commit_self_leaf as well as M6/M6a/M6b/M9/M9a/M9b.
            int b0 = m0.AppendVertex(new Vector3d(65, -3, 8)), b1 = m0.AppendVertex(new Vector3d(65, 3, 8));
            int b2 = m0.AppendVertex(new Vector3d(65, 3, 12)), b3 = m0.AppendVertex(new Vector3d(65, -3, 12));
            int tP2a = m0.AppendTriangle(b0, b1, b2);
            int tP2b = m0.AppendTriangle(b0, b2, b3);

            // Clean 2-tri leaf plate P1 on z = 10 (x in [60, 70], y in [-5, 5], z = 10), crossing P2 along y in [-3, 3], z = 10.
            int a0 = m0.AppendVertex(new Vector3d(60, -5, 10)), a1 = m0.AppendVertex(new Vector3d(70, -5, 10));
            int a2 = m0.AppendVertex(new Vector3d(70, 5, 10)), a3 = m0.AppendVertex(new Vector3d(60, 5, 10));
            int tP1a = m0.AppendTriangle(a0, a1, a2);
            int tP1b = m0.AppendTriangle(a0, a2, a3);

            // Third leaf plate P3 on z = 10 (x in [85, 95], y in [-5, 5], z = 10) crossed by a single non-active-plane
            // Mesh 0 triangle W (covers pa >= 0 with pb == -1).
            int c0 = m0.AppendVertex(new Vector3d(85, -5, 10)), c1 = m0.AppendVertex(new Vector3d(95, -5, 10));
            int c2 = m0.AppendVertex(new Vector3d(95, 5, 10)), c3 = m0.AppendVertex(new Vector3d(85, 5, 10));
            m0.AppendTriangle(c0, c1, c2);
            m0.AppendTriangle(c0, c2, c3);
            int w0 = m0.AppendVertex(new Vector3d(90, -2, 8)), w1 = m0.AppendVertex(new Vector3d(91, 2, 8)), w2 = m0.AppendVertex(new Vector3d(89, 0, 12));
            int tW = m0.AppendTriangle(w0, w1, w2);

            // Mesh 1 activates z = 10 coplanarly (a small quad on z = 10 overlapping cylA's top cap) and cuts z = 10 via Blob.
            DMesh3 m1 = Blob(6, 6, new Vector3d(0, 0, 10));
            int q10 = m1.AppendVertex(new Vector3d(-4, -4, 10)), q11 = m1.AppendVertex(new Vector3d(4, -4, 10));
            int q12 = m1.AppendVertex(new Vector3d(4, 4, 10)), q13 = m1.AppendVertex(new Vector3d(-4, 4, 10));
            m1.AppendTriangle(q10, q11, q12);
            m1.AppendTriangle(q10, q12, q13);

            // Mesh 2 activates x = 65 coplanarly (a small quad on x = 65 overlapping cylB's cap) and cuts x = 65 via Blob.
            DMesh3 m2 = Blob(6, 6, new Vector3d(65, 90, 0));
            int q20 = m2.AppendVertex(new Vector3d(65, 86, -4)), q21 = m2.AppendVertex(new Vector3d(65, 94, -4));
            int q22 = m2.AppendVertex(new Vector3d(65, 94, 4)), q23 = m2.AppendVertex(new Vector3d(65, 86, 4));
            m2.AppendTriangle(q20, q21, q22);
            m2.AppendTriangle(q20, q22, q23);
            var inputs = new List<DMesh3> { m0, m1, m2 };

            ExactMeshArrangement par = Run(inputs, true);
            ExactMeshArrangement ser = Run(inputs, false);
            Assert.True(par.UsedLinearCoplanarPairs, "expected linear coplanar pairs path");
            Assert.True(par.SelfIntersectingPairs > 0, "expected kept same-mesh leaf pairs");
            Assert.NotNull(par.ActivePlaneCutLists);
            Assert.NotNull(ser.ActivePlaneCutLists);
            Assert.Equal(ser.ActivePlaneCutLists.Length, par.ActivePlaneCutLists.Length);
            for (int ap = 0; ap < par.ActivePlaneCutLists.Length; ++ap)
                Assert.Equal(ser.ActivePlaneCutLists[ap], par.ActivePlaneCutLists[ap]);

            // Map Mesh 0 local triangle ids to global ExactMeshArrangement.Triangles indices.
            int gP1a = -1, gP1b = -1, gP2a = -1, gP2b = -1, gW = -1;
            for (int ti = 0; ti < par.Triangles.Count; ++ti) {
                var tri = par.Triangles[ti];
                if (tri.Mesh != 0) continue;
                if (tri.Tid == tP1a) gP1a = ti;
                else if (tri.Tid == tP1b) gP1b = ti;
                else if (tri.Tid == tP2a) gP2a = ti;
                else if (tri.Tid == tP2b) gP2b = ti;
                else if (tri.Tid == tW) gW = ti;
            }
            Assert.True(gP1a >= 0 && gP1b >= 0 && gP2a >= 0 && gP2b >= 0 && gW >= 0, "failed to locate constructed leaf triangles");

            // Identify active plane z = 10 (unique plane cut by Mesh 1) and x = 65 (unique plane cut by Mesh 2).
            int apZ10 = -1, apX65 = -1;
            for (int ap = 0; ap < par.ActivePlaneCutLists.Length; ++ap) {
                int[] cuts = par.ActivePlaneCutLists[ap];
                if (cuts == null) continue;
                for (int i = 1; i < cuts.Length; ++i)
                    Assert.True(cuts[i - 1] < cuts[i], $"plane {ap} cut list must be strictly ascending");
                if (cuts.Any(ti => par.Triangles[ti].Mesh == 1)) {
                    Assert.Equal(-1, apZ10);
                    apZ10 = ap;
                }
                if (cuts.Any(ti => par.Triangles[ti].Mesh == 2)) {
                    Assert.Equal(-1, apX65);
                    apX65 = ap;
                }
            }
            Assert.True(apZ10 >= 0 && apX65 >= 0 && apZ10 != apX65, $"expected distinct active planes for z=10 ({apZ10}) and x=65 ({apX65})");

            // Independent exact expectation on z = 10: P2 (both tris) and W must be recorded; P1 (coplanar with z = 10) must not.
            var cutsZ10 = new HashSet<int>(par.ActivePlaneCutLists[apZ10]);
            Assert.Contains(gP2a, cutsZ10);
            Assert.Contains(gP2b, cutsZ10);
            Assert.Contains(gW, cutsZ10);
            Assert.DoesNotContain(gP1a, cutsZ10);
            Assert.DoesNotContain(gP1b, cutsZ10);
            foreach (int ti in par.ActivePlaneCutLists[apZ10]) {
                var tri = par.Triangles[ti];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                inputs[tri.Mesh].GetTriVertices(tri.Tid, ref v0, ref v1, ref v2);
                double minZ = Math.Min(v0.z, Math.Min(v1.z, v2.z)), maxZ = Math.Max(v0.z, Math.Max(v1.z, v2.z));
                Assert.True(minZ <= 10.0 && maxZ >= 10.0 && !(minZ == 10.0 && maxZ == 10.0),
                    $"cut tri {ti} on z=10 must genuinely cross z=10 (z range [{minZ}, {maxZ}])");
            }

            // Independent exact expectation on x = 65: P1 (both tris) must be recorded; P2 (coplanar with x = 65) and W must not.
            var cutsX65 = new HashSet<int>(par.ActivePlaneCutLists[apX65]);
            Assert.Contains(gP1a, cutsX65);
            Assert.Contains(gP1b, cutsX65);
            Assert.DoesNotContain(gP2a, cutsX65);
            Assert.DoesNotContain(gP2b, cutsX65);
            Assert.DoesNotContain(gW, cutsX65);
            foreach (int ti in par.ActivePlaneCutLists[apX65]) {
                var tri = par.Triangles[ti];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                inputs[tri.Mesh].GetTriVertices(tri.Tid, ref v0, ref v1, ref v2);
                double minX = Math.Min(v0.x, Math.Min(v1.x, v2.x)), maxX = Math.Max(v0.x, Math.Max(v1.x, v2.x));
                Assert.True(minX <= 65.0 && maxX >= 65.0 && !(minX == 65.0 && maxX == 65.0),
                    $"cut tri {ti} on x=65 must genuinely cross x=65 (x range [{minX}, {maxX}])");
            }

            // Legacy pair path must produce the exact same arrangement output.
            var legacy = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            legacy.Compute();
            Assert.Equal(OutputHash(legacy), OutputHash(par));
        }

        static string ScenarioHash(DMesh3 m)
        {
            var buf = new List<byte>();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                buf.AddRange(BitConverter.GetBytes(v));
                buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(p.x)));
                buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(p.y)));
                buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(p.z)));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i q = m.GetTriangle(t);
                buf.AddRange(BitConverter.GetBytes(t)); buf.AddRange(BitConverter.GetBytes(q.a));
                buf.AddRange(BitConverter.GetBytes(q.b)); buf.AddRange(BitConverter.GetBytes(q.c));
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
        }
    }
}
