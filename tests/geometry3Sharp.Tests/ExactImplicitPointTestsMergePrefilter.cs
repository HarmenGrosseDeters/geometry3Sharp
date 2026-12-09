using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #2409 Lever 4 (re-scoped):
    /// - wide-point pre-tightening in ExactMeshArrangement.merge_points() via exact_ref + try_tighten_approx
    ///   (default MergeWideErrorFactor = 2^20 = 1048576)
    /// - certified 3D coordinate-box disjointness guard (boxes_disjoint) on size-2 clusters in merge_cluster()
    /// Covers IEEE-754 boundary cases (normal, subnormal/Sterbenz, overflow, non-finite), procedural dt = 1
    /// and near-parallel 3-plane stand-ins with cluster-size bounds that fail on master, size-2 hyperplane
    /// ties, arrangement & boolean bit-identity, serial == parallel, reuse, and Similarity.All().
    /// </summary>
    public class ExactImplicitPointTestsMergePrefilter
    {
        static string MeshHash(DMesh3 mesh)
        {
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 28 + mesh.TriangleCount * 16 + 16);
                void AddInt(int v) => buf.AddRange(BitConverter.GetBytes(v));
                void AddDouble(double d) => buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(d + 0.0)));
                AddInt(mesh.VertexCount);
                foreach (int vid in mesh.VertexIndices()) {
                    AddInt(vid);
                    Vector3d v = mesh.GetVertex(vid);
                    AddDouble(v.x);
                    AddDouble(v.y);
                    AddDouble(v.z);
                }
                AddInt(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices()) {
                    AddInt(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    AddInt(t.a);
                    AddInt(t.b);
                    AddInt(t.c);
                }
                byte[] hash = sha.ComputeHash(buf.ToArray());
                return BitConverter.ToString(hash).Replace("-", "");
            }
        }

        // Canonical exact point signature (ExactPoint3 is reduced with W > 0, so (X, Y, Z, W) uniquely identifies the point).
        static string ExactPointKey(ExactPoint3 p)
        {
            return $"{p.X}/{p.Y}/{p.Z}/{p.W}";
        }

        static string[] CanonicalOutputTriangles(ExactMeshArrangement arr)
        {
            var list = new string[arr.Output.Count];
            for (int i = 0; i < arr.Output.Count; ++i) {
                var ot = arr.Output[i];
                list[i] = $"{ot.Mesh}:{ot.Source}:{ExactPointKey(arr.Exact(ot.A))}|{ExactPointKey(arr.Exact(ot.B))}|{ExactPointKey(arr.Exact(ot.C))}";
            }
            Array.Sort(list, StringComparer.Ordinal);
            return list;
        }

        static string[] CanonicalConstraintEdges(ExactMeshArrangement arr)
        {
            var list = new List<string>(arr.ConstraintEdges.Count);
            foreach (long ek in arr.ConstraintEdges) {
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFF);
                string su = ExactPointKey(arr.Exact(u));
                string sv = ExactPointKey(arr.Exact(v));
                list.Add(string.CompareOrdinal(su, sv) <= 0 ? $"{su}--{sv}" : $"{sv}--{su}");
            }
            list.Sort(StringComparer.Ordinal);
            return list.ToArray();
        }

        // Canonical equivalence classes of all points (exact point value -> multiset size and canonical point's kind).
        static Dictionary<string, int> CanonicalPointCounts(ExactMeshArrangement arr)
        {
            var counts = new Dictionary<string, int>(StringComparer.Ordinal);
            for (int id = 0; id < arr.PointCount; ++id) {
                int c = arr.Canonical(id);
                // Every point must map to an equal exact canonical point whose own canonical is itself.
                Assert.Equal(c, arr.Canonical(c));
                Assert.True(arr.ExactEquals(id, c), $"point {id} not exact-equal to its canonical {c}");
                string k = ExactPointKey(arr.Exact(c));
                counts[k] = counts.TryGetValue(k, out int cur) ? cur + 1 : 1;
            }
            return counts;
        }

        static void AssertArrangementsBitIdentical(ExactMeshArrangement a, ExactMeshArrangement b, string label)
        {
            Assert.Equal(a.PointCount, b.PointCount);
            Assert.Equal(a.MergedPoints, b.MergedPoints);
            Assert.Equal(a.Output.Count, b.Output.Count);
            Assert.Equal(a.ConstraintEdges.Count, b.ConstraintEdges.Count);

            var ca = CanonicalPointCounts(a);
            var cb = CanonicalPointCounts(b);
            Assert.Equal(ca.Count, cb.Count);
            foreach (var kv in ca) {
                Assert.True(cb.TryGetValue(kv.Key, out int vb), $"{label}: missing canonical point {kv.Key}");
                Assert.Equal(kv.Value, vb);
            }

            Assert.Equal(CanonicalOutputTriangles(a), CanonicalOutputTriangles(b));
            Assert.Equal(CanonicalConstraintEdges(a), CanonicalConstraintEdges(b));
        }

        // Stand-in 1 (segment_point at dt = 1):
        // Two subdivided boxes whose faces are tilted by 2^-44 (generating EdgePlane intersections with dt = 1 and
        // approxErr ~ edge length), plus a third disjoint finely subdivided box in the same order_key range.
        // Without wide-point pre-tightening, the wide dt = 1 points bridge the disjoint box's vertices into one
        // mega-cluster (MergeMaxClusterSize >= 150). Built strictly from dyadic coordinates (no libm trig).
        static List<DMesh3> MakeWideWallWithBackgroundGrid()
        {
            var a = new GridBox3Generator {
                Box = new Box3d(new Vector3d(10.0, -5.0, 3.0), new Vector3d(4.0, 3.0, 2.0)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            var b = new DMesh3(a);
            double eps1 = ExactPoint3.ScaleB(1.0, -44);
            double eps2 = ExactPoint3.ScaleB(1.0, -45);
            foreach (int vid in b.VertexIndices()) {
                Vector3d v = b.GetVertex(vid);
                double dx = v.x - 10.0, dy = v.y + 5.0, dz = v.z - 3.0;
                b.SetVertex(vid, new Vector3d(
                    v.x + 0.75 + eps1 * dz,
                    v.y - 0.5 + eps2 * dx,
                    v.z + eps1 * dx - eps2 * dy));
            }
            // Disjoint box placed on the same Alpha . p range as (10, -5, 3), far away in 3D, with ~290 vertices.
            var bg = new GridBox3Generator {
                Box = new Box3d(new Vector3d(10.0, -5.0, 3.0) + new Vector3d(-0.75 * 16.0, 16.0, 0.0), new Vector3d(2.0, 2.0, 2.0)),
                EdgeVertices = 8
            }.Generate().MakeDMesh();
            return new List<DMesh3> { a, b, bg };
        }

        // Stand-in 2 (near-parallel 3-plane intersections in merge.points2):
        // Plane T0 is z = 0; plane T1 is tilted by 2^-44 around y = 2 so |det(n0, n1, n2)| / |n|^3 ~ 2^-44:
        // planes_approx has ad > 2.02 * edet and returns a FINITE wide approxErr (~1e-2, >> 2^14 * baseE),
        // created during prepare_triangle() and merged in the SECOND merge_points() call. A disjoint background
        // grid in the same order_key range gets bridged into a >=150 mega-cluster without pre-tightening.
        static List<DMesh3> MakeNearParallelThreePlanesWithBackground()
        {
            double eps = ExactPoint3.ScaleB(1.0, -44);
            var m0 = new DMesh3();
            m0.AppendTriangle(
                m0.AppendVertex(new Vector3d(0.0, 0.0, 0.0)),
                m0.AppendVertex(new Vector3d(8.0, 0.0, 0.0)),
                m0.AppendVertex(new Vector3d(0.0, 8.0, 0.0)));

            var m1 = new DMesh3();
            m1.AppendTriangle(
                m1.AppendVertex(new Vector3d(-1.0, -2.0, -eps)),
                m1.AppendVertex(new Vector3d(9.0, -2.0, -eps)),
                m1.AppendVertex(new Vector3d(2.0, 6.0, eps)));

            // Multiple vertical cutting planes x = 1, 1.5, 2, 2.5, 3, 3.5 cutting both T0 and T1 inside T0
            var m2 = new DMesh3();
            for (int k = 0; k < 6; ++k) {
                double x = 1.0 + 0.5 * k;
                m2.AppendTriangle(
                    m2.AppendVertex(new Vector3d(x, -1.0, -2.0)),
                    m2.AppendVertex(new Vector3d(x, 8.0, -2.0)),
                    m2.AppendVertex(new Vector3d(x, 2.0, 4.0)));
            }

            // Disjoint fine box placed so its Alpha . p range overlaps the crossing points (near x ~ 2, y ~ 2, z = 0).
            var bg = new GridBox3Generator {
                Box = new Box3d(new Vector3d(2.0, 2.0, 0.0) + new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.01, 0.01, 0.01)),
                EdgeVertices = 8
            }.Generate().MakeDMesh();
            // Shift bg far away in 3D along a vector nearly orthogonal to Alpha = (1, 0.754877666..., 0.56984029...)
            double dy = 32.0;
            double dx = -Math.Round(ExactMeshArrangement.Alpha[1] * dy * 1024.0) / 1024.0;
            MeshTransforms.Translate(bg, new Vector3d(dx, dy, 0.0));
            return new List<DMesh3> { m0, m1, m2, bg };
        }

        // Stand-in 3 (size-2 clusters of distinct points sharing Alpha . p = const, plus coincident pairs):
        // Places distinct vertices of two closed boxes so pairs lie on the exact same Alpha . p hyperplane
        // while separated along X, Y, and Z individually, plus overlapping faces so coincident vertices merge.
        static List<DMesh3> MakeHyperplaneTieSize2Meshes()
        {
            double a1 = ExactMeshArrangement.Alpha[1];
            double a2 = ExactMeshArrangement.Alpha[2];

            // Base cube at origin [0, 1]^3
            var m0 = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5))
            }.Generate().MakeDMesh();

            // Second cube sharing corner (1, 1, 1) and overlapping [0.5, 1.5]^3 (gives genuine merges + clean boolean)
            var m1 = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(1.0, 1.0, 1.0), new Vector3d(0.5, 0.5, 0.5))
            }.Generate().MakeDMesh();

            // Three small isolated tetrahedra whose apex vertices share exact Alpha . p with corners of m0
            // (producing size-2 clusters in merge_points() separated in X/Y, X/Z, and Y/Z respectively).
            var m2 = new DMesh3();
            Vector3d[] basePts = {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0),
                new Vector3d(0.0, 0.0, 1.0),
                new Vector3d(1.0, 1.0, 0.0),
                new Vector3d(1.0, 0.0, 1.0)
            };
            // Shifts orthogonal to Alpha: (-(a1*dy + a2*dz), dy, dz) -> identical Alpha . p within <= 2 U
            Vector3d[] shifts = {
                new Vector3d(-(a1 * 10.0), 10.0, 0.0),          // separated in X and Y
                new Vector3d(-(a2 * 12.0), 0.0, 12.0),          // separated in X and Z
                new Vector3d(-(a1 * 14.0 + a2 * 8.0), 14.0, 8.0), // separated in X, Y, Z
                new Vector3d(-(a1 * 18.0), 18.0, 0.0),
                new Vector3d(-(a2 * 20.0), 0.0, 20.0),
                new Vector3d(-(a1 * 22.0 - a2 * 6.0), 22.0, -6.0)
            };
            for (int i = 0; i < basePts.Length; ++i) {
                Vector3d p = basePts[i] + shifts[i];
                // Small closed tetrahedron with one vertex at exact p (the other 3 vertices have distinct Alpha . p)
                int v0 = m2.AppendVertex(p);
                int v1 = m2.AppendVertex(p + new Vector3d(0.125, 0.0, 0.0));
                int v2 = m2.AppendVertex(p + new Vector3d(0.0, 0.125, 0.0));
                int v3 = m2.AppendVertex(p + new Vector3d(0.0, 0.0, 0.125));
                m2.AppendTriangle(v0, v2, v1);
                m2.AppendTriangle(v0, v1, v3);
                m2.AppendTriangle(v0, v3, v2);
                m2.AppendTriangle(v1, v2, v3);
            }
            return new List<DMesh3> { m0, m1, m2 };
        }

        static List<DMesh3> CloneMeshes(List<DMesh3> src)
        {
            var dst = new List<DMesh3>(src.Count);
            foreach (DMesh3 m in src)
                dst.Add(new DMesh3(m));
            return dst;
        }

        [Fact]
        public void BoxesDisjoint_ExactBoundaryRounding_Subnormal_Overflow_AndNonFinite()
        {
            // Separation on each axis independently with BOTH signs (kills dropping X/Y/Z or dropping Math.Abs on any axis)
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(3.0, 0, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(-3.0, 0, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 3.0, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, -3.0, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 0, 3.0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 0, -3.0), 1.0));

            // 1.01 rounding margin boundary on all 3 axes: 1.005 * (ea + eb) and exact 1.01 * (ea + eb) stay false; 1.015 * (ea + eb) is true
            // (kills 1.01 -> 1.0 and kills '>' -> '>=' on X, Y, Z)
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(2.01, 0, 0), 1.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(2.02, 0, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(2.03, 0, 0), 1.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 2.02, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 2.03, 0), 1.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 0, 2.02), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(0, 0, 2.03), 1.0));

            // Asymmetric ea, eb (kills ea + eb -> max(ea, eb), ea, or eb)
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(10.5, 0, 0), 10.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 10.0, new Vector3d(10.5, 0, 0), 1.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 1.0, new Vector3d(11.2, 0, 0), 10.0));

            // Zero errors: exact equality (including -0.0 vs +0.0) -> false; 1 ulp apart -> true
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(-0.0, 0.0, -0.0), 0.0, new Vector3d(0.0, -0.0, 0.0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(1.0, 2.0, 3.0), 0.0, new Vector3d(1.0, 2.0, 3.0), 0.0));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(1.0, 2.0, 3.0), 0.0, new Vector3d(1.0 + ExactPoint3.ScaleB(1.0, -52), 2.0, 3.0), 0.0));

            // Subnormal ea + eb < 2^-1022: exact subtraction + monotonic 1.01 * sum
            double tiny = double.Epsilon; // 2^-1074
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), tiny, new Vector3d(2 * tiny, 0, 0), tiny));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), tiny, new Vector3d(3 * tiny, 0, 0), tiny));
            double edgeNormal = ExactPoint3.ScaleB(1.0, -1022);
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(edgeNormal, 0, 0), tiny, new Vector3d(edgeNormal - 2 * tiny, 0, 0), tiny));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(edgeNormal, 0, 0), tiny, new Vector3d(edgeNormal - 3 * tiny, 0, 0), tiny));

            // Normal-normal Sterbenz subtraction above 2^-1022 with subnormal ea + eb (ulp(2^-1020) = 2^-1072)
            double norm = ExactPoint3.ScaleB(1.0, -1020);
            double step = ExactPoint3.ScaleB(1.0, -1072);
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(norm, 0, 0), step, new Vector3d(norm + 2 * step, 0, 0), step));
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(norm, 0, 0), step, new Vector3d(norm + 3 * step, 0, 0), step));

            // Overflow of a.c - b.c with finite bound -> sound true
            Assert.True(ExactMeshArrangement.boxes_disjoint(new Vector3d(double.MaxValue, 0, 0), 1e100, new Vector3d(-double.MaxValue, 0, 0), 1e100));

            // Simultaneous overflow of a.c - b.c and 1.01 * sum -> conservative false
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(double.MaxValue, 0, 0), double.MaxValue / 2.01, new Vector3d(-double.MaxValue, 0, 0), double.MaxValue / 2.01));

            // Overflow of ea + eb or 1.01 * (ea + eb) -> conservative false
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), double.MaxValue, new Vector3d(1e100, 0, 0), double.MaxValue));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), double.MaxValue / 2.01, new Vector3d(double.MaxValue, 0, 0), double.MaxValue / 2.01));

            // Negative errors, Inf, NaN -> always conservative false
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), -1.0, new Vector3d(100, 0, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 0.0, new Vector3d(100, 0, 0), -1.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), double.PositiveInfinity, new Vector3d(100, 0, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), double.NaN, new Vector3d(100, 0, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(double.PositiveInfinity, 0, 0), 0.0, new Vector3d(0, 0, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, double.NegativeInfinity, 0), 0.0, new Vector3d(0, 0, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, double.NaN), 0.0, new Vector3d(0, 0, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 0.0, new Vector3d(0, double.NaN, 0), 0.0));
            Assert.False(ExactMeshArrangement.boxes_disjoint(new Vector3d(0, 0, 0), 0.0, new Vector3d(double.PositiveInfinity, 0, 0), 0.0));
        }

        [Fact]
        public void WideBridgingPoints_NearlyCoplanarWallAndNearParallelPlanes_BitIdentical_AndShattersMegaCluster()
        {
            // Pin defaults (Class 6)
            var probe = new ExactMeshArrangement(new List<DMesh3>());
            Assert.True(probe.PreTightenWideMerge);
            Assert.Equal(1048576.0, probe.MergeWideErrorFactor);
            Assert.True(probe.MergePairBoxGuard);

            // 1. Stand-in 1 (segment_point at dt = 1): exercises both FixedPoint3 (r > 0) and ExactBox (r < 0)
            List<DMesh3> wallMeshes = MakeWideWallWithBackgroundGrid();
            foreach (bool fixedWidth in new[] { true, false }) {
                var arrOff = new ExactMeshArrangement(CloneMeshes(wallMeshes)) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    PreTightenWideMerge = false
                };
                arrOff.Compute();

                var arrOn = new ExactMeshArrangement(CloneMeshes(wallMeshes)) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    PreTightenWideMerge = true
                };
                arrOn.Compute();

                Assert.Equal(0L, arrOff.MergeWidePreTightened);
                Assert.True(arrOn.MergeWidePreTightened > 0, $"fixed={fixedWidth}: expected wide dt=1 points pre-tightened");
                // Fails on master (PreTightenWideMerge = false): without pre-tightening, dt=1 wide points bridge
                // the background box's ~290 vertices into one mega-cluster; pre-tightening shatters it!
                Assert.True(arrOff.MergeMaxClusterSize >= 150, $"fixed={fixedWidth}: stand-in must build a >=150 mega-cluster without pre-tightening, got {arrOff.MergeMaxClusterSize}");
                Assert.True(arrOn.MergeMaxClusterSize * 4 < arrOff.MergeMaxClusterSize,
                    $"fixed={fixedWidth}: expected pre-tightening to shatter mega-cluster ({arrOn.MergeMaxClusterSize} vs {arrOff.MergeMaxClusterSize})");
                Assert.True(arrOn.MergeMaxClusterSize <= 25,
                    $"fixed={fixedWidth}: expected small clusters after pre-tightening, got {arrOn.MergeMaxClusterSize}");

                AssertArrangementsBitIdentical(arrOff, arrOn, $"wall fixed={fixedWidth}");
            }

            // 2. Stand-in 2 (near-parallel 3-plane intersections in merge.points2): finite wide approxErr (> 2^20 * baseE)
            List<DMesh3> planesMeshes = MakeNearParallelThreePlanesWithBackground();
            foreach (bool fixedWidth in new[] { true, false }) {
                var arrOff = new ExactMeshArrangement(CloneMeshes(planesMeshes)) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    PreTightenWideMerge = false
                };
                arrOff.Compute();

                var arrOn = new ExactMeshArrangement(CloneMeshes(planesMeshes)) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    PreTightenWideMerge = true
                };
                arrOn.Compute();

                Assert.True(arrOn.SegmentCrossings > 0, "expected segment crossings in prepare_triangle (2nd merge_points)");
                Assert.True(arrOn.MergeWidePreTightened > 0, $"fixed={fixedWidth}: expected wide 3-plane points pre-tightened");
                Assert.True(arrOff.MergeMaxClusterSize >= 100, $"fixed={fixedWidth}: 3-plane stand-in must build >=100 cluster without pre-tightening, got {arrOff.MergeMaxClusterSize}");
                Assert.True(arrOn.MergeMaxClusterSize * 3 < arrOff.MergeMaxClusterSize,
                    $"fixed={fixedWidth}: expected pre-tightening to shatter 3-plane mega-cluster ({arrOn.MergeMaxClusterSize} vs {arrOff.MergeMaxClusterSize})");

                AssertArrangementsBitIdentical(arrOff, arrOn, $"3planes fixed={fixedWidth}");
            }

            // Also verify MergeWideErrorFactor <= 0 disables pre-tightening identically to PreTightenWideMerge = false
            var arrZeroFactor = new ExactMeshArrangement(CloneMeshes(wallMeshes)) {
                SelfIntersections = true,
                PreTightenWideMerge = true,
                MergeWideErrorFactor = 0.0
            };
            arrZeroFactor.Compute();
            Assert.Equal(0L, arrZeroFactor.MergeWidePreTightened);
            Assert.True(arrZeroFactor.MergeMaxClusterSize >= 150);
        }

        [Fact]
        public void Size2Cluster_3DBoxGuard_SeparatesHyperplaneTies_BitIdentical_AndAvoidsExactMaterialization()
        {
            List<DMesh3> meshes = MakeHyperplaneTieSize2Meshes();

            var arrOn = new ExactMeshArrangement(CloneMeshes(meshes)) {
                SelfIntersections = true,
                MergePairBoxGuard = true
            };
            arrOn.Compute();

            var arrOff = new ExactMeshArrangement(CloneMeshes(meshes)) {
                SelfIntersections = true,
                MergePairBoxGuard = false
            };
            arrOff.Compute();

            var arrNoFilters = new ExactMeshArrangement(CloneMeshes(meshes)) {
                SelfIntersections = true,
                MergePairBoxGuard = true,
                DisableFilters = true
            };
            arrNoFilters.Compute();

            Assert.True(arrOn.MergePairBoxRejected >= 4, $"expected >= 4 size-2 hyperplane ties rejected by 3D box guard, got {arrOn.MergePairBoxRejected}");
            Assert.Equal(0L, arrOff.MergePairBoxRejected);
            Assert.Equal(0L, arrNoFilters.MergePairBoxRejected);
            Assert.True(arrOn.MergedPoints > 0, "expected genuine coincident vertices to still merge");

            // Box-rejected pair endpoints stay lazy (HasExact == false) when MergePairBoxGuard is on,
            // whereas ComparePoints materializes them when MergePairBoxGuard is off.
            int exactOn = 0, exactOff = 0;
            for (int id = 0; id < arrOn.PointCount; ++id)
                if (arrOn.HasExact(id)) exactOn++;
            for (int id = 0; id < arrOff.PointCount; ++id)
                if (arrOff.HasExact(id)) exactOff++;
            Assert.True(exactOn < exactOff, $"expected 3D box guard to avoid exact_ref materializations ({exactOn} vs {exactOff})");

            AssertArrangementsBitIdentical(arrOff, arrOn, "size-2 3D box guard");
            AssertArrangementsBitIdentical(arrOff, arrNoFilters, "size-2 DisableFilters");

            // End-to-end ExactMeshBoolean check on all 3 meshes of the hyperplane-tie fixture (closed, manifold, finite)
            var bOn = new ExactMeshBoolean(CloneMeshes(meshes), (w) => w[0] > 0 || w[1] > 0 || w[2] > 0);
            Assert.True(bOn.Compute(), bOn.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(bOn.Result));
            Assert.True(Invariance.AllFinite(bOn.Result));

            // Coincident size-2 cluster check (kills M8_alwaysDisjoint):
            // c1 (in y = 1) has vertical edge (1,1,-1)-(1,1,1) crossing c0 (z = 0) at (1,1,0) -> EdgePlane point #1;
            // c2 (in x = 1, containing that vertical line) has Input vertex (1,1,0) -> point #2 (no 3rd EdgePlane).
            // Result: MergeMaxClusterSize == 2 and MergedPoints >= 1 (equal pair in a size-2 cluster MUST merge).
            var c0 = new DMesh3();
            c0.AppendTriangle(
                c0.AppendVertex(new Vector3d(0.0, 0.0, 0.0)),
                c0.AppendVertex(new Vector3d(4.0, 0.0, 0.0)),
                c0.AppendVertex(new Vector3d(0.0, 4.0, 0.0)));
            var c1 = new DMesh3();
            c1.AppendTriangle(
                c1.AppendVertex(new Vector3d(1.0, 1.0, -1.0)),
                c1.AppendVertex(new Vector3d(1.0, 1.0, 1.0)),
                c1.AppendVertex(new Vector3d(3.0, 1.0, 0.0)));
            var c2 = new DMesh3();
            c2.AppendTriangle(
                c2.AppendVertex(new Vector3d(1.0, 1.0, 0.0)),
                c2.AppendVertex(new Vector3d(1.0, 2.0, 1.0)),
                c2.AppendVertex(new Vector3d(1.0, 2.0, -1.0)));

            var coincOn = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(c0), new DMesh3(c1), new DMesh3(c2) }) {
                SelfIntersections = true,
                MergePairBoxGuard = true
            };
            coincOn.Compute();
            var coincOff = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(c0), new DMesh3(c1), new DMesh3(c2) }) {
                SelfIntersections = true,
                MergePairBoxGuard = false
            };
            coincOff.Compute();

            Assert.Equal(2, coincOn.MergeMaxClusterSize);
            Assert.True(coincOn.MergedPoints >= 1, $"expected coincident size-2 cluster to merge, got {coincOn.MergedPoints}");
            AssertArrangementsBitIdentical(coincOff, coincOn, "coincident size-2 cluster");
        }

        [Fact]
        public void WidePreTighten_MovesCenterToExact_AndRespectsWideErrorFactor()
        {
            // 1. Center-update soundness test (kills mutating order_key(a, ea) -> order_key(approx[id], ea)):
            // Triangle t0 lies in z = 100; far triangle tFar forces large D rounding so edge (101,101,100-2^-46) ->
            // (105,101,100+3*2^-46) crossing t0 at exact (102,101,100) hits segment_point dt = 1 with initial
            // approx = (103,101,100) (1 full unit off from exact!). Triangle tInput has an Input vertex at exact
            // (102,101,100). If pre-tightening shrinks ea without moving a to ta, the shrunk interval around
            // (103,101,100) misses (102,101,100) and fails to merge.
            double d = ExactPoint3.ScaleB(1.0, -46);
            var m0 = new DMesh3();
            m0.AppendTriangle(
                m0.AppendVertex(new Vector3d(100.0, 100.0, 100.0)),
                m0.AppendVertex(new Vector3d(108.0, 100.0, 100.0)),
                m0.AppendVertex(new Vector3d(100.0, 108.0, 100.0)));
            var mEdge = new DMesh3();
            mEdge.AppendTriangle(
                mEdge.AppendVertex(new Vector3d(101.0, 101.0, 100.0 - d)),
                mEdge.AppendVertex(new Vector3d(105.0, 101.0, 100.0 + 3.0 * d)),
                mEdge.AppendVertex(new Vector3d(103.0, 104.0, 102.0)));
            // Triangle in plane containing edge endpoints and (102,101,100), providing an Input vertex at (102,101,100)
            var mInput = new DMesh3();
            mInput.AppendTriangle(
                mInput.AppendVertex(new Vector3d(102.0, 101.0, 100.0)),
                mInput.AppendVertex(new Vector3d(102.0, 103.0, 102.0)),
                mInput.AppendVertex(new Vector3d(102.0, 103.0, 98.0)));
            // Far triangle at z = -10000 so centerD shifts z and D rounding makes |sp| < esp on mEdge x m0
            var mFar = new DMesh3();
            mFar.AppendTriangle(
                mFar.AppendVertex(new Vector3d(0.0, 0.0, -10000.0)),
                mFar.AppendVertex(new Vector3d(1.0, 0.0, -10000.0)),
                mFar.AppendVertex(new Vector3d(0.0, 1.0, -10000.0)));

            var wideCoinc = new List<DMesh3> { m0, mEdge, mInput, mFar };
            var arrOff = new ExactMeshArrangement(CloneMeshes(wideCoinc)) {
                SelfIntersections = true,
                PreTightenWideMerge = false,
                RefreshExactApprox = false
            };
            arrOff.Compute();

            // Verify the fixture actually produced a wide EdgePlane point whose un-refreshed approx is far from exact
            int wideOffCenterCount = 0;
            for (int id = 0; id < arrOff.PointCount; ++id) {
                if (arrOff.KindOf(id) == ExactMeshArrangement.PointKind.EdgePlane) {
                    Vector3d a = arrOff.Approx(id);
                    Vector3d ex = arrOff.Exact(id).ApproxVector3d();
                    double baseE = ExactMeshArrangement.exact_approx_error(a, false);
                    if (arrOff.ApproxError(id) > 1048576.0 * baseE && (a - ex).Length > 0.25)
                        wideOffCenterCount++;
                }
            }
            Assert.True(wideOffCenterCount > 0, "fixture must produce a wide EdgePlane point with off-center initial approx");

            var arrOn = new ExactMeshArrangement(CloneMeshes(wideCoinc)) {
                SelfIntersections = true,
                PreTightenWideMerge = true,
                RefreshExactApprox = false
            };
            arrOn.Compute();

            Assert.True(arrOn.MergeWidePreTightened >= 1, $"expected wide point pre-tightened, got {arrOn.MergeWidePreTightened}");
            Assert.True(arrOn.MergedPoints >= 1, $"expected wide EdgePlane point to merge with Input vertex, got {arrOn.MergedPoints}");
            AssertArrangementsBitIdentical(arrOff, arrOn, "wide off-center coincident merge");

            // 2. MergeWideErrorFactor value test (kills dropping `wideFactor *`, mutating `wideFactor = 1.0`,
            // or hardcoding `1048576.0` instead of reading MergeWideErrorFactor):
            // Well-conditioned intersecting boxes away from the origin (exact_approx_error >> Tiny).
            var boxA = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(10.0, 12.0, 14.0), new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            var boxB = new GridBox3Generator {
                Box = new Box3d(new Vector3d(10.0, 12.0, 14.0), new Vector3d(0.875, 0.75, 0.625)),
                EdgeVertices = 2
            }.Generate().MakeDMesh();
            foreach (int vid in boxB.VertexIndices()) {
                Vector3d v = boxB.GetVertex(vid) - new Vector3d(10.0, 12.0, 14.0);
                double nx = (6.0 * v.x - 3.0 * v.y + 2.0 * v.z) * 0.125 + 10.625;
                double ny = (2.0 * v.x + 6.0 * v.y - 3.0 * v.z) * 0.125 + 12.375;
                double nz = (-3.0 * v.x + 2.0 * v.y + 6.0 * v.z) * 0.125 + 14.25;
                boxB.SetVertex(vid, new Vector3d(nx, ny, nz));
            }

            var arrDefault = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(boxA), new DMesh3(boxB) }) {
                SelfIntersections = true
            };
            arrDefault.Compute();
            Assert.Equal(0L, arrDefault.MergeWidePreTightened);

            var arrFactorOne = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(boxA), new DMesh3(boxB) }) {
                SelfIntersections = true,
                MergeWideErrorFactor = 1.0
            };
            arrFactorOne.Compute();
            Assert.True(arrFactorOne.MergeWidePreTightened > 0,
                $"expected MergeWideErrorFactor = 1.0 to pre-tighten normal EdgePlane points, got {arrFactorOne.MergeWidePreTightened}");
            AssertArrangementsBitIdentical(arrDefault, arrFactorOne, "well-conditioned default vs factor 1.0");
        }

        [Fact]
        public void MergeEnclosure_ExactRadiusForWGreaterThanOne_WEqualsOne_AndThresholdBoundary()
        {
            // 1. W > 1 wide EdgePlane point (both FixedWidthPoints = true and false):
            // Kills M6 (`try_tighten_approx(..., wIsOne: true)` giving 1*U instead of 4*U for W > 1) and
            // verifies merge_enclosure does not write back to approx / approxErr.
            List<DMesh3> wallMeshes = MakeWideWallWithBackgroundGrid();
            foreach (bool fixedWidth in new[] { true, false }) {
                var arr = new ExactMeshArrangement(CloneMeshes(wallMeshes)) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    PreTightenWideMerge = false,
                    RefreshExactApprox = false
                };
                arr.Compute();

                int checkedWNotOne = 0;
                bool checkedM14 = false;
                for (int id = 0; id < arr.PointCount; ++id) {
                    if (arr.KindOf(id) != ExactMeshArrangement.PointKind.EdgePlane)
                        continue;
                    Vector3d origA = arr.Approx(id);
                    double origE = arr.ApproxError(id);
                    double base4 = ExactMeshArrangement.exact_approx_error(origA, false);
                    double base1 = ExactMeshArrangement.exact_approx_error(origA, true);
                    ExactPoint3 ep = arr.Exact(id);
                    if (ep.W.IsOne == false && origE > arr.MergeWideErrorFactor * base4) {
                        Assert.True(arr.merge_enclosure(id, arr.MergeWideErrorFactor, out Vector3d a, out double ea));
                        double expected4 = ExactMeshArrangement.exact_approx_error(a, false);
                        double wrong1 = ExactMeshArrangement.exact_approx_error(a, true);
                        Assert.NotEqual(wrong1, expected4);
                        Assert.Equal(expected4, ea);
                        Assert.Equal(origA, arr.Approx(id));
                        Assert.Equal(origE, arr.ApproxError(id));
                        checkedWNotOne++;

                        // M14 boundary check: wideFactor chosen so wideFactor * base1 = 0.5 * origE < origE
                        // while wideFactor * base4 ~ 2 * origE > origE -> must NOT trigger with exact_approx_error(a, false),
                        // whereas mutating to exact_approx_error(a, true) triggers and returns true.
                        if (!checkedM14 && base4 > 3.5 * base1) {
                            double midFactor = origE / (2.0 * base1);
                            Assert.False(arr.merge_enclosure(id, midFactor, out Vector3d aNo, out double eaNo));
                            Assert.Equal(origA, aNo);
                            Assert.Equal(origE, eaNo);
                            double belowFactor = origE / (2.0 * base4);
                            Assert.True(arr.merge_enclosure(id, belowFactor, out _, out double eaYes));
                            Assert.Equal(expected4, eaYes);
                            checkedM14 = true;
                        }
                    }
                }
                Assert.True(checkedWNotOne > 0, $"fixed={fixedWidth}: expected W > 1 wide EdgePlane points");
                Assert.True(checkedM14, $"fixed={fixedWidth}: expected M14 threshold boundary check to execute");
            }

            // 2. W == 1 wide EdgePlane point (both FixedWidthPoints = true and false):
            // Asserts exact 1*U radius (`exact_approx_error(a, true)`), killing `wIsOne: false`.
            double d = ExactPoint3.ScaleB(1.0, -46);
            var m0 = new DMesh3();
            m0.AppendTriangle(
                m0.AppendVertex(new Vector3d(100.0, 100.0, 100.0)),
                m0.AppendVertex(new Vector3d(108.0, 100.0, 100.0)),
                m0.AppendVertex(new Vector3d(100.0, 108.0, 100.0)));
            var mEdge = new DMesh3();
            mEdge.AppendTriangle(
                mEdge.AppendVertex(new Vector3d(101.0, 101.0, 100.0 - d)),
                mEdge.AppendVertex(new Vector3d(105.0, 101.0, 100.0 + 3.0 * d)),
                mEdge.AppendVertex(new Vector3d(103.0, 104.0, 102.0)));
            var mFar = new DMesh3();
            mFar.AppendTriangle(
                mFar.AppendVertex(new Vector3d(0.0, 0.0, -10000.0)),
                mFar.AppendVertex(new Vector3d(1.0, 0.0, -10000.0)),
                mFar.AppendVertex(new Vector3d(0.0, 1.0, -10000.0)));
            var w1Meshes = new List<DMesh3> { m0, mEdge, mFar };

            foreach (bool fixedWidth in new[] { true, false }) {
                var arr = new ExactMeshArrangement(CloneMeshes(w1Meshes)) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    PreTightenWideMerge = false,
                    RefreshExactApprox = false
                };
                arr.Compute();

                int checkedWOne = 0;
                for (int id = 0; id < arr.PointCount; ++id) {
                    if (arr.KindOf(id) != ExactMeshArrangement.PointKind.EdgePlane)
                        continue;
                    Vector3d origA = arr.Approx(id);
                    double origE = arr.ApproxError(id);
                    double base4 = ExactMeshArrangement.exact_approx_error(origA, false);
                    ExactPoint3 ep = arr.Exact(id);
                    if (ep.W.IsOne && origE > arr.MergeWideErrorFactor * base4) {
                        Assert.True(arr.merge_enclosure(id, arr.MergeWideErrorFactor, out Vector3d a, out double ea));
                        double expected1 = ExactMeshArrangement.exact_approx_error(a, true);
                        double wrong4 = ExactMeshArrangement.exact_approx_error(a, false);
                        Assert.NotEqual(wrong4, expected1);
                        Assert.Equal(expected1, ea);
                        Assert.Equal(origA, arr.Approx(id));
                        Assert.Equal(origE, arr.ApproxError(id));
                        checkedWOne++;
                    }
                }
                Assert.True(checkedWOne > 0, $"fixed={fixedWidth}: expected W == 1 wide EdgePlane point");
            }
        }

        [Fact]
        public void Determinism_SerialEqualsParallel_Reuse_AndSimilarityAll()
        {
            List<DMesh3> wallMeshes = MakeWideWallWithBackgroundGrid();
            List<DMesh3> tieMeshes = MakeHyperplaneTieSize2Meshes();

            // 1. Serial == Parallel on ExactMeshArrangement (both stand-ins, including exact Lever 4 counters)
            foreach (var entry in new[] { ("wall", wallMeshes), ("ties", tieMeshes) }) {
                var par = new ExactMeshArrangement(CloneMeshes(entry.Item2)) { SelfIntersections = true };
                par.Compute();

                ExactMeshArrangement ser;
                bool prevSerial = gParallel.SerialOnThisThread;
                try {
                    gParallel.SerialOnThisThread = true;
                    ser = new ExactMeshArrangement(CloneMeshes(entry.Item2)) { SelfIntersections = true };
                    ser.Compute();
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }

                Assert.Equal(ser.MergeWidePreTightened, par.MergeWidePreTightened);
                Assert.Equal(ser.MergeMaxClusterSize, par.MergeMaxClusterSize);
                Assert.Equal(ser.MergePairBoxRejected, par.MergePairBoxRejected);
                AssertArrangementsBitIdentical(ser, par, $"serial==parallel ({entry.Item1})");
            }

            // 2. Reuse: Compute() across wall -> ties -> wall (and toggle off -> on) resets counters cleanly
            var freshWall = new ExactMeshArrangement(CloneMeshes(wallMeshes)) { SelfIntersections = true };
            freshWall.Compute();
            var freshTies = new ExactMeshArrangement(CloneMeshes(tieMeshes)) { SelfIntersections = true };
            freshTies.Compute();

            var reuse = new ExactMeshArrangement(CloneMeshes(wallMeshes)) { SelfIntersections = true };
            reuse.Compute();
            Assert.Equal(freshWall.MergeWidePreTightened, reuse.MergeWidePreTightened);
            Assert.Equal(freshWall.MergeMaxClusterSize, reuse.MergeMaxClusterSize);
            Assert.Equal(freshWall.MergePairBoxRejected, reuse.MergePairBoxRejected);

            reuse.Meshes = CloneMeshes(tieMeshes);
            reuse.Compute();
            Assert.Equal(freshTies.MergeWidePreTightened, reuse.MergeWidePreTightened);
            Assert.Equal(freshTies.MergeMaxClusterSize, reuse.MergeMaxClusterSize);
            Assert.Equal(freshTies.MergePairBoxRejected, reuse.MergePairBoxRejected);
            AssertArrangementsBitIdentical(freshTies, reuse, "reuse ties");

            reuse.Meshes = CloneMeshes(wallMeshes);
            reuse.PreTightenWideMerge = false;
            reuse.Compute();
            Assert.Equal(0L, reuse.MergeWidePreTightened);
            Assert.True(reuse.MergeMaxClusterSize >= 150);

            reuse.PreTightenWideMerge = true;
            reuse.Compute();
            Assert.Equal(freshWall.MergeWidePreTightened, reuse.MergeWidePreTightened);
            Assert.Equal(freshWall.MergeMaxClusterSize, reuse.MergeMaxClusterSize);
            Assert.Equal(freshWall.MergePairBoxRejected, reuse.MergePairBoxRejected);
            AssertArrangementsBitIdentical(freshWall, reuse, "reuse wall");

            // 3. Similarity.All() on ExactMeshBoolean (Union, Intersection, Difference) of the wide-wall stand-in:
            // closed, manifold, finite on every transform, and bit-identical on every exact 2^k transform.
            DMesh3 wa = wallMeshes[0], wb = wallMeshes[1];
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                var baseBool = new ExactMeshBoolean(new DMesh3(wa), new DMesh3(wb), op);
                Assert.True(baseBool.Compute(), baseBool.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(baseBool.Result));
                Assert.True(Invariance.AllFinite(baseBool.Result));
                string baseHash = MeshHash(baseBool.Result);

                foreach (Similarity s in Similarity.All()) {
                    DMesh3 ta = Invariance.Transformed(wa, s);
                    DMesh3 tb = Invariance.Transformed(wb, s);
                    var tr = new ExactMeshBoolean(ta, tb, op);
                    Assert.True(tr.Compute(), $"{op} {s.Name}: {tr.Error}");
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(tr.Result));
                    Assert.True(Invariance.AllFinite(tr.Result));
                    if (s.IsExact) {
                        DMesh3 back = Invariance.MappedBack(tr.Result, s);
                        Assert.Equal(baseHash, MeshHash(back));
                    }
                }
            }
        }
    }
}
