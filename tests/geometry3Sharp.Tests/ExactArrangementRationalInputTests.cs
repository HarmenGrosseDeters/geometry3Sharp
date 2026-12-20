using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ExactArrangementRationalInputTests
    {
        static ExactPoint3 Rat(long nx, long ny, long nz, long w)
        {
            return ExactPoint3.Create(new BigInteger(nx), new BigInteger(ny), new BigInteger(nz), new BigInteger(w));
        }

        static ExactPoint3 RatBig(BigInteger x, BigInteger y, BigInteger z, BigInteger w)
        {
            return ExactPoint3.Create(x, y, z, w);
        }

        static List<(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)> CanonicalTriangles(ExactMeshArrangement arr)
        {
            var list = new List<(ExactPoint3, ExactPoint3, ExactPoint3)>(arr.Output.Count);
            foreach (var t in arr.Output) {
                var a = arr.ToInputExact(arr.Exact(t.A));
                var b = arr.ToInputExact(arr.Exact(t.B));
                var c = arr.ToInputExact(arr.Exact(t.C));
                // Sort vertices cyclically by exact lexicographic order to preserve winding
                var min = a;
                int rot = 0;
                if (CompareExact(b, min) < 0) { min = b; rot = 1; }
                if (CompareExact(c, min) < 0) { rot = 2; }
                if (rot == 1) { var tmp = a; a = b; b = c; c = tmp; }
                else if (rot == 2) { var tmp = c; c = b; b = a; a = tmp; }
                list.Add((a, b, c));
            }
            list.Sort((x, y) => {
                int c = CompareExact(x.Item1, y.Item1);
                if (c != 0) return c;
                c = CompareExact(x.Item2, y.Item2);
                return c != 0 ? c : CompareExact(x.Item3, y.Item3);
            });
            return list;
        }

        static int CompareExact(ExactPoint3 a, ExactPoint3 b)
        {
            int c = (a.X * b.W).CompareTo(b.X * a.W);
            if (c != 0) return c;
            c = (a.Y * b.W).CompareTo(b.Y * a.W);
            if (c != 0) return c;
            return (a.Z * b.W).CompareTo(b.Z * a.W);
        }

        static int CountBoundaryEdges(List<(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)> tris, out bool manifold, out bool finite)
        {
            var edgeCounts = new Dictionary<(ExactPoint3, ExactPoint3), int>();
            finite = true;
            foreach (var (a, b, c) in tris) {
                if (a.W.Sign <= 0 || b.W.Sign <= 0 || c.W.Sign <= 0)
                    finite = false;
                void AddEdge(ExactPoint3 u, ExactPoint3 v)
                {
                    var key = CompareExact(u, v) <= 0 ? (u, v) : (v, u);
                    edgeCounts.TryGetValue(key, out int cnt);
                    edgeCounts[key] = cnt + 1;
                }
                AddEdge(a, b);
                AddEdge(b, c);
                AddEdge(c, a);
            }
            int boundary = 0;
            manifold = true;
            foreach (var kv in edgeCounts) {
                if (kv.Value == 1) boundary++;
                else if (kv.Value != 2) manifold = false;
            }
            return boundary;
        }

        static void AssertSameTriangleSet(ExactMeshArrangement expected, ExactMeshArrangement actual)
        {
            var e = CanonicalTriangles(expected);
            var a = CanonicalTriangles(actual);
            Assert.Equal(e.Count, a.Count);
            for (int i = 0; i < e.Count; ++i) {
                Assert.True(e[i].a.Equals(a[i].a) && e[i].b.Equals(a[i].b) && e[i].c.Equals(a[i].c),
                    $"Triangle {i} differs");
            }
        }

        static (ExactPoint3[] verts, Index3i[] tris) BuildBoxWithExactDiagonalSeamVertex()
        {
            // Closed box [0,1] x [0,3] x [0,1]
            // Bottom face (z=0) has diagonal (0,0,0) -> (1,3,0) as two unsplit triangles.
            // A vertical cutting seam splits the interior diagonally? Even simpler:
            // Split the bottom face into 2 triangles along (0,0,0)-(1,3,0), keeping one triangle unsplit
            // while splitting the other at P = (1/5, 3/5, 0) (whose double rounding leaves the diagonal).
            var verts = new[] {
                Rat(0, 0, 0, 1), // 0
                Rat(1, 0, 0, 1), // 1
                Rat(1, 3, 0, 1), // 2
                Rat(0, 3, 0, 1), // 3
                Rat(0, 0, 1, 1), // 4
                Rat(1, 0, 1, 1), // 5
                Rat(1, 3, 1, 1), // 6
                Rat(0, 3, 1, 1), // 7
                Rat(1, 3, 0, 5), // 8 = (1/5, 3/5, 0) exactly on diagonal 0 -> 2
            };
            var tris = new[] {
                // Bottom (z=0): triangle (0, 3, 2) unsplit; triangle (0, 2, 1) split at 8 = (1/5, 3/5, 0)
                // Double-rounded (1/5, 3/5, 0) falls strictly inside (0, 2, 1), leaving a 0.5-ulp crack along (0, 2).
                new Index3i(0, 3, 2),
                new Index3i(0, 8, 1),
                new Index3i(8, 2, 1),
                // Top (z=1)
                new Index3i(4, 5, 6),
                new Index3i(4, 6, 7),
                // Sides (outward CCW)
                new Index3i(0, 1, 5), new Index3i(0, 5, 4), // y=0
                new Index3i(1, 2, 6), new Index3i(1, 6, 5), // x=1
                new Index3i(2, 3, 7), new Index3i(2, 7, 6), // y=3
                new Index3i(3, 0, 4), new Index3i(3, 4, 7), // x=0
            };
            return (verts, tris);
        }

        [Fact]
        public void RationalVertexOnAdjacentEdge_RemainsWatertight()
        {
            var (verts, tris) = BuildBoxWithExactDiagonalSeamVertex();

            // Verify that double-rounding P = (1/5, 3/5, 0) knocks it strictly off the diagonal (0,0)-(1,3)
            var dA = new Vector2d(0.0, 0.0);
            var dC = new Vector2d(1.0, 3.0);
            var dP = new Vector2d(1.0 / 5.0, 3.0 / 5.0);
            Assert.NotEqual(0, ExactPredicates.Orient2d(dA, dC, dP));

            // Confirm the double-rounded DMesh3 version actually cracks (boundary edges > 0)
            var dMesh = new DMesh3();
            foreach (var p in verts)
                dMesh.AppendVertex(p.ToVector3d(0));
            foreach (var t in tris)
                dMesh.AppendTriangle(t.a, t.b, t.c);
            var dArr = new ExactMeshArrangement(new List<DMesh3> { dMesh }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            dArr.Compute();
            var dTris = CanonicalTriangles(dArr);
            int dBoundary = CountBoundaryEdges(dTris, out _, out _);
            Assert.True(dBoundary > 0, $"Expected double-rounded mesh to crack on (1/5, 3/5, 0), got boundaryEdges={dBoundary}");

            // Now run exact RationalMesh: zero boundary cracks, manifold, finite, exact vertex preserved
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);
            var rArr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            rArr.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.None, rArr.Stopped);
            var rTris = CanonicalTriangles(rArr);
            Assert.True(rTris.Count >= tris.Length + 1); // unsplit triangle (0,2,1) must be split at P
            int rBoundary = CountBoundaryEdges(rTris, out bool rManifold, out bool rFinite);
            Assert.Equal(0, rBoundary);
            Assert.True(rManifold, "Expected manifold arrangement output");
            Assert.True(rFinite, "Expected finite exact coordinates");

            var target = Rat(1, 3, 0, 5);
            Assert.Contains(rTris, t => t.a.Equals(target) || t.b.Equals(target) || t.c.Equals(target));
            foreach (var t in rTris) {
                Vector3d va = t.a.ToVector3d(0), vb = t.b.ToVector3d(0), vc = t.c.ToVector3d(0);
                Assert.True(va.x >= 0 && va.x <= 1 && va.y >= 0 && va.y <= 3 && va.z >= 0 && va.z <= 1);
                Assert.True(vb.x >= 0 && vb.x <= 1 && vb.y >= 0 && vb.y <= 3 && vb.z >= 0 && vb.z <= 1);
                Assert.True(vc.x >= 0 && vc.x <= 1 && vc.y >= 0 && vc.y <= 3 && vc.z >= 0 && vc.z <= 1);
            }
        }

        [Fact]
        public void RationalPlaneAndEdgePlaneEquations_AreExact()
        {
            // Tilted triangle with distinct denominators W = 3, 5, 7 (kills M1 & M2)
            var a = Rat(1, 2, 1, 3);
            var b = Rat(7, 1, 3, 5);
            var c = Rat(2, 9, 4, 7);
            var rm = new ExactMeshArrangement.RationalMesh(new[] { a, b, c }, new[] { new Index3i(0, 1, 2) }, 0);
            var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr.Compute();

            var tri = arr.Triangles[0];
            Assert.False(tri.Degenerate);
            var p = tri.P;
            Assert.False(p.A.IsZero && p.B.IsZero && p.C.IsZero);

            for (int k = 0; k < 3; ++k) {
                ExactPoint3 v = arr.Exact(tri.Corners[k]);
                BigInteger lhs = p.A * v.X + p.B * v.Y + p.C * v.Z - p.D * v.W;
                Assert.True(lhs.IsZero, $"Corner {k} not on triangle plane: residual={lhs}");
            }

            // Check orientation sign matches exact ((b - a) x (c - a))
            BigInteger ux = b.X * a.W - a.X * b.W, uy = b.Y * a.W - a.Y * b.W, uz = b.Z * a.W - a.Z * b.W;
            BigInteger vx = c.X * a.W - a.X * c.W, vy = c.Y * a.W - a.Y * c.W, vz = c.Z * a.W - a.Z * c.W;
            BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            Assert.True((p.A * nx + p.B * ny + p.C * nz).Sign > 0);

            var eps = tri.EdgePlanes;
            for (int k = 0; k < 3; ++k) {
                var ep = eps[k];
                ExactPoint3 p0 = arr.Exact(tri.Corners[k]);
                ExactPoint3 p1 = arr.Exact(tri.Corners[(k + 1) % 3]);
                Assert.True((ep.A * p0.X + ep.B * p0.Y + ep.C * p0.Z - ep.D * p0.W).IsZero, $"EdgePlane {k} misses p0");
                Assert.True((ep.A * p1.X + ep.B * p1.Y + ep.C * p1.Z - ep.D * p1.W).IsZero, $"EdgePlane {k} misses p1");
                Assert.True((ep.A * p.A + ep.B * p.B + ep.C * p.C).IsZero, $"EdgePlane {k} not perpendicular to triangle plane");
            }
        }

        [Fact]
        public void CoplanarOverlapTJunctionAndThreePlane_ExactRational()
        {
            // Two overlapping coplanar rational triangles (W = 3, 7) on tilted plane x + y + z = 1
            // plus a third crossing triangle (W = 5) creating EdgePlane, Segments, and Planes points.
            var verts = new[] {
                // T0 on x+y+z=1 (W=3): (1/3, 0, 2/3), (2/3, 1/3, 0), (0, 2/3, 1/3)
                Rat(1, 0, 2, 3),
                Rat(2, 1, 0, 3),
                Rat(0, 2, 1, 3),
                // T1 on x+y+z=1 (W=7): (1/7, 5/7, 1/7), (6/7, 0, 1/7), (1/7, 0, 6/7)
                Rat(1, 5, 1, 7),
                Rat(6, 0, 1, 7),
                Rat(1, 0, 6, 7),
                // T2 crossing plane (W=5): tilted plane crossing both T0 and T1
                Rat(0, 0, 0, 1),
                Rat(4, 1, 1, 5),
                Rat(1, 4, 2, 5),
                // T3 third distinct plane crossing T0, T1, T2
                Rat(0, 1, 0, 3),
                Rat(3, 1, 1, 3),
                Rat(1, 1, 3, 3),
            };
            var tris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(3, 4, 5),
                new Index3i(6, 7, 8),
                new Index3i(9, 10, 11),
            };
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);

            var filtered = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = false,
                LocalFilters = true
            };
            var noLocal = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = false,
                LocalFilters = false
            };
            var exactOnly = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = true,
                LocalFilters = false
            };
            filtered.Compute();
            noLocal.Compute();
            exactOnly.Compute();

            Assert.True(filtered.SegmentCrossings > 0);
            Assert.True(filtered.Output.Count > tris.Length);
            AssertSameTriangleSet(exactOnly, filtered);
            AssertSameTriangleSet(exactOnly, noLocal);
        }

        [Fact]
        public void LocalPoints_WithRationalOrigin_MatchesExactAndKillsBadOriginScaling()
        {
            // Place a rational triangle with W = 3 far from the origin and put tiny-offset intersection points
            // on it so the main double filter is undecided and LocalPoints.Get executes on a W > 1 origin (kills M7).
            BigInteger big = new BigInteger(1) << 40;
            BigInteger w = 3;
            BigInteger step = 1000;
            var verts = new[] {
                // T0 in z=0 plane with W=3, offset far from origin: (big/3, 1/3, 0), ((big+step)/3, 1/3, 0), (big/3, (1+step)/3, 0)
                RatBig(big, 1, 0, w),
                RatBig(big + step, 1, 0, w),
                RatBig(big, 1 + step, 0, w),
                // T1 coplanar triangle with slightly shifted corners forcing LocalPoints on tiny separations
                RatBig(big + 1, 1 + 1, 0, w),
                RatBig(big + step - 1, 1 + 2, 0, w),
                RatBig(big + 2, 1 + step - 1, 0, w),
                // T2 non-coplanar triangle slicing near (big/3, 1/3, 0)
                RatBig(big + 50, 1 + 50, -100, w),
                RatBig(big + 50, 1 + 50, 100, w),
                RatBig(big + 51, 1 + 52, 0, w),
            };
            var tris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(3, 4, 5),
                new Index3i(6, 7, 8),
            };
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);

            var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = false,
                LocalFilters = true
            };
            arr.Compute();

            // Directly exercise LocalPoints.Get on a W > 1 origin as well (guarantees M7 kills deterministically)
            var t0 = arr.Triangles[0];
            var origin = arr.Exact(t0.Corners[0]);
            Assert.False(origin.W.IsOne);
            var local = new ExactMeshArrangement.LocalPoints(arr);
            local.Reset(t0);
            int pId = arr.Triangles[1].Corners[0];
            Assert.True(local.Get(pId, out Vector3d lp));
            // Expected local (x, y) = (p - o) = (1/3, 1/3) in projection dropping z (axis 2 -> i=0, j=1)
            Assert.InRange(lp.x, 1.0 / 3.0 - 1e-12, 1.0 / 3.0 + 1e-12);
            Assert.InRange(lp.y, 1.0 / 3.0 - 1e-12, 1.0 / 3.0 + 1e-12);

            var exactOnly = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = true,
                LocalFilters = false
            };
            exactOnly.Compute();
            AssertSameTriangleSet(exactOnly, arr);
        }

        [Fact]
        public void MixedDMesh3AndRationalMesh_ScaleExpUnificationAndWelding()
        {
            // DMesh3 quad in z=0 plane with coords multiples of 2^-3
            var dMesh = new DMesh3();
            int v0 = dMesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = dMesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = dMesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int v3 = dMesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            dMesh.AppendTriangle(v0, v1, v2);
            dMesh.AppendTriangle(v0, v2, v3);

            // RationalMesh with ScaleExp = +4 (so world coords = (X/W) * 16):
            // Coincident vertex (1, 0, 0) represented at ScaleExp = +4 as (1/16, 0, 0) = (1, 0, 0, 16)
            // Plus a vertical crossing triangle cutting dMesh along x = 1/3
            var rVerts = new[] {
                Rat(1, 0, 0, 16),     // world (1, 0, 0) == dMesh v1
                Rat(1, 0, -1, 48),    // world (1/3, 0, -1/3)
                Rat(1, 3, 1, 48),     // world (1/3, 1, 1/3)
                Rat(1, 48, 1, 48),    // world (1/3, 16, 1/3)
            };
            var rTris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(1, 3, 2),
            };
            var rm = new ExactMeshArrangement.RationalMesh(rVerts, rTris, 4);

            var arr = new ExactMeshArrangement(new List<DMesh3> { dMesh }, new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.None, arr.Stopped);

            // Coincident vertex (1,0,0) across DMesh3 (mesh 0) and RationalMesh (mesh 1) MUST weld to same point ID
            Assert.Equal(arr.VertexPoints[0][v1], arr.VertexPoints[1][0]);

            // Check exact output parity with DisableFilters = true
            var exactOnly = new ExactMeshArrangement(new List<DMesh3> { dMesh }, new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = true
            };
            exactOnly.Compute();
            AssertSameTriangleSet(exactOnly, arr);

            // Crossing vertex at (1/3, 1/2, 0) must exist in output (where edge (1,2) crosses z=0)
            var expectedCross = Rat(2, 3, 0, 6);
            var trisOut = CanonicalTriangles(arr);
            Assert.Contains(trisOut, t => t.a.Equals(expectedCross) || t.b.Equals(expectedCross) || t.c.Equals(expectedCross));
        }

        [Fact]
        public void SubUlpNonCollinearRationalTriangle_NotMarkedDegenerate()
        {
            BigInteger s = BigInteger.One << 80;
            var verts = new[] {
                // Truly collinear: (0,0,0), (1, 1/3, 0), (2, 2/3, 0)
                Rat(0, 0, 0, 1),
                Rat(1, 0, 0, 1),
                Rat(2, 0, 0, 1),
                // Sub-ULP non-collinear: A=(0,0,0), B=(1, 1/3, 0), C=(2, 2/3 + 2^-80, 0)
                RatBig(0, 0, 0, 1),
                RatBig(3, 1, 0, 3),
                RatBig(6 * s, 2 * s + 3, 0, 3 * s),
                // Truly collinear with W=3: (0,0,0), (1, 1/3, 0), (2, 2/3, 0)
                Rat(6, 2, 0, 3),
            };
            // Verify double-rounded corners of the sub-ULP non-collinear triangle appear collinear
            Vector2d dA = new Vector2d(verts[3].ToVector3d(0).x, verts[3].ToVector3d(0).y);
            Vector2d dB = new Vector2d(verts[4].ToVector3d(0).x, verts[4].ToVector3d(0).y);
            Vector2d dC = new Vector2d(verts[5].ToVector3d(0).x, verts[5].ToVector3d(0).y);
            Assert.Equal(0, ExactPredicates.Orient2d(dA, dB, dC));

            var tris = new[] {
                new Index3i(3, 4, 5), // sub-ULP non-collinear -> NOT degenerate
                new Index3i(3, 4, 6), // truly collinear -> degenerate
            };
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);
            var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr.Compute();

            Assert.False(arr.Triangles[0].Degenerate);
            Assert.True(arr.Triangles[1].Degenerate);
            Assert.Single(arr.Output);
        }

        [Fact]
        public void RationalTriangleBox_StrictlyEnclosesExactVertices()
        {
            // x = 1 + 2^-53 is an exact halfway tie between 1.0 and 1.0 + 2^-52; IEEE-754 ties-to-even rounds it DOWN to 1.0!
            // Without outward 2-ULP padding (M3), the BVH box Max.x is 1.0 and misses a probe at 1.0 + 2^-52.
            BigInteger p53 = BigInteger.One << 53;
            var verts = new[] {
                RatBig(0, 0, 0, 1),
                RatBig(p53 + 1, 0, 0, p53),
                RatBig(0, p53, 0, p53),
            };
            double roundedX = ExactPoint3.ToDouble(verts[1].X, verts[1].W, 0);
            Assert.Equal(1.0, roundedX);
            double nextDouble = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + 1);
            Assert.True(nextDouble > 1.0);

            var rm = new ExactMeshArrangement.RationalMesh(verts, new[] { new Index3i(0, 1, 2) }, 0);
            var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr.Compute();

            // Probe box strictly at nextDouble on X must overlap the padded BVH box
            var probe = new AxisAlignedBox3d(new Vector3d(nextDouble, 0.0, 0.0));
            Assert.True(arr.Trees[0].Any(probe), "Rational BVH box failed to pad outward past rounded vertex coordinate");
        }

        [Fact]
        public void Invariance_ScalingPermutationDeterminismAndReuse()
        {
            var baseVerts = new[] {
                Rat(0, 0, 0, 1),
                Rat(5, 0, 0, 3),
                Rat(0, 7, 0, 5),
                Rat(1, 1, -2, 3),
                Rat(2, 1, 4, 3),
                Rat(1, 4, 1, 7),
            };
            var baseTris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(3, 4, 5),
            };
            var rm0 = new ExactMeshArrangement.RationalMesh(baseVerts, baseTris, 0);
            var arr0 = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm0 }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr0.Compute();
            var refTris = CanonicalTriangles(arr0);
            Assert.True(refTris.Count > baseTris.Length);

            // 1. Instance reuse: second Compute() on the same instance matches exactly
            arr0.Compute();
            Assert.Equal(refTris.Count, CanonicalTriangles(arr0).Count);
            var reuseTris = CanonicalTriangles(arr0);
            for (int i = 0; i < refTris.Count; ++i)
                Assert.True(refTris[i].a.Equals(reuseTris[i].a) && refTris[i].b.Equals(reuseTris[i].b) && refTris[i].c.Equals(reuseTris[i].c));

            // 2. 2^k scaling bit identity: ScaleExp = -7 and +11 yield identical grid Exact(id) and bit-exact 2^k ToInputVector
            foreach (int k in new[] { -7, 11 }) {
                var rmk = new ExactMeshArrangement.RationalMesh(baseVerts, baseTris, k);
                var arrk = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rmk }) {
                    SelfIntersections = true,
                    RegionClipping = false
                };
                arrk.Compute();
                var kTris = CanonicalTriangles(arrk);
                Assert.Equal(refTris.Count, kTris.Count);
                for (int i = 0; i < refTris.Count; ++i) {
                    Vector3d rA = refTris[i].a.ToVector3d(k), kA = kTris[i].a.ToVector3d(0);
                    Vector3d rB = refTris[i].b.ToVector3d(k), kB = kTris[i].b.ToVector3d(0);
                    Vector3d rC = refTris[i].c.ToVector3d(k), kC = kTris[i].c.ToVector3d(0);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rA.x), BitConverter.DoubleToInt64Bits(kA.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rA.y), BitConverter.DoubleToInt64Bits(kA.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rA.z), BitConverter.DoubleToInt64Bits(kA.z));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rB.x), BitConverter.DoubleToInt64Bits(kB.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rB.y), BitConverter.DoubleToInt64Bits(kB.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rB.z), BitConverter.DoubleToInt64Bits(kB.z));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rC.x), BitConverter.DoubleToInt64Bits(kC.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rC.y), BitConverter.DoubleToInt64Bits(kC.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rC.z), BitConverter.DoubleToInt64Bits(kC.z));
                }
            }

            // 3. Vertex and triangle permutation invariance
            var permVerts = new[] { baseVerts[4], baseVerts[1], baseVerts[5], baseVerts[0], baseVerts[2], baseVerts[3] };
            // old->new: 0->3, 1->1, 2->4, 3->5, 4->0, 5->2
            var permTris = new[] {
                new Index3i(5, 0, 2),
                new Index3i(3, 1, 4),
            };
            var rmPerm = new ExactMeshArrangement.RationalMesh(permVerts, permTris, 0);
            var arrPerm = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rmPerm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arrPerm.Compute();
            AssertSameTriangleSet(arr0, arrPerm);
        }

        [Fact]
        public void InvalidRationalInputs_ThrowCleanly()
        {
            var validV = new[] { Rat(0, 0, 0, 1), Rat(1, 0, 0, 1), Rat(0, 1, 0, 1) };
            var validT = new[] { new Index3i(0, 1, 2) };

            Assert.Throws<ArgumentNullException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> {
                    new ExactMeshArrangement.RationalMesh(null, validT, 0)
                }).Compute();
            });
            Assert.Throws<ArgumentNullException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> {
                    new ExactMeshArrangement.RationalMesh(validV, null, 0)
                }).Compute();
            });
            Assert.Throws<ArgumentException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> {
                    new ExactMeshArrangement.RationalMesh(new[] { default(ExactPoint3), validV[1], validV[2] }, validT, 0)
                }).Compute();
            });
            Assert.Throws<ArgumentOutOfRangeException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> {
                    new ExactMeshArrangement.RationalMesh(validV, new[] { new Index3i(0, 1, 3) }, 0)
                }).Compute();
            });
            Assert.Throws<ArgumentOutOfRangeException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> {
                    new ExactMeshArrangement.RationalMesh(validV, new[] { new Index3i(-1, 1, 2) }, 0)
                }).Compute();
            });
        }

        [Fact]
        public void PointSideOfTriangle_FilterAndExactAgreeAcrossSubUlpOffset()
        {
            // Tilted plane T0: x + y + z = 1/3, with all corners W = 3 and AABB [0, 1/3]^3.
            // T1 lies strictly inside T0's AABB and strictly on the +1 side of T0:
            //   v3 = (1/9, 1/9, 1/3)         -> x+y+z - 1/3 = +2/9   (float filter decides +1; M4a flips to -1)
            //   v4 = (1/9, 1/9, 1/9 + 2^-80) -> x+y+z - 1/3 = +2^-80 (filter undecided -> exact PlaneSide decides +1)
            //   v5 = (1/6, 1/12, 1/12+2^-80) -> x+y+z - 1/3 = +2^-80 (filter undecided -> exact PlaneSide decides +1)
            // Under M4a, T1 appears to straddle T0 (and T0 straddles T1's nearly-vertical plane), causing a false intersection.
            BigInteger p80 = BigInteger.One << 80;
            var verts = new[] {
                Rat(1, 0, 0, 3),
                Rat(0, 1, 0, 3),
                Rat(0, 0, 1, 3),
                Rat(1, 1, 3, 9),                                // (1/9, 1/9, 1/3)
                RatBig(p80, p80, p80 + 9, 9 * p80),             // (1/9, 1/9, 1/9 + 2^-80)
                RatBig(2 * p80, p80, p80 + 12, 12 * p80),       // (1/6, 1/12, 1/12 + 2^-80)
            };
            var tris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(3, 4, 5),
            };
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);

            var filtered = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = false
            };
            var exactOnly = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = true
            };
            filtered.Compute();
            exactOnly.Compute();

            Assert.Equal(0, exactOnly.IntersectingPairs);
            Assert.Equal(0, filtered.IntersectingPairs);
            Assert.Equal(2, filtered.Output.Count);
            AssertSameTriangleSet(exactOnly, filtered);
        }

        [Fact]
        public void RationalPlaneRescaling_OverflowingCoefficientsMatchExact()
        {
            // Denominator W = 2^400 + 3 yields plane coefficients > 2^1024 (maxBits > 900), exercising the
            // PlaneApprox rescaling branch (ok == true) and verifying parity with DisableFilters == true.
            BigInteger w = (BigInteger.One << 400) + 3;
            var verts = new[] {
                RatBig(w, 0, 0, w),
                RatBig(0, w + 1, 0, w),
                RatBig(0, 0, w + 2, w),
                RatBig(w / 2, w / 2, -w, w),
                RatBig(w / 2, w / 2, 2 * w, w),
                RatBig(w / 2, 2 * w, 0, w),
            };
            var tris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(3, 4, 5),
            };
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);

            var filtered = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = false
            };
            var exactOnly = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = true
            };
            filtered.Compute();
            exactOnly.Compute();

            double[] pa = filtered.Triangles[0].PlaneApprox;
            Assert.True(Math.Abs(pa[0]) <= double.MaxValue && Math.Abs(pa[1]) <= double.MaxValue
                && Math.Abs(pa[2]) <= double.MaxValue && Math.Abs(pa[3]) <= double.MaxValue);
            Assert.True(filtered.IntersectingPairs > 0);
            AssertSameTriangleSet(exactOnly, filtered);
        }

        [Fact]
        public void LocalPoints_WithUnequalRationalDenominators_ComputesExactDiff()
        {
            // Origin o has W = 3, query point x has W = 5 (unequal denominators!).
            // o = (1/3, 2/3, 0), x = (2/5, 4/5, 0) -> x - o = (1/15, 2/15, 0)
            var verts = new[] {
                Rat(1, 2, 0, 3),
                Rat(4, 2, 0, 3),
                Rat(1, 5, 0, 3),
                Rat(2, 4, 0, 5),
                Rat(4, 4, 0, 5),
                Rat(2, 8, 0, 5),
            };
            var tris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(3, 4, 5),
            };
            var rm = new ExactMeshArrangement.RationalMesh(verts, tris, 0);
            var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr.Compute();

            var t0 = arr.Triangles[0];
            Assert.Equal(new BigInteger(3), arr.Exact(t0.Corners[0]).W);
            Assert.Equal(new BigInteger(5), arr.Exact(arr.Triangles[1].Corners[0]).W);

            var local = new ExactMeshArrangement.LocalPoints(arr);
            local.Reset(t0);
            Assert.True(local.Get(arr.Triangles[1].Corners[0], out Vector3d lp));
            Assert.InRange(lp.x, 1.0 / 15.0 - 1e-14, 1.0 / 15.0 + 1e-14);
            Assert.InRange(lp.y, 2.0 / 15.0 - 1e-14, 2.0 / 15.0 + 1e-14);
        }

        [Fact]
        public void RationalTriangleBox_PadsBothSidesAndAllAxes()
        {
            // -1 - 2^-53 is an exact halfway tie between -1.0 and -1.0 - 2^-52; ties-to-even rounds it UP to -1.0.
            // Without step_down_2 padding on minX, minY, minZ, a probe at prevDouble(-1.0) misses the box.
            // Likewise +1 + 2^-53 rounds DOWN to +1.0; without step_up_2 on maxY, maxZ, nextDouble(1.0) misses.
            BigInteger p53 = BigInteger.One << 53;
            BigInteger negTie = -(p53 + 1);
            BigInteger posTie = p53 + 1;
            var verts = new[] {
                RatBig(negTie, negTie, negTie, p53),
                RatBig(posTie, posTie, posTie, p53),
                RatBig(negTie, posTie, negTie, p53),
            };
            double prevNegOne = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(-1.0) + 1);
            double nextPosOne = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + 1);
            Assert.True(prevNegOne < -1.0);
            Assert.True(nextPosOne > 1.0);

            var rm = new ExactMeshArrangement.RationalMesh(verts, new[] { new Index3i(0, 1, 2) }, 0);
            var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            arr.Compute();

            Assert.True(arr.Trees[0].Any(new AxisAlignedBox3d(new Vector3d(prevNegOne, 0, 0))), "Missing minX step_down_2 pad");
            Assert.True(arr.Trees[0].Any(new AxisAlignedBox3d(new Vector3d(0, prevNegOne, 0))), "Missing minY step_down_2 pad");
            Assert.True(arr.Trees[0].Any(new AxisAlignedBox3d(new Vector3d(0, 0, prevNegOne))), "Missing minZ step_down_2 pad");
            Assert.True(arr.Trees[0].Any(new AxisAlignedBox3d(new Vector3d(0, nextPosOne, 0))), "Missing maxY step_up_2 pad");
            Assert.True(arr.Trees[0].Any(new AxisAlignedBox3d(new Vector3d(0, 0, nextPosOne))), "Missing maxZ step_up_2 pad");
        }

        [Fact]
        public void TouchOnlyAndMixedScale_RationalAndDMesh3()
        {
            // RationalMesh with ScaleExp = -4 (< DMesh3's eMin = -1) sharing vertices and having:
            //  - T0, T1 sharing 2 vertices (dihedral fold -> touch_only == true)
            //  - T0, T2 sharing 1 vertex coplanarly overlapping (-> touch_only == false, split in Output)
            //  - DMesh3 triangle (W == 1) intersecting T0 (W > 1)
            var rVerts = new[] {
                Rat(0, 0, 0, 1),     // 0: (0, 0, 0)
                Rat(48, 0, 0, 3),    // 1: (1, 0, 0)
                Rat(16, 48, 0, 3),   // 2: (1/3, 1, 0)
                Rat(16, 16, 48, 3),  // 3: (1/3, 1/3, 1)  (above z=0)
                Rat(32, 16, 0, 3),   // 4: (2/3, 1/3, 0)  (inside T0, coplanar overlap!)
                Rat(64, -16, 0, 3),  // 5: (4/3, -1/3, 0)
            };
            var rTris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(0, 3, 1), // shares edge (0,1), vertex 3 strictly above z=0
                new Index3i(0, 5, 4), // shares vertex 0, coplanar overlap with T0
            };
            var rm = new ExactMeshArrangement.RationalMesh(rVerts, rTris, -4);

            var dMesh = new DMesh3();
            int d0 = dMesh.AppendVertex(new Vector3d(0.5, -0.5, -0.5));
            int d1 = dMesh.AppendVertex(new Vector3d(0.5, 1.5, -0.5));
            int d2 = dMesh.AppendVertex(new Vector3d(0.5, 0.5, 1.5));
            dMesh.AppendTriangle(d0, d1, d2);

            var filtered = new ExactMeshArrangement(new List<DMesh3> { dMesh }, new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = false
            };
            var exactOnly = new ExactMeshArrangement(new List<DMesh3> { dMesh }, new List<ExactMeshArrangement.RationalMesh> { rm }) {
                SelfIntersections = true,
                RegionClipping = false,
                DisableFilters = true
            };
            filtered.Compute();
            exactOnly.Compute();

            Assert.Equal(-4, filtered.ScaleExp);
            Assert.True(filtered.touch_only(filtered.Triangles[1], filtered.Triangles[2])); // T0 (idx 1) vs T1 (idx 2)
            Assert.False(filtered.touch_only(filtered.Triangles[1], filtered.Triangles[3])); // T0 vs T2 (coplanar)
            AssertSameTriangleSet(exactOnly, filtered);
        }

        [Fact]
        public void RegionClippingOrBuildRegions_AndScaleExpOverflow_Throw()
        {
            var v = new[] { Rat(0, 0, 0, 1), Rat(1, 0, 0, 1), Rat(0, 1, 0, 1) };
            var t = new[] { new Index3i(0, 1, 2) };
            var rm = new ExactMeshArrangement.RationalMesh(v, t, 0);

            Assert.Throws<InvalidOperationException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                    RegionClipping = true
                }.Compute();
            });
            Assert.Throws<InvalidOperationException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                    BuildRegions = true
                }.Compute();
            });
            Assert.Throws<InvalidOperationException>(() => {
                new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                    RegionClipping = false,
                    CullOutsideOf = new[] { 0 },
                    CullTest = (mi, ti) => false
                }.Compute();
            });

            // ScaleExp overflow: int.MaxValue vs DMesh3 vertex at 0.5 (eMin = -1) must throw, never wrap silently
            var dMesh = new DMesh3();
            int a = dMesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = dMesh.AppendVertex(new Vector3d(0.5, 0, 0));
            int c = dMesh.AppendVertex(new Vector3d(0, 0.5, 0));
            dMesh.AppendTriangle(a, b, c);
            var hugeRm = new ExactMeshArrangement.RationalMesh(v, t, int.MaxValue);
            Assert.Throws<ArgumentOutOfRangeException>(() => {
                new ExactMeshArrangement(new List<DMesh3> { dMesh }, new List<ExactMeshArrangement.RationalMesh> { hugeRm }) {
                    SelfIntersections = true,
                    RegionClipping = false
                }.Compute();
            });
        }

        [Fact]
        public void SerialEqualsParallel_BuildTriangles_BitIdentical()
        {
            // 12x12 grid = 288 rational triangles (>= 256) on z = 1/3 (W = 3) so build_triangles() fans out across threads.
            const int n = 12;
            var rVerts = new ExactPoint3[(n + 1) * (n + 1)];
            for (int j = 0; j <= n; ++j) {
                for (int i = 0; i <= n; ++i)
                    rVerts[j * (n + 1) + i] = Rat(3L * i, 3L * j, n, 3L * n); // (i/n, j/n, 1/3)
            }
            var rTris = new Index3i[n * n * 2];
            int t = 0;
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    int b = a + 1;
                    int c = a + (n + 1) + 1;
                    int d = a + (n + 1);
                    rTris[t++] = new Index3i(a, b, c);
                    rTris[t++] = new Index3i(a, c, d);
                }
            }
            var rm = new ExactMeshArrangement.RationalMesh(rVerts, rTris, 0);

            var dMesh = new DMesh3();
            int v0 = dMesh.AppendVertex(new Vector3d(0.5, -0.25, 0.0));
            int v1 = dMesh.AppendVertex(new Vector3d(0.5, 1.25, 0.0));
            int v2 = dMesh.AppendVertex(new Vector3d(0.5, 1.25, 1.0));
            int v3 = dMesh.AppendVertex(new Vector3d(0.5, -0.25, 1.0));
            dMesh.AppendTriangle(v0, v1, v2);
            dMesh.AppendTriangle(v0, v2, v3);

            ExactMeshArrangement Run()
            {
                var arr = new ExactMeshArrangement(new List<DMesh3> { dMesh }, new List<ExactMeshArrangement.RationalMesh> { rm }) {
                    SelfIntersections = true,
                    RegionClipping = false
                };
                arr.Compute();
                Assert.Equal(ExactMeshArrangement.StopReason.None, arr.Stopped);
                return arr;
            }

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            ExactMeshArrangement par;
            try {
                gParallel.SerialOnThisThread = false;
                gParallel.SerialOrderOnThisThread = 0;
                par = Run();
                Assert.True(par.Output.Count > 288);

                foreach (int order in new[] { 0, -1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    ExactMeshArrangement ser = Run();

                    Assert.Equal(par.Output.Count, ser.Output.Count);
                    Assert.Equal(par.PointCount, ser.PointCount);
                    for (int i = 0; i < par.Output.Count; ++i) {
                        var po = par.Output[i];
                        var so = ser.Output[i];
                        Assert.Equal(po.A, so.A);
                        Assert.Equal(po.B, so.B);
                        Assert.Equal(po.C, so.C);
                        Assert.Equal(po.Mesh, so.Mesh);
                        Assert.Equal(po.Source, so.Source);
                    }
                    for (int p = 0; p < par.PointCount; ++p) {
                        Assert.True(par.Exact(p).Equals(ser.Exact(p)), $"Point {p} exact mismatch (order {order})");
                        Vector3d pv = par.PointToVector(p);
                        Vector3d sv = ser.PointToVector(p);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(pv.x), BitConverter.DoubleToInt64Bits(sv.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(pv.y), BitConverter.DoubleToInt64Bits(sv.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(pv.z), BitConverter.DoubleToInt64Bits(sv.z));
                    }
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Fact]
        public void SimilarityAll_RationalArrangement_Invariance()
        {
            var (baseVerts, tris) = BuildBoxWithExactDiagonalSeamVertex();
            var baseCorners = new Vector3d[8];
            for (int i = 0; i < 8; ++i)
                baseCorners[i] = baseVerts[i].ToVector3d(0);

            var baseArr = new ExactMeshArrangement(new List<DMesh3>(),
                new List<ExactMeshArrangement.RationalMesh> { new ExactMeshArrangement.RationalMesh(baseVerts, tris, 0) }) {
                SelfIntersections = true,
                RegionClipping = false
            };
            baseArr.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.None, baseArr.Stopped);
            var baseCanon = CanonicalTriangles(baseArr);
            Assert.Equal(0, CountBoundaryEdges(baseCanon, out bool baseManifold, out bool baseFinite));
            Assert.True(baseManifold);
            Assert.True(baseFinite);

            foreach (Similarity sim in Similarity.All()) {
                var tc = new Vector3d[8];
                int eMin = int.MaxValue;
                for (int i = 0; i < 8; ++i) {
                    tc[i] = sim.Apply(baseCorners[i]);
                    for (int k = 0; k < 3; ++k) {
                        ExactPoint3.Decompose(tc[i][k], out BigInteger m, out int e);
                        if (!m.IsZero && e < eMin)
                            eMin = e;
                    }
                }
                if (eMin == int.MaxValue)
                    eMin = 0;

                var verts = new ExactPoint3[9];
                for (int i = 0; i < 8; ++i) {
                    ExactPoint3.Decompose(tc[i].x, out BigInteger mx, out int ex);
                    ExactPoint3.Decompose(tc[i].y, out BigInteger my, out int ey);
                    ExactPoint3.Decompose(tc[i].z, out BigInteger mz, out int ez);
                    BigInteger gx = mx.IsZero ? BigInteger.Zero : (mx << (ex - eMin));
                    BigInteger gy = my.IsZero ? BigInteger.Zero : (my << (ey - eMin));
                    BigInteger gz = mz.IsZero ? BigInteger.Zero : (mz << (ez - eMin));
                    verts[i] = ExactPoint3.Create(gx, gy, gz, BigInteger.One);
                }
                // Vertex 8 = (4 * c0 + c2) / 5 lies exactly on diagonal 0 -> 2 in Q^3 in every frame.
                verts[8] = ExactPoint3.Create(
                    4 * verts[0].X + verts[2].X,
                    4 * verts[0].Y + verts[2].Y,
                    4 * verts[0].Z + verts[2].Z,
                    new BigInteger(5));

                var rm = new ExactMeshArrangement.RationalMesh(verts, tris, eMin);
                var arr = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                    SelfIntersections = true,
                    RegionClipping = false,
                    DisableFilters = false
                };
                var exactOnly = new ExactMeshArrangement(new List<DMesh3>(), new List<ExactMeshArrangement.RationalMesh> { rm }) {
                    SelfIntersections = true,
                    RegionClipping = false,
                    DisableFilters = true
                };
                arr.Compute();
                exactOnly.Compute();
                Assert.Equal(ExactMeshArrangement.StopReason.None, arr.Stopped);
                Assert.Equal(ExactMeshArrangement.StopReason.None, exactOnly.Stopped);
                AssertSameTriangleSet(exactOnly, arr);

                var canon = CanonicalTriangles(arr);
                Assert.Equal(0, CountBoundaryEdges(canon, out bool manifold, out bool finite));
                Assert.True(manifold, sim.Name);
                Assert.True(finite, sim.Name);
                Assert.Equal(baseArr.Output.Count, arr.Output.Count);

                double vol6 = 0.0;
                Vector3d origin = arr.PointToVector(arr.Output[0].A);
                foreach (var tri in arr.Output) {
                    Vector3d a = arr.PointToVector(tri.A) - origin;
                    Vector3d b = arr.PointToVector(tri.B) - origin;
                    Vector3d c = arr.PointToVector(tri.C) - origin;
                    vol6 += a.Dot(b.Cross(c));
                }
                double expectedVol = 3.0 * sim.Scale * sim.Scale * sim.Scale;
                double tol = Math.Max(1e-9, 200 * sim.Resolution(3.0)) * expectedVol;
                Assert.True(Math.Abs(vol6 / 6.0 - expectedVol) <= tol,
                    $"{sim.Name}: volume {vol6 / 6.0} vs {expectedVol} (tol {tol})");

                if (sim.IsExact) {
                    ExactPoint3.Decompose(sim.Scale, out BigInteger sM, out int sE);
                    Assert.Equal(BigInteger.One, sM);
                    ExactPoint3 ScaleExact(ExactPoint3 p) => sE >= 0
                        ? ExactPoint3.Create(p.X << sE, p.Y << sE, p.Z << sE, p.W)
                        : ExactPoint3.Create(p.X, p.Y, p.Z, p.W << (-sE));
                    Assert.Equal(baseCanon.Count, canon.Count);
                    for (int i = 0; i < baseCanon.Count; ++i) {
                        Assert.True(ScaleExact(baseCanon[i].a).Equals(canon[i].a), $"{sim.Name}: tri {i}.a");
                        Assert.True(ScaleExact(baseCanon[i].b).Equals(canon[i].b), $"{sim.Name}: tri {i}.b");
                        Assert.True(ScaleExact(baseCanon[i].c).Equals(canon[i].c), $"{sim.Name}: tri {i}.c");
                    }
                    Assert.Equal(baseArr.PointCount, arr.PointCount);
                    for (int p = 0; p < baseArr.PointCount; ++p) {
                        Vector3d bv = baseArr.PointToVector(p);
                        Vector3d sv = sim.Inverse(arr.PointToVector(p));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(bv.x), BitConverter.DoubleToInt64Bits(sv.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(bv.y), BitConverter.DoubleToInt64Bits(sv.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(bv.z), BitConverter.DoubleToInt64Bits(sv.z));
                    }
                }
            }
        }
    }
}
