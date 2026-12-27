using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ExactMeshMinkowskiSumTests
    {
        // ============================================================
        // Procedural Mesh Helpers
        // ============================================================

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));

            // Outward CCW faces.
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2); // -Z
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7); // +Z
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4); // -Y
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6); // +Y
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3); // -X
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5); // +X
            return m;
        }

        static DMesh3 MakeTetrahedron(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (ExactPredicates.Orient3d(a, b, c, d) > 0) {
                Vector3d tmp = b; b = c; c = tmp;
            }
            var m = new DMesh3();
            int i0 = m.AppendVertex(a);
            int i1 = m.AppendVertex(b);
            int i2 = m.AppendVertex(c);
            int i3 = m.AppendVertex(d);
            m.AppendTriangle(i0, i1, i2);
            m.AppendTriangle(i0, i3, i1);
            m.AppendTriangle(i1, i3, i2);
            m.AppendTriangle(i2, i3, i0);
            return m;
        }

        static DMesh3 MakeOctahedron(double r)
        {
            var m = new DMesh3();
            int px = m.AppendVertex(new Vector3d(r, 0, 0));
            int nx = m.AppendVertex(new Vector3d(-r, 0, 0));
            int py = m.AppendVertex(new Vector3d(0, r, 0));
            int ny = m.AppendVertex(new Vector3d(0, -r, 0));
            int pz = m.AppendVertex(new Vector3d(0, 0, r));
            int nz = m.AppendVertex(new Vector3d(0, 0, -r));
            m.AppendTriangle(px, py, pz);
            m.AppendTriangle(py, nx, pz);
            m.AppendTriangle(nx, ny, pz);
            m.AppendTriangle(ny, px, pz);
            m.AppendTriangle(py, px, nz);
            m.AppendTriangle(nx, py, nz);
            m.AppendTriangle(ny, nx, nz);
            m.AppendTriangle(px, ny, nz);
            return m;
        }

        static DMesh3 MakeConvexIcosphere(double radius, int subdivisions)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            double scale = radius / Math.Sqrt(1.0 + phi * phi);
            var verts = new List<Vector3d> {
                new Vector3d(-1, phi, 0) * scale,  new Vector3d(1, phi, 0) * scale,
                new Vector3d(-1, -phi, 0) * scale, new Vector3d(1, -phi, 0) * scale,
                new Vector3d(0, -1, phi) * scale,  new Vector3d(0, 1, phi) * scale,
                new Vector3d(0, -1, -phi) * scale, new Vector3d(0, 1, -phi) * scale,
                new Vector3d(phi, 0, -1) * scale,  new Vector3d(phi, 0, 1) * scale,
                new Vector3d(-phi, 0, -1) * scale, new Vector3d(-phi, 0, 1) * scale
            };
            var tris = new List<Index3i> {
                new Index3i(0,11,5), new Index3i(0,5,1),  new Index3i(0,1,7),  new Index3i(0,7,10), new Index3i(0,10,11),
                new Index3i(1,5,9),  new Index3i(5,11,4), new Index3i(11,10,2),new Index3i(10,7,6), new Index3i(7,1,8),
                new Index3i(3,9,4),  new Index3i(3,4,2),  new Index3i(3,2,6),  new Index3i(3,6,8),  new Index3i(3,8,9),
                new Index3i(4,9,5),  new Index3i(2,4,11), new Index3i(6,2,10), new Index3i(8,6,7),  new Index3i(9,8,1)
            };

            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                int Midpoint(int a, int b)
                {
                    long key = a < b ? (((long)a << 32) | (uint)b) : (((long)b << 32) | (uint)a);
                    if (midCache.TryGetValue(key, out int idx))
                        return idx;
                    Vector3d mid = ((verts[a] + verts[b]) * 0.5).Normalized * radius;
                    idx = verts.Count;
                    verts.Add(mid);
                    midCache[key] = idx;
                    return idx;
                }
                var nextTris = new List<Index3i>(tris.Count * 4);
                foreach (var f in tris) {
                    int ab = Midpoint(f.a, f.b);
                    int bc = Midpoint(f.b, f.c);
                    int ca = Midpoint(f.c, f.a);
                    nextTris.Add(new Index3i(f.a, ab, ca));
                    nextTris.Add(new Index3i(f.b, bc, ab));
                    nextTris.Add(new Index3i(f.c, ca, bc));
                    nextTris.Add(new Index3i(ab, bc, ca));
                }
                tris = nextTris;
            }

            var m = new DMesh3();
            for (int i = 0; i < verts.Count; ++i)
                m.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Count; ++i)
                m.AppendTriangle(tris[i].a, tris[i].b, tris[i].c);
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0)
                m.ReverseOrientation();
            return m;
        }

        // Procedural L-shape: union of [0, 2] x [0, 1] x [0, 1] and [0, 1] x [1, 2] x [0, 1].
        // Exact volume = 2 + 1 = 3. Notch occupies (1, 2] x (1, 2] x [0, 1].
        static DMesh3 MakeLShape()
        {
            var a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 1, 1));
            var b = MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 2, 1));
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            Assert.True(op.Compute(), op.Error);
            return op.Result;
        }

        // Hollow box: outer [0, 4]^3 minus inner cavity [1, 3]^3 (inward-oriented cavity shell).
        // Exact volume = 64 - 8 = 56.
        static DMesh3 MakeHollowBox(Vector3d outerMin, Vector3d outerMax, Vector3d innerMin, Vector3d innerMax)
        {
            DMesh3 outer = MakeBox(outerMin, outerMax);
            DMesh3 inner = MakeBox(innerMin, innerMax);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        // Non-convex star-like cross extruded along Z for comparing SingleArrangement vs HierarchicalTree.
        static DMesh3 MakeRibbedCross()
        {
            var b1 = MakeBox(new Vector3d(-2, -0.5, 0), new Vector3d(2, 0.5, 1));
            var b2 = MakeBox(new Vector3d(-0.5, -2, 0), new Vector3d(0.5, 2, 1));
            var b3 = MakeBox(new Vector3d(-1.5, -0.5, 1), new Vector3d(1.5, 0.5, 2));
            var b4 = MakeBox(new Vector3d(-0.5, -1.5, 1), new Vector3d(0.5, 1.5, 2));
            var op = new ExactMeshBoolean(new[] { b1, b2, b3, b4 }, ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            Assert.True(op.Compute(), op.Error);
            return op.Result;
        }

        static DMesh3 TransformMesh(DMesh3 src, Similarity s)
        {
            var dst = new DMesh3(src, false, MeshComponents.None);
            foreach (int vid in dst.VertexIndices())
                dst.SetVertex(vid, s.Apply(dst.GetVertex(vid)));
            return dst;
        }

        static DMesh3 PermuteMesh(DMesh3 src, int seed)
        {
            var rng = new Random(seed);
            var vids = new List<int>(src.VertexIndices());
            var tids = new List<int>(src.TriangleIndices());
            for (int i = vids.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                int t = vids[i]; vids[i] = vids[j]; vids[j] = t;
            }
            for (int i = tids.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                int t = tids[i]; tids[i] = tids[j]; tids[j] = t;
            }
            var map = new Dictionary<int, int>();
            var dst = new DMesh3();
            foreach (int vid in vids)
                map[vid] = dst.AppendVertex(src.GetVertex(vid));
            foreach (int tid in tids) {
                Index3i f = src.GetTriangle(tid);
                int rot = rng.Next(3);
                if (rot == 1) f = new Index3i(f.b, f.c, f.a);
                else if (rot == 2) f = new Index3i(f.c, f.a, f.b);
                dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
            }
            return dst;
        }

        // ============================================================
        // Independent Oracles (zero shared code with ExactMeshMinkowskiSum)
        // ============================================================

        static void AssertCleanWatertightManifold(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, "result mesh is empty");
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                Assert.True(!double.IsNaN(v.x) && !double.IsInfinity(v.x)
                         && !double.IsNaN(v.y) && !double.IsInfinity(v.y)
                         && !double.IsNaN(v.z) && !double.IsInfinity(v.z),
                    $"non-finite vertex {vid}: {v}");
            }
            string reason = MeshRobustRepair.NotCleanReason(mesh, true);
            Assert.True(reason.Length == 0, $"result mesh not clean: {reason}");
        }

        // Exact rational mixed-volume oracle for convex polyhedron S ⊕ [0, a]^3:
        //   V(S ⊕ [0,a]^3) = V(S) + a*(A_yz + A_xz + A_xy) + a^2*(w_x + w_y + w_z) + a^3
        // Computed directly from S's double vertices via ExactPoint3.Decompose.
        static ExactRational ExactMixedVolumeWithCube(DMesh3 s, double a)
        {
            int eMin = int.MaxValue;
            ExactPoint3.Decompose(a, out BigInteger am, out int ae);
            if (!am.IsZero && ae < eMin) eMin = ae;
            foreach (int vid in s.VertexIndices()) {
                Vector3d p = s.GetVertex(vid);
                ExactPoint3.Decompose(p.x, out BigInteger mx, out int ex); if (!mx.IsZero && ex < eMin) eMin = ex;
                ExactPoint3.Decompose(p.y, out BigInteger my, out int ey); if (!my.IsZero && ey < eMin) eMin = ey;
                ExactPoint3.Decompose(p.z, out BigInteger mz, out int ez); if (!mz.IsZero && ez < eMin) eMin = ez;
            }
            BigInteger ToG(double x) {
                ExactPoint3.Decompose(x, out BigInteger m, out int e);
                return m.IsZero ? BigInteger.Zero : (m << (e - eMin));
            }

            BigInteger aG = ToG(a);
            BigInteger minX = 0, minY = 0, minZ = 0, maxX = 0, maxY = 0, maxZ = 0;
            bool first = true;
            var gv = new Dictionary<int, (BigInteger x, BigInteger y, BigInteger z)>();
            foreach (int vid in s.VertexIndices()) {
                Vector3d p = s.GetVertex(vid);
                var q = (ToG(p.x), ToG(p.y), ToG(p.z));
                gv[vid] = q;
                if (first) { minX = maxX = q.Item1; minY = maxY = q.Item2; minZ = maxZ = q.Item3; first = false; }
                else {
                    if (q.Item1 < minX) minX = q.Item1; if (q.Item1 > maxX) maxX = q.Item1;
                    if (q.Item2 < minY) minY = q.Item2; if (q.Item2 > maxY) maxY = q.Item2;
                    if (q.Item3 < minZ) minZ = q.Item3; if (q.Item3 > maxZ) maxZ = q.Item3;
                }
            }
            var o = gv[s.GetTriangle(0).a];
            BigInteger v6 = 0, sumAbsCx = 0, sumAbsCy = 0, sumAbsCz = 0;
            foreach (int tid in s.TriangleIndices()) {
                Index3i f = s.GetTriangle(tid);
                var pa = gv[f.a]; var pb = gv[f.b]; var pc = gv[f.c];
                BigInteger bx = pb.x - pa.x, by = pb.y - pa.y, bz = pb.z - pa.z;
                BigInteger cx = pc.x - pa.x, cy = pc.y - pa.y, cz = pc.z - pa.z;
                BigInteger nx = by * cz - bz * cy;
                BigInteger ny = bz * cx - bx * cz;
                BigInteger nz = bx * cy - by * cx;
                sumAbsCx += BigInteger.Abs(nx);
                sumAbsCy += BigInteger.Abs(ny);
                sumAbsCz += BigInteger.Abs(nz);
                v6 += ExactPoint3.Det3(
                    pa.x - o.x, pa.y - o.y, pa.z - o.z,
                    pb.x - o.x, pb.y - o.y, pb.z - o.z,
                    pc.x - o.x, pc.y - o.y, pc.z - o.z);
            }
            // V(S) = v6/6; A_yz = sumAbsCx/4; w_x = maxX - minX. Multiply all terms to common denominator 12.
            BigInteger wx = maxX - minX, wy = maxY - minY, wz = maxZ - minZ;
            BigInteger num12 = 2 * v6
                             + 3 * aG * (sumAbsCx + sumAbsCy + sumAbsCz)
                             + 12 * aG * aG * (wx + wy + wz)
                             + 12 * aG * aG * aG;
            int shift = 3 * eMin;
            if (shift >= 0)
                return ExactRational.Create(num12 << shift, 12);
            return ExactRational.Create(num12, new BigInteger(12) << (-shift));
        }

        static List<Vector3d> BuildTestDirections()
        {
            var dirs = new List<Vector3d>(64);
            // 6 axes
            dirs.Add(Vector3d.AxisX); dirs.Add(-Vector3d.AxisX);
            dirs.Add(Vector3d.AxisY); dirs.Add(-Vector3d.AxisY);
            dirs.Add(Vector3d.AxisZ); dirs.Add(-Vector3d.AxisZ);
            // 12 edge diagonals
            for (int sx = -1; sx <= 1; sx += 2)
                for (int sy = -1; sy <= 1; sy += 2) {
                    dirs.Add(new Vector3d(sx, sy, 0).Normalized);
                    dirs.Add(new Vector3d(sx, 0, sy).Normalized);
                    dirs.Add(new Vector3d(0, sx, sy).Normalized);
                }
            // 8 corner diagonals
            for (int sx = -1; sx <= 1; sx += 2)
                for (int sy = -1; sy <= 1; sy += 2)
                    for (int sz = -1; sz <= 1; sz += 2)
                        dirs.Add(new Vector3d(sx, sy, sz).Normalized);
            // 38 Fibonacci sphere directions (total = 64)
            int fibCount = 38;
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < fibCount; ++i) {
                double y = 1.0 - (2.0 * i + 1.0) / fibCount;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                dirs.Add(new Vector3d(Math.Cos(theta) * r, y, Math.Sin(theta) * r).Normalized);
            }
            return dirs;
        }

        static double Support(DMesh3 m, Vector3d u)
        {
            double best = double.NegativeInfinity;
            foreach (int vid in m.VertexIndices()) {
                double d = u.Dot(m.GetVertex(vid));
                if (d > best) best = d;
            }
            return best;
        }

        static void VerifySupportFunctionOracle(DMesh3 a, DMesh3 b, DMesh3 result, double tol)
        {
            foreach (Vector3d u in BuildTestDirections()) {
                double ha = Support(a, u);
                double hb = Support(b, u);
                double hr = Support(result, u);
                double err = Math.Abs(hr - (ha + hb));
                Assert.True(err <= tol, $"support mismatch along {u}: h(R)={hr}, h(A)+h(B)={ha + hb}, err={err}, tol={tol}");
            }
        }

        static void VerifyExactIntegerSupportOnPath1(DMesh3 a, DMesh3 b, ExactPoint3[] exactResultVerts)
        {
            int[] coords = { -1, 0, 1, 2, -2, 3 };
            for (int i = 0; i < 64; ++i) {
                int ux = coords[i % coords.Length];
                int uy = coords[(i / 6 + 1) % coords.Length];
                int uz = coords[(i / 36 + 2) % coords.Length];
                if (ux == 0 && uy == 0 && uz == 0) ux = 1;
                Vector3d u = new Vector3d(ux, uy, uz);

                ExactRational MaxDotMesh(DMesh3 m)
                {
                    ExactRational best = ExactRational.Zero;
                    bool first = true;
                    foreach (int vid in m.VertexIndices()) {
                        Vector3d v = m.GetVertex(vid);
                        ExactRational s = RatFromDouble(v.x) * ExactRational.FromInteger(ux)
                                        + RatFromDouble(v.y) * ExactRational.FromInteger(uy)
                                        + RatFromDouble(v.z) * ExactRational.FromInteger(uz);
                        if (first || s.CompareTo(best) > 0) { best = s; first = false; }
                    }
                    return best;
                }

                ExactRational bestR = ExactRational.Zero;
                for (int vi = 0; vi < exactResultVerts.Length; ++vi) {
                    ExactPoint3 p = exactResultVerts[vi];
                    BigInteger num = p.X * ux + p.Y * uy + p.Z * uz;
                    ExactRational s = ExactRational.Create(num, p.W);
                    if (vi == 0 || s.CompareTo(bestR) > 0) bestR = s;
                }
                ExactRational expected = MaxDotMesh(a) + MaxDotMesh(b);
                Assert.True(bestR.Equals(expected),
                    $"exact integer support mismatch along ({ux},{uy},{uz}): {bestR.Num}/{bestR.Den} vs {expected.Num}/{expected.Den}");
            }
        }

        static ExactRational RatFromDouble(double x)
        {
            ExactPoint3.Decompose(x, out BigInteger m, out int e);
            if (m.IsZero) return ExactRational.Zero;
            if (e >= 0) return ExactRational.FromInteger(m << e);
            return ExactRational.Create(m, BigInteger.One << (-e));
        }

        // Independent membership oracle: x ∈ solid ⊕ convexTool iff (x - convexTool) ∩ solid ≠ ∅.
        static void VerifySampledMembershipOracle(
            DMesh3 solid,
            DMesh3 convexTool,
            DMesh3 result,
            double skipBand,
            int seed,
            int randomCount,
            params Vector3d[] explicitProbes)
        {
            var solidTree = new DMeshAABBTree3(solid, true);
            var toolTree = new DMeshAABBTree3(convexTool, true);
            var resTree = new DMeshAABBTree3(result, true);

            // One representative vertex per connected component of solid catches full containment inside (x - tool).
            var comps = new MeshConnectedComponents(solid);
            comps.FindConnectedT();
            var solidCompVerts = new List<Vector3d>();
            foreach (var c in comps.Components) {
                Index3i f = solid.GetTriangle(c.Indices[0]);
                solidCompVerts.Add(solid.GetVertex(f.a));
            }
            Vector3d toolSample = Vector3d.Zero;
            foreach (int vid in convexTool.VertexIndices()) {
                toolSample = convexTool.GetVertex(vid);
                break;
            }

            var samples = new List<Vector3d>();
            if (explicitProbes != null)
                samples.AddRange(explicitProbes);

            // Random points inside padded result bounding box.
            AxisAlignedBox3d rb = result.GetBounds();
            Vector3d pad = 0.1 * rb.Diagonal;
            var rng = new Random(seed);
            for (int i = 0; i < randomCount; ++i) {
                samples.Add(new Vector3d(
                    rb.Min.x - pad.x + rng.NextDouble() * (rb.Width + 2 * pad.x),
                    rb.Min.y - pad.y + rng.NextDouble() * (rb.Height + 2 * pad.y),
                    rb.Min.z - pad.z + rng.NextDouble() * (rb.Depth + 2 * pad.z)));
            }

            // Targeted inward/outward boundary offsets (catches thin pockets and missing slabs).
            var tids = new List<int>(result.TriangleIndices());
            double offsetDist = Math.Max(skipBand * 4.0, rb.Diagonal.Length * 0.01);
            int step = Math.Max(1, tids.Count / 20);
            for (int i = 0; i < tids.Count; i += step) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                result.GetTriVertices(tids[i], ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                if (n.LengthSquared == 0) continue;
                n.Normalize();
                Vector3d cen = (a + b + c) / 3.0;
                samples.Add(cen + offsetDist * n);
                samples.Add(cen - offsetDist * n);
            }

            int checkedCount = 0;
            for (int i = 0; i < samples.Count; ++i) {
                Vector3d x = samples[i];
                resTree.FindNearestTriangle(x, out double d2);
                if (Math.Sqrt(d2) <= skipBand)
                    continue;
                checkedCount++;

                bool inResult = resTree.IsInside(x);
                bool intersects = solidTree.TestIntersection(toolTree, v => x - v);
                if (!intersects) {
                    if (solidTree.IsInside(x - toolSample)) {
                        intersects = true;
                    } else {
                        for (int ci = 0; ci < solidCompVerts.Count; ++ci) {
                            if (toolTree.IsInside(x - solidCompVerts[ci])) {
                                intersects = true;
                                break;
                            }
                        }
                    }
                }
                Assert.True(inResult == intersects,
                    $"membership oracle mismatch at {x}: inResult={inResult}, (x-B)∩A={intersects}, dist={Math.Sqrt(d2)}");
            }
            Assert.True(checkedCount >= 20, $"too few non-skipped membership samples: {checkedCount}");
        }

        static double BoundingDriftTolerance(ExactMeshMinkowskiSum op)
        {
            double area = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).y;
            double maxAbs = 0.0;
            foreach (int vid in op.Result.VertexIndices()) {
                Vector3d v = op.Result.GetVertex(vid);
                maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))));
            }
            double ulp = Math.Max(maxAbs, 1.0) * 2.220446049250313e-16;
            return area * Math.Max(op.MaxRoundingDrift, 4.0 * ulp) + 1e-12 * op.ExactVolume;
        }

        // ============================================================
        // Tests
        // ============================================================

        [Fact]
        public void CubePlusCube_ExactVolumeAndMinimalTopology()
        {
            DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 b = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            var op = new ExactMeshMinkowskiSum(a, b);

            Assert.True(op.Compute(), op.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, op.ExecutionPath);
            Assert.True(op.RoundingClean);
            Assert.True(op.ExactInputsToUnion);
            Assert.True(op.HasSingleExactVolume);
            Assert.Equal(new BigInteger(8), op.ExactVolumeNumerator);
            Assert.Equal(BigInteger.One, op.ExactVolumeDenominator);
            Assert.Equal(8.0, op.RoundedVolume);
            Assert.Equal(0.0, op.RoundingVolumeDifference);
            Assert.Equal(8, op.Result.VertexCount);
            Assert.Equal(12, op.Result.TriangleCount);
            AssertCleanWatertightManifold(op.Result);
            VerifyExactIntegerSupportOnPath1(a, b, op.ResultExactVertices);
            VerifySupportFunctionOracle(a, b, op.Result, 1e-12);
            VerifySampledMembershipOracle(a, b, op.Result, 1e-6, 101, 80,
                new Vector3d(1, 1, 1), new Vector3d(1.9, 1.9, 1.9), new Vector3d(2.2, 1, 1));

            // Asymmetric shifted boxes: [1,4]x[-2,1]x[0,2] ⊕ [-1,1]x[0,3]x[2,5] => size 5 x 6 x 5, volume 150.
            DMesh3 c = MakeBox(new Vector3d(1, -2, 0), new Vector3d(4, 1, 2));
            DMesh3 d = MakeBox(new Vector3d(-1, 0, 2), new Vector3d(1, 3, 5));
            var op2 = new ExactMeshMinkowskiSum(c, d);
            Assert.True(op2.Compute(), op2.Error);
            Assert.Equal(new BigInteger(150), op2.ExactVolumeNumerator);
            Assert.Equal(BigInteger.One, op2.ExactVolumeDenominator);
            Assert.Equal(0.0, op2.RoundingVolumeDifference);
            Assert.Equal(8, op2.Result.VertexCount);
            Assert.Equal(12, op2.Result.TriangleCount);
            AssertCleanWatertightManifold(op2.Result);
            VerifyExactIntegerSupportOnPath1(c, d, op2.ResultExactVertices);
        }

        [Fact]
        public void SpherePlusCube_MatchesExactMixedVolumeAndConvergesToSteiner()
        {
            double r = 1.0, side = 0.5;
            DMesh3 cube = MakeBox(Vector3d.Zero, new Vector3d(side, side, side));
            double steiner = side * side * side
                           + 6.0 * side * side * r
                           + 3.0 * Math.PI * side * r * r
                           + (4.0 / 3.0) * Math.PI * r * r * r;

            double prevGap = double.PositiveInfinity;
            int[] subs = { 0, 1, 2 };
            foreach (int sub in subs) {
                DMesh3 sphere = MakeConvexIcosphere(r, sub);
                ExactRational expected = ExactMixedVolumeWithCube(sphere, side);

                var op = new ExactMeshMinkowskiSum(sphere, cube);
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, op.ExecutionPath);
                Assert.True(op.HasSingleExactVolume);
                Assert.True(op.ExactVolumeRational.Equals(expected),
                    $"sub={sub}: exact {op.ExactVolumeNumerator}/{op.ExactVolumeDenominator} != expected {expected.Num}/{expected.Den}");
                AssertCleanWatertightManifold(op.Result);
                Assert.True(op.RoundingVolumeDifference <= BoundingDriftTolerance(op),
                    $"sub={sub}: rounding diff {op.RoundingVolumeDifference} exceeds bound {BoundingDriftTolerance(op)}");

                double gap = steiner - op.ExactVolume;
                Assert.True(gap > 0 && gap < prevGap,
                    $"sub={sub}: Steiner gap {gap} did not decrease monotonically from below (prev={prevGap})");
                prevGap = gap;

                VerifySupportFunctionOracle(sphere, cube, op.Result, 1e-10);
                if (sub == 0)
                    VerifySampledMembershipOracle(sphere, cube, op.Result, 1e-4, 202, 80);
            }
        }

        [Fact]
        public void ConvexConvex_TetrahedronOctahedronAndSubdividedBox()
        {
            DMesh3 tetA = MakeTetrahedron(
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, 0, 1));
            DMesh3 tetB = MakeTetrahedron(
                new Vector3d(0, 0, 0), new Vector3d(0.5, 0.25, 0),
                new Vector3d(0, 0.5, 0.25), new Vector3d(0.25, 0, 0.5));
            var opTet = new ExactMeshMinkowskiSum(tetA, tetB);
            Assert.True(opTet.Compute(), opTet.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, opTet.ExecutionPath);
            AssertCleanWatertightManifold(opTet.Result);
            VerifyExactIntegerSupportOnPath1(tetA, tetB, opTet.ResultExactVertices);
            VerifySampledMembershipOracle(tetA, tetB, opTet.Result, 1e-5, 303, 80);

            DMesh3 oct = MakeOctahedron(1.0);
            DMesh3 cube = MakeBox(new Vector3d(-0.25, -0.25, -0.25), new Vector3d(0.25, 0.25, 0.25));
            var opOct = new ExactMeshMinkowskiSum(oct, cube);
            Assert.True(opOct.Compute(), opOct.Error);
            Assert.True(opOct.ExactVolumeRational.Equals(ExactMixedVolumeWithCube(oct, 0.5)));
            AssertCleanWatertightManifold(opOct.Result);
            VerifyExactIntegerSupportOnPath1(oct, cube, opOct.ResultExactVertices);

            // Subdivided flat-faced box verifies coplanar merge + collinear removal -> 8 verts / 12 tris.
            DMesh3 subBox = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 6
            }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(subBox, subBox.TriangleIndices(), subBox.GetVertex).x < 0)
                subBox.ReverseOrientation();
            var opSub = new ExactMeshMinkowskiSum(subBox, cube);
            Assert.True(opSub.Compute(), opSub.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, opSub.ExecutionPath);
            Assert.Equal(8, opSub.Result.VertexCount);
            Assert.Equal(12, opSub.Result.TriangleCount);
            Assert.Equal(ExactRational.Create(27, 8), opSub.ExactVolumeRational); // 1.5^3 = 27/8
            AssertCleanWatertightManifold(opSub.Result);
        }

        [Fact]
        public void LShapePlusCube_Path2b_ExactVolumeAndCommutativity()
        {
            DMesh3 lshape = MakeLShape();
            DMesh3 cube = MakeBox(new Vector3d(0, 0, 0), new Vector3d(0.25, 0.25, 0.25));
            // L ⊕ [0, 0.25]^3:
            //   XY footprint = [0, 2.25]x[0, 1.25] ∪ [0, 1.25]x[0, 2.25]
            //                = 2.25*1.25 + 1.25*2.25 - 1.25*1.25 = 4.0625 = 65/16
            //   Z height = 1.25 = 5/4
            //   Exact volume = 65/16 * 5/4 = 325/64 = 5.078125
            ExactRational expected = ExactRational.Create(325, 64);

            var opAB = new ExactMeshMinkowskiSum(lshape, cube) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(opAB.Compute(), opAB.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep, opAB.ExecutionPath);
            Assert.True(opAB.HasSingleExactVolume);
            Assert.True(opAB.ExactVolumeRational.Equals(expected),
                $"L⊕cube exact {opAB.ExactVolumeNumerator}/{opAB.ExactVolumeDenominator} != 325/64");
            Assert.True(opAB.Counts["patch_count"] < opAB.Counts["raw_triangles_g"]);
            Assert.True(opAB.RoundingVolumeDifference <= BoundingDriftTolerance(opAB));
            AssertCleanWatertightManifold(opAB.Result);
            VerifySupportFunctionOracle(lshape, cube, opAB.Result, 1e-10);
            VerifySampledMembershipOracle(lshape, cube, opAB.Result, 1e-5, 404, 100,
                new Vector3d(1.75, 1.75, 0.5),  // deep inside empty notch (outside!)
                new Vector3d(1.5, 1.5, 0.5),    // outside notch (x-B = [1.25,1.5]x[1.25,1.5], misses L)
                new Vector3d(0.5, 0.5, 0.5),    // deep inside L
                new Vector3d(2.1, 0.5, 0.5));   // inside swept +X slab

            // Commutativity: cube ⊕ L
            var opBA = new ExactMeshMinkowskiSum(cube, lshape) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(opBA.Compute(), opBA.Error);
            Assert.True(opBA.ExactVolumeRational.Equals(expected));
            AssertCleanWatertightManifold(opBA.Result);
        }

        [Fact]
        public void HollowBoxPlusSmallCube_PreservesAndShrinksInnerCavity()
        {
            DMesh3 hollow = MakeHollowBox(
                new Vector3d(0, 0, 0), new Vector3d(4, 4, 4),
                new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            DMesh3 cube = MakeBox(new Vector3d(-0.25, -0.25, -0.25), new Vector3d(0.25, 0.25, 0.25));
            // Outer = [-0.25, 4.25]^3 = 4.5^3 = 729/8; Inner cavity = [1.25, 2.75]^3 = 1.5^3 = 27/8.
            // Exact volume = (729 - 27) / 8 = 702 / 8 = 351 / 4 = 87.75.
            ExactRational expected = ExactRational.Create(351, 4);

            var op = new ExactMeshMinkowskiSum(hollow, cube) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep, op.ExecutionPath);
            Assert.True(op.HasSingleExactVolume);
            Assert.True(op.ExactVolumeRational.Equals(expected),
                $"hollow⊕cube exact {op.ExactVolumeNumerator}/{op.ExactVolumeDenominator} != 351/4");
            AssertCleanWatertightManifold(op.Result);
            VerifySupportFunctionOracle(hollow, cube, op.Result, 1e-10);
            VerifySampledMembershipOracle(hollow, cube, op.Result, 1e-5, 505, 80,
                new Vector3d(2, 2, 2),      // cavity center (outside!)
                new Vector3d(1.1, 2, 2),    // inside thickened cavity wall (inside!)
                new Vector3d(4.1, 2, 2),    // inside expanded outer wall (inside!)
                new Vector3d(4.4, 2, 2));   // outside
        }

        [Fact]
        public void UnionModes_SingleArrangementAndHierarchicalTree_AgreeWithinBound()
        {
            DMesh3 cross = MakeRibbedCross();
            DMesh3 cube = MakeBox(new Vector3d(-0.125, -0.125, -0.125), new Vector3d(0.125, 0.125, 0.125));

            var single = new ExactMeshMinkowskiSum(cross, cube) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement
            };
            Assert.True(single.Compute(), single.Error);
            AssertCleanWatertightManifold(single.Result);
            Assert.True(single.HasSingleExactVolume);
            Assert.Equal(1, single.Counts["union_calls"]);

            foreach (int groupSize in new[] { 2, 8 }) {
                var tree = new ExactMeshMinkowskiSum(cross, cube) {
                    UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                    TreeGroupSize = groupSize
                };
                Assert.True(tree.Compute(), tree.Error);
                AssertCleanWatertightManifold(tree.Result);
                Assert.True(tree.Counts["union_calls"] > 1);
                Assert.False(tree.HasSingleExactVolume);
                double rel = Math.Abs(tree.RoundedVolume - single.ExactVolume) / single.ExactVolume;
                Assert.True(rel <= 1e-3, $"tree(g={groupSize}) vs single rel={rel} > 1e-3");
                VerifySupportFunctionOracle(cross, cube, tree.Result, 1e-4);
                VerifySampledMembershipOracle(cross, cube, tree.Result, 1e-4, 606 + groupSize, 60);
            }
        }

        [Fact]
        public void SimilarityAll_InvarianceAndPow2BitIdentity()
        {
            // Path 1: simplicial octahedron ⊕ tetrahedron stays strictly convex under all Similarity.All() frames.
            DMesh3 oct = MakeOctahedron(1.0);
            DMesh3 tool = MakeTetrahedron(
                new Vector3d(0, 0, 0), new Vector3d(0.25, 0, 0),
                new Vector3d(0, 0.25, 0), new Vector3d(0, 0, 0.25));
            var baseP1 = new ExactMeshMinkowskiSum(oct, tool);
            Assert.True(baseP1.Compute(), baseP1.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, baseP1.ExecutionPath);

            foreach (Similarity s in Similarity.All()) {
                var op = new ExactMeshMinkowskiSum(TransformMesh(oct, s), TransformMesh(tool, s));
                Assert.True(op.Compute(), $"{s.Name}: {op.Error}");
                Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, op.ExecutionPath);
                AssertCleanWatertightManifold(op.Result);

                if (s.IsExact) {
                    // Bit-for-bit equality after inverse 2^k scaling.
                    Assert.Equal(baseP1.Counts["exact_orient3d_calls"], op.Counts["exact_orient3d_calls"]);
                    Assert.Equal(baseP1.Counts["bigint_orient3d_calls"], op.Counts["bigint_orient3d_calls"]);
                    Assert.Equal(baseP1.Result.VertexCount, op.Result.VertexCount);
                    Assert.Equal(baseP1.Result.TriangleCount, op.Result.TriangleCount);
                    double invScale = 1.0 / s.Scale;
                    foreach (int vid in baseP1.Result.VertexIndices()) {
                        Vector3d vb = baseP1.Result.GetVertex(vid);
                        Vector3d vs = op.Result.GetVertex(vid) * invScale;
                        Assert.Equal(BitConverter.DoubleToInt64Bits(vb.x), BitConverter.DoubleToInt64Bits(vs.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(vb.y), BitConverter.DoubleToInt64Bits(vs.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(vb.z), BitConverter.DoubleToInt64Bits(vs.z));
                    }
                    foreach (int tid in baseP1.Result.TriangleIndices())
                        Assert.Equal(baseP1.Result.GetTriangle(tid), op.Result.GetTriangle(tid));

                    // Exact rational volume scales by s^3.
                    double s3 = s.Scale * s.Scale * s.Scale;
                    ExactRational expectedVol = baseP1.ExactVolumeRational * RatFromDouble(s3);
                    Assert.True(op.ExactVolumeRational.Equals(expectedVol), $"{s.Name}: exact volume scaling mismatch");
                } else {
                    double s3 = s.Scale * s.Scale * s.Scale;
                    double rel = Math.Abs(op.RoundedVolume - baseP1.RoundedVolume * s3) / (baseP1.RoundedVolume * s3);
                    Assert.True(rel <= 1e-4, $"{s.Name}: Path 1 volume rel diff {rel}");
                }
            }

            // Path 2b: L-shape ⊕ simplicial octahedron (SingleArrangement AND HierarchicalTree)
            DMesh3 lshape = MakeLShape();
            DMesh3 octTool = MakeOctahedron(0.25);
            foreach (var mode in new[] { ExactMeshMinkowskiSum.UnionModes.SingleArrangement, ExactMeshMinkowskiSum.UnionModes.HierarchicalTree }) {
                var baseP2 = new ExactMeshMinkowskiSum(lshape, octTool) { UnionMode = mode, TreeGroupSize = 4 };
                Assert.True(baseP2.Compute(), $"{mode}: {baseP2.Error}");

                foreach (Similarity s in Similarity.All()) {
                    var op = new ExactMeshMinkowskiSum(TransformMesh(lshape, s), TransformMesh(octTool, s)) {
                        UnionMode = mode,
                        TreeGroupSize = 4
                    };
                    Assert.True(op.Compute(), $"{mode} {s.Name}: {op.Error}");
                    AssertCleanWatertightManifold(op.Result);

                    if (s.IsExact) {
                        Assert.Equal(5L, op.Counts["patch_count"]);
                        Assert.Equal(baseP2.Counts["arrangement_pieces"], op.Counts["arrangement_pieces"]);
                        Assert.Equal(baseP2.Result.VertexCount, op.Result.VertexCount);
                        Assert.Equal(baseP2.Result.TriangleCount, op.Result.TriangleCount);
                        double invScale = 1.0 / s.Scale;
                        foreach (int vid in baseP2.Result.VertexIndices()) {
                            Vector3d vb = baseP2.Result.GetVertex(vid);
                            Vector3d vs = op.Result.GetVertex(vid) * invScale;
                            Assert.Equal(BitConverter.DoubleToInt64Bits(vb.x), BitConverter.DoubleToInt64Bits(vs.x));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(vb.y), BitConverter.DoubleToInt64Bits(vs.y));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(vb.z), BitConverter.DoubleToInt64Bits(vs.z));
                        }
                        foreach (int tid in baseP2.Result.TriangleIndices())
                            Assert.Equal(baseP2.Result.GetTriangle(tid), op.Result.GetTriangle(tid));
                        double s3 = s.Scale * s.Scale * s.Scale;
                        ExactRational expectedVol = baseP2.ExactVolumeRational * RatFromDouble(s3);
                        Assert.True(op.ExactVolumeRational.Equals(expectedVol), $"{mode} {s.Name}: Path 2b exact volume scaling mismatch");
                    } else {
                        double s3 = s.Scale * s.Scale * s.Scale;
                        double rel = Math.Abs(op.RoundedVolume - baseP2.RoundedVolume * s3) / (baseP2.RoundedVolume * s3);
                        Assert.True(rel <= 1e-3, $"{mode} {s.Name}: Path 2b volume rel diff {rel}");
                    }
                }
            }
        }

        [Fact]
        public void Reuse_Determinism_AndPermutationInvariance()
        {
            DMesh3 lshape = MakeLShape();
            DMesh3 cube = MakeBox(new Vector3d(0, 0, 0), new Vector3d(0.25, 0.25, 0.25));
            var op = new ExactMeshMinkowskiSum(lshape, cube) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(5L, op.Counts["patch_count"]);
            DMesh3 r1 = new DMesh3(op.Result, false, MeshComponents.None);
            ExactRational ev1 = op.ExactVolumeRational;
            ExactRational rv1 = op.RoundedVolumeRational;

            // Compute twice on same instance -> bit-identical.
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(ev1, op.ExactVolumeRational);
            Assert.Equal(rv1, op.RoundedVolumeRational);
            Assert.Equal(r1.VertexCount, op.Result.VertexCount);
            Assert.Equal(r1.TriangleCount, op.Result.TriangleCount);
            foreach (int vid in r1.VertexIndices()) {
                Vector3d a = r1.GetVertex(vid), b = op.Result.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
            }

            // Vertex/triangle permutation invariance on Path 1 (bit-identical mesh).
            DMesh3 oct = MakeOctahedron(1.0);
            var opP1 = new ExactMeshMinkowskiSum(oct, cube);
            Assert.True(opP1.Compute(), opP1.Error);
            var opP1Perm = new ExactMeshMinkowskiSum(PermuteMesh(oct, 42), PermuteMesh(cube, 99));
            Assert.True(opP1Perm.Compute(), opP1Perm.Error);
            Assert.Equal(opP1.Counts["exact_orient3d_calls"], opP1Perm.Counts["exact_orient3d_calls"]);
            Assert.Equal(opP1.Counts["bigint_orient3d_calls"], opP1Perm.Counts["bigint_orient3d_calls"]);
            Assert.Equal(opP1.Result.VertexCount, opP1Perm.Result.VertexCount);
            Assert.Equal(opP1.Result.TriangleCount, opP1Perm.Result.TriangleCount);
            foreach (int vid in opP1.Result.VertexIndices())
                Assert.Equal(opP1.Result.GetVertex(vid), opP1Perm.Result.GetVertex(vid));
            foreach (int tid in opP1.Result.TriangleIndices())
                Assert.Equal(opP1.Result.GetTriangle(tid), opP1Perm.Result.GetTriangle(tid));

            // Permutation invariance on Path 2b (identical exact volume, patch count, and clean output).
            var opPerm = new ExactMeshMinkowskiSum(PermuteMesh(lshape, 7), PermuteMesh(cube, 13)) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement
            };
            Assert.True(opPerm.Compute(), opPerm.Error);
            Assert.Equal(5L, opPerm.Counts["patch_count"]);
            Assert.Equal(ev1, opPerm.ExactVolumeRational);
            AssertCleanWatertightManifold(opPerm.Result);
        }

        [Fact]
        public void PreVsPostRoundingVolumeSeparation_BoundedDrift()
        {
            // Mixed-exponent sum where exact summed coordinates require > 53 bits in double:
            // Box [1, 2]^3 ⊕ tiny rotated tetrahedron at scale 2^-60 forces double rounding of exact sum vertices.
            DMesh3 box = MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            double eps = ExactPoint3.ScaleB(1.0, -56);
            DMesh3 tinyTet = MakeTetrahedron(
                new Vector3d(0, 0, 0),
                new Vector3d(eps * 3.0, 0, 0),
                new Vector3d(0, eps * 5.0, 0),
                new Vector3d(0, 0, eps * 7.0));

            var op = new ExactMeshMinkowskiSum(box, tinyTet);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, op.ExecutionPath);
            Assert.True(op.HasSingleExactVolume);
            Assert.False(op.ExactInputsToUnion);
            Assert.True(op.MaxInputSumRoundingError > 0.0);
            Assert.False(op.ExactVolumeRational.Equals(op.RoundedVolumeRational),
                "expected pre-rounding exact volume and post-rounding volume to differ on mixed-exponent >53-bit sum");
            Assert.True(op.RoundingVolumeDifference > 0.0);
            Assert.True(op.RoundingVolumeDifference <= BoundingDriftTolerance(op),
                $"diff {op.RoundingVolumeDifference} > bound {BoundingDriftTolerance(op)}");
            AssertCleanWatertightManifold(op.Result);

            // Also verify rotated Path 2b L-shape ⊕ simplicial octahedron separates pre/post-rounding volumes cleanly.
            DMesh3 lRot = TransformMesh(MakeLShape(), Similarity.Rotated);
            DMesh3 oRot = TransformMesh(MakeOctahedron(0.2), Similarity.Rotated);
            var opRot = new ExactMeshMinkowskiSum(lRot, oRot) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(opRot.Compute(), opRot.Error);
            Assert.False(opRot.ExactVolumeRational.Equals(opRot.RoundedVolumeRational),
                "expected Path 2b non-dyadic arrangement vertices to separate ExactVolume from RoundedVolume");
            Assert.True(opRot.RoundingVolumeDifference > 0.0);
            Assert.True(opRot.RoundingVolumeDifference <= BoundingDriftTolerance(opRot));
            Assert.True(opRot.RoundingVolumeRelativeDifference <= 1e-3);
            AssertCleanWatertightManifold(opRot.Result);
        }

        [Fact]
        public void RefusalsAndEdgeCases()
        {
            DMesh3 cube = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            DMesh3 lshape = MakeLShape();

            // Null / empty
            var opNull = new ExactMeshMinkowskiSum(null, cube);
            Assert.False(opNull.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput, opNull.Status);

            var opEmpty = new ExactMeshMinkowskiSum(new DMesh3(), cube);
            Assert.False(opEmpty.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput, opEmpty.Status);

            // Non-finite vertex (even unused)
            var bad = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            bad.AppendVertex(new Vector3d(double.NaN, 0, 0));
            var opNan = new ExactMeshMinkowskiSum(bad, cube);
            Assert.False(opNan.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput, opNan.Status);

            // Unused finite far vertex must not distort bounds or result.
            var farUnused = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            farUnused.AppendVertex(new Vector3d(1e20, 1e20, 1e20));
            var opFar = new ExactMeshMinkowskiSum(farUnused, cube);
            Assert.True(opFar.Compute(), opFar.Error);
            Assert.Equal(new BigInteger(8), opFar.ExactVolumeNumerator);
            Assert.Equal(BigInteger.One, opFar.ExactVolumeDenominator);

            // Open box -> OpenInput
            var openBox = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            openBox.RemoveTriangle(0);
            var opOpen = new ExactMeshMinkowskiSum(openBox, cube);
            Assert.False(opOpen.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.OpenInput, opOpen.Status);

            // Inconsistent orientation (one flipped triangle on closed box) -> InconsistentOrientation
            var flippedOne = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            flippedOne.ReverseTriOrientation(0);
            var opInc = new ExactMeshMinkowskiSum(flippedOne, cube);
            Assert.False(opInc.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation, opInc.Status);

            // Consistently inverted box (negative volume) -> InconsistentOrientation
            var inverted = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            inverted.ReverseOrientation();
            var opInv = new ExactMeshMinkowskiSum(inverted, cube);
            Assert.False(opInv.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation, opInv.Status);

            // Two non-convex L-shapes -> NonConvexOperands
            var opNC = new ExactMeshMinkowskiSum(lshape, lshape);
            Assert.False(opNC.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.NonConvexOperands, opNC.Status);

            // Exact boundary budget tests and shipped defaults pin.
            var defaults = new ExactMeshMinkowskiSum(cube, cube);
            Assert.Equal(ExactMeshMinkowskiSum.UnionModes.Auto, defaults.UnionMode);
            Assert.Equal(4, defaults.TreeGroupSize);
            Assert.True(defaults.JoinConvexPatches);
            Assert.Equal(32, defaults.SingleArrangementPatchLimit);
            Assert.Equal(2000000, defaults.MaxConvexPointPairs);
            Assert.Equal(6000, defaults.MaxPatchHulls);
            Assert.Equal(4000000L, defaults.MaxArrangementPieces);
            Assert.True(defaults.SafeRounding);
            Assert.False(defaults.StrictRounding);
            Assert.Equal(1e-5, defaults.RoundingMaxDisplacement);

            var opPairOk = new ExactMeshMinkowskiSum(cube, cube) { MaxConvexPointPairs = 64 };
            Assert.True(opPairOk.Compute(), opPairOk.Error);
            var opPairFail = new ExactMeshMinkowskiSum(cube, cube) { MaxConvexPointPairs = 63 };
            Assert.False(opPairFail.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opPairFail.Status);

            var opPatchOk = new ExactMeshMinkowskiSum(lshape, cube) { JoinConvexPatches = false, MaxPatchHulls = 10 };
            Assert.True(opPatchOk.Compute(), opPatchOk.Error);
            Assert.Equal(10L, opPatchOk.Counts["patch_count"]);
            var opPatchFail = new ExactMeshMinkowskiSum(lshape, cube) { JoinConvexPatches = false, MaxPatchHulls = 9 };
            Assert.False(opPatchFail.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opPatchFail.Status);

            // Pre-cancelled token -> Cancelled
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                var opCancel = new ExactMeshMinkowskiSum(cube, cube) { Cancellation = cts.Token };
                Assert.False(opCancel.Compute());
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Cancelled, opCancel.Status);
            }

            // Disconnected pair of convex boxes must NOT be treated as convex.
            var twoBoxes = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            MeshEditor.Append(twoBoxes, MakeBox(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
            var opTwoNonConvex = new ExactMeshMinkowskiSum(twoBoxes, lshape);
            Assert.False(opTwoNonConvex.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.NonConvexOperands, opTwoNonConvex.Status);

            // Double-wrapped unit cube with edge-midpoint subdivision on shell 2: zero shared edges or triangles,
            // every face plane lies in hull.PlaneKeys, zero reflex dihedrals, vol6 == 2 * hull.vol6.
            // Kills the vol6 equality check in IsExactlyConvex independently of PlaneKeys.
            DMesh3 doubleWrapped = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            DMesh3 subShell = MakeSubdividedCubeShell(Vector3d.Zero, new Vector3d(1, 1, 1));
            MeshEditor.Append(doubleWrapped, subShell);
            var opDoubleWrap = new ExactMeshMinkowskiSum(doubleWrapped, lshape);
            Assert.False(opDoubleWrap.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.NonConvexOperands, opDoubleWrap.Status);

            // Hollow box (outer convex shell + inward cavity shell) must NOT be treated as convex.
            var hollow = MakeHollowBox(Vector3d.Zero, new Vector3d(4, 4, 4), new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            var opHollowL = new ExactMeshMinkowskiSum(hollow, lshape);
            Assert.False(opHollowL.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.NonConvexOperands, opHollowL.Status);

            // Dyadic 1-ulp inward-bent cube (platform-independent, no trig) must be rejected by exact zero-tolerance convexity.
            var bentCube = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            foreach (int vid in bentCube.VertexIndices()) {
                Vector3d p = bentCube.GetVertex(vid);
                if (p.x == 1.0 && p.y == 1.0 && p.z == 1.0) {
                    bentCube.SetVertex(vid, new Vector3d(1.0 - ExactPoint3.ScaleB(1.0, -52), 1.0, 1.0));
                    break;
                }
            }
            var opBent = new ExactMeshMinkowskiSum(lshape, bentCube);
            Assert.False(opBent.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.NonConvexOperands, opBent.Status);

            // Finite double overflow on sum -> InvalidInput (no ArgumentException from Decompose).
            DMesh3 huge = MakeBox(new Vector3d(1e308, 1e308, 1e308), new Vector3d(1.1e308, 1.1e308, 1.1e308));
            var opOverflow = new ExactMeshMinkowskiSum(huge, huge);
            Assert.False(opOverflow.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput, opOverflow.Status);
        }

        // Builds a closed [min, max] cube whose 12 edges are split at their midpoints and whose 6 faces are fanned
        // from each face center, so no edge or triangle overlaps an unsubdivided MakeBox(min, max).
        static DMesh3 MakeSubdividedCubeShell(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            var mid = (min + max) * 0.5;
            double[] xs = { min.x, mid.x, max.x };
            double[] ys = { min.y, mid.y, max.y };
            double[] zs = { min.z, mid.z, max.z };
            var v = new int[3, 3, 3];
            for (int ix = 0; ix < 3; ++ix) {
                for (int iy = 0; iy < 3; ++iy) {
                    for (int iz = 0; iz < 3; ++iz) {
                        if (ix == 1 && iy == 1 && iz == 1) continue;
                        v[ix, iy, iz] = m.AppendVertex(new Vector3d(xs[ix], ys[iy], zs[iz]));
                    }
                }
            }
            // -Z (iz=0), outward normal (0,0,-1) => CW in XY
            AddSubFace(m, v[1, 1, 0], v[0, 0, 0], v[0, 1, 0], v[0, 2, 0], v[1, 2, 0], v[2, 2, 0], v[2, 1, 0], v[2, 0, 0], v[1, 0, 0]);
            // +Z (iz=2), outward normal (0,0,+1) => CCW in XY
            AddSubFace(m, v[1, 1, 2], v[0, 0, 2], v[1, 0, 2], v[2, 0, 2], v[2, 1, 2], v[2, 2, 2], v[1, 2, 2], v[0, 2, 2], v[0, 1, 2]);
            // -Y (iy=0), outward normal (0,-1,0)
            AddSubFace(m, v[1, 0, 1], v[0, 0, 0], v[1, 0, 0], v[2, 0, 0], v[2, 0, 1], v[2, 0, 2], v[1, 0, 2], v[0, 0, 2], v[0, 0, 1]);
            // +Y (iy=2), outward normal (0,+1,0)
            AddSubFace(m, v[1, 2, 1], v[0, 2, 0], v[0, 2, 1], v[0, 2, 2], v[1, 2, 2], v[2, 2, 2], v[2, 2, 1], v[2, 2, 0], v[1, 2, 0]);
            // -X (ix=0), outward normal (-1,0,0)
            AddSubFace(m, v[0, 1, 1], v[0, 0, 0], v[0, 0, 1], v[0, 0, 2], v[0, 1, 2], v[0, 2, 2], v[0, 2, 1], v[0, 2, 0], v[0, 1, 0]);
            // +X (ix=2), outward normal (+1,0,0)
            AddSubFace(m, v[2, 1, 1], v[2, 0, 0], v[2, 1, 0], v[2, 2, 0], v[2, 2, 1], v[2, 2, 2], v[2, 1, 2], v[2, 0, 2], v[2, 0, 1]);
            return m;
        }

        static void AddSubFace(DMesh3 m, int c, int r0, int r1, int r2, int r3, int r4, int r5, int r6, int r7)
        {
            m.AppendTriangle(c, r0, r1);
            m.AppendTriangle(c, r1, r2);
            m.AppendTriangle(c, r2, r3);
            m.AppendTriangle(c, r3, r4);
            m.AppendTriangle(c, r4, r5);
            m.AppendTriangle(c, r5, r6);
            m.AppendTriangle(c, r6, r7);
            m.AppendTriangle(c, r7, r0);
        }

        [Fact]
        public void ExtremeMixedExponents_SwappedRoles_MidRunCancel_AndWorkSeries()
        {
            // Class 5: mixed extreme dyadic exponents (2^-200 ⊕ 2^200).
            double sLo = ExactPoint3.ScaleB(1.0, -200);
            double sHi = ExactPoint3.ScaleB(1.0, 200);
            DMesh3 tiny = MakeBox(Vector3d.Zero, new Vector3d(sLo, sLo, sLo));
            DMesh3 big = MakeBox(Vector3d.Zero, new Vector3d(sHi, sHi, sHi));
            var opExt = new ExactMeshMinkowskiSum(tiny, big);
            Assert.True(opExt.Compute(), opExt.Error);
            AssertCleanWatertightManifold(opExt.Result);
            BigInteger sideNum = (BigInteger.One << 400) + BigInteger.One;
            ExactRational expectedExt = ExactRational.Create(sideNum * sideNum * sideNum, BigInteger.One << 600);
            Assert.True(opExt.ExactVolumeRational.Equals(expectedExt), "mixed 2^-200/2^200 exact volume mismatch");

            // Class 7: swapped roles metadata matches caller's MeshA/MeshB.
            DMesh3 cube = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));
            DMesh3 lshape = MakeLShape();
            var opSwap = new ExactMeshMinkowskiSum(cube, lshape) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(opSwap.Compute(), opSwap.Error);
            Assert.Equal(1L, opSwap.Counts["input_a_convex"]);
            Assert.Equal(0L, opSwap.Counts["input_b_convex"]);
            Assert.Equal((long)cube.TriangleCount, opSwap.Counts["input_a_triangles"]);
            Assert.Equal((long)lshape.TriangleCount, opSwap.Counts["input_b_triangles"]);

            // Class 7: reuse instance across Path 2b -> failing OpenInput -> Path 1 matches fresh instance bit-for-bit.
            DMesh3 oct = MakeOctahedron(1.0);
            DMesh3 openBox = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            openBox.RemoveTriangle(0);
            var reused = new ExactMeshMinkowskiSum(lshape, cube);
            Assert.True(reused.Compute(), reused.Error);
            reused.MeshA = openBox;
            reused.MeshB = cube;
            Assert.False(reused.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.OpenInput, reused.Status);
            reused.MeshA = oct;
            reused.MeshB = cube;
            Assert.True(reused.Compute(), reused.Error);
            var fresh = new ExactMeshMinkowskiSum(oct, cube);
            Assert.True(fresh.Compute(), fresh.Error);
            Assert.Equal(fresh.ExecutionPath, reused.ExecutionPath);
            Assert.Equal(fresh.ExactVolumeRational, reused.ExactVolumeRational);
            Assert.Equal(fresh.RoundedVolumeRational, reused.RoundedVolumeRational);
            Assert.Equal(fresh.Result.VertexCount, reused.Result.VertexCount);
            foreach (int vid in fresh.Result.VertexIndices()) {
                Vector3d a = fresh.Result.GetVertex(vid), b = reused.Result.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
            }

            // Class 7: mid-run cancellation, right after the convexity check, and recovery on reuse.
            DMesh3 sph = new Sphere3Generator_NormalizedCube { Radius = 5, EdgeVertices = 40 }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(sph, sph.TriangleIndices(), sph.GetVertex).x < 0) sph.ReverseOrientation();
            DMesh3 unitCube = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            using (var cts = new CancellationTokenSource()) {
                reused.MeshA = sph;
                reused.MeshB = unitCube;
                reused.Cancellation = cts.Token;
                reused.PhaseNamesForTests = new CancelAtLap("convexity", cts);
                Assert.False(reused.Compute());
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Cancelled, reused.Status);
                Assert.Null(reused.Result);
                Assert.True(reused.PhaseMilliseconds.ContainsKey("convexity"));
                reused.PhaseNamesForTests = null;
            }
            reused.Cancellation = CancellationToken.None;
            reused.MeshA = unitCube;
            reused.MeshB = unitCube;
            Assert.True(reused.Compute(), reused.Error);
            Assert.Equal(new BigInteger(8), reused.ExactVolumeNumerator);
            Assert.Equal(BigInteger.One, reused.ExactVolumeDenominator);

            // Class 14: size-series predicate work counter on Path 1 icospheres (4x tris per subdivision).
            long prevWork = 0;
            foreach (int sub in new[] { 0, 1, 2 }) {
                DMesh3 ico = MakeConvexIcosphere(1.0, sub);
                var opWork = new ExactMeshMinkowskiSum(ico, cube);
                Assert.True(opWork.Compute(), opWork.Error);
                long work = opWork.Counts["exact_orient3d_calls"] + opWork.Counts["bigint_orient3d_calls"];
                Assert.True(work > 0, $"sub={sub}: expected positive predicate work count");
                if (prevWork > 0)
                    Assert.True(work <= prevWork * 16, $"sub={sub}: super-quadratic work growth {work} vs {prevWork}");
                prevWork = work;
            }
        }

        [Fact]
        public void ReviewFindings_RoundingModes_AutoCrossover_AndEdgeCases()
        {
            DMesh3 cube = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            DMesh3 smallCube = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));
            DMesh3 lshape = MakeLShape();

            // F4: Path 1 always populates rounding_edits == 0 when clean.
            var opP1 = new ExactMeshMinkowskiSum(cube, cube);
            Assert.True(opP1.Compute(), opP1.Error);
            Assert.True(opP1.Counts.ContainsKey("rounding_edits"));
            Assert.Equal(0L, opP1.Counts["rounding_edits"]);

            // F2: Path 2b SafeRounding=false on clean exact output must report RoundingClean=true.
            var opCleanNoRepair = new ExactMeshMinkowskiSum(lshape, smallCube) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement,
                SafeRounding = false,
                StrictRounding = false
            };
            Assert.True(opCleanNoRepair.Compute(), opCleanNoRepair.Error);
            Assert.True(opCleanNoRepair.RoundingClean);
            AssertCleanWatertightManifold(opCleanNoRepair.Result);

            // F2: Path 1 SafeRounding=false + StrictRounding=true rejects degenerate rounded output.
            DMesh3 box12 = MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            double eps = ExactPoint3.ScaleB(1.0, -56);
            DMesh3 tinyTet = MakeTetrahedron(
                Vector3d.Zero,
                new Vector3d(eps * 3.0, 0, 0),
                new Vector3d(0, eps * 5.0, 0),
                new Vector3d(0, 0, eps * 7.0));
            var opP1Strict = new ExactMeshMinkowskiSum(box12, tinyTet) {
                SafeRounding = false,
                StrictRounding = true
            };
            Assert.False(opP1Strict.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.RoundingNotClean, opP1Strict.Status);

            // F2: Path 2b SafeRounding=false + StrictRounding=true rejects unclean rounded output (non-dyadic tiny shift).
            var opP2Strict = new ExactMeshMinkowskiSum(lshape, tinyTet) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement,
                SafeRounding = false,
                StrictRounding = true
            };
            Assert.False(opP2Strict.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.RoundingNotClean, opP2Strict.Status);

            // F5: UnionModes.Auto crossover around SingleArrangementPatchLimit (32).
            var opAutoSmall = new ExactMeshMinkowskiSum(lshape, smallCube) { UnionMode = ExactMeshMinkowskiSum.UnionModes.Auto };
            Assert.True(opAutoSmall.Compute(), opAutoSmall.Error);
            Assert.Equal(0L, opAutoSmall.Counts["union_mode_tree"]);
            Assert.Equal(1L, opAutoSmall.Counts["union_calls"]);

            DMesh3 sphSmall = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(sphSmall, sphSmall.TriangleIndices(), sphSmall.GetVertex).x < 0)
                sphSmall.ReverseOrientation();
            var opAutoLarge = new ExactMeshMinkowskiSum(sphSmall, smallCube) { UnionMode = ExactMeshMinkowskiSum.UnionModes.Auto, JoinConvexPatches = false };
            Assert.True(opAutoLarge.Compute(), opAutoLarge.Error);
            Assert.True(opAutoLarge.Counts["patch_count"] > opAutoLarge.SingleArrangementPatchLimit);
            Assert.Equal(1L, opAutoLarge.Counts["union_mode_tree"]);
            AssertCleanWatertightManifold(opAutoLarge.Result);

            // F5: Path 2b MaxConvexPointPairs and MaxArrangementPieces budget forwarding.
            var opP2Pairs = new ExactMeshMinkowskiSum(lshape, smallCube) { MaxConvexPointPairs = 10 };
            Assert.False(opP2Pairs.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opP2Pairs.Status);

            var opPieces = new ExactMeshMinkowskiSum(lshape, smallCube) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement,
                MaxArrangementPieces = 1
            };
            Assert.False(opPieces.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opPieces.Status);

            // F5: zero-volume double-sided degenerate sheet -> InvalidInput.
            var sheet = new DMesh3();
            int s0 = sheet.AppendVertex(new Vector3d(0, 0, 0));
            int s1 = sheet.AppendVertex(new Vector3d(1, 0, 0));
            int s2 = sheet.AppendVertex(new Vector3d(0, 1, 0));
            sheet.AppendTriangle(s0, s1, s2);
            sheet.AppendTriangle(s0, s2, s1);
            var opSheet = new ExactMeshMinkowskiSum(sheet, cube);
            Assert.False(opSheet.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput, opSheet.Status);

            // F1: cancellation while checking a convex operand must return Cancelled, never throw OperationCanceledException.
            DMesh3 denseConvex = MakeConvexIcosphere(1.0, 3);
            using (var cts = new CancellationTokenSource()) {
                // cancelled after the convexity check: the hull of the vertex sums sees it
                var opCancel = new ExactMeshMinkowskiSum(denseConvex, cube) {
                    Cancellation = cts.Token,
                    PhaseNamesForTests = new CancelAtLap("convexity", cts)
                };
                Assert.False(opCancel.Compute());
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Cancelled, opCancel.Status);
                Assert.Null(opCancel.Result);
            }

            // M_drop_hull_cancel killer: ComputeGridHull must propagate HullStatus.Cancelled as OperationCanceledException,
            // never return null (which would misclassify a cancelled hull as InvalidInput or non-convex).
            var tetGrid = new[] {
                new ConvexHull3.ExactInt3(0, 0, 0),
                new ConvexHull3.ExactInt3(1, 0, 0),
                new ConvexHull3.ExactInt3(0, 1, 0),
                new ConvexHull3.ExactInt3(0, 0, 1)
            };
            var opPreCanceled = new ExactMeshMinkowskiSum(cube, cube) {
                Cancellation = new CancellationToken(canceled: true)
            };
            Assert.Throws<OperationCanceledException>(() => opPreCanceled.ComputeGridHull(tetGrid));

            // M8 killer: Exact53 guard in ExactOrient3d dihedral pre-check.
            // Bbox is [0,1]^3 (center (0.5,0.5,0.5), grid 2^-54): corners have |local| = 2^53 (BitLength 54 -> Exact53=false, Double=(0,0,0)),
            // while q0..q2 near 0.375 have |local| <= 2^51 (Exact53=true) and plane x+y+z = 1.125+e54 (center is strictly outside).
            double e54 = ExactPoint3.ScaleB(1.0, -54);
            DMesh3 wideConvex = ConvexHull3.Compute(new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, 0, 1),
                new Vector3d(0.375 + e54, 0.375, 0.375),
                new Vector3d(0.375, 0.375 + e54, 0.375),
                new Vector3d(0.375, 0.375, 0.375 + e54)
            });
            var opWide = new ExactMeshMinkowskiSum(wideConvex, wideConvex);
            Assert.True(opWide.Compute(), opWide.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, opWide.ExecutionPath);
            Assert.True(opWide.Counts["bigint_orient3d_calls"] > 0);
        }

        [Fact]
        public void ReviewMutantKillers_EDCF()
        {
            // Mutant E killer (drop candidate.PlaneKeys.Contains(key) in IsExactlyConvex):
            // Two overlapping boxes [0,2]x[0,2]x[0,1] and [1,3]x[1,3]x[0,1] appended into one DMesh3 without union.
            // Both have convex 90-degree edges and vol6(A) = 6*(4+4) = 48 == vol6(Hull(A)) = 6*8 = 48,
            // so ONLY the PlaneKeys boundary check rejects A as non-convex.
            DMesh3 overlapBoxes = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1));
            MeshEditor.Append(overlapBoxes, MakeBox(new Vector3d(1, 1, 0), new Vector3d(3, 3, 1)));
            DMesh3 toolQuarter = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));
            var opE = new ExactMeshMinkowskiSum(overlapBoxes, toolQuarter);
            Assert.True(opE.Compute(), opE.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep, opE.ExecutionPath);
            // Union xy-area = 2*(9/4)^2 - (5/4)^2 = 137/16; height = 5/4; exact vol = 685/64 = 10.703125
            // (mutant E takes Path 1 ConvexConvex and yields 765/64 = 11.953125).
            Assert.Equal(new BigInteger(685), opE.ExactVolumeNumerator);
            Assert.Equal(new BigInteger(64), opE.ExactVolumeDenominator);
            AssertCleanWatertightManifold(opE.Result);

            // Mutant D killer (Path 2b totalShift = centerG instead of centerG + centerC):
            // L-shape + shifted cube [3, 3.25]^3 must land at bounds [3, 5.25] x [3, 5.25] x [3, 4.25].
            DMesh3 lshape = MakeLShape();
            DMesh3 shiftedCube = MakeBox(new Vector3d(3, 3, 3), new Vector3d(3.25, 3.25, 3.25));
            var opD = new ExactMeshMinkowskiSum(lshape, shiftedCube);
            Assert.True(opD.Compute(), opD.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep, opD.ExecutionPath);
            AxisAlignedBox3d boundsD = opD.Result.CachedBounds;
            Assert.True((boundsD.Min - new Vector3d(3, 3, 3)).Length <= 1e-12, $"unexpected min {boundsD.Min}");
            Assert.True((boundsD.Max - new Vector3d(5.25, 5.25, 4.25)).Length <= 1e-12, $"unexpected max {boundsD.Max}");
            Assert.Equal(new BigInteger(325), opD.ExactVolumeNumerator);
            Assert.Equal(new BigInteger(64), opD.ExactVolumeDenominator);
            AssertCleanWatertightManifold(opD.Result);

            // Mutant C killer (drop c.a != c.b orientation check in PrepareOperand):
            // Unit cube with ONE z=0 triangle flipped keeps every undirected edge degree == 2 (passes OpenInput)
            // and signed vol6 > 0 (passes v6 <= 0), so only c.a != c.b catches the inconsistent orientation
            // before dispatch (pairing with lshape also prevents ExactMeshBoolean's root union from masking it).
            DMesh3 badCube = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            Index3i t0 = badCube.GetTriangle(0);
            badCube.RemoveTriangle(0);
            badCube.AppendTriangle(t0.a, t0.c, t0.b);
            var opC = new ExactMeshMinkowskiSum(badCube, MakeLShape());
            Assert.False(opC.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation, opC.Status);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.None, opC.ExecutionPath);
            Assert.Contains("has inconsistent triangle orientation", opC.Error);

            // Mutant F killer (RoundingVolumeRelativeDifference uses absolute diff instead of diff / |ExactVolume|):
            // Scale both rotated Path 2b operands by 16 so ExactVolume > 1000 while RoundingVolumeDifference > 0.
            DMesh3 lScaled = MakeLShape();
            MeshTransforms.Scale(lScaled, 16.0);
            DMesh3 lRot = TransformMesh(lScaled, Similarity.Rotated);
            DMesh3 oScaled = MakeOctahedron(0.2 * 16.0);
            DMesh3 oRot = TransformMesh(oScaled, Similarity.Rotated);
            var opF = new ExactMeshMinkowskiSum(lRot, oRot) { UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement };
            Assert.True(opF.Compute(), opF.Error);
            Assert.True(opF.ExactVolume > 1000.0, $"expected large volume, got {opF.ExactVolume}");
            Assert.True(opF.RoundingVolumeDifference > 0.0, "expected non-zero rounding volume difference");
            double expectedRel = opF.RoundingVolumeDifference / opF.ExactVolume;
            Assert.True(Math.Abs(opF.RoundingVolumeRelativeDifference - expectedRel) <= 1e-12 * Math.Max(1e-30, expectedRel),
                $"rel {opF.RoundingVolumeRelativeDifference} != diff/vol {expectedRel}");
            Assert.True(opF.RoundingVolumeRelativeDifference < 0.01 * opF.RoundingVolumeDifference,
                $"rel {opF.RoundingVolumeRelativeDifference} not scaled relative to diff {opF.RoundingVolumeDifference}");
            AssertCleanWatertightManifold(opF.Result);
        }

        [Fact]
        public void ReviewMutantKillers_N12_N13_N17_N22_Budget_AndNonManifold()
        {
            DMesh3 lshape = MakeLShape();
            DMesh3 toolQuarter = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));

            // N12 killer (drop uniqueList.Sort() in BuildGridMesh):
            // 10 vertex+triangle permutations of L-shape on Path 2b SingleArrangement must stay bit-identical.
            var opBase = new ExactMeshMinkowskiSum(lshape, toolQuarter) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement
            };
            Assert.True(opBase.Compute(), opBase.Error);
            for (int seed = 0; seed < 10; ++seed) {
                var opPerm = new ExactMeshMinkowskiSum(PermuteMesh(lshape, seed), toolQuarter) {
                    UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement
                };
                Assert.True(opPerm.Compute(), $"seed {seed}: {opPerm.Error}");
                Assert.Equal(opBase.Result.VertexCount, opPerm.Result.VertexCount);
                Assert.Equal(opBase.Result.TriangleCount, opPerm.Result.TriangleCount);
                foreach (int vid in opBase.Result.VertexIndices()) {
                    Vector3d vb = opBase.Result.GetVertex(vid);
                    Vector3d vPerm = opPerm.Result.GetVertex(vid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(vb.x), BitConverter.DoubleToInt64Bits(vPerm.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(vb.y), BitConverter.DoubleToInt64Bits(vPerm.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(vb.z), BitConverter.DoubleToInt64Bits(vPerm.z));
                }
                foreach (int tid in opBase.Result.TriangleIndices())
                    Assert.Equal(opBase.Result.GetTriangle(tid), opPerm.Result.GetTriangle(tid));
            }

            // N13 killer (Path 2b pair budget '>' -> '>='): exact boundary is 320 pairs.
            var opPair320 = new ExactMeshMinkowskiSum(lshape, toolQuarter) { JoinConvexPatches = false, MaxConvexPointPairs = 320 };
            Assert.True(opPair320.Compute(), opPair320.Error);
            var opPair319 = new ExactMeshMinkowskiSum(lshape, toolQuarter) { JoinConvexPatches = false, MaxConvexPointPairs = 319 };
            Assert.False(opPair319.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opPair319.Status);

            // N17 killer (keep triangles that collapse after exact welding in BuildGridMesh):
            // Unit cube plus zero-area 2-triangle component (p, q, q'), (q', q, p) with q = q' = (0,0,0) on distinct vids.
            DMesh3 cubeWithCollapsed = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            int vp = cubeWithCollapsed.AppendVertex(new Vector3d(1, 1, 1));
            int vq = cubeWithCollapsed.AppendVertex(new Vector3d(0, 0, 0));
            int vq2 = cubeWithCollapsed.AppendVertex(new Vector3d(0, 0, 0));
            cubeWithCollapsed.AppendTriangle(vp, vq, vq2);
            cubeWithCollapsed.AppendTriangle(vq2, vq, vp);
            var opN17 = new ExactMeshMinkowskiSum(cubeWithCollapsed, toolQuarter);
            Assert.True(opN17.Compute(), opN17.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, opN17.ExecutionPath);
            Assert.Equal(new BigInteger(125), opN17.ExactVolumeNumerator);
            Assert.Equal(new BigInteger(64), opN17.ExactVolumeDenominator);
            AssertCleanWatertightManifold(opN17.Result);

            // N22 killer (Exact53 guard <= 53 -> <= 54 in MakeCachedPoint):
            // Fixed exact-double slanted parallelepiped on the 2^-55 grid whose local coordinates reach
            // 54 odd bits (rounding flips coplanar face diagonals to strictly reflex under double Orient3d).
            long p53 = 1L << 53;
            long[] O = { -3L * (p53 / 2), -3L * (p53 / 2), -(p53 / 2) + 1 };
            long[] E1 = { 2L * p53 + 2, p53 / 2, p53 / 4 };
            long[] E2 = { p53 / 4 + 2, 2L * p53 + 2, -(p53 / 8) };
            long[] E3 = { p53 / 2 + 2, -(p53 / 4), p53 };
            var para = new DMesh3();
            for (int s1 = 0; s1 <= 1; ++s1) {
                for (int s2 = 0; s2 <= 1; ++s2) {
                    for (int s3 = 0; s3 <= 1; ++s3) {
                        double x = ExactPoint3.ToDouble(new BigInteger(O[0] + s1 * E1[0] + s2 * E2[0] + s3 * E3[0]), BigInteger.One, -55);
                        double y = ExactPoint3.ToDouble(new BigInteger(O[1] + s1 * E1[1] + s2 * E2[1] + s3 * E3[1]), BigInteger.One, -55);
                        double z = ExactPoint3.ToDouble(new BigInteger(O[2] + s1 * E1[2] + s2 * E2[2] + s3 * E3[2]), BigInteger.One, -55);
                        para.AppendVertex(new Vector3d(x, y, z));
                    }
                }
            }
            int[][] faces = {
                new[] { 0, 2, 6, 4 }, new[] { 1, 5, 7, 3 },
                new[] { 0, 4, 5, 1 }, new[] { 2, 3, 7, 6 },
                new[] { 0, 1, 3, 2 }, new[] { 4, 6, 7, 5 }
            };
            foreach (int[] f in faces) {
                para.AppendTriangle(f[0], f[1], f[2]);
                para.AppendTriangle(f[0], f[2], f[3]);
            }
            DMesh3 toolEighth = MakeBox(Vector3d.Zero, new Vector3d(0.125, 0.125, 0.125));
            var opN22 = new ExactMeshMinkowskiSum(para, toolEighth);
            Assert.True(opN22.Compute(), opN22.Error);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, opN22.ExecutionPath);
            Assert.True(opN22.Counts["bigint_orient3d_calls"] > 0);
            AssertCleanWatertightManifold(opN22.Result);

            // Cumulative MaxArrangementPieces budget across HierarchicalTree union calls.
            var opTreeFull = new ExactMeshMinkowskiSum(lshape, toolQuarter) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2, JoinConvexPatches = false,
                MaxArrangementPieces = 0
            };
            Assert.True(opTreeFull.Compute(), opTreeFull.Error);
            long totalPieces = opTreeFull.Counts["arrangement_pieces"];
            Assert.True(opTreeFull.Counts["union_calls"] > 1);
            Assert.True(totalPieces > 0);

            var opTreeExact = new ExactMeshMinkowskiSum(lshape, toolQuarter) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2, JoinConvexPatches = false,
                MaxArrangementPieces = totalPieces
            };
            Assert.True(opTreeExact.Compute(), opTreeExact.Error);
            Assert.Equal(totalPieces, opTreeExact.Counts["arrangement_pieces"]);

            var opTreeOver = new ExactMeshMinkowskiSum(lshape, toolQuarter) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2, JoinConvexPatches = false,
                MaxArrangementPieces = totalPieces - 1
            };
            Assert.False(opTreeOver.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opTreeOver.Status);

            // Kills CB rootPieceCap <= 0 -> < 0: rootPieceCap == 0 must refuse instead of passing MaxPieces = 0 (unlimited).
            long treeSum = opTreeOver.Counts["arrangement_pieces"];
            Assert.True(treeSum > 0 && treeSum < totalPieces);
            var opRootZero = new ExactMeshMinkowskiSum(lshape, toolQuarter) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2, JoinConvexPatches = false,
                MaxArrangementPieces = treeSum
            };
            Assert.False(opRootZero.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opRootZero.Status);
            Assert.Equal(treeSum, opRootZero.Counts["arrangement_pieces"]);

            // Kills CB ignore-prior (tree only): a tree-stage refusal must never report cumulative work above MaxArrangementPieces.
            var opTreeBelow = new ExactMeshMinkowskiSum(lshape, toolQuarter) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2, JoinConvexPatches = false,
                MaxArrangementPieces = treeSum - 1
            };
            Assert.False(opTreeBelow.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, opTreeBelow.Status);
            long treeBelowPieces = opTreeBelow.Counts["arrangement_pieces"];
            Assert.True(treeBelowPieces <= treeSum - 1,
                $"tree refusal exceeded budget: {treeBelowPieces} > {treeSum - 1}");

            // Non-manifold edge in G: two unit cubes sharing edge x = y = 1 must return InvalidInput (not OpenInput).
            DMesh3 edgeTouch = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            MeshEditor.Append(edgeTouch, MakeBox(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1)));
            var opNM = new ExactMeshMinkowskiSum(edgeTouch, toolQuarter);
            Assert.False(opNM.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput, opNM.Status);
            Assert.Contains("non-manifold edge", opNM.Error);
        }

        [Fact]
        public void StepA_ParallelDeterminism_CertifiedInputs_AndPow2BitIdentity()
        {
            // L-shape + small cube under HierarchicalTree (g=2) exercises parallel patch_hulls,
            // parallel leaf & internal levels, CertifiedInputs on clean internal nodes, and root union.
            DMesh3 lshape = MakeLShape();
            DMesh3 tool = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));

            ExactMeshMinkowskiSum RunWith(DMesh3 a, DMesh3 b, bool serial, int orderSeed = 0, int groupSize = 2,
                ExactMeshMinkowskiSum.UnionModes mode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree)
            {
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                gParallel.SerialOnThisThread = serial;
                gParallel.SerialOrderOnThisThread = orderSeed;
                try {
                    var op = new ExactMeshMinkowskiSum(a, b) {
                        UnionMode = mode,
                        TreeGroupSize = groupSize,
                        JoinConvexPatches = false
                    };
                    Assert.True(op.Compute(), op.Error);
                    Assert.True(op.RoundingClean);
                    Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(op.Result, true));
                    return op;
                } finally {
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }

            static void AssertCountsMatch(ExactMeshMinkowskiSum expected, ExactMeshMinkowskiSum actual)
            {
                Assert.Equal(expected.Counts["certified_inputs_passed"], actual.Counts["certified_inputs_passed"]);
                Assert.Equal(expected.Counts["certified_self_join_skipped"], actual.Counts["certified_self_join_skipped"]);
                Assert.Equal(expected.Counts["arrangement_pieces"], actual.Counts["arrangement_pieces"]);
                Assert.Equal(expected.Counts["exact_orient3d_calls"], actual.Counts["exact_orient3d_calls"]);
                Assert.Equal(expected.Counts["bigint_orient3d_calls"], actual.Counts["bigint_orient3d_calls"]);
                Assert.Equal(expected.ExactVolumeNumerator, actual.ExactVolumeNumerator);
                Assert.Equal(expected.ExactVolumeDenominator, actual.ExactVolumeDenominator);
            }

            static DMesh3 ScaleMeshCopy(DMesh3 src, double s)
            {
                var dst = new DMesh3();
                var map = new int[src.MaxVertexID];
                foreach (int vid in src.VertexIndices())
                    map[vid] = dst.AppendVertex(src.GetVertex(vid) * s);
                foreach (int tid in src.TriangleIndices()) {
                    Index3i f = src.GetTriangle(tid);
                    dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
                }
                return dst;
            }

            static void AssertBitIdentical(DMesh3 expected, DMesh3 actual, double invScale)
            {
                Assert.Equal(expected.VertexCount, actual.VertexCount);
                Assert.Equal(expected.TriangleCount, actual.TriangleCount);
                foreach (int vid in expected.VertexIndices()) {
                    Vector3d u = expected.GetVertex(vid);
                    Vector3d v = actual.GetVertex(vid) * invScale;
                    Assert.Equal(BitConverter.DoubleToInt64Bits(u.x), BitConverter.DoubleToInt64Bits(v.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(u.y), BitConverter.DoubleToInt64Bits(v.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(u.z), BitConverter.DoubleToInt64Bits(v.z));
                }
                foreach (int tid in expected.TriangleIndices())
                    Assert.Equal(expected.GetTriangle(tid), actual.GetTriangle(tid));
            }

            var par = RunWith(lshape, tool, serial: false);
            var serFwd = RunWith(lshape, tool, serial: true, orderSeed: 0);
            var serRev = RunWith(lshape, tool, serial: true, orderSeed: -1);
            var serRand = RunWith(lshape, tool, serial: true, orderSeed: 42);

            // 10 patches, g=2: 5 clean leaf outputs -> L1 (2+2=4) -> L2 (2) -> L3 (2) -> root (1) => 9 certified inputs & 9 actual self-join skips.
            Assert.Equal(9L, par.Counts["certified_inputs_passed"]);
            Assert.Equal(9L, par.Counts["certified_self_join_skipped"]);
            long orientCalls = par.Counts["exact_orient3d_calls"];
            Assert.True(orientCalls > 500,
                $"expected patch_hulls orient3d calls to be reduced, got {orientCalls}");
            AssertCountsMatch(par, serFwd);
            AssertCountsMatch(par, serRev);
            AssertCountsMatch(par, serRand);

            AssertBitIdentical(par.Result, serFwd.Result, 1.0);
            AssertBitIdentical(par.Result, serRev.Result, 1.0);
            AssertBitIdentical(par.Result, serRand.Result, 1.0);

            // 10 patches, g=3 (batches 3+3+3+1) exercises the count == 1 raw-hull leaf pass-through.
            // Raw patch hull must stay CertifiedClean = false: L1 (2+1) -> L2 (2) -> root (1) => 6 certified inputs & 6 skips (not 7).
            var g3Par = RunWith(lshape, tool, serial: false, groupSize: 3);
            var g3SerRev = RunWith(lshape, tool, serial: true, orderSeed: -1, groupSize: 3);
            Assert.Equal(6L, g3Par.Counts["certified_inputs_passed"]);
            Assert.Equal(6L, g3Par.Counts["certified_self_join_skipped"]);
            AssertCountsMatch(g3Par, g3SerRev);
            AssertBitIdentical(g3Par.Result, g3SerRev.Result, 1.0);

            // SingleArrangement passes no certified inputs and skips no self-joins.
            var single = RunWith(lshape, tool, serial: false, mode: ExactMeshMinkowskiSum.UnionModes.SingleArrangement);
            Assert.Equal(0L, single.Counts["certified_inputs_passed"]);
            Assert.Equal(0L, single.Counts["certified_self_join_skipped"]);

            // 2^k scaling bit-identity under parallel tree execution.
            foreach (int k in new[] { -6, 6 }) {
                double s = ExactPoint3.ScaleB(1.0, k);
                double inv = ExactPoint3.ScaleB(1.0, -k);
                var scaled = RunWith(ScaleMeshCopy(lshape, s), ScaleMeshCopy(tool, s), serial: false);
                AssertBitIdentical(par.Result, scaled.Result, inv);
                Assert.Equal(par.Counts["arrangement_pieces"], scaled.Counts["arrangement_pieces"]);
                Assert.Equal(par.Counts["certified_self_join_skipped"], scaled.Counts["certified_self_join_skipped"]);
            }

            // Mixed-exponent parallel patch_hulls reduction propagates ExactInputsToUnion == false deterministically.
            DMesh3 lShift = new DMesh3(lshape, false, MeshComponents.None);
            foreach (int vid in lShift.VertexIndices())
                lShift.SetVertex(vid, lShift.GetVertex(vid) + new Vector3d(1, 1, 1));
            double eps = ExactPoint3.ScaleB(1.0, -56);
            DMesh3 tinyTet = MakeTetrahedron(
                Vector3d.Zero,
                new Vector3d(eps * 3.0, 0, 0),
                new Vector3d(0, eps * 5.0, 0),
                new Vector3d(0, 0, eps * 7.0));
            var nonExPar = RunWith(lShift, tinyTet, serial: false);
            var nonExSer = RunWith(lShift, tinyTet, serial: true, orderSeed: -1);
            Assert.False(nonExPar.ExactInputsToUnion);
            Assert.True(nonExPar.MaxInputSumRoundingError > 0.0);
            Assert.Equal(nonExPar.ExactInputsToUnion, nonExSer.ExactInputsToUnion);
            Assert.Equal(BitConverter.DoubleToInt64Bits(nonExPar.MaxInputSumRoundingError),
                         BitConverter.DoubleToInt64Bits(nonExSer.MaxInputSumRoundingError));
            AssertBitIdentical(nonExPar.Result, nonExSer.Result, 1.0);

            // Cancelled token under HierarchicalTree returns Cancelled cleanly.
            var opCancel = new ExactMeshMinkowskiSum(lshape, tool) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2, JoinConvexPatches = false,
                Cancellation = new CancellationToken(canceled: true)
            };
            Assert.False(opCancel.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Cancelled, opCancel.Status);
        }

        static ExactMeshMinkowskiSum RunTreeWithOrder(DMesh3 a, DMesh3 b, bool serial, int orderSeed, long cap)
        {
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            gParallel.SerialOnThisThread = serial;
            gParallel.SerialOrderOnThisThread = orderSeed;
            try {
                var op = new ExactMeshMinkowskiSum(a, b) {
                    UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                    TreeGroupSize = 2, JoinConvexPatches = false,
                    MaxArrangementPieces = cap
                };
                op.Compute();
                return op;
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Fact]
        public void StepA_BudgetFailurePaths_ParallelEqualsSerial_AndNeverExceedCap()
        {
            // #3157 review M1 (racy shared budget) and M4 (no r.Pieces > remaining check in ReduceTreeLevel):
            // on every refusal the reported cumulative work stays within MaxArrangementPieces, and the
            // parallel tree gives the same Status, Error and counts as serial runs in orders 0, -1 and 42.
            DMesh3 lshape = MakeLShape();
            DMesh3 tool = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));

            var full = RunTreeWithOrder(lshape, tool, serial: false, orderSeed: 0, cap: 0);
            Assert.True(full.Status == ExactMeshMinkowskiSum.MinkowskiStatus.Success, full.Error);
            long total = full.Counts["arrangement_pieces"];
            Assert.True(total > 32, $"total pieces {total}");

            long[] caps = { 1, total / 16, total / 8, total / 5, total / 4, total / 3, total / 2, 2 * total / 3, total - 1 };
            int failures = 0;
            foreach (long cap in caps) {
                var par = RunTreeWithOrder(lshape, tool, serial: false, orderSeed: 0, cap: cap);
                if (par.Status != ExactMeshMinkowskiSum.MinkowskiStatus.Success) {
                    failures++;
                    Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, par.Status);
                    long pieces = par.Counts["arrangement_pieces"];
                    Assert.True(pieces <= cap, $"cap {cap}: refusal reported {pieces} pieces");
                }
                foreach (int order in new[] { 0, -1, 42 }) {
                    var ser = RunTreeWithOrder(lshape, tool, serial: true, orderSeed: order, cap: cap);
                    Assert.Equal(par.Status, ser.Status);
                    Assert.Equal(par.Error, ser.Error);
                    Assert.Equal(par.Counts["arrangement_pieces"], ser.Counts["arrangement_pieces"]);
                    Assert.Equal(par.Counts["union_calls"], ser.Counts["union_calls"]);
                }
            }
            Assert.True(failures >= 5, $"only {failures} caps failed");
        }

        [Fact]
        public void StepA_InternalLevelUnions_GetBudgetMinusPiecesAlreadySpent()
        {
            // #3157 review M8: the MaxPieces handed to the unions of an internal tree level must be
            // MaxArrangementPieces minus the pieces spent by the earlier levels. With the whole cap instead, the
            // result is the same (ReduceTreeLevel refuses afterwards), but each inner union may build its full
            // arrangement before the refusal. Observable: with k pieces left at the level start, the inner union
            // refuses early with its lower bound ("has at least"), and does not report its complete piece count.
            DMesh3 lshape = MakeLShape();
            DMesh3 tool = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));

            var full = RunTreeWithOrder(lshape, tool, serial: false, orderSeed: 0, cap: 0);
            Assert.True(full.Status == ExactMeshMinkowskiSum.MinkowskiStatus.Success, full.Error);
            long total = full.Counts["arrangement_pieces"];

            // A cap of a quarter of the total ends in the first internal level; the pieces reported are those of
            // the leaf level, since the refused union is the first one of its level.
            var probe = RunTreeWithOrder(lshape, tool, serial: false, orderSeed: 0, cap: total / 4);
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, probe.Status);
            Assert.StartsWith("tree internal union failed: ", probe.Error);
            long spent = probe.Counts["arrangement_pieces"];
            Assert.True(spent > 0 && spent < total / 4, $"spent {spent}");

            foreach (long k in new long[] { 1, 2, 3 }) {
                foreach (bool serial in new[] { false, true }) {
                    var op = RunTreeWithOrder(lshape, tool, serial, orderSeed: serial ? -1 : 0, cap: spent + k);
                    Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, op.Status);
                    Assert.Equal(spent, op.Counts["arrangement_pieces"]);
                    Assert.StartsWith("tree internal union failed: the arrangement has at least ", op.Error);
                    Assert.EndsWith("more than MaxPieces = " + k, op.Error);
                }
            }
        }

        [Fact]
        public void StepA_MaxInputSumRoundingError_IsMaxOverPatchHulls()
        {
            // #3157 review M5: the patch-hull reduction must keep the maximum input rounding error, not the last one.
            // Two disjoint boxes and a tool with one x offset of 0.25 + 5 * 2^-54 (u = 2^-56): only that offset rounds.
            // x = -3 gives -2.75 + 20u, in [2, 4) by magnitude (ulp 32u): error 12u = 3 * 2^-54. Every other x
            // (-2.25, 0.5, 1.5 -> -2 + 20u, 0.75 + 20u, 1.75 + 20u, ulp <= 16u) rounds by 4u. G0 = G + 0 is exact.
            // So only the hull of the x = -3 face reaches the maximum, and it is not the last patch hull.
            DMesh3 gen = MakeBox(new Vector3d(-3.0, 0.5, 0.5), new Vector3d(-2.25, 1.5, 1.5));
            MeshEditor.Append(gen, MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5)));
            DMesh3 tool = MakeTetrahedron(Vector3d.Zero,
                new Vector3d(0.25 + ExactPoint3.ScaleB(5.0, -54), 0, 0), new Vector3d(0, 0.25, 0), new Vector3d(0, 0, 0.25));
            long expectedBits = BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(3.0, -54));
            foreach (bool serial in new[] { false, true }) {
                var op = RunTreeWithOrder(gen, tool, serial, orderSeed: serial ? -1 : 0, cap: 0);
                Assert.True(op.Status == ExactMeshMinkowskiSum.MinkowskiStatus.Success, op.Error);
                Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep, op.ExecutionPath);
                Assert.True(op.RoundingClean);
                Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(op.Result, true));
                Assert.False(op.ExactInputsToUnion);
                Assert.Equal(expectedBits, BitConverter.DoubleToInt64Bits(op.MaxInputSumRoundingError));
            }
        }

        [Fact]
        public void StepA_CaptureTreeUnionResult_RequiresRoundingClean()
        {
            // #3157 review M3: a successful union whose rounding is not clean must not be certified for SkipSelfPairs.
            // No procedural input gives an unclean intermediate rounding, so the boolean result is forged.
            var method = typeof(ExactMeshMinkowskiSum).GetMethod("CaptureTreeUnionResult",
                System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static);
            Assert.NotNull(method);

            ExactMeshBoolean Forge(int remainingIntersections)
            {
                DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One);
                var op = new ExactMeshBoolean(box, MakeBox(Vector3d.Zero, Vector3d.One), ExactMeshBoolean.Operations.Union) {
                    Status = ExactMeshBoolean.BooleanStatus.Success,
                    Result = box,
                    Rounding = new MeshRoundingRepair(box) { RemainingIntersections = remainingIntersections }
                };
                return op;
            }

            bool Certified(ExactMeshBoolean op)
            {
                object r = method.Invoke(null, new object[] { op, "prefix: " });
                var field = r.GetType().GetField("CertifiedClean");
                var status = r.GetType().GetField("Status");
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Success, (ExactMeshMinkowskiSum.MinkowskiStatus)status.GetValue(r));
                return (bool)field.GetValue(r);
            }

            var clean = Forge(0);
            Assert.True(clean.RoundingClean);
            Assert.True(Certified(clean));

            var unclean = Forge(1);
            Assert.False(unclean.RoundingClean);
            Assert.False(Certified(unclean));
        }

        static DMesh3 Reversed(DMesh3 mesh) { var r = new DMesh3(mesh); r.ReverseOrientation(); return r; }
        // (a turned box is not convex any more in doubles, a tetrahedron is. Away from the origin: the sum lies elsewhere than the operand)
        static DMesh3 SmallTetrahedron()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(2, 0, 0), new Vector3d(2.125, 0, 0), new Vector3d(2, 0.125, 0), new Vector3d(2, 0, 0.125) }) m.AppendVertex(v);
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(2, 0, 3);
            return m;
        }
        static DMesh3 Together(params DMesh3[] parts) { var m = new DMesh3(); foreach (DMesh3 p in parts) MeshEditor.Append(m, p); return m; }

        /// <summary>
        /// a part that is inside out beside a larger one is turned: its walls were swept without its inside, so the sum had a hollow box (#3930). A part smaller than the tool came out right, and still does
        /// </summary>
        [Theory]
        [InlineData(0.75)]
        [InlineData(0.0625)]
        public void APartThatIsInsideOut_IsTurned(double size)
        {
            DMesh3 one = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)), tool = SmallTetrahedron();
            DMesh3 other = MakeBox(new Vector3d(3, 0, 0), new Vector3d(3 + size, size, size)), hollow = Reversed(MakeBox(new Vector3d(0.25, 0.25, 0.25), new Vector3d(0.75, 0.75, 0.75)));
            var cases = new (DMesh3 file, DMesh3 meant)[] {
                (Together(one, Reversed(other)), Together(one, other)),
                (Together(Reversed(other), one), Together(other, one)),
                (Together(one, hollow, Reversed(other)), Together(one, hollow, other)),
            };
            foreach (var (file, meant) in cases)
                foreach (Similarity sim in Similarity.All())
                    foreach (bool swap in new[] { false, true }) {
                        DMesh3 a = Invariance.Transformed(file, sim), b = Invariance.Transformed(tool, sim), c = Invariance.Transformed(meant, sim);
                        var op = swap ? new ExactMeshMinkowskiSum(b, a) : new ExactMeshMinkowskiSum(a, b);
                        var expected = swap ? new ExactMeshMinkowskiSum(b, c) : new ExactMeshMinkowskiSum(c, b);
                        Assert.True(expected.Compute(), sim.Name + expected.Error);
                        for (int run = 0; run < 2; ++run) {
                            Assert.True(op.Compute(), sim.Name + op.Error);
                            Assert.True(op.ExactVolumeRational.Equals(expected.ExactVolumeRational), sim.Name);
                            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
                            gs.SolidBooleanTurnedInput turned = swap ? op.TurnedInputB : op.TurnedInputA;
                            Assert.Equal((1, 12, 0), (turned.Parts, turned.Triangles, turned.UnclearParts));
                            Assert.Null(swap ? op.TurnedInputA : op.TurnedInputB);
                            Assert.InRange(turned.Volume / (size * size * size * sim.Scale * sim.Scale * sim.Scale), 1 - 1e-4, 1 + 1e-4);
                            Assert.Same(a, swap ? op.MeshB : op.MeshA);
                        }
                        op.TurnInsideOutParts = false;
                        Assert.Equal(size < 0.1, op.Compute());        // (smaller than the tool its swept walls fill it)
                        if (size < 0.1) Assert.InRange(op.ExactVolume / expected.ExactVolume, 1 - 1e-9, 1 + 1e-9);
                        Assert.Null(swap ? op.TurnedInputB : op.TurnedInputA);
                        Assert.Null(expected.TurnedInputA);
                        Assert.Null(expected.TurnedInputB);
                    }
        }

        /// <summary> as given (TurnInsideOutParts = false), or where it is not clear what a part is: refused, not swept as a hollow box. The wall of a hollow space is no such part </summary>
        [Fact]
        public void APartThatStaysInsideOut_IsRefused_ButNotTheWallOfAHollowSpace()
        {
            DMesh3 one = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)), tool = SmallTetrahedron();
            DMesh3 beside = Reversed(MakeBox(new Vector3d(3, 0, 0), new Vector3d(3.75, 0.75, 0.75))), hollow = Reversed(MakeBox(new Vector3d(0.25, 0.25, 0.25), new Vector3d(0.75, 0.75, 0.75)));
            DMesh3 body = MakeBox(new Vector3d(0.375, 0.375, 0.375), new Vector3d(0.625, 0.625, 0.625)), far = MakeBox(new Vector3d(5, 5, 5), new Vector3d(6, 6, 6));
            var clean = ExactMeshMinkowskiSum.MinkowskiStatus.Success;
            var refused = ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation;
            var cases = new (DMesh3 mesh, bool turn, ExactMeshMinkowskiSum.MinkowskiStatus status)[] {
                (Together(one, beside), false, refused),
                (Together(beside, one), false, refused),
                (Together(one, far, beside), false, refused),      // (in the box around an outward part, but not in the part)
                (Together(one, hollow), false, clean),
                (Together(one, hollow), true, clean),
                (Together(one, hollow, body), true, clean),
                (Together(one, hollow, Reversed(body)), true, clean),      // (a hollow in a hollow: the outward part is around it, so the sum may be hollow there)
                (Together(one, beside, body), false, refused),
            };
            for (int i = 0; i < cases.Length; ++i)
                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 mesh = Invariance.Transformed(cases[i].mesh, sim), other = Invariance.Transformed(tool, sim);
                    foreach (var op in new[] { new ExactMeshMinkowskiSum(mesh, other), new ExactMeshMinkowskiSum(other, mesh) }) {
                        op.TurnInsideOutParts = cases[i].turn;
                        Assert.Equal(cases[i].status == clean, op.Compute());
                        Assert.Equal(sim.Name + i + cases[i].status, sim.Name + i + op.Status);
                    }
                }
        }

        /// <summary> hollow spaces that overlap, and one whose wall is stored twice a little apart: the winding number is negative where both lie, but nothing is inside out </summary>
        [Fact]
        public void HollowSpacesThatOverlap_AreNoPartInsideOut()
        {
            DMesh3 one = MakeBox(Vector3d.Zero, new Vector3d(4, 4, 4)), tool = SmallTetrahedron(), hollow = Reversed(MakeBox(new Vector3d(1, 1, 1), new Vector3d(2.5, 2.5, 2.5)));
            DMesh3 twice = Reversed(MakeBox(new Vector3d(1.002, 1.002, 1.002), new Vector3d(2.502, 2.502, 2.502))), second = Reversed(MakeBox(new Vector3d(2, 1.5, 1.5), new Vector3d(3.25, 3, 3)));
            // (what the file means: the hollows as one, less the walls in it, which a sum keeps)
            Func<DMesh3, DMesh3, double> volume = (a, b) => {
                var sum = new ExactMeshMinkowskiSum(a, b);
                Assert.True(sum.Compute(), sum.Status + " " + sum.Error);
                return Invariance.Volume(sum.Result);
            };
            double plain = volume(Together(one, hollow), tool), doubled = volume(Together(one, hollow, twice), tool);
            Assert.InRange(doubled / plain, 1 - 1e-3, 1 + 1e-3);
            double both = volume(Together(one, hollow, second), tool);
            Assert.InRange(both, 0.9 * plain, plain);
            Assert.Equal(both, volume(tool, Together(second, one, hollow)), 9);
        }
    }
}
