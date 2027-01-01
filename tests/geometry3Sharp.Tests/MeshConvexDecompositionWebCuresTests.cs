using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, invariance, and determinism tests for #4710 convex decomposition cures:
    /// Cure 1 (scale-only frame fallback when centering breaks cleanliness),
    /// Cure 2 (offset-bucketed concave-edge plane dedup bit-identical to linear scan),
    /// Cure 3B (PCA-frame grid-clustered search proxy above 50,000 triangles with original-search fallback).
    /// </summary>
    public class MeshConvexDecompositionWebCuresTests
    {
        // =====================================================================
        // Procedural mesh builders (small, fast, deterministic)
        // =====================================================================

        /// <summary>
        /// Builds a clean closed non-convex L-shaped solid in x in [-0.2, 1.2], y in [0, 1], z in [0, 1]
        /// (center.x = 0.5 exact) whose triangles all have large area (>= 0.01) and zero self-intersections
        /// in caller coordinates, yet develops an unrepairable coplanar face overlap after centering:
        /// let u = 2^-54 (1 ULP in (-0.5, -0.25)). Two opposing large flat walls sit at x = 0.0 and x = 0.3*u
        /// over z in [0.15, 0.85], y in [0, 1] (strictly separated by 0.3*u > 0 in caller coordinates, connected
        /// via wide beveled walls so every triangle has large area). Subtracting center.x = 0.5 rounds BOTH
        /// x = 0.0 and x = 0.3*u to the exact same plane x' = -0.5, collapsing the gap into opposite-normal
        /// coplanar overlapping faces across the cut plane so the centered path fails with CutFailed;
        /// Cure 1 (center = 0, exact ScaleB) preserves the exact 0.3*u separation and succeeds cleanly.
        /// </summary>
        static DMesh3 MakeCenteringCollisionSolid()
        {
            double u = ExactPoint3.ScaleB(1.0, -54); // 1 ULP in (-0.5, -0.25)
            // Simple CCW polygon in (x, z) extruded along y in [0, 1].
            // Main L-body in x in [0.3*u, 1.2], z in [0, 1] with concave cutout [0.45, 1.2] x [0.45, 1.0].
            // A clean C-arm on the left brings a flat vertical wall at x = 0.0 facing the main wall at x = 0.3*u
            // across z in [0.15, 0.85] (crossing the z = 0.45 cut plane).
            var poly = new Vector2d[] {
                new Vector2d(-0.2, 0.0),
                new Vector2d(1.2, 0.0),
                new Vector2d(1.2, 0.45),
                new Vector2d(0.45, 0.45),
                new Vector2d(0.45, 1.0),
                new Vector2d(0.05, 1.0),
                new Vector2d(0.3 * u, 0.85),  // inner wall top (x = 0.3*u)
                new Vector2d(0.3 * u, 0.15),  // inner wall bottom (x = 0.3*u)
                new Vector2d(-0.05, 0.10),    // bottom of clean gap
                new Vector2d(0.0, 0.15),      // outer wall bottom (x = 0.0, separated from 0.3*u!)
                new Vector2d(0.0, 0.85),      // outer wall top (x = 0.0, separated from 0.3*u!)
                new Vector2d(-0.2, 0.90),
            };
            return ExtrudeSimplePolygonXZ(poly, y0: 0.0, y1: 1.0);
        }

        // Extrudes a simple CCW polygon in the (x, z) plane along y in [y0, y1] using ear-clipping caps.
        static DMesh3 ExtrudeSimplePolygonXZ(Vector2d[] poly, double y0, double y1)
        {
            int n = poly.Length;
            var m = DMesh3.WithoutNormals();
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, y0, poly[i].y));
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, y1, poly[i].y));

            // Side quads: outward normal for CCW in (x, z) viewed from +Y? Check orientation:
            // For edge p_i -> p_j = (dx, dz): cross((dx, 0, dz), (0, 1, 0)) = (-dz, 0, dx) points inward for CCW in (x, z).
            // So outward normal is (dz, 0, -dx) = cross((0, 1, 0), (dx, 0, dz)), i.e. triangle (i, n+i, j) and (j, n+i, n+j).
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + i, j);
                m.AppendTriangle(j, n + i, n + j);
            }

            // Ear-clip the 2D polygon in (x, z) for the two caps.
            var tris2d = EarClipCCW(poly);
            foreach (var t in tris2d) {
                // y = y0 cap: outward normal is -Y -> cross((b-a), (c-a)).y < 0 => CCW in (x, z) has (a, b, c) normal -Y!
                // Check: (1,0,0) x (0,0,1) = (0,-1,0) = -Y. Yes!
                m.AppendTriangle(t.a, t.b, t.c);
                // y = y1 cap: outward normal is +Y -> reverse winding
                m.AppendTriangle(n + t.a, n + t.c, n + t.b);
            }
            return m;
        }

        static List<Index3i> EarClipCCW(Vector2d[] poly)
        {
            var idx = new List<int>(poly.Length);
            for (int i = 0; i < poly.Length; ++i) idx.Add(i);
            var tris = new List<Index3i>(poly.Length - 2);
            int guard = 0;
            while (idx.Count > 3 && guard++ < poly.Length * poly.Length) {
                bool clipped = false;
                for (int k = 0; k < idx.Count; ++k) {
                    int ia = idx[(k + idx.Count - 1) % idx.Count];
                    int ib = idx[k];
                    int ic = idx[(k + 1) % idx.Count];
                    Vector2d a = poly[ia], b = poly[ib], c = poly[ic];
                    double area2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    if (area2 <= 0.0) continue;
                    bool hasInside = false;
                    for (int m = 0; m < idx.Count; ++m) {
                        int ip = idx[m];
                        if (ip == ia || ip == ib || ip == ic) continue;
                        if (PointInTri2d(poly[ip], a, b, c)) { hasInside = true; break; }
                    }
                    if (!hasInside) {
                        tris.Add(new Index3i(ia, ib, ic));
                        idx.RemoveAt(k);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped) break;
            }
            if (idx.Count == 3)
                tris.Add(new Index3i(idx[0], idx[1], idx[2]));
            return tris;
        }

        static bool PointInTri2d(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            double c1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            double c2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
            double c3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);
            return c1 >= 0.0 && c2 >= 0.0 && c3 >= 0.0;
        }

        static DMesh3 ScalePow2(DMesh3 src, int exp)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(
                    ExactPoint3.ScaleB(v.x, exp),
                    ExactPoint3.ScaleB(v.y, exp),
                    ExactPoint3.ScaleB(v.z, exp)));
            }
            return m;
        }

        static DMesh3 Translate(DMesh3 src, Vector3d offset)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, m.GetVertex(vid) + offset);
            return m;
        }

        /// <summary>
        /// Builds a clean closed thin-walled open box (wall thickness = 0.08 on outer 2.0 x 1.2 x 1.0)
        /// subdivided uniformly to ~1,200 triangles so a lowered GridProxyTriangleThreshold exercises
        /// Cure 3B on a thin-walled non-convex shape quickly (< 2 s).
        /// </summary>
        static DMesh3 MakeSubdividedThinWalledBox(int subdivisions = 2)
        {
            DMesh3 outer = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 2.0, 1.2, 1.0);
            DMesh3 inner = MeshConvexDecompositionTests.MakeBox(0.08, 0.08, 0.08, 1.92, 1.12, 1.5);
            var diff = new ExactMeshBoolean(outer, inner, ExactMeshBoolean.Operations.Difference);
            Assert.True(diff.Compute() && diff.RoundingClean, diff.Error);
            DMesh3 m = diff.Result;
            for (int s = 0; s < subdivisions; ++s)
                m = SubdivideMidpoint(m);
            return m;
        }

        // Exact 1-to-4 midpoint subdivision preserving cleanliness, closedness, and orientation.
        static DMesh3 SubdivideMidpoint(DMesh3 src)
        {
            var dst = DMesh3.WithoutNormals();
            int maxV = src.MaxVertexID;
            var vmap = new int[maxV];
            for (int i = 0; i < maxV; ++i) vmap[i] = DMesh3.InvalidID;
            foreach (int vid in src.VertexIndices())
                vmap[vid] = dst.AppendVertex(src.GetVertex(vid));

            var edgeMid = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            int GetMid(int a, int b)
            {
                int lo = a < b ? a : b;
                int hi = a < b ? b : a;
                long key = ((long)lo << 32) | (uint)hi;
                if (!edgeMid.TryGetValue(key, out int mid)) {
                    Vector3d p = 0.5 * (src.GetVertex(lo) + src.GetVertex(hi));
                    mid = dst.AppendVertex(p);
                    edgeMid[key] = mid;
                }
                return mid;
            }

            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                int a = vmap[t.a], b = vmap[t.b], c = vmap[t.c];
                int ab = GetMid(t.a, t.b);
                int bc = GetMid(t.b, t.c);
                int ca = GetMid(t.c, t.a);
                dst.AppendTriangle(a, ab, ca);
                dst.AppendTriangle(ab, b, bc);
                dst.AppendTriangle(ca, bc, c);
                dst.AppendTriangle(ab, bc, ca);
            }
            return dst;
        }

        static void AssertBitIdenticalHulls(MeshConvexDecomposition a, MeshConvexDecomposition b, int scaleExpAtoB = 0)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Hulls.Count, b.Hulls.Count);
            for (int hi = 0; hi < a.Hulls.Count; ++hi) {
                DMesh3 ha = a.Hulls[hi];
                DMesh3 hb = b.Hulls[hi];
                Assert.Equal(ha.VertexCount, hb.VertexCount);
                Assert.Equal(ha.TriangleCount, hb.TriangleCount);
                int[] va = ha.VertexIndices().ToArray();
                int[] vb = hb.VertexIndices().ToArray();
                for (int i = 0; i < va.Length; ++i) {
                    Vector3d pa = ha.GetVertex(va[i]);
                    Vector3d pb = hb.GetVertex(vb[i]);
                    if (scaleExpAtoB != 0) {
                        pa = new Vector3d(
                            ExactPoint3.ScaleB(pa.x, scaleExpAtoB),
                            ExactPoint3.ScaleB(pa.y, scaleExpAtoB),
                            ExactPoint3.ScaleB(pa.z, scaleExpAtoB));
                    }
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
                }
                int[] ta = ha.TriangleIndices().ToArray();
                int[] tb = hb.TriangleIndices().ToArray();
                for (int i = 0; i < ta.Length; ++i)
                    Assert.Equal(ha.GetTriangle(ta[i]), hb.GetTriangle(tb[i]));
            }
        }

        // =====================================================================
        // Cure 1: scale-only (center = 0) frame fallback
        // =====================================================================

        [Fact]
        public void Cure1_CleanInputSelfIntersectingAfterCentering_SucceedsAndMatchesPow2Scale()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            // Confirm the centered frame genuinely introduces self-intersections (precondition of Cure 1).
            AxisAlignedBox3d b = mesh.CachedBounds;
            var center = new Vector3d(
                ExactPoint3.ScaleB(b.Min.x, -1) + ExactPoint3.ScaleB(b.Max.x, -1),
                ExactPoint3.ScaleB(b.Min.y, -1) + ExactPoint3.ScaleB(b.Max.y, -1),
                ExactPoint3.ScaleB(b.Min.z, -1) + ExactPoint3.ScaleB(b.Max.z, -1));
            DMesh3 centered = Translate(mesh, -center);
            Assert.NotEqual(string.Empty, MeshRobustRepair.NotCleanReason(centered, checkSelfIntersections: true));

            var d0 = new MeshConvexDecomposition(mesh);
            Assert.True(d0.Compute(), d0.Status + ": " + d0.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d0.Status);
            Assert.True(d0.UsedUncenteredFrame, "Cure 1 scale-only fallback must have triggered");
            Assert.False(d0.UsedOverlapFallback);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d0, checkCertifiedConcavity: false);
            Assert.All(d0.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d0.MaxConcavity <= d0.ConcavityThreshold * d0.ReferenceScale);

            // Same input scaled by 2^k must also succeed and produce exact 2^k-scaled bit-identical hulls.
            foreach (int exp in new[] { 5, -5 }) {
                DMesh3 scaled = ScalePow2(mesh, exp);
                Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(scaled, checkSelfIntersections: true));
                var ds = new MeshConvexDecomposition(scaled);
                Assert.True(ds.Compute(), $"exp={exp}: {ds.Status}: {ds.Error}");
                Assert.True(ds.UsedUncenteredFrame, $"exp={exp}: Cure 1 must trigger");
                AssertBitIdenticalHulls(d0, ds, scaleExpAtoB: exp);
            }

            // Reuse: second Compute() on the same instance must be bit-identical.
            var dAgain = new MeshConvexDecomposition(mesh);
            Assert.True(dAgain.Compute());
            Assert.True(dAgain.Compute());
            AssertBitIdenticalHulls(d0, dAgain);
        }

        [Fact]
        public void Cure1_UtmCoordinates_StaysCenteredAndUnchanged()
        {
            // Clean L-bracket (size 10 m) placed at UTM coordinates (500,000, 5,600,000, 100).
            DMesh3 local = ExtrudeSimplePolygonXZ(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 3),
                new Vector2d(3, 3), new Vector2d(3, 10), new Vector2d(0, 10)
            }, y0: 0, y1: 4);
            var utmOffset = new Vector3d(500000.0, 5600000.0, 100.0);
            DMesh3 utm = Translate(local, utmOffset);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(utm, checkSelfIntersections: true));

            var d = new MeshConvexDecomposition(utm);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedUncenteredFrame, "UTM input is clean when centered and must stay on the centered path");
            Assert.False(d.UsedOverlapFallback);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(utm, d, checkCertifiedConcavity: false);
            Assert.Equal(2, d.Hulls.Count);
        }

        // =====================================================================
        // Cure 2: offset-bucketed plane dedup vs original linear scan
        // =====================================================================

        // Exact copy of the pre-Cure-2 linear-scan AddCandidate kept here as the bit-identical reference oracle.
        static void ReferenceAddCandidate(
            List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)> list,
            Vector3d n, double offset, double weight, double cosTol, double offsetTol, sbyte voidSide)
        {
            double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
            if ((ax >= ay && ax >= az && n.x < 0) ||
                (ay > ax && ay >= az && n.y < 0) ||
                (az > ax && az > ay && n.z < 0)) {
                n = -n;
                offset = -offset;
                voidSide = (sbyte)(-voidSide);
            }
            for (int i = 0; i < list.Count; ++i) {
                var item = list[i];
                double dot = item.Normal.Dot(n);
                if (dot >= cosTol && Math.Abs(item.Offset - offset) <= offsetTol) {
                    sbyte vs = item.VoidSide != 0 ? item.VoidSide : voidSide;
                    list[i] = (item.Normal, item.Offset, item.Weight + weight, vs);
                    return;
                }
                if (dot <= -cosTol && Math.Abs(item.Offset + offset) <= offsetTol) {
                    sbyte vs = item.VoidSide != 0 ? item.VoidSide : (sbyte)(-voidSide);
                    list[i] = (item.Normal, item.Offset, item.Weight + weight, vs);
                    return;
                }
            }
            list.Add((n, offset, weight, voidSide));
        }

        [Fact]
        public void Cure2_ConcavePlaneTable_BitIdenticalToLinearScanNearBothTolerances()
        {
            const double cosTol = 0.9993908270190958; // cos(2 deg)
            const double twoDegRad = 2.0 * Math.PI / 180.0;
            const double offsetTol = 1e-3;

            var rng = new Random(47102027);
            var inputs = new List<(Vector3d N, double Offset, double Weight, sbyte VoidSide)>();

            // 1. Seed 40 base planes including near-zero offsets and sign-tie normals (x ≈ y, y ≈ z).
            var bases = new List<(Vector3d N, double Off)>();
            bases.Add((new Vector3d(1, 1, 0).Normalized, 0.0));
            bases.Add((new Vector3d(1, -1, 0).Normalized, -1e-30));
            bases.Add((new Vector3d(1, 1, 1).Normalized, offsetTol));
            bases.Add((new Vector3d(0, 1, -1).Normalized, -offsetTol));
            for (int b = 0; b < 36; ++b) {
                var v = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                if (v.LengthSquared < 1e-6) v = Vector3d.AxisX;
                v.Normalize();
                double off = (b < 10) ? (rng.NextDouble() * 4 - 2) * offsetTol : (rng.NextDouble() * 2 - 1) * 0.5;
                bases.Add((v, off));
            }

            // 2. Emit 1,500 planes clustered tightly around BOTH tolerances (cosTol and offsetTol),
            //    including exact-boundary, just-inside, just-outside, mirrored (-n, -off), and voidSide mixes.
            sbyte[] voidSides = { -1, 0, 1 };
            double[] angleFactors = { 0.0, 0.5, 0.999, 0.999999, 1.0, 1.000001, 1.001, 1.5 };
            double[] offsetFactors = { -1.001, -1.000001, -1.0, -0.999999, -0.5, 0.0, 0.5, 0.999999, 1.0, 1.000001, 1.001 };

            for (int k = 0; k < 1500; ++k) {
                var bp = bases[rng.Next(bases.Count)];
                Vector3d n = bp.N;
                // Build unit tangent orthogonal to n
                Vector3d tmp = Math.Abs(n.x) < 0.8 ? Vector3d.AxisX : Vector3d.AxisY;
                Vector3d u = n.Cross(tmp).Normalized;
                Vector3d v = n.Cross(u).Normalized;
                double phi = rng.NextDouble() * 2.0 * Math.PI;
                Vector3d tang = Math.Cos(phi) * u + Math.Sin(phi) * v;
                double ang = twoDegRad * angleFactors[rng.Next(angleFactors.Length)];
                Vector3d pn = (Math.Cos(ang) * n + Math.Sin(ang) * tang).Normalized;
                double poff = bp.Off + offsetTol * offsetFactors[rng.Next(offsetFactors.Length)];

                // Flip sign half the time (especially near canonicalization boundaries like n.x ≈ -n.y)
                if (rng.Next(2) == 0) {
                    pn = -pn;
                    poff = -poff;
                }
                double w = 0.01 + rng.NextDouble() * 2.0;
                sbyte vs = voidSides[rng.Next(voidSides.Length)];
                inputs.Add((pn, poff, w, vs));
            }

            // 3. Explicit IEEE-754 bucket-boundary & overflow edge cases:
            //    (-1e-30 vs +offsetTol has |a - b| == offsetTol exactly in IEEE-754)
            inputs.Add((new Vector3d(0.6, 0.8, 0.0), -1e-30, 1.0, 0));
            inputs.Add((new Vector3d(0.6, 0.8, 0.0), offsetTol, 2.0, 1));
            inputs.Add((new Vector3d(-0.6, -0.8, 0.0), -offsetTol, 3.0, -1));
            // Mirrored near canonicalization tie (x == -y): n1=(s, -s, 0) stays +x, n2=(-s, s, 0) flips to +x,
            // while n3=(s - 1e-4, -s - 1e-4, 0) has |y| > |x| and y < 0 so it flips to (-s+1e-4, s+1e-4, 0),
            // giving dot(n1, n3) <= -cosTol!
            double s = Math.Sqrt(0.5);
            inputs.Add((new Vector3d(s, -s, 0.0), 0.123, 1.5, 1));
            inputs.Add((new Vector3d(s - 1e-4, -s - 1e-4, 0.0).Normalized, 0.123 + 0.5 * offsetTol, 2.5, 0));
            inputs.Add((new Vector3d(s - 1e-4, -s - 1e-4, 0.0).Normalized, -0.123 - 0.5 * offsetTol, 3.5, -1));
            // Overflow offsets (>= 1e9 * offsetTol)
            inputs.Add((Vector3d.AxisZ, 1e10 * offsetTol, 1.0, 1));
            inputs.Add((Vector3d.AxisZ, 1e10 * offsetTol + 0.5 * offsetTol, 2.0, 0));
            inputs.Add((-Vector3d.AxisZ, -1e10 * offsetTol, 3.0, -1));

            var refList = new List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)>();
            var table = new MeshConvexDecomposition.ConcavePlaneTable(cosTol, offsetTol);
            foreach (var p in inputs) {
                ReferenceAddCandidate(refList, p.N, p.Offset, p.Weight, cosTol, offsetTol, p.VoidSide);
                table.Add(p.N, p.Offset, p.Weight, p.VoidSide);
            }

            Assert.Equal(refList.Count, table.Entries.Count);
            for (int i = 0; i < refList.Count; ++i) {
                var r = refList[i];
                var a = table.Entries[i];
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Normal.x), BitConverter.DoubleToInt64Bits(a.Normal.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Normal.y), BitConverter.DoubleToInt64Bits(a.Normal.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Normal.z), BitConverter.DoubleToInt64Bits(a.Normal.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Offset), BitConverter.DoubleToInt64Bits(a.Offset));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Weight), BitConverter.DoubleToInt64Bits(a.Weight));
                Assert.Equal(r.VoidSide, a.VoidSide);
            }
        }

        // =====================================================================
        // Cure 3B: PCA-frame grid-clustered search proxy (>50,000 tris)
        // =====================================================================

        [Fact]
        public void Cure3B_ThinWalledShapeAboveLimit_ValidAndRepeatableAcrossThreadsAndPow2Scale()
        {
            DMesh3 thinBox = MakeSubdividedThinWalledBox(subdivisions: 2);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(thinBox, checkSelfIntersections: true));
            Assert.True(thinBox.TriangleCount > 400, $"Expected > 400 tris, got {thinBox.TriangleCount}");

            // Default threshold must be the fixed 50,000-triangle limit (not triggered on this small mesh).
            var def = new MeshConvexDecomposition(thinBox);
            Assert.Equal(50000, def.GridProxyTriangleThreshold);

            // Lower the triangle limit internally for this test to exercise Cure 3B on the thin-walled mesh.
            var d1 = new MeshConvexDecomposition(thinBox) {
                GridProxyTriangleThreshold = 300,
                MaxThreads = 1
            };
            Assert.True(d1.Compute(), d1.Status + ": " + d1.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d1.Status);
            Assert.True(d1.ProxySearches > 0, "Cure 3B grid proxy must have proposed planes above the threshold");
            Assert.False(d1.UsedOverlapFallback);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(thinBox, d1, checkCertifiedConcavity: false);
            Assert.All(d1.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d1.MaxConcavity <= d1.ConcavityThreshold * d1.ReferenceScale);

            // Exact repeatability on 4 threads vs 1 thread.
            var d4 = new MeshConvexDecomposition(thinBox) {
                GridProxyTriangleThreshold = 300,
                MaxThreads = 4
            };
            Assert.True(d4.Compute(), d4.Status + ": " + d4.Error);
            Assert.Equal(d1.ProxySearches, d4.ProxySearches);
            AssertBitIdenticalHulls(d1, d4);

            // Reuse on the same instance must repeat bit-identically.
            Assert.True(d1.Compute());
            AssertBitIdenticalHulls(d4, d1);
        }

        [Fact]
        public void Cure3B_ThinWalledShapeAboveLimit_RepeatsBitIdenticallyUnderPow2Scale()
        {
            DMesh3 thinBox = MakeSubdividedThinWalledBox(subdivisions: 2);
            var d0 = new MeshConvexDecomposition(thinBox) {
                GridProxyTriangleThreshold = 300,
                MaxThreads = 4
            };
            Assert.True(d0.Compute(), d0.Status + ": " + d0.Error);
            Assert.True(d0.ProxySearches > 0, "Cure 3B grid proxy must have run");

            foreach (int exp in new[] { 4, -4 }) {
                DMesh3 scaled = ScalePow2(thinBox, exp);
                var ds = new MeshConvexDecomposition(scaled) {
                    GridProxyTriangleThreshold = 300,
                    MaxThreads = 4
                };
                Assert.True(ds.Compute(), $"exp={exp}: {ds.Status}: {ds.Error}");
                Assert.Equal(d0.ProxySearches, ds.ProxySearches);
                AssertBitIdenticalHulls(d0, ds, scaleExpAtoB: exp);
            }
        }

        [Fact]
        public void Cure3B_FallsBackToOriginalSearch_WhenProxyPlanesDoNotWork()
        {
            DMesh3 thinBox = MakeSubdividedThinWalledBox(subdivisions: 2);
            int hookCalls = 0;
            var d = new MeshConvexDecomposition(thinBox) {
                GridProxyTriangleThreshold = 300,
                MaxThreads = 1,
                RankedPlanesTestHook = planes => {
                    // On the first split (which uses the grid proxy), replace all proposed planes with an
                    // off-mesh plane so TryCommitExactCut rejects them all and triggers fallback to today's search.
                    if (hookCalls++ == 0)
                        return new List<MeshConvexDecomposition.CuttingPlane> {
                            new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 1e6, 0.1)
                        };
                    return planes;
                }
            };

            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.True(d.ProxySearches > 0, "Cure 3B proxy must have run on the first split");
            Assert.True(d.ProxyFallbacks > 0, "Cure 3B must have fallen back to today's search when proxy planes failed");
            Assert.False(d.UsedOverlapFallback);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(thinBox, d, checkCertifiedConcavity: false);
            Assert.All(d.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d.MaxConcavity <= d.ConcavityThreshold * d.ReferenceScale);
        }
    }
}
