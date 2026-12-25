// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

// Cut-cell mesher: exact initialization from the partition, grid coordinates and the volume check
namespace g3
{
    public partial class PolyhedralCutCellMesher
    {
        static Dictionary<int, ExactRational> ComputeInitialMaterialVol6(SliceState st, out List<int> matIds)
        {
            // All initial vertices from InitFromPartition have W == 1, so each triangle contributes an exact BigInteger
            // signed determinant det(a, b, c) = a . (b x c) to BackCell (+det) and FrontCell (-det).
            var sums = new Dictionary<int, BigInteger>();
            var seenMats = new List<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f == null) continue;
                ExactPoint3 pa = st.ExactVertices[f.OuterLoop[0]];
                ExactPoint3 pb = st.ExactVertices[f.OuterLoop[1]];
                ExactPoint3 pc = st.ExactVertices[f.OuterLoop[2]];
                BigInteger det = pa.X * (pb.Y * pc.Z - pb.Z * pc.Y)
                               - pa.Y * (pb.X * pc.Z - pb.Z * pc.X)
                               + pa.Z * (pb.X * pc.Y - pb.Y * pc.X);
                if (f.BackCell > 0) {
                    int mat = st.CellMaterials[f.BackCell];
                    if (!sums.TryGetValue(mat, out BigInteger prev))
                        seenMats.Add(mat);
                    sums[mat] = prev + det;
                }
                if (f.FrontCell > 0) {
                    int mat = st.CellMaterials[f.FrontCell];
                    if (!sums.TryGetValue(mat, out BigInteger prev))
                        seenMats.Add(mat);
                    sums[mat] = prev - det;
                }
            }
            seenMats.Sort();
            matIds = new List<int>(seenMats.Count);
            var result = new Dictionary<int, ExactRational>(seenMats.Count);
            for (int i = 0; i < seenMats.Count; ++i) {
                int mat = seenMats[i];
                BigInteger v = sums[mat];
                if (!v.IsZero) {
                    matIds.Add(mat);
                    result[mat] = ExactRational.FromInteger(v);
                }
            }
            return result;
        }

        internal static bool VerifyExactMaterialVolumesConserved(
            List<int> expectedMatIds,
            Dictionary<int, ExactRational> expectedMatVol6,
            PolyhedralMesh3 mesh,
            CancellationToken cancellation,
            out bool cancelled,
            out string error)
        {
            cancelled = false;
            int faceCount = mesh.FaceCount;
            var faceIndepVol6 = new ExactRational[faceCount];
            var faceVecAreaX = new ExactRational[faceCount];
            var faceVecAreaY = new ExactRational[faceCount];
            var faceVecAreaZ = new ExactRational[faceCount];
            IReadOnlyList<ExactPoint3> verts = mesh.ExactVertices;

            // Independent per-face 6*V and 2*A_f computed from exact projected 2D signed area over outer + hole loops:
            //   2*A_f = (S_f / |N_dom|) * (NX, NY, NZ),   6*V_f = (D / |N_dom|) * S_f,
            // where S_f = SignedArea2DExact(OuterLoop) + sum_h SignedArea2DExact(HoleLoops[h]).
            // Completely independent of ComputeFaceVol6Term's 3D Det3 fan; catches per-cell errors even when
            // opposite errors on an internal same-material face cancel in the per-material sum.
            for (int fi = 0; fi < faceCount; ++fi) {
                if ((fi & 255) == 0 && cancellation.IsCancellationRequested) {
                    cancelled = true;
                    error = "operation was cancelled";
                    return false;
                }
                PolyhedralFace pf = mesh.Faces[fi];
                ExactPlaneKey plane = pf.ExactPlane;
                BigInteger domAbs = BigInteger.Abs(plane.NormalComponent(plane.DomAxis));
                if (domAbs.IsZero) {
                    error = "Face has degenerate zero supporting plane normal.";
                    return false;
                }
                PolyhedralMesh3.GetProjectionAxes(plane, out int uAxis, out int vAxis, out int domSign);
                var areaTerms = new List<ExactRational>(1 + pf.HoleLoops.Length);
                areaTerms.Add(PolyhedralMesh3.SignedArea2DExact(verts, pf.OuterLoop, uAxis, vAxis, domSign));
                for (int h = 0; h < pf.HoleLoops.Length; ++h)
                    areaTerms.Add(PolyhedralMesh3.SignedArea2DExact(verts, pf.HoleLoops[h], uAxis, vAxis, domSign));
                ExactRational netArea2 = ExactRational.Sum(areaTerms);
                ExactRational scale = netArea2 * ExactRational.Create(BigInteger.One, domAbs);
                faceIndepVol6[fi] = scale * ExactRational.FromInteger(plane.D);
                faceVecAreaX[fi] = scale * ExactRational.FromInteger(plane.NX);
                faceVecAreaY[fi] = scale * ExactRational.FromInteger(plane.NY);
                faceVecAreaZ[fi] = scale * ExactRational.FromInteger(plane.NZ);
            }

            var actualMatTerms = new Dictionary<int, List<ExactRational>>(expectedMatIds.Count);
            var cellVolTerms = new List<ExactRational>(16);
            var cellAxTerms = new List<ExactRational>(16);
            var cellAyTerms = new List<ExactRational>(16);
            var cellAzTerms = new List<ExactRational>(16);
            for (int ci = 0; ci < mesh.CellCount; ++ci) {
                if ((ci & 255) == 0 && cancellation.IsCancellationRequested) {
                    cancelled = true;
                    error = "operation was cancelled";
                    return false;
                }
                PolyhedralCell c = mesh.Cells[ci];
                cellVolTerms.Clear();
                cellAxTerms.Clear();
                cellAyTerms.Clear();
                cellAzTerms.Clear();
                for (int k = 0; k < c.FaceIds.Length; ++k) {
                    int fi = c.FaceIds[k];
                    bool rev = c.FaceReversed[k];
                    ExactRational fv = faceIndepVol6[fi];
                    if (fv.Sign != 0) cellVolTerms.Add(rev ? (ExactRational.Zero - fv) : fv);
                    ExactRational ax = faceVecAreaX[fi];
                    if (ax.Sign != 0) cellAxTerms.Add(rev ? (ExactRational.Zero - ax) : ax);
                    ExactRational ay = faceVecAreaY[fi];
                    if (ay.Sign != 0) cellAyTerms.Add(rev ? (ExactRational.Zero - ay) : ay);
                    ExactRational az = faceVecAreaZ[fi];
                    if (az.Sign != 0) cellAzTerms.Add(rev ? (ExactRational.Zero - az) : az);
                }
                ExactRational indepVol6 = ExactRational.Sum(cellVolTerms);
                // Defence in depth (K6): FinalizeMesh already rejects zero/negative-volume shells, so c.ExactVol6.Sign <= 0
                // is an invariant backstop alongside the independent per-cell 6*V match.
                if (c.ExactVol6.Sign <= 0 || !indepVol6.Equals(c.ExactVol6)) {
                    error = "Independent exact per-cell 6*V volume mismatch.";
                    return false;
                }
                // Defence in depth (K5): divergence-theorem closure (sum_f 2*A_f == 0) certifies 6*V is invariant under
                // any reference-point shift; an unclosed cell (e.g. a dropped D=0 face) is also caught by NonManifoldCellEdgeCount.
                if (ExactRational.Sum(cellAxTerms).Sign != 0 ||
                    ExactRational.Sum(cellAyTerms).Sign != 0 ||
                    ExactRational.Sum(cellAzTerms).Sign != 0) {
                    error = "Cell boundary failed exact vector-area closure check.";
                    return false;
                }
                if (!actualMatTerms.TryGetValue(c.MaterialId, out List<ExactRational> terms)) {
                    terms = new List<ExactRational>();
                    actualMatTerms[c.MaterialId] = terms;
                }
                terms.Add(c.ExactVol6);
            }
            if (actualMatTerms.Count != expectedMatVol6.Count) {
                error = "Exact material count mismatch after slicing.";
                return false;
            }
            for (int i = 0; i < expectedMatIds.Count; ++i) {
                int matId = expectedMatIds[i];
                if (!actualMatTerms.TryGetValue(matId, out List<ExactRational> terms) ||
                    !ExactRational.Sum(terms).Equals(expectedMatVol6[matId])) {
                    error = "Exact 6*V material volume mismatch after slicing.";
                    return false;
                }
            }
            error = null;
            return true;
        }

        // ---------------------------------------------------------------------------
        // Step 1: Exact initialization from ExactMeshPartition.Complex
        // ---------------------------------------------------------------------------

        internal static PolyhedralMesh3 FinalizePartitionForTest(
            ExactMeshPartition part, int maxCells, CancellationToken cancellation,
            out PolyhedralMesherStatus failStatus, out string error)
        {
            SliceState st = InitFromPartition(part, out error);
            if (st == null) {
                failStatus = PolyhedralMesherStatus.PartitionFailed;
                return null;
            }
            return FinalizeMesh(st, maxCells, cancellation, out failStatus, out error);
        }

        static SliceState InitFromPartition(ExactMeshPartition part, out string error)
        {
            error = null;
            NTMesh3 complex = part.Complex;

            // Collect only vertices referenced by live triangles so unused far vertices cannot shift ScaleExponent or rootBox.
            var usedVertSet = new HashSet<int>();
            var usedVertIds = new List<int>();
            int maxTid = complex.MaxTriangleID;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index3i t = complex.GetTriangle(tid);
                if (t.a >= 0 && usedVertSet.Add(t.a)) usedVertIds.Add(t.a);
                if (t.b >= 0 && usedVertSet.Add(t.b)) usedVertIds.Add(t.b);
                if (t.c >= 0 && usedVertSet.Add(t.c)) usedVertIds.Add(t.c);
            }
            usedVertIds.Sort();

            // Find minimum binary exponent across all referenced non-zero coordinates so every input vertex becomes an integer (W = 1).
            bool anyNonZero = false;
            int minExp = int.MaxValue;
            for (int i = 0; i < usedVertIds.Count; ++i) {
                int vid = usedVertIds[i];
                Vector3d p = complex.GetVertex(vid);
                if (double.IsNaN(p.x) || double.IsInfinity(p.x) ||
                    double.IsNaN(p.y) || double.IsInfinity(p.y) ||
                    double.IsNaN(p.z) || double.IsInfinity(p.z)) {
                    error = "Partition complex vertex has non-finite coordinate";
                    return null;
                }
                UpdateMinExp(p.x, ref minExp, ref anyNonZero);
                UpdateMinExp(p.y, ref minExp, ref anyNonZero);
                UpdateMinExp(p.z, ref minExp, ref anyNonZero);
            }
            int scaleExp = anyNonZero ? minExp : 0;

            var st = new SliceState { ScaleExponent = scaleExp };
            var vidMap = new Dictionary<int, int>(usedVertIds.Count);

            for (int i = 0; i < usedVertIds.Count; ++i) {
                int vid = usedVertIds[i];
                Vector3d p = complex.GetVertex(vid);
                BigInteger ix = DoubleToGridInt(p.x, scaleExp);
                BigInteger iy = DoubleToGridInt(p.y, scaleExp);
                BigInteger iz = DoubleToGridInt(p.z, scaleExp);
                vidMap[vid] = st.GetOrAddVertex(ExactPoint3.FromInteger(ix, iy, iz));
            }

            int maxMat = 0;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index3i t = complex.GetTriangle(tid);
                Index2i im = part.InterfaceMaterials[tid];
                int back = im.a, front = im.b;
                if (back > 0) {
                    st.CellMaterials[back] = back;
                    if (back > maxMat) maxMat = back;
                }
                if (front > 0) {
                    st.CellMaterials[front] = front;
                    if (front > maxMat) maxMat = front;
                }

                int a = vidMap[t.a], b = vidMap[t.b], d = vidMap[t.c];
                if (a == b || b == d || d == a) {
                    error = "Partition complex triangle has duplicate vertex index";
                    return null;
                }

                ExactPoint3 pa = st.ExactVertices[a];
                ExactPoint3 pb = st.ExactVertices[b];
                ExactPoint3 pd = st.ExactVertices[d];

                // All initial vertices have W == 1.
                BigInteger ux = pb.X - pa.X, uy = pb.Y - pa.Y, uz = pb.Z - pa.Z;
                BigInteger vx = pd.X - pa.X, vy = pd.Y - pa.Y, vz = pd.Z - pa.Z;
                BigInteger nx = uy * vz - uz * vy;
                BigInteger ny = uz * vx - ux * vz;
                BigInteger nz = ux * vy - uy * vx;
                if (nx.IsZero && ny.IsZero && nz.IsZero) {
                    error = "Partition complex triangle is exactly degenerate";
                    return null;
                }
                BigInteger dist = nx * pa.X + ny * pa.Y + nz * pa.Z;
                ExactPlaneKey plane = ExactPlaneKey.Create(nx, ny, nz, dist);

                st.AddFace(new WorkFace {
                    BackCell = back,
                    FrontCell = front,
                    OuterLoop = new[] { a, b, d },
                    HoleLoops = new int[0][],
                    Plane = plane
                });
            }
            st.NextCellId = maxMat + 1;
            return st;
        }

        static void UpdateMinExp(double v, ref int minExp, ref bool anyNonZero)
        {
            if (v == 0.0) return;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero) {
                anyNonZero = true;
                if (e < minExp) minExp = e;
            }
        }

        static BigInteger DoubleToGridInt(double v, int scaleExp)
        {
            if (v == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero) return BigInteger.Zero;
            int shift = e - scaleExp;
            return shift >= 0 ? (m << shift) : (m >> (-shift));
        }

        static ExactRational WorldRationalToGrid(BigInteger num, BigInteger den, int scaleExp)
        {
            if (num.IsZero) return ExactRational.Zero;
            if (scaleExp >= 0)
                return ExactRational.Create(num, den << scaleExp);
            return ExactRational.Create(num << (-scaleExp), den);
        }

        internal static int BigIntegerBitLength(BigInteger value)
        {
            if (value.IsZero)
                return 0;
            byte[] bytes = BigInteger.Abs(value).ToByteArray();
            int hi = bytes.Length - 1;
            while (hi > 0 && bytes[hi] == 0)
                hi--;
            int top = 0;
            byte b = bytes[hi];
            while (b != 0) {
                b >>= 1;
                top++;
            }
            return (hi << 3) + top;
        }

        internal static long ComputePlaneVisitWeight(BigInteger planeNum, BigInteger planeDen)
        {
            int bits = Math.Max(BigIntegerBitLength(planeNum), BigIntegerBitLength(planeDen));
            if (bits <= 64)
                return 1L;
            long excess = bits - 64;
            return 1L + ((excess * excess + 1023L) >> 10);
        }

        static ExactBox3 ComputeExactBounds(List<ExactPoint3> verts)
        {
            ExactRational minX = ExactRational.Create(verts[0].X, verts[0].W);
            ExactRational maxX = minX;
            ExactRational minY = ExactRational.Create(verts[0].Y, verts[0].W);
            ExactRational maxY = minY;
            ExactRational minZ = ExactRational.Create(verts[0].Z, verts[0].W);
            ExactRational maxZ = minZ;

            for (int i = 1; i < verts.Count; ++i) {
                ExactPoint3 p = verts[i];
                ExactRational px = ExactRational.Create(p.X, p.W);
                ExactRational py = ExactRational.Create(p.Y, p.W);
                ExactRational pz = ExactRational.Create(p.Z, p.W);
                if (px.CompareTo(minX) < 0) minX = px;
                if (px.CompareTo(maxX) > 0) maxX = px;
                if (py.CompareTo(minY) < 0) minY = py;
                if (py.CompareTo(maxY) > 0) maxY = py;
                if (pz.CompareTo(minZ) < 0) minZ = pz;
                if (pz.CompareTo(maxZ) > 0) maxZ = pz;
            }
            return new ExactBox3(minX, maxX, minY, maxY, minZ, maxZ);
        }

        static ExactRational InterpolateExact(ExactRational lo, ExactRational hi, int i, int n)
        {
            // ((n - i) * lo + i * hi) / n
            ExactRational span = hi - lo;
            ExactRational frac = ExactRational.Create((BigInteger)i, (BigInteger)n);
            return lo + span * frac;
        }

        static double ComputeUniformGridCellVolume(ExactBox3 rootBox, int nx, int ny, int nz, int scaleExp)
        {
            ExactRational dx = rootBox.MaxX - rootBox.MinX;
            ExactRational dy = rootBox.MaxY - rootBox.MinY;
            ExactRational dz = rootBox.MaxZ - rootBox.MinZ;
            ExactRational vol = dx * dy * dz;
            BigInteger denom = vol.Den * (BigInteger)nx * (BigInteger)ny * (BigInteger)nz;
            return vol.Sign == 0 ? 0.0 : ExactPoint3.ToDouble(vol.Num, denom, 3 * scaleExp);
        }
    }
}
