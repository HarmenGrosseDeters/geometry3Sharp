// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using g3;
using g3.CoreMathPort;

// Tetrahedralization: size fields, the wrap's alpha and the estimate of the tet count
namespace gs
{
    public partial class MeshTetrahedralization
    {
        MeshAlphaWrap MakeWrap(Func<Vector3d, double> alphaField, double surfaceAngle)
        {
            double ra = targetAlphaOverride > 0 ? targetAlphaOverride : RelativeAlpha;
            return new MeshAlphaWrap(Mesh) { RelativeAlpha = ra, RelativeOffset = RelativeOffset, CancelF = CancelF, MaxThreads = MaxThreads, GuardNarrowPassages = WrapGuardNarrowPassages,
                RefineMinAngleDegrees = surfaceAngle, AlphaField = alphaField, CenterInput = false, Shared = shared, MeasureLostSurface = false };
        }

        const int DeviationSamples = 20000;
        const double LocalAlphaGradation = 0.25, LocalAlphaMaxRefinement = 4;

        double SizeAlphaFloor(double a0, double usedOffset)
        {
            double f = MinSizeFactor > 0 ? MinSizeFactor : 0.25;
            double sizeMin = f < 0.25 ? BoundaryAlphaPerSize * f * a0 : Math.Max(a0 / LocalAlphaMaxRefinement, BoundaryAlphaPerSize * f * a0);
            return Math.Max(sizeMin, MeshAlphaWrap.AlphaFieldFloorOffsets * usedOffset);
        }

        /// <summary>
        /// The passes of MaxSurfaceDeviation: starting from the uniform wrap (wrap), measure the distance d_j of fixed area-weighted input samples
        /// to the wrap's surface, give the samples farther than the tolerance T the alpha alpha_j = alpha * T / d_j (at least alpha / 4; with the
        /// next pass the smaller of the old alpha_j and the rule on the new distance), and wrap again with the graded field. false: a wrap failed or
        /// was cancelled (wrap is then that wrap).
        /// </summary>
        bool RefineAlpha(ref MeshAlphaWrap wrap, double surfaceAngle)
        {
            double a0 = wrap.UsedAlpha, tol = Math.Max(MaxSurfaceDeviation, 2 * wrap.UsedOffset);
            // (the wrap clamps a local alpha to 3 offsets: nothing to refine if alpha is not above that)
            double aMin = Math.Max(a0 / LocalAlphaMaxRefinement, MeshAlphaWrap.AlphaFieldFloorOffsets * wrap.UsedOffset);
            Vector3d[] pos = AlphaSizeField.Samples(Mesh, DeviationSamples);
            int passes = LocalAlphaPasses >= 1 && LocalAlphaPasses <= 3 ? LocalAlphaPasses : 1;
            if (pos.Length == 0 || !(aMin > 0) || !(aMin < a0))
                return true;
            var aj = new double[pos.Length];
            // BoundaryFollowsSize: start from its alphas (the wrap measured first is the size's); then only samples refined beyond them count, and a
            // pass that refines none does not wrap again (its field would be the one already wrapped)
            bool seeded = sizeAlphas != null && sizeAlphas.Length == aj.Length;
            double fieldMin = seeded ? Math.Min(aMin, SizeAlphaFloor(a0, wrap.UsedOffset)) : aMin;
            for (int i = 0; i < aj.Length; ++i) aj[i] = seeded ? Math.Min(a0, Math.Max(fieldMin, sizeAlphas[i])) : a0;
            AlphaSizeField field = null;
            int executed = 0;
            long refined = 0;
            for (int pass = 0; pass < passes; ++pass) {
                var tree = new DMeshAABBTree3(wrap.Result, true);
                long changed = 0;
                for (int i = 0; i < pos.Length; ++i) {
                    if ((i & 255) == 0 && CancelF()) { localCancelled = true; return false; }
                    tree.FindNearestTriangle(pos[i], out double d2);
                    double next0 = NextAlpha(aj[i], Math.Sqrt(d2), tol, aMin);
                    if (next0 < aj[i]) changed++;
                    aj[i] = next0;
                }
                if (seeded) {
                    if (changed == 0) break;
                    // the samples refined beyond the size alphas, thinned as AlphaSizeField.FineSamples (the unit of the count without the size)
                    var beyond = new double[aj.Length];
                    for (int i = 0; i < aj.Length; ++i) beyond[i] = aj[i] < Math.Min(a0, Math.Max(fieldMin, sizeAlphas[i])) ? aj[i] : a0;
                    refined = new AlphaSizeField(pos, beyond, a0, aMin, gradation).FineSamples;
                }
                field = new AlphaSizeField(pos, aj, a0, fieldMin, gradation);
                if (field.FineSamples == 0)
                    break;
                MeshAlphaWrap next = MakeWrap(field.At, surfaceAngle);
                if (LocalWrapMaxSteinerPoints > 0) next.MaxSteinerPoints = LocalWrapMaxSteinerPoints;
                bool ok = next.Compute();
                if (next.Status == MeshAlphaWrap.WrapStatus.Cancelled) { wrap = next; return false; }
                if (!ok || next.Status != MeshAlphaWrap.WrapStatus.Success) {
                    // a refined wrap that failed (eg its point limit): the last successful wrap is the result, and the run says so (the same call without
                    // the option succeeds, so it must not fail with it)
                    localWrapFailedStatus = (long)next.Status;
                    break;
                }
                wrap = next;
                executed++;
            }
            localAlphaPasses = executed; localFineSamples = seeded ? refined : field == null ? 0 : field.FineSamples;
            return true;
        }
        // BoundaryFollowsSize: the alphas of the input samples (BoundaryAlphaPerSize * size, clamped), also the start of RefineAlpha; null = none
        double[] sizeAlphas;
        AlphaSizeField sizeCurvField;
        long sizeFineSamples;
        bool sizeWrapFailed, sizeRan;

        /// <summary>
        /// BoundaryFollowsSize: the wrap once more with a local alpha of BoundaryAlphaPerSize times the wanted size at the input samples (the
        /// samples of MaxSurfaceDeviation, the field AlphaSizeField). The size is TargetEdgeLength, SizeFunction, and CurvatureSizingFactor
        /// (the smaller; an invalid function value gives none), as the refinement uses them. false: cancelled (wrap is then that wrap); a failed wrap keeps the uniform one.
        /// </summary>
        bool FollowSize(ref MeshAlphaWrap wrap, double surfaceAngle)
        {
            double a0 = wrap.UsedAlpha;
            double aMin = SizeAlphaFloor(a0, wrap.UsedOffset);
            if (!(aMin > 0) || !(aMin < a0)) return true;
            Vector3d[] pos = AlphaSizeField.Samples(Mesh, DeviationSamples);
            if (pos.Length == 0) return true;
            double scale = targetSizeScale;
            bool scaled = scale != 1.0;
            double h = TargetEdgeLength > 0 && !double.IsInfinity(TargetEdgeLength) ? (scaled ? scale * TargetEdgeLength : TargetEdgeLength) : double.PositiveInfinity;
            AlphaSizeField curvField = null;
            if (CurvatureSizingFactor > 0 && !double.IsInfinity(CurvatureSizingFactor) && wrap.Result.VertexCount > 0) {
                curvField = BuildCurvatureField(wrap.Result, a0, scale, scaled);
                if (CancelF()) return false;
            }
            var aj = new double[pos.Length];
            for (int i = 0; i < pos.Length; ++i) {
                if ((i & 255) == 0 && CancelF()) return false;
                double s = h;
                if (curvField != null) {
                    double c = curvField.At(pos[i]);
                    if (c > 0 && !double.IsInfinity(c)) s = Math.Min(s, c);
                }
                if (SizeFunction != null) {
                    double u = SizeFunction(pos[i]);
                    if (u > 0 && !double.IsInfinity(u)) s = Math.Min(s, scaled ? scale * u : u);     // NaN, not positive, infinite: no size from the function here
                }
                double a = BoundaryAlphaPerSize * s;                             // infinity (no size) stays infinity: a0 below
                aj[i] = a < a0 ? Math.Max(aMin, a) : a0;
            }
            sizeAlphas = aj;
            var field = new AlphaSizeField(pos, aj, a0, aMin, gradation);
            sizeFineSamples = field.FineSamples;
            if (field.FineSamples == 0) return true;
            // (with the surface angle refinement, unlike MaxSurfaceDeviation: without it the boundary triangles of the box and the twisted bar of the
            // research note reach a radius-edge of 4 and the tets above the bound rise 4-5x; the field is constant on the surface for a uniform size,
            // and a dihedral miss from the steps of a graded one gets the retry of Compute())
            MeshAlphaWrap next = MakeWrap(field.At, surfaceAngle);
            int cap = SizeWrapMaxSteinerPoints > 0 ? SizeWrapMaxSteinerPoints : LocalWrapMaxSteinerPoints;
            if (cap > 0) next.MaxSteinerPoints = cap;
            bool ok = next.Compute();
            if (next.Status == MeshAlphaWrap.WrapStatus.Cancelled) { wrap = next; return false; }
            if (!ok || next.Status != MeshAlphaWrap.WrapStatus.Success) { sizeWrapFailed = true; sizeAlphas = null; return true; }   // the uniform wrap, also for MaxSurfaceDeviation
            wrap = next;
            sizeCurvField = curvField;
            return true;
        }

        /// <summary>
        /// the alpha of a sample after a pass (tests): unchanged if the wrap is within the tolerance of it, else alphaJ * tol / d (the alpha it was wrapped with, scaled
        /// by how far the distance is above the tolerance; alphaJ is alpha at the first pass), at least aMin, and never above the old alphaJ, so a later pass never
        /// makes a sample coarser, also where the pass before got it within the tolerance. Written as alphaJ * (tol / d): no overflow of the product at extreme scales.
        /// </summary>
        internal static double NextAlpha(double alphaJ, double d, double tol, double aMin)
        {
            return d > tol ? Math.Min(alphaJ, Math.Max(aMin, alphaJ * (tol / d))) : alphaJ;
        }

        // Portable cube root via CoreMath.Exp(CoreMath.Log(x) / 3.0): cross-platform bit-identical, not a correctly rounded exact cbrt.
        static double Cbrt(double x) => x > 0 && !double.IsInfinity(x) ? CoreMath.Exp(CoreMath.Log(x) / 3.0) : 0;

        static double TargetRelativeAlpha(double hRel, double minRA, double maxRA)
        {
            double ra = hRel > 0 ? 1.0 / (2.0 * hRel) : maxRA;
            if (double.IsNaN(ra) || double.IsInfinity(ra)) ra = maxRA;
            return Math.Max(minRA, Math.Min(maxRA, ra));
        }

        static double RatioError(int actual, int target)
        {
            if (actual <= 0) return double.PositiveInfinity;
            double a = actual, t = target;
            return a >= t ? a / t : t / a;
        }

        static double TetMeshVolumeUnit(TetMesh3 mesh, int scaleExp)
        {
            if (mesh == null || mesh.Tets.Count == 0) return 0;
            double vol6 = 0;
            foreach (Index4i t in mesh.Tets) {
                Vector3d va = mesh.Vertices[t.a], vb = mesh.Vertices[t.b], vc = mesh.Vertices[t.c], vd = mesh.Vertices[t.d];
                Vector3d a = new Vector3d(ExactPoint3.ScaleB(va.x, -scaleExp), ExactPoint3.ScaleB(va.y, -scaleExp), ExactPoint3.ScaleB(va.z, -scaleExp));
                Vector3d b = new Vector3d(ExactPoint3.ScaleB(vb.x, -scaleExp), ExactPoint3.ScaleB(vb.y, -scaleExp), ExactPoint3.ScaleB(vb.z, -scaleExp)) - a;
                Vector3d c = new Vector3d(ExactPoint3.ScaleB(vc.x, -scaleExp), ExactPoint3.ScaleB(vc.y, -scaleExp), ExactPoint3.ScaleB(vc.z, -scaleExp)) - a;
                Vector3d d = new Vector3d(ExactPoint3.ScaleB(vd.x, -scaleExp), ExactPoint3.ScaleB(vd.y, -scaleExp), ExactPoint3.ScaleB(vd.z, -scaleExp)) - a;
                vol6 += Math.Abs(b.Dot(c.Cross(d)));
            }
            return vol6 / 6.0;
        }

        internal static int Pow2Exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }

        // Scale-invariant dimensionless volume fraction phi = V / D^3 over used triangle vertices (exact under 2^k scaling).
        static bool EstimateDimensionlessVolume(DMesh3 mesh, bool fillEnclosedCavities, out double phi, out double diagUnit, out int scaleExp, out bool exactVol)
        {
            phi = 0; diagUnit = 0; scaleExp = 0; exactVol = false;
            if (mesh == null || mesh.TriangleCount == 0) return false;
            Vector3d bmin = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d bmax = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in mesh.TriangleIndices()) {
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite) return false;
                if (a.x < bmin.x) bmin.x = a.x; if (a.x > bmax.x) bmax.x = a.x;
                if (a.y < bmin.y) bmin.y = a.y; if (a.y > bmax.y) bmax.y = a.y;
                if (a.z < bmin.z) bmin.z = a.z; if (a.z > bmax.z) bmax.z = a.z;
                if (b.x < bmin.x) bmin.x = b.x; if (b.x > bmax.x) bmax.x = b.x;
                if (b.y < bmin.y) bmin.y = b.y; if (b.y > bmax.y) bmax.y = b.y;
                if (b.z < bmin.z) bmin.z = b.z; if (b.z > bmax.z) bmax.z = b.z;
                if (c.x < bmin.x) bmin.x = c.x; if (c.x > bmax.x) bmax.x = c.x;
                if (c.y < bmin.y) bmin.y = c.y; if (c.y > bmax.y) bmax.y = c.y;
                if (c.z < bmin.z) bmin.z = c.z; if (c.z > bmax.z) bmax.z = c.z;
            }
            double hx = 0.5 * bmax.x - 0.5 * bmin.x;
            double hy = 0.5 * bmax.y - 0.5 * bmin.y;
            double hz = 0.5 * bmax.z - 0.5 * bmin.z;
            double maxHalf = Math.Max(hx, Math.Max(hy, hz));
            if (!(maxHalf > 0) || double.IsInfinity(maxHalf)) return false;
            scaleExp = Pow2Exp(maxHalf);
            Vector3d minUnit = new Vector3d(ExactPoint3.ScaleB(bmin.x, -scaleExp), ExactPoint3.ScaleB(bmin.y, -scaleExp), ExactPoint3.ScaleB(bmin.z, -scaleExp));
            Vector3d maxUnit = new Vector3d(ExactPoint3.ScaleB(bmax.x, -scaleExp), ExactPoint3.ScaleB(bmax.y, -scaleExp), ExactPoint3.ScaleB(bmax.z, -scaleExp));
            Vector3d spanUnit = maxUnit - minUnit;
            diagUnit = spanUnit.Length;
            if (!(diagUnit > 0) || double.IsInfinity(diagUnit)) return false;
            double vUnit = 0;
            if (mesh.IsClosed()) {
                // Sum |signed volume| per connected component so disjoint oppositely oriented shells do not cancel.
                // When FillEnclosedCavities is true, enclosed inner cavities are filled by the wrap, so exclude them from the sum.
                var visited = new bool[mesh.MaxTriangleID];
                var stack = new Stack<int>();
                var comps = new List<(int seed, double absVol6)>();
                foreach (int seed in mesh.TriangleIndices()) {
                    if (visited[seed]) continue;
                    visited[seed] = true;
                    stack.Push(seed);
                    double compVol6 = 0;
                    while (stack.Count > 0) {
                        int tid = stack.Pop();
                        mesh.GetTriVertices(tid, ref a, ref b, ref c);
                        Vector3d pa = new Vector3d(ExactPoint3.ScaleB(a.x, -scaleExp), ExactPoint3.ScaleB(a.y, -scaleExp), ExactPoint3.ScaleB(a.z, -scaleExp)) - minUnit;
                        Vector3d pb = new Vector3d(ExactPoint3.ScaleB(b.x, -scaleExp), ExactPoint3.ScaleB(b.y, -scaleExp), ExactPoint3.ScaleB(b.z, -scaleExp)) - minUnit;
                        Vector3d pc = new Vector3d(ExactPoint3.ScaleB(c.x, -scaleExp), ExactPoint3.ScaleB(c.y, -scaleExp), ExactPoint3.ScaleB(c.z, -scaleExp)) - minUnit;
                        compVol6 += pa.Dot(pb.Cross(pc));
                        Index3i nbrs = mesh.GetTriNeighbourTris(tid);
                        if (nbrs.a >= 0 && !visited[nbrs.a]) { visited[nbrs.a] = true; stack.Push(nbrs.a); }
                        if (nbrs.b >= 0 && !visited[nbrs.b]) { visited[nbrs.b] = true; stack.Push(nbrs.b); }
                        if (nbrs.c >= 0 && !visited[nbrs.c]) { visited[nbrs.c] = true; stack.Push(nbrs.c); }
                    }
                    comps.Add((seed, Math.Abs(compVol6)));
                }
                bool[] cavityTri = null;
                if (fillEnclosedCavities && comps.Count > 1) {
                    List<(int[] Cavity, int[] Encloser)> cavities = MeshPostRepairCleanup.FindEnclosedCavities(mesh);
                    if (cavities.Count > 0) {
                        cavityTri = new bool[mesh.MaxTriangleID];
                        foreach (var (cav, _) in cavities)
                            foreach (int tid in cav) cavityTri[tid] = true;
                    }
                }
                double totalVol6 = 0;
                foreach (var (seed, absVol6) in comps)
                    if (cavityTri == null || !cavityTri[seed]) totalVol6 += absVol6;
                vUnit = totalVol6 / 6.0;
                exactVol = vUnit > 0 && !double.IsInfinity(vUnit);
            }
            double d3 = diagUnit * diagUnit * diagUnit;
            if (!exactVol) {
                vUnit = 0.5 * spanUnit.x * spanUnit.y * spanUnit.z;
                if (!(vUnit > 0) || double.IsInfinity(vUnit))
                    vUnit = 0.01 * d3;
            }
            phi = Math.Max(1e-6, Math.Min(1.0, vUnit / d3));
            return true;
        }
        const double CreaseSteinerPerVertex = 0.25;

        // S1-F: the feature pass on a copy of the wrap's surface, recovered into a labelled Delaunay3; null (S1-R) if the pass changes nothing or the recovery fails
        Delaunay3 FeaturedTriangulation(MeshAlphaWrap wrap)
        {
            creaseCounts = new Dictionary<string, long>();
            var fp = new AlphaWrapFeaturePass(new DMesh3(wrap.Result, true), Mesh, wrap.UsedAlpha, wrap.UsedOffset) {
                CancelF = CancelF, CreaseAngleDegrees = CreaseAngleDegrees, MaxThreads = MaxThreads };
            if (!fp.Compute() || CancelF()) return null;
            if (fp.TotalChanges == 0) return null;
            double floor = MinFeatureFactor * Math.Min(wrap.UsedOffset, wrap.UsedAlpha - wrap.UsedOffset);
            TetFeatureSurface r = TetFeatureSurface.Recover(fp.Mesh, floor, CreaseSteinerLimit >= 0 ? CreaseSteinerLimit : 100 + (int)(CreaseSteinerPerVertex * fp.Mesh.VertexCount), CancelF, Mesh);
            if (r == null) { creaseCounts["crease_recovery_failed"] = 1; return null; }
            creaseCounts["crease_recovered"] = 1;
            creaseCounts["crease_flips"] = r.Flips; creaseCounts["crease_steiner"] = r.Steiner;
            creaseCounts["crease_missing_triangles"] = r.MissingTrianglesBefore; creaseCounts["crease_missing_edges"] = r.MissingEdgesBefore;
            return r.Dt;
        }

        internal delegate double SizeField(Vector3d p, out bool invalid);

        AlphaSizeField BuildCurvatureField(DMesh3 surface, double usedAlpha, double scale, bool scaled)
        {
            if (surface == null || surface.VertexCount == 0) return null;
            MeshPrincipalCurvature pc = MeshPrincipalCurvature.Compute(surface, CurvatureSmoothingRounds);
            double minSize = (MinSizeFactor > 0 ? MinSizeFactor : 0.25) * usedAlpha;
            bool graded = GradingFactor > 0 && !double.IsInfinity(GradingFactor);
            double curvSlope = graded ? GradingFactor : DefaultCurvatureGrading;
            if (scaled) curvSlope *= scale;
            double cf = scaled ? scale * CurvatureSizingFactor : CurvatureSizingFactor;
            var posList = new List<Vector3d>(surface.VertexCount);
            var sizeList = new List<double>(surface.VertexCount);
            foreach (int v in surface.VertexIndices()) {
                if (!pc.Valid[v]) continue;
                double k1 = pc.K1[v], k2 = pc.K2[v];
                if (double.IsNaN(k1) || double.IsInfinity(k1) || double.IsNaN(k2) || double.IsInfinity(k2)) continue;
                double kmax = Math.Max(Math.Abs(k1), Math.Abs(k2));
                if (!(kmax > 0)) continue;
                double hv = cf / kmax;
                if (double.IsNaN(hv) || double.IsInfinity(hv)) continue;
                posList.Add(surface.GetVertex(v));
                sizeList.Add(Math.Max(minSize, hv));
            }
            return posList.Count > 0 ? new AlphaSizeField(posList.ToArray(), sizeList.ToArray(), 1048576.0 * usedAlpha, minSize, curvSlope) : null;
        }

        // the size field of the options set (the smallest size at a point), or false if none is; sizes are not clamped here (the refiner does)
        bool BuildSizeField(MeshAlphaWrap wrap, out SizeField field)
        {
            field = null;
            double scale = targetSizeScale;
            bool scaled = scale != 1.0;
            double h = TargetEdgeLength;
            bool uniform = h > 0 && !double.IsInfinity(h);
            if (uniform && scaled) h *= scale;
            bool user = SizeFunction != null;
            bool graded = GradingFactor > 0 && !double.IsInfinity(GradingFactor);
            bool curv = CurvatureSizingFactor > 0 && !double.IsInfinity(CurvatureSizingFactor);
            // Apply targetEdgeOverride as the uniform background size unless the caller already supplied a full spatial field
            // (TargetEdgeLength, SizeFunction, or GradingFactor), so their coarse regions are not flattened and scale cleanly by targetSizeScale.
            if (!uniform && !user && !graded && targetEdgeOverride > 0 && !double.IsInfinity(targetEdgeOverride)) {
                h = targetEdgeOverride;
                uniform = true;
            }
            if (!uniform && !user && !graded && !curv) return false;
            DMesh3 surface = wrap.Result;
            DMeshAABBTree3 tree = null;
            double h0 = 0, g = GradingFactor;
            double h0Scale = scaled && targetFirstAlpha > 0 && wrap.UsedAlpha > 0 ? scale * (targetFirstAlpha / wrap.UsedAlpha) : scale;
            if (graded) {
                double sum = 0; int n = 0;
                foreach (int e in surface.EdgeIndices()) { Index2i v = surface.GetEdgeV(e); sum += surface.GetVertex(v.a).Distance(surface.GetVertex(v.b)); n++; }
                h0 = n > 0 ? sum / n : wrap.UsedAlpha;
                tree = new DMeshAABBTree3(surface, true);
            }
            AlphaSizeField curvField = curv && surface.VertexCount > 0 ? (sizeCurvField ?? BuildCurvatureField(surface, wrap.UsedAlpha, scale, scaled)) : null;
            Func<Vector3d, double> f = SizeFunction;
            field = (Vector3d p, out bool invalid) => {
                invalid = false;
                double s = double.PositiveInfinity;
                if (uniform) s = h;
                if (graded) {
                    int tid = tree.FindNearestTriangle(p);
                    double d = tid < 0 ? 0 : Math.Sqrt(MeshQueries.TriDistanceSqr(surface, tid, p));
                    double gd = scaled ? h0Scale * h0 + (scale * g) * d : h0 + g * d;
                    s = Math.Min(s, gd);
                }
                if (curvField != null)
                    s = Math.Min(s, curvField.At(p));
                if (user) {
                    double u = f(p);
                    if (double.IsNaN(u) || u <= 0 || double.IsInfinity(u)) invalid = true;     // no size from the function here; the other sources stay
                    else s = Math.Min(s, scaled ? scale * u : u);
                }
                return s;
            };
            return true;
        }
    }
}
