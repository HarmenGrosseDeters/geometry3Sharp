using System;
using System.Collections.Generic;
using g3;

namespace DamageStudy
{
    public sealed class BooleanJudgeResult
    {
        public JudgeVerdict Verdict;
        public string Reasons;
        public TopologySummary RepTopo;
        public int BaseBodies;
        public int BaseHollows;
        public bool TopoMatchesBase;
        public double RefVolume;
        public double RepVolume;
        public double RelVolError;
        public double RefToRepFarShare;
        public double UndamagedRefToRepFarShare;
        public double RepToRefFarShare;
        public double RepFarOutsideHoleShare;
        public double InOutIoU;
        public double NearSurfaceDisagree;
    }

    public static class BooleanJudge
    {
        public enum BoolOp
        {
            Union,
            Difference,
            Intersection
        }

        static double Halton(int index, int b)
        {
            double f = 1.0, r = 0.0;
            while (index > 0)
            {
                f /= b;
                r += f * (index % b);
                index /= b;
            }
            return r;
        }

        static bool EvalOp(bool inA, bool inB, BoolOp op)
        {
            switch (op)
            {
                case BoolOp.Union: return inA || inB;
                case BoolOp.Intersection: return inA && inB;
                case BoolOp.Difference: return inA && !inB;
                default: throw new ArgumentOutOfRangeException(nameof(op));
            }
        }

        public static double EstimateIntersectionVolume(RawMesh m1, RawBvh b1, RawMesh m2, RawBvh b2, int nSamples = 32768)
        {
            double ox0 = Math.Max(m1.MinX, m2.MinX);
            double oy0 = Math.Max(m1.MinY, m2.MinY);
            double oz0 = Math.Max(m1.MinZ, m2.MinZ);
            double ox1 = Math.Min(m1.MaxX, m2.MaxX);
            double oy1 = Math.Min(m1.MaxY, m2.MaxY);
            double oz1 = Math.Min(m1.MaxZ, m2.MaxZ);
            if (!(ox1 > ox0 && oy1 > oy0 && oz1 > oz0)) return 0.0;
            int inBoth = 0;
            for (int i = 1; i <= nSamples; ++i)
            {
                double px = ox0 + Halton(i, 2) * (ox1 - ox0);
                double py = oy0 + Halton(i, 3) * (oy1 - oy0);
                double pz = oz0 + Halton(i, 5) * (oz1 - oz0);
                if (b1.IsInside(px, py, pz, 3) && b2.IsInside(px, py, pz, 3))
                    inBoth++;
            }
            return ((double)inBoth / nSamples) * (ox1 - ox0) * (oy1 - oy0) * (oz1 - oz0);
        }

        struct SurfSample
        {
            public double X, Y, Z;
            public double Nx, Ny, Nz;
            public bool Damaged;
        }

        static List<SurfSample> SampleRawSurface(RawMesh m, int count, bool[] damagedMask, uint seed)
        {
            var samples = new List<SurfSample>(count);
            if (m == null || m.TriCount == 0 || m.TotalArea <= 0) return samples;
            double[] cdf = new double[m.TriCount];
            double acc = 0.0;
            for (int t = 0; t < m.TriCount; ++t)
            {
                int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
                double e1x = m.Vx[b] - m.Vx[a], e1y = m.Vy[b] - m.Vy[a], e1z = m.Vz[b] - m.Vz[a];
                double e2x = m.Vx[c] - m.Vx[a], e2y = m.Vy[c] - m.Vy[a], e2z = m.Vz[c] - m.Vz[a];
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                acc += 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
                cdf[t] = acc;
            }
            if (acc <= 0) return samples;

            var rng = new Random((int)seed);
            for (int i = 0; i < count; ++i)
            {
                double u = ((i + rng.NextDouble()) / count) * acc;
                int idx = Array.BinarySearch(cdf, u);
                if (idx < 0) idx = ~idx;
                if (idx >= m.TriCount) idx = m.TriCount - 1;

                double r1 = Math.Sqrt(rng.NextDouble());
                double r2 = rng.NextDouble();
                double wa = 1.0 - r1;
                double wb = r1 * (1.0 - r2);
                double wc = r1 * r2;

                int a = m.Ta[idx], b = m.Tb[idx], c = m.Tc[idx];
                double e1x = m.Vx[b] - m.Vx[a], e1y = m.Vy[b] - m.Vy[a], e1z = m.Vz[b] - m.Vz[a];
                double e2x = m.Vx[c] - m.Vx[a], e2y = m.Vy[c] - m.Vy[a], e2z = m.Vz[c] - m.Vz[a];
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                double nlen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > 0) { nx /= nlen; ny /= nlen; nz /= nlen; }

                samples.Add(new SurfSample
                {
                    X = wa * m.Vx[a] + wb * m.Vx[b] + wc * m.Vx[c],
                    Y = wa * m.Vy[a] + wb * m.Vy[b] + wc * m.Vy[c],
                    Z = wa * m.Vz[a] + wb * m.Vz[b] + wc * m.Vz[c],
                    Nx = nx, Ny = ny, Nz = nz,
                    Damaged = damagedMask != null && idx < damagedMask.Length && damagedMask[idx]
                });
            }
            return samples;
        }

        static void ComputeBox(RawMesh m, out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ)
        {
            minX = m.MinX; minY = m.MinY; minZ = m.MinZ;
            maxX = m.MaxX; maxY = m.MaxY; maxZ = m.MaxZ;
        }

        static void ExpandBox(RawMesh m, ref double minX, ref double minY, ref double minZ, ref double maxX, ref double maxY, ref double maxZ)
        {
            if (m.MinX < minX) minX = m.MinX; if (m.MaxX > maxX) maxX = m.MaxX;
            if (m.MinY < minY) minY = m.MinY; if (m.MaxY > maxY) maxY = m.MaxY;
            if (m.MinZ < minZ) minZ = m.MinZ; if (m.MaxZ > maxZ) maxZ = m.MaxZ;
        }

        public static double EstimateExpectedVolume(
            RawMesh refA, RawBvh bvhA,
            RawMesh refB, RawBvh bvhB,
            RawMesh addedBody, RawBvh addedBvh, int damagedSide,
            BoolOp op, double cachedRefABVol = -1.0)
        {
            if (addedBody == null || addedBvh == null)
            {
                double vAB = cachedRefABVol >= 0.0 ? cachedRefABVol : EstimateIntersectionVolume(refA, bvhA, refB, bvhB, 32768);
                switch (op)
                {
                    case BoolOp.Union: return Math.Max(0.0, refA.SignedVolume + refB.SignedVolume - vAB);
                    case BoolOp.Intersection: return Math.Max(0.0, vAB);
                    case BoolOp.Difference: return Math.Max(0.0, refA.SignedVolume - vAB);
                    default: throw new ArgumentOutOfRangeException(nameof(op));
                }
            }

            // Inclusion-exclusion with addedBody on damagedSide (A_eff = A U Add, or B_eff = B U Add)
            bool addOnA = damagedSide == 0;
            RawMesh host = addOnA ? refA : refB;
            RawBvh hostBvh = addOnA ? bvhA : bvhB;
            RawMesh other = addOnA ? refB : refA;
            RawBvh otherBvh = addOnA ? bvhB : bvhA;

            double vHostAdd = EstimateIntersectionVolume(host, hostBvh, addedBody, addedBvh, 16384);
            double vHostEff = Math.Max(0.0, host.SignedVolume + addedBody.SignedVolume - vHostAdd);
            double vHostOther = cachedRefABVol >= 0.0 ? cachedRefABVol : EstimateIntersectionVolume(refA, bvhA, refB, bvhB, 32768);
            double vAddOther = EstimateIntersectionVolume(addedBody, addedBvh, other, otherBvh, 16384);

            // |host U add| ∩ |other| = |host ∩ other| + |add ∩ other| - |host ∩ add ∩ other|
            double ox0 = Math.Max(Math.Max(host.MinX, addedBody.MinX), other.MinX);
            double oy0 = Math.Max(Math.Max(host.MinY, addedBody.MinY), other.MinY);
            double oz0 = Math.Max(Math.Max(host.MinZ, addedBody.MinZ), other.MinZ);
            double ox1 = Math.Min(Math.Min(host.MaxX, addedBody.MaxX), other.MaxX);
            double oy1 = Math.Min(Math.Min(host.MaxY, addedBody.MaxY), other.MaxY);
            double oz1 = Math.Min(Math.Min(host.MaxZ, addedBody.MaxZ), other.MaxZ);
            double vTriple = 0.0;
            if (ox1 > ox0 && oy1 > oy0 && oz1 > oz0)
            {
                const int n3 = 16384;
                int inAll = 0;
                for (int i = 1; i <= n3; ++i)
                {
                    double px = ox0 + Halton(i, 2) * (ox1 - ox0);
                    double py = oy0 + Halton(i, 3) * (oy1 - oy0);
                    double pz = oz0 + Halton(i, 5) * (oz1 - oz0);
                    if (hostBvh.IsInside(px, py, pz, 3) && addedBvh.IsInside(px, py, pz, 3) && otherBvh.IsInside(px, py, pz, 3))
                        inAll++;
                }
                vTriple = ((double)inAll / n3) * (ox1 - ox0) * (oy1 - oy0) * (oz1 - oz0);
            }

            double vEffA = addOnA ? vHostEff : refA.SignedVolume;
            double vEffB = addOnA ? refB.SignedVolume : vHostEff;
            double vEffAB = Math.Max(0.0, vHostOther + vAddOther - vTriple);
            switch (op)
            {
                case BoolOp.Union: return Math.Max(0.0, vEffA + vEffB - vEffAB);
                case BoolOp.Intersection: return Math.Max(0.0, vEffAB);
                case BoolOp.Difference: return Math.Max(0.0, vEffA - vEffAB);
                default: throw new ArgumentOutOfRangeException(nameof(op));
            }
        }

        public static BooleanJudgeResult Judge(
            RawMesh refA, RawBvh bvhA,
            RawMesh refB, RawBvh bvhB,
            BoolOp op,
            RawMesh repMesh,
            RawMesh addedBody, RawBvh addedBvh, int damagedSide,
            bool[] deletedTriMask,
            bool hasHoleDamage,
            double maxVertexJitter,
            uint seed,
            double cachedRefABVol = -1.0,
            int baseBodies = -1,
            int baseHollows = -1,
            int damagedComponents = 0,
            int cleanDamagedSideComponents = 0)
        {
            var res = new BooleanJudgeResult();
            var reasons = new List<string>();

            var repBvh = new RawBvh(repMesh);
            var repTopo = IndependentJudge.AnalyzeTopology(repMesh, repBvh);
            res.RepTopo = repTopo;
            res.RepVolume = repMesh.SignedVolume;
            res.BaseBodies = baseBodies;
            res.BaseHollows = baseHollows;

            bool hasAdded = addedBody != null && addedBvh != null;
            bool addOnA = hasAdded && damagedSide == 0;
            bool addOnB = hasAdded && damagedSide == 1;

            // Active bounding box for the boolean result
            double minX, minY, minZ, maxX, maxY, maxZ;
            ComputeBox(refA, out minX, out minY, out minZ, out maxX, out maxY, out maxZ);
            if (addOnA) ExpandBox(addedBody, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
            double bMinX = refB.MinX, bMinY = refB.MinY, bMinZ = refB.MinZ;
            double bMaxX = refB.MaxX, bMaxY = refB.MaxY, bMaxZ = refB.MaxZ;
            if (addOnB) ExpandBox(addedBody, ref bMinX, ref bMinY, ref bMinZ, ref bMaxX, ref bMaxY, ref bMaxZ);

            double actMinX, actMinY, actMinZ, actMaxX, actMaxY, actMaxZ;
            if (op == BoolOp.Union)
            {
                actMinX = Math.Min(minX, bMinX); actMinY = Math.Min(minY, bMinY); actMinZ = Math.Min(minZ, bMinZ);
                actMaxX = Math.Max(maxX, bMaxX); actMaxY = Math.Max(maxY, bMaxY); actMaxZ = Math.Max(maxZ, bMaxZ);
            }
            else if (op == BoolOp.Difference)
            {
                actMinX = minX; actMinY = minY; actMinZ = minZ;
                actMaxX = maxX; actMaxY = maxY; actMaxZ = maxZ;
            }
            else // Intersection
            {
                actMinX = Math.Max(minX, bMinX); actMinY = Math.Max(minY, bMinY); actMinZ = Math.Max(minZ, bMinZ);
                actMaxX = Math.Min(maxX, bMaxX); actMaxY = Math.Min(maxY, bMaxY); actMaxZ = Math.Min(maxZ, bMaxZ);
            }
            double diag = Math.Sqrt(
                Math.Max(0.0, actMaxX - actMinX) * Math.Max(0.0, actMaxX - actMinX) +
                Math.Max(0.0, actMaxY - actMinY) * Math.Max(0.0, actMaxY - actMinY) +
                Math.Max(0.0, actMaxZ - actMinZ) * Math.Max(0.0, actMaxZ - actMinZ));
            if (diag <= 0) diag = Math.Max(refA.Diag, refB.Diag);

            double refVol = EstimateExpectedVolume(refA, bvhA, refB, bvhB, addedBody, addedBvh, damagedSide, op, cachedRefABVol);
            res.RefVolume = refVol;

            // Hard mesh validity checks
            if (!repTopo.AllFinite || repMesh.TriCount == 0)
            {
                if (refVol > 0) reasons.Add("empty_or_nonfinite");
                else { res.Verdict = JudgeVerdict.Right; res.Reasons = "ok_empty"; return res; }
            }
            if (repTopo.DegenerateTris > 0) reasons.Add("degenerate_tris=" + repTopo.DegenerateTris);
            if (repTopo.BoundaryEdges > 0) reasons.Add("open_boundary_edges=" + repTopo.BoundaryEdges);
            if (repTopo.NonManifoldEdges > 0) reasons.Add("nonmanifold_edges=" + repTopo.NonManifoldEdges);
            if (repTopo.SelfIntersections > 0) reasons.Add("self_intersections");
            if (!repTopo.OrientationConsistent) reasons.Add("inverted_orientation");

            if (reasons.Count > 0)
            {
                res.Verdict = JudgeVerdict.Wrong;
                res.Reasons = string.Join(";", reasons);
                return res;
            }

            // Compute hole padded box on the damaged input
            RawMesh dmgRef = damagedSide == 0 ? refA : refB;
            double delMinX = double.PositiveInfinity, delMinY = double.PositiveInfinity, delMinZ = double.PositiveInfinity;
            double delMaxX = double.NegativeInfinity, delMaxY = double.NegativeInfinity, delMaxZ = double.NegativeInfinity;
            if (deletedTriMask != null)
            {
                for (int t = 0; t < dmgRef.TriCount; ++t)
                {
                    if (!deletedTriMask[t]) continue;
                    int[] vs = { dmgRef.Ta[t], dmgRef.Tb[t], dmgRef.Tc[t] };
                    for (int k = 0; k < 3; ++k)
                    {
                        double x = dmgRef.Vx[vs[k]], y = dmgRef.Vy[vs[k]], z = dmgRef.Vz[vs[k]];
                        if (x < delMinX) delMinX = x; if (x > delMaxX) delMaxX = x;
                        if (y < delMinY) delMinY = y; if (y > delMaxY) delMaxY = y;
                        if (z < delMinZ) delMinZ = z; if (z > delMaxZ) delMaxZ = z;
                    }
                }
            }
            double holePad = 0.02 * diag;
            double seamTol = 1e-4 * diag;
            double seamTolSq = seamTol * seamTol;
            double surfTol = Math.Max(0.01 * diag, 1.5 * maxVertexJitter);
            double surfTolSq = surfTol * surfTol;

            // Sample expected boundary surface from A, B, and optional addedBody
            var expSamples = new List<SurfSample>(4096);
            var sA = SampleRawSurface(refA, 2560, damagedSide == 0 ? deletedTriMask : null, seed ^ 0x1234567u);
            for (int i = 0; i < sA.Count; ++i)
            {
                var s = sA[i];
                if (addOnA && addedBvh.IsInside(s.X, s.Y, s.Z, 3)) continue;
                if (bvhB.NearestDistanceSq(s.X, s.Y, s.Z) <= seamTolSq) continue;
                bool inB = bvhB.IsInside(s.X, s.Y, s.Z, 3) || (addOnB && addedBvh.IsInside(s.X, s.Y, s.Z, 3));
                bool keep = (op == BoolOp.Union || op == BoolOp.Difference) ? !inB : inB;
                if (keep) expSamples.Add(s);
            }

            var sB = SampleRawSurface(refB, 2560, damagedSide == 1 ? deletedTriMask : null, seed ^ 0x2345678u);
            for (int i = 0; i < sB.Count; ++i)
            {
                var s = sB[i];
                if (addOnB && addedBvh.IsInside(s.X, s.Y, s.Z, 3)) continue;
                if (bvhA.NearestDistanceSq(s.X, s.Y, s.Z) <= seamTolSq) continue;
                bool inA = bvhA.IsInside(s.X, s.Y, s.Z, 3) || (addOnA && addedBvh.IsInside(s.X, s.Y, s.Z, 3));
                bool keep = op == BoolOp.Union ? !inA : inA;
                if (keep)
                {
                    if (op == BoolOp.Difference) { s.Nx = -s.Nx; s.Ny = -s.Ny; s.Nz = -s.Nz; }
                    expSamples.Add(s);
                }
            }

            if (hasAdded)
            {
                double hostArea = addOnA ? refA.TotalArea : refB.TotalArea;
                int addCount = Math.Max(512, Math.Min(2560, (int)(2560.0 * addedBody.TotalArea / Math.Max(1e-12, hostArea))));
                var sAdd = SampleRawSurface(addedBody, addCount, null, seed ^ 0x7654321u);
                for (int i = 0; i < sAdd.Count; ++i)
                {
                    var s = sAdd[i];
                    if (addOnA)
                    {
                        if (bvhA.IsInside(s.X, s.Y, s.Z, 3)) continue;
                        if (bvhB.NearestDistanceSq(s.X, s.Y, s.Z) <= seamTolSq) continue;
                        bool inB = bvhB.IsInside(s.X, s.Y, s.Z, 3);
                        bool keep = (op == BoolOp.Union || op == BoolOp.Difference) ? !inB : inB;
                        if (keep) expSamples.Add(s);
                    }
                    else
                    {
                        if (bvhB.IsInside(s.X, s.Y, s.Z, 3)) continue;
                        if (bvhA.NearestDistanceSq(s.X, s.Y, s.Z) <= seamTolSq) continue;
                        bool inA = bvhA.IsInside(s.X, s.Y, s.Z, 3);
                        bool keep = op == BoolOp.Union ? !inA : inA;
                        if (keep)
                        {
                            if (op == BoolOp.Difference) { s.Nx = -s.Nx; s.Ny = -s.Ny; s.Nz = -s.Nz; }
                            expSamples.Add(s);
                        }
                    }
                }
            }

            int refFarAll = 0, refUndamCount = 0, refUndamFar = 0;
            for (int i = 0; i < expSamples.Count; ++i)
            {
                var s = expSamples[i];
                double d2 = repBvh.NearestDistanceSq(s.X, s.Y, s.Z);
                bool far = d2 > surfTolSq;
                if (far) refFarAll++;
                if (!s.Damaged)
                {
                    refUndamCount++;
                    if (far) refUndamFar++;
                }
            }
            res.RefToRepFarShare = expSamples.Count > 0 ? (double)refFarAll / expSamples.Count : 0.0;
            res.UndamagedRefToRepFarShare = refUndamCount > 0 ? (double)refUndamFar / refUndamCount : 0.0;

            // Reverse direction: samples on repMesh must lie near the ACTIVE boundary of A <op> B
            var repSamples = SampleRawSurface(repMesh, 4096, null, seed ^ 0x9E3779Bu);
            int repFar = 0, repFarOutsideHole = 0;
            for (int i = 0; i < repSamples.Count; ++i)
            {
                var s = repSamples[i];
                double dA = bvhA.NearestDistanceSq(s.X, s.Y, s.Z);
                double dB = bvhB.NearestDistanceSq(s.X, s.Y, s.Z);
                double dAdd = hasAdded ? addedBvh.NearestDistanceSq(s.X, s.Y, s.Z) : double.PositiveInfinity;

                bool onA = dA <= surfTolSq || (addOnA && dAdd <= surfTolSq);
                bool onB = dB <= surfTolSq || (addOnB && dAdd <= surfTolSq);
                bool valid = false;

                if (onA)
                {
                    bool inB = bvhB.IsInside(s.X, s.Y, s.Z, 3) || (addOnB && addedBvh.IsInside(s.X, s.Y, s.Z, 3));
                    if (op == BoolOp.Union || op == BoolOp.Difference) valid = !inB || dB <= surfTolSq || (addOnB && dAdd <= surfTolSq);
                    else valid = inB || dB <= surfTolSq || (addOnB && dAdd <= surfTolSq);
                }
                if (!valid && onB)
                {
                    bool inA = bvhA.IsInside(s.X, s.Y, s.Z, 3) || (addOnA && addedBvh.IsInside(s.X, s.Y, s.Z, 3));
                    if (op == BoolOp.Union) valid = !inA || dA <= surfTolSq || (addOnA && dAdd <= surfTolSq);
                    else valid = inA || dA <= surfTolSq || (addOnA && dAdd <= surfTolSq);
                }

                if (!valid)
                {
                    repFar++;
                    bool inHoleBox = hasHoleDamage && !double.IsInfinity(delMinX) &&
                        s.X >= delMinX - holePad && s.X <= delMaxX + holePad &&
                        s.Y >= delMinY - holePad && s.Y <= delMaxY + holePad &&
                        s.Z >= delMinZ - holePad && s.Z <= delMaxZ + holePad;
                    if (!inHoleBox) repFarOutsideHole++;
                }
            }
            res.RepToRefFarShare = repSamples.Count > 0 ? (double)repFar / repSamples.Count : 0.0;
            res.RepFarOutsideHoleShare = repSamples.Count > 0 ? (double)repFarOutsideHole / repSamples.Count : 0.0;

            res.RelVolError = refVol > 0 ? Math.Abs(repMesh.SignedVolume - refVol) / refVol : 1.0;

            // Volumetric IoU over active bounding box
            double pad = 0.02 * diag;
            double bx0 = actMinX - pad, by0 = actMinY - pad, bz0 = actMinZ - pad;
            double bx1 = actMaxX + pad, by1 = actMaxY + pad, bz1 = actMaxZ + pad;
            const int nVol = 4096;
            int inter = 0, uni = 0;
            for (int i = 1; i <= nVol; ++i)
            {
                double px = bx0 + Halton(i, 2) * (bx1 - bx0);
                double py = by0 + Halton(i, 3) * (by1 - by0);
                double pz = bz0 + Halton(i, 5) * (bz1 - bz0);
                bool inA = bvhA.IsInside(px, py, pz, 3) || (addOnA && addedBvh.IsInside(px, py, pz, 3));
                bool inB = bvhB.IsInside(px, py, pz, 3) || (addOnB && addedBvh.IsInside(px, py, pz, 3));
                bool inRef = EvalOp(inA, inB, op);
                bool inRep = repBvh.IsInside(px, py, pz, 3);
                if (inRef && inRep) inter++;
                if (inRef || inRep) uni++;
            }
            res.InOutIoU = uni > 0 ? (double)inter / uni : 1.0;

            // Near-surface inside/outside check
            int nearCount = expSamples.Count > 0 ? Math.Min(2048, expSamples.Count) : 0;
            int nearDisagree = 0;
            var nrng = new Random((int)(seed ^ 0x55AA55AAu));
            for (int i = 0; i < nearCount; ++i)
            {
                var s = expSamples[(i * expSamples.Count) / nearCount];
                double sign = (i & 1) == 0 ? 1.0 : -1.0;
                double off = sign * (0.004 + 0.016 * nrng.NextDouble()) * diag;
                if (maxVertexJitter > 0) off = sign * Math.Max(Math.Abs(off), 1.5 * maxVertexJitter);
                double px = s.X + off * s.Nx, py = s.Y + off * s.Ny, pz = s.Z + off * s.Nz;
                bool inA = bvhA.IsInside(px, py, pz, 3) || (addOnA && addedBvh.IsInside(px, py, pz, 3));
                bool inB = bvhB.IsInside(px, py, pz, 3) || (addOnB && addedBvh.IsInside(px, py, pz, 3));
                bool inRef = EvalOp(inA, inB, op);
                bool inRep = repBvh.IsInside(px, py, pz, 3);
                if (inRef != inRep) nearDisagree++;
            }
            res.NearSurfaceDisagree = nearCount > 0 ? (double)nearDisagree / nearCount : 0.0;

            double jitterVolBound = maxVertexJitter > 0 ? maxVertexJitter * dmgRef.TotalArea / Math.Max(1e-12, refVol) : 0.0;
            double volTol = maxVertexJitter > 0 ? Math.Max(0.01, Math.Min(0.05, 1.5 * jitterVolBound)) : 0.01;
            double iouTol = maxVertexJitter > 0 ? Math.Max(0.85, 0.98 - 1.5 * jitterVolBound) : 0.98;

            bool bodyMismatch = false;
            bool hollowMismatch = false;
            if (baseBodies > 0 && !hasAdded)
            {
                if (repTopo.Bodies != baseBodies) bodyMismatch = true;
                if (repTopo.Hollows != baseHollows) hollowMismatch = true;
            }
            res.TopoMatchesBase = !bodyMismatch && !hollowMismatch;

            if (bodyMismatch) reasons.Add("bodies=" + repTopo.Bodies + "_vs_" + baseBodies);
            if (hollowMismatch) reasons.Add("hollows=" + repTopo.Hollows + "_vs_" + baseHollows);
            if (res.UndamagedRefToRepFarShare > 0.005) reasons.Add("undam_lost=" + res.UndamagedRefToRepFarShare.ToString("F4"));
            if (!hasHoleDamage && res.RefToRepFarShare > 0.005) reasons.Add("ref_far=" + res.RefToRepFarShare.ToString("F4"));
            if (res.RepToRefFarShare > 0.005) reasons.Add("rep_far=" + res.RepToRefFarShare.ToString("F4"));
            if (res.RelVolError > volTol) reasons.Add("vol_err=" + res.RelVolError.ToString("F4"));
            if (res.InOutIoU < iouTol) reasons.Add("iou=" + res.InOutIoU.ToString("F4"));

            if (reasons.Count == 0)
            {
                res.Verdict = JudgeVerdict.Right;
                res.Reasons = "ok";
                return res;
            }

            bool splitExplainsBodies = !bodyMismatch ||
                (damagedComponents > cleanDamagedSideComponents && repTopo.Bodies >= baseBodies && repTopo.Bodies <= baseBodies + (damagedComponents - cleanDamagedSideComponents));
            if (hasHoleDamage &&
                res.UndamagedRefToRepFarShare <= 0.005 &&
                res.RepFarOutsideHoleShare <= 0.005 &&
                res.InOutIoU >= 0.70 &&
                splitExplainsBodies &&
                !hollowMismatch)
            {
                bool holeAmbiguous = (res.RepToRefFarShare <= 0.005 || res.RepFarOutsideHoleShare <= 0.1 * res.RepToRefFarShare);
                if (holeAmbiguous)
                {
                    res.Verdict = JudgeVerdict.Unclear;
                    res.Reasons = "ambiguous_hole_closure:" + string.Join(";", reasons);
                    return res;
                }
            }

            res.Verdict = JudgeVerdict.Wrong;
            res.Reasons = string.Join(";", reasons);
            return res;
        }
    }
}
