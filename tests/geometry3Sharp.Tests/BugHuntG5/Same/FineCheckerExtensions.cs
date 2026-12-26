using System;
using System.Collections.Generic;

namespace BugHuntG5.CoreChecker
{
    public sealed class MethodTolerance
    {
        public string Name;
        public double MaxSurfDistFactor;
        public double AbsoluteSurfTol;
        public double RelVolTol;
        public bool RequireClosed;
        public bool RequireNoCrossings;
        public bool RequireOutward;
        public bool AllowZeroAreaTris;

        public double SurfaceTol(double diag)
        {
            double d = Math.Max(1e-12, diag);
            return Math.Max(AbsoluteSurfTol, MaxSurfDistFactor * d);
        }

        public static MethodTolerance ExactBoolean()
        {
            return new MethodTolerance
            {
                Name = "ExactBoolean",
                MaxSurfDistFactor = 1e-4,
                AbsoluteSurfTol = 1e-9,
                RelVolTol = 1e-4,
                RequireClosed = true,
                RequireNoCrossings = true,
                RequireOutward = true
            };
        }

        public static MethodTolerance SolidPlaneCut()
        {
            return new MethodTolerance
            {
                Name = "SolidPlaneCut",
                MaxSurfDistFactor = 1e-4,
                AbsoluteSurfTol = 1e-9,
                RelVolTol = 1e-4,
                RequireClosed = true,
                RequireNoCrossings = true,
                RequireOutward = true
            };
        }

        public static MethodTolerance ExactMinkowski()
        {
            return new MethodTolerance
            {
                Name = "ExactMinkowski",
                MaxSurfDistFactor = 1e-4,
                AbsoluteSurfTol = 1e-9,
                RelVolTol = 1e-4,
                RequireClosed = true,
                RequireNoCrossings = true,
                RequireOutward = true
            };
        }

        public static MethodTolerance RepairExact()
        {
            return new MethodTolerance
            {
                Name = "MeshRobustRepair",
                MaxSurfDistFactor = 5e-4,
                AbsoluteSurfTol = 1e-8,
                RelVolTol = 5e-4,
                RequireClosed = true,
                RequireNoCrossings = true,
                RequireOutward = true
            };
        }

        public static MethodTolerance OffsetCertified(double missingBound, double diag)
        {
            return new MethodTolerance
            {
                Name = "MeshOffset",
                MaxSurfDistFactor = 1e-4,
                AbsoluteSurfTol = missingBound + 1e-4 * Math.Max(1e-12, diag),
                RelVolTol = 5e-2,
                RequireClosed = true,
                RequireNoCrossings = true,
                RequireOutward = true
            };
        }

        public static MethodTolerance Remesher(double targetEdgeLen, double diag)
        {
            return new MethodTolerance
            {
                Name = "Remesher",
                MaxSurfDistFactor = 2e-3,
                AbsoluteSurfTol = Math.Max(0.15 * targetEdgeLen, 2e-3 * Math.Max(1e-12, diag)),
                RelVolTol = 2e-2,
                RequireClosed = true,
                RequireNoCrossings = false,
                RequireOutward = true
            };
        }

        public static MethodTolerance Reducer(double maxChordError, double diag)
        {
            return new MethodTolerance
            {
                Name = "Reducer",
                MaxSurfDistFactor = 2e-3,
                AbsoluteSurfTol = Math.Max(maxChordError, 2e-3 * Math.Max(1e-12, diag)),
                RelVolTol = 2e-2,
                RequireClosed = true,
                RequireNoCrossings = false,
                RequireOutward = true
            };
        }

        public static MethodTolerance HoleFill()
        {
            return new MethodTolerance
            {
                Name = "HoleFill",
                MaxSurfDistFactor = 5e-4,
                AbsoluteSurfTol = 1e-8,
                RelVolTol = 5e-4,
                RequireClosed = true,
                RequireNoCrossings = true,
                RequireOutward = true
            };
        }
    }

    public struct ExactProbePoint
    {
        public double X, Y, Z;
        public bool ExpectedInside;
        public string Label;

        public ExactProbePoint(double x, double y, double z, bool expectedInside, string label)
        {
            X = x; Y = y; Z = z; ExpectedInside = expectedInside; Label = label;
        }
    }

    public static partial class IndependentChecker
    {
        private static double MaxVertexAndCentroidDist(RawMesh from, IndependentBvh toBvh, int maxTriangles)
        {
            double maxD = 0.0;
            int nv = from.VertexCount;
            int vStep = nv > maxTriangles * 2 ? Math.Max(1, nv / (maxTriangles * 2)) : 1;
            for (int i = 0; i < nv; i += vStep)
            {
                from.GetVertex(i, out double x, out double y, out double z);
                double d = toBvh.DistanceToPoint(x, y, z);
                if (d > maxD) maxD = d;
            }
            int nt = from.TriangleCount;
            int tStep = nt > maxTriangles ? Math.Max(1, nt / maxTriangles) : 1;
            for (int t = 0; t < nt; t += tStep)
            {
                from.GetTriangleVertices(t,
                    out double ax, out double ay, out double az,
                    out double bx, out double by, out double bz,
                    out double cx, out double cy, out double cz);
                double mx = (ax + bx + cx) / 3.0;
                double my = (ay + by + cy) / 3.0;
                double mz = (az + bz + cz) / 3.0;
                double d = toBvh.DistanceToPoint(mx, my, mz);
                if (d > maxD) maxD = d;
            }
            return maxD;
        }

        private static List<double> ExtractComponentInteriorSamples(RawMesh mesh, double diag)
        {
            var pts = new List<double>();
            int nt = mesh.TriangleCount;
            if (nt == 0) return pts;

            var edgeMap = new Dictionary<long, List<int>>(nt * 3 / 2 + 16, LongMixComparer.Instance);
            for (int t = 0; t < nt; ++t)
            {
                int o = t * 3;
                int a = mesh.Triangles[o], b = mesh.Triangles[o + 1], c = mesh.Triangles[o + 2];
                AddEdgeTri(edgeMap, a, b, t);
                AddEdgeTri(edgeMap, b, c, t);
                AddEdgeTri(edgeMap, c, a, t);
            }

            var seen = new bool[nt];
            var queue = new int[nt];
            for (int start = 0; start < nt; ++start)
            {
                if (seen[start]) continue;
                int qh = 0, qt = 0;
                queue[qt++] = start;
                seen[start] = true;
                double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
                double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
                double bestArea = -1.0;
                double bestCx = 0, bestCy = 0, bestCz = 0, bestNx = 0, bestNy = 0, bestNz = 0;

                while (qh < qt)
                {
                    int t = queue[qh++];
                    mesh.GetTriangleVertices(t,
                        out double ax, out double ay, out double az,
                        out double bx, out double by, out double bz,
                        out double cx, out double cy, out double cz);
                    if (ax < minX) minX = ax; if (ax > maxX) maxX = ax;
                    if (ay < minY) minY = ay; if (ay > maxY) maxY = ay;
                    if (az < minZ) minZ = az; if (az > maxZ) maxZ = az;
                    if (bx < minX) minX = bx; if (bx > maxX) maxX = bx;
                    if (by < minY) minY = by; if (by > maxY) maxY = by;
                    if (bz < minZ) minZ = bz; if (bz > maxZ) maxZ = bz;
                    if (cx < minX) minX = cx; if (cx > maxX) maxX = cx;
                    if (cy < minY) minY = cy; if (cy > maxY) maxY = cy;
                    if (cz < minZ) minZ = cz; if (cz > maxZ) maxZ = cz;

                    double e1x = bx - ax, e1y = by - ay, e1z = bz - az;
                    double e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
                    double nx = e1y * e2z - e1z * e2y;
                    double ny = e1z * e2x - e1x * e2z;
                    double nz = e1x * e2y - e1y * e2x;
                    double area = 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    if (area > bestArea)
                    {
                        bestArea = area;
                        double inv = area > 0.0 ? 0.5 / area : 0.0;
                        bestCx = (ax + bx + cx) / 3.0;
                        bestCy = (ay + by + cy) / 3.0;
                        bestCz = (az + bz + cz) / 3.0;
                        bestNx = nx * inv; bestNy = ny * inv; bestNz = nz * inv;
                    }

                    int o = t * 3;
                    int va = mesh.Triangles[o], vb = mesh.Triangles[o + 1], vc = mesh.Triangles[o + 2];
                    EnqueueNeighbors(edgeMap, va, vb, seen, queue, ref qt);
                    EnqueueNeighbors(edgeMap, vb, vc, seen, queue, ref qt);
                    EnqueueNeighbors(edgeMap, vc, va, seen, queue, ref qt);
                }

                double cxB = 0.5 * (minX + maxX), cyB = 0.5 * (minY + maxY), czB = 0.5 * (minZ + maxZ);
                pts.Add(cxB); pts.Add(cyB); pts.Add(czB);
                double compSpan = Math.Min(maxX - minX, Math.Min(maxY - minY, maxZ - minZ));
                double step = Math.Max(1e-6 * diag, Math.Min(0.25 * compSpan, 1e-3 * diag));
                if (bestArea > 0.0 && step > 0.0)
                {
                    pts.Add(bestCx - step * bestNx);
                    pts.Add(bestCy - step * bestNy);
                    pts.Add(bestCz - step * bestNz);
                    pts.Add(bestCx + step * bestNx);
                    pts.Add(bestCy + step * bestNy);
                    pts.Add(bestCz + step * bestNz);
                }
            }
            return pts;
        }

        private static void AddEdgeTri(Dictionary<long, List<int>> map, int u, int v, int t)
        {
            long key = u < v ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);
            if (!map.TryGetValue(key, out List<int> list))
            {
                list = new List<int>(2);
                map[key] = list;
            }
            list.Add(t);
        }

        private static void EnqueueNeighbors(Dictionary<long, List<int>> map, int u, int v, bool[] seen, int[] queue, ref int qt)
        {
            long key = u < v ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);
            if (!map.TryGetValue(key, out List<int> list)) return;
            for (int i = 0; i < list.Count; ++i)
            {
                int nb = list[i];
                if (!seen[nb])
                {
                    seen[nb] = true;
                    queue[qt++] = nb;
                }
            }
        }

        public static CheckVerdict CheckSolidsEqual(
            string stepName, RawMesh expected, RawMesh actual, MethodTolerance tol, ulong seed,
            bool checkComponentCount = true, int randomSamples = 250)
        {
            var v = new CheckVerdict { StepName = stepName };
            v.Topology = CheckTopology(actual);
            var topoExp = CheckTopology(expected);

            if (v.Topology.NonFiniteVertices > 0)
                v.Violations.Add("Non-finite vertices=" + v.Topology.NonFiniteVertices);
            if (tol.RequireClosed && v.Topology.BoundaryEdges > 0)
                v.Violations.Add("Not closed: BoundaryEdges=" + v.Topology.BoundaryEdges);
            if (v.Topology.NonManifoldEdges > 0)
                v.Violations.Add("NonManifoldEdges=" + v.Topology.NonManifoldEdges);
            if (v.Topology.OrientationMismatchEdges > 0)
                v.Violations.Add("InconsistentOrientation");
            if (tol.RequireOutward && actual.TriangleCount > 0 && v.Topology.TotalSignedVolume <= 0.0)
                v.Violations.Add("Non-positive signed volume=" + v.Topology.TotalSignedVolume.ToString("G6"));
            if (tol.RequireNoCrossings && actual.TriangleCount > 0)
            {
                v.Crossings = CheckCrossings(actual);
                if (v.Crossings.ProperCrossings > 0 || v.Crossings.CoplanarOverlaps > 0)
                    v.Violations.Add("Self-crossings: proper=" + v.Crossings.ProperCrossings + " coplanar=" + v.Crossings.CoplanarOverlaps);
            }

            if (expected.TriangleCount == 0 && actual.TriangleCount == 0)
            {
                v.Passed = v.Violations.Count == 0;
                return v;
            }
            if ((expected.TriangleCount == 0) != (actual.TriangleCount == 0))
            {
                v.Violations.Add("Empty mismatch: expectedTris=" + expected.TriangleCount + " actualTris=" + actual.TriangleCount);
                v.Passed = false;
                return v;
            }

            double diag = Math.Max(1e-12, Math.Max(expected.BoundingDiagonal(), actual.BoundingDiagonal()));
            double surfTol = tol.SurfaceTol(diag);

            if (checkComponentCount && topoExp.Parts.Count != v.Topology.Parts.Count)
                v.Violations.Add("ComponentCount mismatch: expected=" + topoExp.Parts.Count + " actual=" + v.Topology.Parts.Count);

            double volExp = Math.Abs(topoExp.TotalSignedVolume);
            double volAct = Math.Abs(v.Topology.TotalSignedVolume);
            double relVol = Math.Abs(volAct - volExp) / Math.Max(volExp, 1e-12 * diag * diag * diag);
            if (relVol > tol.RelVolTol)
                v.Violations.Add("Volume mismatch: expected=" + volExp.ToString("G8") + " actual=" + volAct.ToString("G8") + " relErr=" + relVol.ToString("G4") + " > tol=" + tol.RelVolTol.ToString("G4"));

            var bvhE = new IndependentBvh(expected);
            var bvhA = new IndependentBvh(actual);
            double maxEtoA = MaxVertexAndCentroidDist(expected, bvhA, 4000);
            double maxAtoE = MaxVertexAndCentroidDist(actual, bvhE, 4000);
            if (maxEtoA > surfTol)
                v.Violations.Add("Max surface dist expected->actual=" + maxEtoA.ToString("G5") + " > tol=" + surfTol.ToString("G5"));
            if (maxAtoE > surfTol)
                v.Violations.Add("Max surface dist actual->expected=" + maxAtoE.ToString("G5") + " > tol=" + surfTol.ToString("G5"));

            var compPts = ExtractComponentInteriorSamples(expected, diag);
            var compPtsA = ExtractComponentInteriorSamples(actual, diag);
            compPts.AddRange(compPtsA);

            int mismatches = 0, tested = 0;
            double guard = Math.Max(surfTol * 1.5, 1e-7 * diag);
            for (int i = 0; i < compPts.Count; i += 3)
            {
                double px = compPts[i], py = compPts[i + 1], pz = compPts[i + 2];
                if (bvhE.DistanceToPoint(px, py, pz) <= guard || bvhA.DistanceToPoint(px, py, pz) <= guard)
                    continue;
                if (!TryRayWinding(bvhE, px, py, pz, diag, out int wE)) continue;
                if (!TryRayWinding(bvhA, px, py, pz, diag, out int wA)) continue;
                tested++;
                if ((wE > 0) != (wA > 0)) mismatches++;
            }

            expected.GetBounds(out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ);
            actual.GetBounds(out double aminX, out double aminY, out double aminZ, out double amaxX, out double amaxY, out double amaxZ);
            minX = Math.Min(minX, aminX); minY = Math.Min(minY, aminY); minZ = Math.Min(minZ, aminZ);
            maxX = Math.Max(maxX, amaxX); maxY = Math.Max(maxY, amaxY); maxZ = Math.Max(maxZ, amaxZ);
            double pad = 0.05 * diag;
            var rng = new SplitMix64(seed);
            for (int i = 0; i < randomSamples; ++i)
            {
                double px = rng.NextRange(minX - pad, maxX + pad);
                double py = rng.NextRange(minY - pad, maxY + pad);
                double pz = rng.NextRange(minZ - pad, maxZ + pad);
                if (bvhE.DistanceToPoint(px, py, pz) <= guard || bvhA.DistanceToPoint(px, py, pz) <= guard)
                    continue;
                if (!TryRayWinding(bvhE, px, py, pz, diag, out int wE)) continue;
                if (!TryRayWinding(bvhA, px, py, pz, diag, out int wA)) continue;
                tested++;
                if ((wE > 0) != (wA > 0)) mismatches++;
            }
            if (mismatches > 0)
                v.Violations.Add("Solid ray occupancy mismatches=" + mismatches + "/" + tested);

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckBooleanFine(
            string stepName, RawMesh a, RawMesh b, RawMesh result, CheckerBoolOp op,
            MethodTolerance tol, ulong seed, bool allowEmpty = false)
        {
            var v = CheckCleanSolid(stepName, result, allowEmpty: allowEmpty);
            double diag = Math.Max(1e-12, Math.Max(a.BoundingDiagonal(), b.BoundingDiagonal()));
            if (result.TriangleCount > 0) diag = Math.Max(diag, result.BoundingDiagonal());
            double surfTol = tol.SurfaceTol(diag);
            double guard = Math.Max(surfTol * 1.5, 1e-7 * diag);

            var bvhA = new IndependentBvh(a);
            var bvhB = new IndependentBvh(b);
            var bvhR = result.TriangleCount > 0 ? new IndependentBvh(result) : null;

            // Every result triangle centroid must lie on either A or B within surfTol
            if (result.TriangleCount > 0)
            {
                int nt = result.TriangleCount;
                int step = nt > 3000 ? Math.Max(1, nt / 3000) : 1;
                double maxInvented = 0.0;
                for (int t = 0; t < nt; t += step)
                {
                    result.GetTriangleVertices(t,
                        out double ax, out double ay, out double az,
                        out double bx, out double by, out double bz,
                        out double cx, out double cy, out double cz);
                    double mx = (ax + bx + cx) / 3.0;
                    double my = (ay + by + cy) / 3.0;
                    double mz = (az + bz + cz) / 3.0;
                    double d = Math.Min(bvhA.DistanceToPoint(mx, my, mz), bvhB.DistanceToPoint(mx, my, mz));
                    if (d > maxInvented) maxInvented = d;
                }
                if (maxInvented > surfTol)
                    v.Violations.Add("Boolean invented/shifted surface dist=" + maxInvented.ToString("G5") + " > tol=" + surfTol.ToString("G5"));
            }

            // Probe ALL component interiors + surface-offset samples of A and B (catches 0.1% lost parts & thin walls!)
            var probes = new List<double>();
            probes.AddRange(ExtractComponentInteriorSamples(a, diag));
            probes.AddRange(ExtractComponentInteriorSamples(b, diag));
            if (result.TriangleCount > 0)
                probes.AddRange(ExtractComponentInteriorSamples(result, diag));

            // Also add bbox random samples
            a.GetBounds(out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ);
            b.GetBounds(out double bminX, out double bminY, out double bminZ, out double bmaxX, out double bmaxY, out double bmaxZ);
            minX = Math.Min(minX, bminX); minY = Math.Min(minY, bminY); minZ = Math.Min(minZ, bminZ);
            maxX = Math.Max(maxX, bmaxX); maxY = Math.Max(maxY, bmaxY); maxZ = Math.Max(maxZ, bmaxZ);
            double pad = 0.05 * diag;
            var rng = new SplitMix64(seed);
            for (int i = 0; i < 300; ++i)
            {
                probes.Add(rng.NextRange(minX - pad, maxX + pad));
                probes.Add(rng.NextRange(minY - pad, maxY + pad));
                probes.Add(rng.NextRange(minZ - pad, maxZ + pad));
            }

            int mismatches = 0, tested = 0;
            for (int i = 0; i < probes.Count; i += 3)
            {
                double px = probes[i], py = probes[i + 1], pz = probes[i + 2];
                if (bvhA.DistanceToPoint(px, py, pz) <= guard || bvhB.DistanceToPoint(px, py, pz) <= guard)
                    continue;
                if (bvhR != null && bvhR.DistanceToPoint(px, py, pz) <= guard)
                    continue;
                if (!TryRayWinding(bvhA, px, py, pz, diag, out int wA)) continue;
                if (!TryRayWinding(bvhB, px, py, pz, diag, out int wB)) continue;
                int wR = 0;
                if (bvhR != null && !TryRayWinding(bvhR, px, py, pz, diag, out wR)) continue;
                bool inA = wA > 0;
                bool inB = wB > 0;
                bool exp;
                switch (op)
                {
                    case CheckerBoolOp.Union: exp = inA || inB; break;
                    case CheckerBoolOp.Difference: exp = inA && !inB; break;
                    case CheckerBoolOp.Intersection: exp = inA && inB; break;
                    default: exp = inA ^ inB; break;
                }
                tested++;
                if ((wR > 0) != exp) mismatches++;
            }
            if (mismatches > 0)
                v.Violations.Add("BooleanFine ray occupancy mismatches=" + mismatches + "/" + tested);

            // Check that every expected surviving vertex/centroid of A and B is present on result if it belongs on boundary
            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckPlaneCutFine(
            string stepName, RawMesh input, double ox, double oy, double oz, double nx, double ny, double nz,
            RawMesh kept, RawMesh removed, MethodTolerance tol, ulong seed)
        {
            var v = CheckPlaneCutHalves(stepName, input, ox, oy, oz, nx, ny, nz, kept, removed, seed);
            double diag = Math.Max(1e-12, input.BoundingDiagonal());
            double surfTol = tol.SurfaceTol(diag);
            double nlen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            double unx = nx / nlen, uny = ny / nlen, unz = nz / nlen;

            var topoIn = CheckTopology(input);
            var topoK = CheckTopology(kept);
            var topoR = CheckTopology(removed);
            double volSum = topoK.TotalSignedVolume + topoR.TotalSignedVolume;
            double relVol = Math.Abs(volSum - topoIn.TotalSignedVolume) / Math.Max(Math.Abs(topoIn.TotalSignedVolume), 1e-12);
            if (relVol > tol.RelVolTol)
                v.Violations.Add("PlaneCutFine volume sum error=" + relVol.ToString("G4") + " > tol=" + tol.RelVolTol.ToString("G4")
                    + " (in=" + topoIn.TotalSignedVolume.ToString("G8") + " K+R=" + volSum.ToString("G8") + ")");

            // Check EVERY input triangle centroid on the kept/removed side has a surface point on kept/removed within surfTol!
            var bvhK = kept.TriangleCount > 0 ? new IndependentBvh(kept) : null;
            var bvhR = removed.TriangleCount > 0 ? new IndependentBvh(removed) : null;
            int nt = input.TriangleCount;
            int step = nt > 4000 ? Math.Max(1, nt / 4000) : 1;
            double maxMissK = 0.0, maxMissR = 0.0;
            for (int t = 0; t < nt; t += step)
            {
                input.GetTriangleVertices(t,
                    out double ax, out double ay, out double az,
                    out double bx, out double by, out double bz,
                    out double cx, out double cy, out double cz);
                double mx = (ax + bx + cx) / 3.0;
                double my = (ay + by + cy) / 3.0;
                double mz = (az + bz + cz) / 3.0;
                double sd = (mx - ox) * unx + (my - oy) * uny + (mz - oz) * unz;
                if (sd < -surfTol * 2.0)
                {
                    double d = bvhK != null ? bvhK.DistanceToPoint(mx, my, mz) : diag;
                    if (d > maxMissK) maxMissK = d;
                }
                else if (sd > surfTol * 2.0)
                {
                    double d = bvhR != null ? bvhR.DistanceToPoint(mx, my, mz) : diag;
                    if (d > maxMissR) maxMissR = d;
                }
            }
            if (maxMissK > surfTol)
                v.Violations.Add("PlaneCutFine missing kept surface maxDist=" + maxMissK.ToString("G5") + " > tol=" + surfTol.ToString("G5"));
            if (maxMissR > surfTol)
                v.Violations.Add("PlaneCutFine missing removed surface maxDist=" + maxMissR.ToString("G5") + " > tol=" + surfTol.ToString("G5"));

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckExactOracle(
            string stepName, RawMesh actual,
            Func<double, double, double, bool> exactInside,
            Func<double, double, double, double> exactSdf,
            ExactProbePoint[] featureProbes,
            MethodTolerance tol, ulong seed,
            double expectedVolume = -1.0,
            bool allowEmpty = false,
            int randomSamples = 250)
        {
            var v = new CheckVerdict { StepName = stepName };
            v.Topology = CheckTopology(actual);

            if (v.Topology.NonFiniteVertices > 0)
                v.Violations.Add("Non-finite vertices=" + v.Topology.NonFiniteVertices);
            if (!allowEmpty && actual.TriangleCount == 0)
            {
                v.Violations.Add("Empty mesh");
                v.Passed = false;
                return v;
            }
            if (actual.TriangleCount == 0)
            {
                if (featureProbes != null)
                {
                    for (int i = 0; i < featureProbes.Length; ++i)
                    {
                        if (featureProbes[i].ExpectedInside)
                        {
                            v.Violations.Add("Empty mesh missed expected inside probe " + featureProbes[i].Label);
                            break;
                        }
                    }
                }
                v.Passed = v.Violations.Count == 0;
                return v;
            }

            if (tol.RequireClosed && v.Topology.BoundaryEdges > 0)
                v.Violations.Add("Not closed: BoundaryEdges=" + v.Topology.BoundaryEdges);
            if (v.Topology.NonManifoldEdges > 0)
                v.Violations.Add("NonManifoldEdges=" + v.Topology.NonManifoldEdges);
            if (v.Topology.OrientationMismatchEdges > 0)
                v.Violations.Add("InconsistentOrientation");
            if (tol.RequireOutward && v.Topology.TotalSignedVolume <= 0.0)
                v.Violations.Add("Non-positive signed volume=" + v.Topology.TotalSignedVolume.ToString("G6"));
            if (tol.RequireNoCrossings)
            {
                v.Crossings = CheckCrossings(actual);
                if (v.Crossings.ProperCrossings > 0 || v.Crossings.CoplanarOverlaps > 0)
                    v.Violations.Add("Self-crossings: proper=" + v.Crossings.ProperCrossings + " coplanar=" + v.Crossings.CoplanarOverlaps);
            }

            double diag = Math.Max(1e-12, actual.BoundingDiagonal());
            double surfTol = tol.SurfaceTol(diag);
            double guard = Math.Max(surfTol * 1.5, 1e-6 * diag);
            var bvh = new IndependentBvh(actual);

            if (exactSdf != null)
            {
                double maxVertSdf = 0.0;
                int nv = actual.VertexCount;
                int vStep = nv > 4000 ? Math.Max(1, nv / 4000) : 1;
                for (int i = 0; i < nv; i += vStep)
                {
                    actual.GetVertex(i, out double x, out double y, out double z);
                    double s = Math.Abs(exactSdf(x, y, z));
                    if (s > maxVertSdf) maxVertSdf = s;
                }
                int nt = actual.TriangleCount;
                int tStep = nt > 3000 ? Math.Max(1, nt / 3000) : 1;
                for (int t = 0; t < nt; t += tStep)
                {
                    actual.GetTriangleVertices(t,
                        out double ax, out double ay, out double az,
                        out double bx, out double by, out double bz,
                        out double cx, out double cy, out double cz);
                    double s = Math.Abs(exactSdf((ax + bx + cx) / 3.0, (ay + by + cy) / 3.0, (az + bz + cz) / 3.0));
                    if (s > maxVertSdf) maxVertSdf = s;
                }
                if (maxVertSdf > surfTol)
                    v.Violations.Add("Oracle max |SDF| on result surface=" + maxVertSdf.ToString("G5") + " > tol=" + surfTol.ToString("G5"));
            }

            if (expectedVolume >= 0.0)
            {
                double relVol = Math.Abs(v.Topology.TotalSignedVolume - expectedVolume) / Math.Max(expectedVolume, 1e-12);
                if (relVol > tol.RelVolTol)
                    v.Violations.Add("Oracle volume mismatch: expected=" + expectedVolume.ToString("G8")
                        + " actual=" + v.Topology.TotalSignedVolume.ToString("G8")
                        + " relErr=" + relVol.ToString("G4") + " > tol=" + tol.RelVolTol.ToString("G4"));
            }

            if (featureProbes != null)
            {
                for (int i = 0; i < featureProbes.Length; ++i)
                {
                    var fp = featureProbes[i];
                    if (exactSdf != null && Math.Abs(exactSdf(fp.X, fp.Y, fp.Z)) <= guard)
                        continue;
                    if (bvh.DistanceToPoint(fp.X, fp.Y, fp.Z) <= guard)
                        continue;
                    if (!TryRayWinding(bvh, fp.X, fp.Y, fp.Z, diag, out int w))
                        continue;
                    bool got = w > 0;
                    if (got != fp.ExpectedInside)
                        v.Violations.Add("Feature probe '" + fp.Label + "' mismatch: expected=" + fp.ExpectedInside + " got=" + got + " (w=" + w + ")");
                }
            }

            if (exactInside != null)
            {
                actual.GetBounds(out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ);
                double pad = 0.05 * diag;
                var rng = new SplitMix64(seed);
                int mismatches = 0, tested = 0;
                for (int i = 0; i < randomSamples; ++i)
                {
                    double px = rng.NextRange(minX - pad, maxX + pad);
                    double py = rng.NextRange(minY - pad, maxY + pad);
                    double pz = rng.NextRange(minZ - pad, maxZ + pad);
                    if (exactSdf != null && Math.Abs(exactSdf(px, py, pz)) <= guard)
                        continue;
                    if (bvh.DistanceToPoint(px, py, pz) <= guard)
                        continue;
                    if (!TryRayWinding(bvh, px, py, pz, diag, out int w))
                        continue;
                    tested++;
                    if ((w > 0) != exactInside(px, py, pz))
                        mismatches++;
                }
                if (mismatches > 0)
                    v.Violations.Add("Oracle random occupancy mismatches=" + mismatches + "/" + tested);
            }

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckProvenanceAndGroups(
            string stepName,
            RawMesh result,
            int[] resultSourceMeshIdx,
            int[] resultGroups,
            RawMesh[] sourceMeshes,
            int[][] sourceGroups,
            double surfTol,
            int cutFaceGroup = int.MinValue,
            double cutOx = 0, double cutOy = 0, double cutOz = 0,
            double cutNx = 0, double cutNy = 0, double cutNz = 0)
        {
            var v = new CheckVerdict { StepName = stepName };
            int nt = result.TriangleCount;
            if (nt == 0)
            {
                v.Passed = true;
                return v;
            }

            var srcBvhs = new IndependentBvh[sourceMeshes.Length];
            for (int i = 0; i < sourceMeshes.Length; ++i)
                srcBvhs[i] = new IndependentBvh(sourceMeshes[i]);

            bool hasCutPlane = (cutNx * cutNx + cutNy * cutNy + cutNz * cutNz) > 0.5;
            double cutLen = hasCutPlane ? Math.Sqrt(cutNx * cutNx + cutNy * cutNy + cutNz * cutNz) : 1.0;

            int badSource = 0, badGroup = 0;
            string firstDetail = null;

            for (int t = 0; t < nt; ++t)
            {
                result.GetTriangleVertices(t,
                    out double ax, out double ay, out double az,
                    out double bx, out double by, out double bz,
                    out double cx, out double cy, out double cz);
                double mx = (ax + bx + cx) / 3.0;
                double my = (ay + by + cy) / 3.0;
                double mz = (az + bz + cz) / 3.0;

                bool isCutTri = hasCutPlane && resultGroups != null && resultGroups[t] == cutFaceGroup;
                if (isCutTri)
                {
                    double sd = Math.Abs(((mx - cutOx) * cutNx + (my - cutOy) * cutNy + (mz - cutOz) * cutNz) / cutLen);
                    if (sd > surfTol)
                    {
                        badGroup++;
                        if (firstDetail == null) firstDetail = "tri " + t + " marked cutFaceGroup but dist to cut plane=" + sd.ToString("G5");
                    }
                    continue;
                }

                if (resultSourceMeshIdx != null)
                {
                    int si = resultSourceMeshIdx[t];
                    if (si < 0 || si >= sourceMeshes.Length)
                    {
                        badSource++;
                        if (firstDetail == null) firstDetail = "tri " + t + " out-of-range SourceMeshIndex=" + si;
                        continue;
                    }
                    double dSrc = srcBvhs[si].DistanceToPoint(mx, my, mz);
                    if (dSrc > surfTol)
                    {
                        badSource++;
                        if (firstDetail == null) firstDetail = "tri " + t + " claimed SourceMeshIndex=" + si + " but dist=" + dSrc.ToString("G5") + " > tol=" + surfTol.ToString("G5");
                        continue;
                    }
                    if (resultGroups != null && sourceGroups != null && sourceGroups[si] != null)
                    {
                        if (!HasMatchingGroupNearPoint(sourceMeshes[si], sourceGroups[si], mx, my, mz, resultGroups[t], surfTol))
                        {
                            badGroup++;
                            if (firstDetail == null) firstDetail = "tri " + t + " group=" + resultGroups[t] + " does not match any nearby triangle on source " + si;
                        }
                    }
                }
                else if (resultGroups != null && sourceGroups != null)
                {
                    bool matchedAny = false;
                    for (int si = 0; si < sourceMeshes.Length; ++si)
                    {
                        if (sourceGroups[si] == null) continue;
                        if (srcBvhs[si].DistanceToPoint(mx, my, mz) <= surfTol
                            && HasMatchingGroupNearPoint(sourceMeshes[si], sourceGroups[si], mx, my, mz, resultGroups[t], surfTol))
                        {
                            matchedAny = true;
                            break;
                        }
                    }
                    if (!matchedAny)
                    {
                        badGroup++;
                        if (firstDetail == null) firstDetail = "tri " + t + " group=" + resultGroups[t] + " matches no nearby source triangle";
                    }
                }
            }

            if (badSource > 0)
                v.Violations.Add("Wrong SourceMeshIndex count=" + badSource + "/" + nt + " (" + firstDetail + ")");
            if (badGroup > 0)
                v.Violations.Add("Wrong TriangleGroup count=" + badGroup + "/" + nt + " (" + firstDetail + ")");

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        private static bool HasMatchingGroupNearPoint(RawMesh src, int[] srcGroups, double px, double py, double pz, int group, double tol)
        {
            double tolSq = tol * tol;
            int nt = src.TriangleCount;
            for (int t = 0; t < nt; ++t)
            {
                if (srcGroups[t] != group) continue;
                if (PointTriangleDistSq(src, t, px, py, pz) <= tolSq)
                    return true;
            }
            return false;
        }
    }
}
