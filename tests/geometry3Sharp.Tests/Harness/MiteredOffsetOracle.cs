using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Independent correctness oracle for <see cref="MeshMiteredOffset"/> (Step 0 of MITERED_OFFSET_STRATEGY.md):
    /// (1) sampled containment via <see cref="DMeshAABBTree3.FastWindingNumber"/> and AABB closest-point distance
    ///     (catches 0.90-0.98*d notches, face-interior dips whose vertices all stay >= d, and miter-envelope bulges
    ///     that the internal 0.90*d vertex-only check can miss);
    /// (2) exact convex reference via <see cref="MeshMiteredOffset.ConvexPolyhedron"/> half-space clipping
    ///     for rotated boxes, cylinders, and convex prisms (volume, surface area, two-sided surface distance,
    ///     and zero off-plane facet check in centered coordinates).
    /// </summary>
    public static class MiteredOffsetOracle
    {
        const double DoubleEps = 2.2204460492503131e-16; // 2^-52

        public sealed class ContainmentReport
        {
            public bool Passed => Violations.Count == 0;
            public int SamplesChecked;
            public int SurfaceSamplesChecked;
            public int RimExemptedSamples;
            public int RimExemptedSurfaceSamples;
            public int MustBeInsideViolations;
            public int MustBeOutsideViolations;
            public int SurfaceDistanceViolations;
            public double MinObservedSurfaceDist = double.PositiveInfinity;
            public double MaxObservedSurfaceDist = 0.0;
            public List<string> Violations = new List<string>();

            public string FailureSummary =>
                Passed ? "" : string.Join("; ", Violations.Take(5)) + (Violations.Count > 5 ? $" (+{Violations.Count - 5} more)" : "");
        }

        public sealed class ConvexReferenceReport
        {
            public bool Passed => Violations.Count == 0;
            public DMesh3 ReferenceMesh;
            public double RefVolume;
            public double ResVolume;
            public double RefArea;
            public double ResArea;
            public double MaxResToRefDist;
            public double MaxRefToResDist;
            public double MaxOffPlaneDist;
            public bool ReferenceTruncatedOnBox;
            public List<string> Violations = new List<string>();

            public string FailureSummary =>
                Passed ? "" : string.Join("; ", Violations.Take(5)) + (Violations.Count > 5 ? $" (+{Violations.Count - 5} more)" : "");
        }

        static AxisAlignedBox3d TriBounds(DMesh3 mesh)
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(tid);
                b.Contain(mesh.GetVertex(f.a));
                b.Contain(mesh.GetVertex(f.b));
                b.Contain(mesh.GetVertex(f.c));
            }
            return b;
        }

        static double MaxAbsCoord(AxisAlignedBox3d a)
        {
            double mx = Math.Max(Math.Abs(a.Min.x), Math.Abs(a.Max.x));
            double my = Math.Max(Math.Abs(a.Min.y), Math.Abs(a.Max.y));
            double mz = Math.Max(Math.Abs(a.Min.z), Math.Abs(a.Max.z));
            return Math.Max(mx, Math.Max(my, mz));
        }

        /// <summary>
        /// Verifies an offset result against the input mesh using sampled fast-winding containment and closest-point
        /// AABB triangle distance. Works for Outward, Inward (non-empty), and DoubleSided (closed or open).
        /// </summary>
        public static ContainmentReport CheckSampledContainment(
            DMesh3 input,
            DMesh3 result,
            MeshMiteredOffset.OffsetModes mode,
            double distance,
            double miterLimit,
            bool isConvexInput = false,
            double innerMarginFraction = 0.02,
            int volumeSamples = 1500,
            int seed = 1337)
        {
            var report = new ContainmentReport();
            if (input == null || result == null || input.TriangleCount == 0 || result.TriangleCount == 0) {
                report.Violations.Add("null or empty mesh");
                return report;
            }

            bool inputClosed = ExactMeshBoolean.IsWindingClosed(input);
            AxisAlignedBox3d inBounds = TriBounds(input);
            AxisAlignedBox3d resBounds = TriBounds(result);
            var inTree = new DMeshAABBTree3(input, autoBuild: true);
            var resTree = new DMeshAABBTree3(result, autoBuild: true);
            if (inputClosed)
                inTree.FastWindingNumber(inBounds.Center);
            resTree.FastWindingNumber(resBounds.Center);

            double diag = Math.Max(1e-300, inBounds.DiagonalLength);
            double maxAbs = Math.Max(MaxAbsCoord(inBounds), MaxAbsCoord(resBounds));
            double ulpSlack = 64.0 * maxAbs * DoubleEps;
            double roundTol = Math.Max(1e-4 * distance, ulpSlack);
            double innerBound = Math.Max(0.0, (1.0 - innerMarginFraction) * distance - roundTol);
            double surfMinBound = Math.Max(0.0, (1.0 - innerMarginFraction) * distance - roundTol);
            double maxEnvelope = Math.Sqrt(3.0) * miterLimit * distance;
            double outerBound = (1.0 + innerMarginFraction) * maxEnvelope + roundTol;
            double inwardCoreBound = isConvexInput
                ? (1.0 + innerMarginFraction) * distance + roundTol
                : outerBound;
            // Align open-sheet flush-rim exemption collar with MeshMiteredOffset.verify_result_distances_core (1.10 * d).
            double openRimCollar = 1.10 * distance + roundTol;

            // Collect open boundary segments for open-sheet DoubleSided rim exclusion.
            List<(Vector3d a, Vector3d b)> openBoundaryEdges = null;
            if (!inputClosed) {
                openBoundaryEdges = new List<(Vector3d, Vector3d)>();
                foreach (int eid in input.BoundaryEdgeIndices()) {
                    Index2i ev = input.GetEdgeV(eid);
                    openBoundaryEdges.Add((input.GetVertex(ev.a), input.GetVertex(ev.b)));
                }
            }

            double DistToInput(Vector3d p)
            {
                inTree.FindNearestTriangleByClosestPoint(p, out double dist);
                return dist;
            }

            double DistToOpenRim(Vector3d p)
            {
                if (openBoundaryEdges == null || openBoundaryEdges.Count == 0)
                    return double.PositiveInfinity;
                double minD2 = double.PositiveInfinity;
                for (int i = 0; i < openBoundaryEdges.Count; ++i) {
                    var (a, b) = openBoundaryEdges[i];
                    Vector3d ab = b - a;
                    double len2 = ab.LengthSquared;
                    double t = len2 > 0 ? MathUtil.Clamp((p - a).Dot(ab) / len2, 0.0, 1.0) : 0.0;
                    double d2 = (p - (a + t * ab)).LengthSquared;
                    if (d2 < minD2) minD2 = d2;
                }
                return Math.Sqrt(minD2);
            }

            bool IsInsideInput(Vector3d p) => inputClosed && inTree.FastWindingNumber(p) > 0.5;
            bool IsInsideResult(Vector3d p) => resTree.FastWindingNumber(p) > 0.5;

            void AddViolation(string msg)
            {
                if (report.Violations.Count < 32)
                    report.Violations.Add(msg);
            }

            // 1. Check result surface samples (all vertices + deterministic centroids & edge midpoints).
            //    Catches face-interior notches below d (even when vertices are >= d) and outward envelope violations.
            foreach (int vid in result.VertexIndices()) {
                Vector3d p = result.GetVertex(vid);
                CheckResultSurfacePoint(p, "vertex");
            }
            int triStep = Math.Max(1, result.TriangleCount / 600);
            int triIdx = 0;
            foreach (int tid in result.TriangleIndices()) {
                if ((triIdx++ % triStep) != 0)
                    continue;
                Index3i f = result.GetTriangle(tid);
                Vector3d a = result.GetVertex(f.a), b = result.GetVertex(f.b), c = result.GetVertex(f.c);
                CheckResultSurfacePoint((a + b + c) / 3.0, "centroid");
                CheckResultSurfacePoint(0.5 * (a + b), "midpoint");
                CheckResultSurfacePoint(0.5 * (b + c), "midpoint");
                CheckResultSurfacePoint(0.5 * (c + a), "midpoint");
            }

            void CheckResultSurfacePoint(Vector3d p, string kind)
            {
                report.SurfaceSamplesChecked++;
                double dist = DistToInput(p);
                if (dist < report.MinObservedSurfaceDist) report.MinObservedSurfaceDist = dist;
                if (dist > report.MaxObservedSurfaceDist) report.MaxObservedSurfaceDist = dist;

                if (dist > outerBound) {
                    report.SurfaceDistanceViolations++;
                    AddViolation(string.Format(CultureInfo.InvariantCulture,
                        "result {0} outside miter envelope: dist={1:G4}*d > {2:G4}*d", kind, dist / distance, outerBound / distance));
                }

                if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                    if (dist < surfMinBound) {
                        report.SurfaceDistanceViolations++;
                        AddViolation(string.Format(CultureInfo.InvariantCulture,
                            "outward result {0} notch: dist={1:G4}*d < {2:G4}*d", kind, dist / distance, surfMinBound / distance));
                    }
                    if (dist > roundTol && IsInsideInput(p)) {
                        report.SurfaceDistanceViolations++;
                        AddViolation(string.Format(CultureInfo.InvariantCulture,
                            "outward result {0} lies inside input solid (dist={1:G4}*d)", kind, dist / distance));
                    }
                } else if (mode == MeshMiteredOffset.OffsetModes.Inward) {
                    if (dist < surfMinBound) {
                        report.SurfaceDistanceViolations++;
                        AddViolation(string.Format(CultureInfo.InvariantCulture,
                            "inward result {0} too close to boundary: dist={1:G4}*d < {2:G4}*d", kind, dist / distance, surfMinBound / distance));
                    }
                    if (dist > roundTol && !IsInsideInput(p)) {
                        report.SurfaceDistanceViolations++;
                        AddViolation(string.Format(CultureInfo.InvariantCulture,
                            "inward result {0} lies outside input solid (dist={1:G4}*d)", kind, dist / distance));
                    }
                } else if (inputClosed) {
                    if (dist < surfMinBound) {
                        report.SurfaceDistanceViolations++;
                        AddViolation(string.Format(CultureInfo.InvariantCulture,
                            "closed DoubleSided result {0} notch: dist={1:G4}*d < {2:G4}*d", kind, dist / distance, surfMinBound / distance));
                    }
                } else if (dist < surfMinBound) {
                    // Open sheet DoubleSided: flat flush-rim walls legitimately lie within [0, d] of the rim.
                    double rimDist = DistToOpenRim(p);
                    if (rimDist <= openRimCollar) {
                        report.RimExemptedSurfaceSamples++;
                    } else {
                        report.SurfaceDistanceViolations++;
                        AddViolation(string.Format(CultureInfo.InvariantCulture,
                            "open-sheet interior result {0} notch: dist={1:G4}*d < {2:G4}*d (rimDist={3:G4}*d)",
                            kind, dist / distance, surfMinBound / distance, rimDist / distance));
                    }
                }
            }

            // 2. Normal-offset probe rays from input triangles: directly probes the thin shell near d
            //    (0.50*d and (1 - innerMargin - 0.005)*d) where 0.90-0.98*d notches hide.
            double[] innerFracs = { 0.50, Math.Max(0.0, 1.0 - innerMarginFraction - 0.005) };
            int inTriStep = Math.Max(1, input.TriangleCount / 250);
            int inIdx = 0;
            foreach (int tid in input.TriangleIndices()) {
                if ((inIdx++ % inTriStep) != 0)
                    continue;
                Index3i f = input.GetTriangle(tid);
                Vector3d a = input.GetVertex(f.a), b = input.GetVertex(f.b), c = input.GetVertex(f.c);
                Vector3d cross = (b - a).Cross(c - a);
                double len = cross.Length;
                if (!(len > 1e-18 * diag * diag))
                    continue;
                Vector3d n = cross / len;
                Vector3d cen = (a + b + c) / 3.0;

                for (int fi = 0; fi < innerFracs.Length; ++fi) {
                    double frac = innerFracs[fi];
                    if (frac <= 0.0) continue;
                    double step = frac * distance;
                    if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                        CheckVolumePoint(cen + step * n);
                    } else if (mode == MeshMiteredOffset.OffsetModes.Inward) {
                        CheckVolumePoint(cen - step * n);
                    } else {
                        CheckVolumePoint(cen + step * n);
                        CheckVolumePoint(cen - step * n);
                    }
                }
            }

            // 3. Stratified deterministic volume sampling over expanded bounding box.
            AxisAlignedBox3d box = inBounds;
            box.Contain(resBounds);
            double pad = Math.Max(0.25 * maxEnvelope, distance);
            box.Expand(pad);

            var rng = new Random(seed);
            for (int i = 0; i < volumeSamples; ++i) {
                Vector3d q = new Vector3d(
                    box.Min.x + rng.NextDouble() * box.Width,
                    box.Min.y + rng.NextDouble() * box.Height,
                    box.Min.z + rng.NextDouble() * box.Depth);
                CheckVolumePoint(q);
            }

            void CheckVolumePoint(Vector3d q)
            {
                report.SamplesChecked++;
                double dist = DistToInput(q);
                bool inInput = IsInsideInput(q);
                bool inResult = IsInsideResult(q);

                if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                    if (inInput || dist <= innerBound) {
                        if (!inResult) {
                            report.MustBeInsideViolations++;
                            AddViolation(string.Format(CultureInfo.InvariantCulture,
                                "outward sample must be inside result (inInput={0}, dist={1:G4}*d <= {2:G4}*d)",
                                inInput, dist / distance, innerBound / distance));
                        }
                    } else if (dist > outerBound) {
                        if (inResult) {
                            report.MustBeOutsideViolations++;
                            AddViolation(string.Format(CultureInfo.InvariantCulture,
                                "outward sample must be outside result (dist={0:G4}*d > {1:G4}*d)",
                                dist / distance, outerBound / distance));
                        }
                    }
                } else if (mode == MeshMiteredOffset.OffsetModes.Inward) {
                    if (!inInput || dist <= innerBound) {
                        if (inResult) {
                            report.MustBeOutsideViolations++;
                            AddViolation(string.Format(CultureInfo.InvariantCulture,
                                "inward sample must be outside result (inInput={0}, dist={1:G4}*d <= {2:G4}*d)",
                                inInput, dist / distance, innerBound / distance));
                        }
                    } else if (dist >= inwardCoreBound) {
                        if (!inResult) {
                            report.MustBeInsideViolations++;
                            AddViolation(string.Format(CultureInfo.InvariantCulture,
                                "inward core sample must be inside result (dist={0:G4}*d >= {1:G4}*d)",
                                dist / distance, inwardCoreBound / distance));
                        }
                    }
                } else {
                    // DoubleSided
                    if (dist > outerBound) {
                        if (inResult) {
                            report.MustBeOutsideViolations++;
                            AddViolation(string.Format(CultureInfo.InvariantCulture,
                                "DoubleSided sample must be outside result (dist={0:G4}*d > {1:G4}*d)",
                                dist / distance, outerBound / distance));
                        }
                    } else if (dist <= innerBound) {
                        // On closed shells every point within innerBound of the surface must be inside;
                        // on open sheets exempt only the flush-capped rim collar (within openRimCollar of an open edge).
                        if (!inputClosed && DistToOpenRim(q) <= openRimCollar) {
                            report.RimExemptedSamples++;
                        } else if (!inResult) {
                            report.MustBeInsideViolations++;
                            AddViolation(string.Format(CultureInfo.InvariantCulture,
                                "DoubleSided sample must be inside result (dist={0:G4}*d <= {1:G4}*d)",
                                dist / distance, innerBound / distance));
                        }
                    }
                }
            }

            return report;
        }

        /// <summary>
        /// Builds the exact mitered convex offset reference mesh directly from the unique face planes of a convex
        /// solid by shifting each plane by <c>+distance</c> (Outward) or <c>-distance</c> (Inward) and clipping a
        /// bounding <see cref="MeshMiteredOffset.ConvexPolyhedron"/> in centered coordinates.
        /// Independent of <see cref="MeshMiteredOffset"/>'s prism/wedge/corner/boolean pipeline.
        /// </summary>
        public static DMesh3 BuildConvexReference(
            DMesh3 convexInput,
            MeshMiteredOffset.OffsetModes mode,
            double distance,
            out List<(Vector3d n, double localRhs)> localShiftedPlanes,
            out Vector3d center,
            out bool truncatedOnBox)
        {
            if (mode != MeshMiteredOffset.OffsetModes.Outward && mode != MeshMiteredOffset.OffsetModes.Inward)
                throw new ArgumentException("Exact convex reference supports Outward and Inward modes only.", nameof(mode));

            AxisAlignedBox3d b = TriBounds(convexInput);
            center = b.Center;
            double diag = Math.Max(1e-300, b.DiagonalLength);
            double sign = mode == MeshMiteredOffset.OffsetModes.Outward ? +1.0 : -1.0;

            localShiftedPlanes = new List<(Vector3d n, double localRhs)>();
            truncatedOnBox = false;
            foreach (int tid in convexInput.TriangleIndices()) {
                Index3i f = convexInput.GetTriangle(tid);
                Vector3d p0 = convexInput.GetVertex(f.a) - center;
                Vector3d p1 = convexInput.GetVertex(f.b) - center;
                Vector3d p2 = convexInput.GetVertex(f.c) - center;
                Vector3d cross = (p1 - p0).Cross(p2 - p0);
                double len = cross.Length;
                if (!(len > 1e-18 * diag * diag))
                    continue;
                Vector3d n = cross / len;
                double localRhs = n.Dot(p0) + sign * distance;

                bool dup = false;
                for (int i = 0; i < localShiftedPlanes.Count; ++i) {
                    if (localShiftedPlanes[i].n.Dot(n) > 1.0 - 1e-10
                        && Math.Abs(localShiftedPlanes[i].localRhs - localRhs) <= 1e-9 * (diag + distance)) {
                        dup = true;
                        break;
                    }
                }
                if (!dup)
                    localShiftedPlanes.Add((n, localRhs));
            }

            double bound = 4.0 * Math.Max(1e-300, b.MaxDim + distance);
            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(bound);
            double clipEps = 1e-12 * bound;
            for (int i = 0; i < localShiftedPlanes.Count; ++i) {
                if (!poly.Clip(localShiftedPlanes[i].n, localShiftedPlanes[i].localRhs, clipEps))
                    return new DMesh3();
            }

            // Detect silent truncation against the initial bounding box (e.g. acute un-beveled wedge).
            double truncLim = 0.99 * bound;
            for (int fi = 0; fi < poly.Faces.Count && !truncatedOnBox; ++fi) {
                var face = poly.Faces[fi];
                for (int i = 0; i < face.Count; ++i) {
                    Vector3d v = poly.Verts[face[i]];
                    if (Math.Abs(v.x) >= truncLim || Math.Abs(v.y) >= truncLim || Math.Abs(v.z) >= truncLim) {
                        truncatedOnBox = true;
                        break;
                    }
                }
            }

            var refMesh = new DMesh3();
            bool nonPos = false;
            if (!poly.EmitScaled(refMesh, center, 1.0, ref nonPos, minVol6: 1e-15 * diag * diag * diag))
                return new DMesh3();
            return refMesh;
        }

        /// <summary>
        /// Verifies that <paramref name="result"/> matches the exact un-beveled convex mitered offset built by
        /// <see cref="BuildConvexReference"/> in volume, surface area, two-sided surface distance, and plane support
        /// (zero off-plane notch facets).
        /// </summary>
        public static ConvexReferenceReport CheckConvexReference(
            DMesh3 convexInput,
            DMesh3 result,
            MeshMiteredOffset.OffsetModes mode,
            double distance,
            double relVolAreaTol = 1e-4,
            double distTolFraction = 1e-3)
        {
            var report = new ConvexReferenceReport();
            DMesh3 refMesh = BuildConvexReference(convexInput, mode, distance, out var localPlanes, out Vector3d center, out bool truncated);
            report.ReferenceMesh = refMesh;
            report.ReferenceTruncatedOnBox = truncated;
            if (truncated)
                report.Violations.Add("convex reference polytope truncated against initial bounding box");
            if (refMesh.TriangleCount == 0 || result == null || result.TriangleCount == 0) {
                report.Violations.Add($"empty mesh (refTris={refMesh.TriangleCount}, resTris={result?.TriangleCount ?? 0})");
                return report;
            }

            Vector2d refVA = MeshMeasurements.VolumeArea(refMesh, refMesh.TriangleIndices(), refMesh.GetVertex);
            Vector2d resVA = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex);
            report.RefVolume = refVA.x;
            report.RefArea = refVA.y;
            report.ResVolume = resVA.x;
            report.ResArea = resVA.y;

            if (Math.Abs(resVA.x - refVA.x) > relVolAreaTol * Math.Max(1e-300, Math.Abs(refVA.x))) {
                report.Violations.Add(string.Format(CultureInfo.InvariantCulture,
                    "volume mismatch: res={0:G9} vs ref={1:G9} (rel={2:G3})",
                    resVA.x, refVA.x, Math.Abs(resVA.x - refVA.x) / Math.Max(1e-300, Math.Abs(refVA.x))));
            }
            if (Math.Abs(resVA.y - refVA.y) > relVolAreaTol * Math.Max(1e-300, Math.Abs(refVA.y))) {
                report.Violations.Add(string.Format(CultureInfo.InvariantCulture,
                    "area mismatch: res={0:G9} vs ref={1:G9} (rel={2:G3})",
                    resVA.y, refVA.y, Math.Abs(resVA.y - refVA.y) / Math.Max(1e-300, Math.Abs(refVA.y))));
            }

            AxisAlignedBox3d refBounds = TriBounds(refMesh);
            AxisAlignedBox3d resBounds = TriBounds(result);
            double maxAbs = Math.Max(MaxAbsCoord(refBounds), MaxAbsCoord(resBounds));
            double distTol = Math.Max(distTolFraction * distance, 64.0 * maxAbs * DoubleEps);

            var refTree = new DMeshAABBTree3(refMesh, autoBuild: true);
            var resTree = new DMeshAABBTree3(result, autoBuild: true);

            double MaxSampleDist(DMesh3 src, DMeshAABBTree3 dstTree)
            {
                double maxD = 0.0;
                foreach (int vid in src.VertexIndices()) {
                    dstTree.FindNearestTriangleByClosestPoint(src.GetVertex(vid), out double d);
                    if (d > maxD) maxD = d;
                }
                foreach (int tid in src.TriangleIndices()) {
                    Index3i f = src.GetTriangle(tid);
                    Vector3d cen = (src.GetVertex(f.a) + src.GetVertex(f.b) + src.GetVertex(f.c)) / 3.0;
                    dstTree.FindNearestTriangleByClosestPoint(cen, out double d);
                    if (d > maxD) maxD = d;
                }
                return maxD;
            }

            report.MaxResToRefDist = MaxSampleDist(result, refTree);
            report.MaxRefToResDist = MaxSampleDist(refMesh, resTree);
            if (report.MaxResToRefDist > distTol) {
                report.Violations.Add(string.Format(CultureInfo.InvariantCulture,
                    "res->ref surface dist {0:G4} exceeds tol {1:G4}", report.MaxResToRefDist, distTol));
            }
            if (report.MaxRefToResDist > distTol) {
                report.Violations.Add(string.Format(CultureInfo.InvariantCulture,
                    "ref->res surface dist {0:G4} exceeds tol {1:G4}", report.MaxRefToResDist, distTol));
            }

            // Every face of result must lie on one of the shifted reference planes (evaluated in centered coordinates
            // to avoid cancellation far from the origin; catches off-plane bevel/notch facets).
            double maxOffPlane = 0.0;
            foreach (int tid in result.TriangleIndices()) {
                Index3i f = result.GetTriangle(tid);
                Vector3d a = result.GetVertex(f.a) - center;
                Vector3d b = result.GetVertex(f.b) - center;
                Vector3d c = result.GetVertex(f.c) - center;
                double bestFaceDist = double.PositiveInfinity;
                for (int i = 0; i < localPlanes.Count; ++i) {
                    var (n, localRhs) = localPlanes[i];
                    double dA = Math.Abs(n.Dot(a) - localRhs);
                    double dB = Math.Abs(n.Dot(b) - localRhs);
                    double dC = Math.Abs(n.Dot(c) - localRhs);
                    double faceDist = Math.Max(dA, Math.Max(dB, dC));
                    if (faceDist < bestFaceDist)
                        bestFaceDist = faceDist;
                }
                if (bestFaceDist > maxOffPlane)
                    maxOffPlane = bestFaceDist;
            }
            report.MaxOffPlaneDist = maxOffPlane;
            if (maxOffPlane > distTol) {
                report.Violations.Add(string.Format(CultureInfo.InvariantCulture,
                    "off-plane facet detected: max plane error {0:G4} > tol {1:G4}", maxOffPlane, distTol));
            }

            return report;
        }
    }
}
