// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Independent oracle for <see cref="MeshConvexDecomposition"/> outputs and self-check tests
    /// proving the oracle catches deliberately corrupted results (issue #3084).
    /// </summary>
    public class MeshConvexDecompositionOracleTests
    {
        internal static void AssertValidDecomposition(
            DMesh3 input,
            MeshConvexDecomposition decomp,
            double maxConcavityTol = -1.0,
            bool checkNoOverlap = true,
            bool checkCertifiedConcavity = true)
        {
            Assert.Equal(ConvexDecompositionStatus.Success, decomp.Status);
            Assert.True(decomp.Pieces.Count >= 1);
            Assert.Equal(decomp.Pieces.Count, decomp.Hulls.Count);
            Assert.True(decomp.AllHullsConvexAndClean);

            double inputVol = ComputeSignedVolume(input);
            double sumPartVol = 0.0;

            for (int i = 0; i < decomp.Pieces.Count; ++i) {
                ConvexDecompositionPiece piece = decomp.Pieces[i];
                Assert.NotNull(piece.Hull);
                AssertHullValidAndConvex(piece.Hull, $"hull[{i}]");

                if (piece.Part != null) {
                    string partReason = MeshRobustRepair.NotCleanReason(piece.Part, checkSelfIntersections: true);
                    Assert.True(string.IsNullOrEmpty(partReason), $"part[{i}] not clean: {partReason}");
                    AssertContainment(piece.Hull, piece.Part, $"piece[{i}]");
                    sumPartVol += ComputeSignedVolume(piece.Part);

                    if (checkCertifiedConcavity) {
                        Assert.True(piece.ConcavityCertified, $"piece[{i}] concavity not certified");
                        var hd = new MeshHausdorffDistance(piece.Part, piece.Hull) {
                            Symmetric = true,
                            CertifiedUpper = true,
                            RelativeTolerance = 1e-3,
                            MaxSubdivisions = 500000
                        };
                        Assert.True(hd.Compute(), $"piece[{i}] independent Hausdorff failed");
                        double pVol = ComputeSignedVolume(piece.Part);
                        double hVol = ComputeSignedVolume(piece.Hull);
                        double rv = MeshConvexDecomposition.DeterministicCbrt(3.0 * Math.Max(0.0, hVol - pVol) / (4.0 * Math.PI));
                        if (maxConcavityTol >= 0.0) {
                            Assert.True(hd.LowerBound <= maxConcavityTol * 1.001 + 1e-9 * Math.Max(1.0, decomp.ReferenceScale),
                                $"piece[{i}] independent H_b lower bound {hd.LowerBound} > threshold {maxConcavityTol}");
                            Assert.True(decomp.VolumeWeight * rv <= maxConcavityTol * 1.001 + 1e-9 * Math.Max(1.0, decomp.ReferenceScale),
                                $"piece[{i}] independent k*R_v {decomp.VolumeWeight * rv} > threshold {maxConcavityTol}");
                        }
                    }
                }
            }

            if (decomp.EmitParts) {
                Assert.True(decomp.AllPartsClean);
                double relVolErr = Math.Abs(sumPartVol - inputVol) / Math.Max(1e-12, Math.Abs(inputVol));
                Assert.True(relVolErr <= 1e-4, $"volume conservation violated: relErr={relVolErr} (sum={sumPartVol}, input={inputVol})");
            }

            if (checkNoOverlap && decomp.PreventHullOverlap) {
                double contactTol = 1e-8 * Math.Max(1.0, decomp.ReferenceScale);
                for (int i = 0; i < decomp.Hulls.Count; ++i) {
                    var ha = new ConvexHull3(decomp.Hulls[i]) { BuildMesh = false };
                    Assert.True(ha.Compute());
                    for (int j = i + 1; j < decomp.Hulls.Count; ++j) {
                        var hb = new ConvexHull3(decomp.Hulls[j]) { BuildMesh = false };
                        Assert.True(hb.Compute());
                        Assert.False(MeshConvexDecomposition.HullsOverlapInterior(ha, hb, contactTol),
                            $"hulls {i} and {j} interiors overlap");
                    }
                }
            }
        }

        internal static void AssertHullValidAndConvex(DMesh3 hull, string label)
        {
            var defects = MeshRobustRepair.FindDefects(hull, checkSelfIntersections: true);
            var nonDegen = defects & ~MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.True(nonDegen == MeshRobustRepair.Defects.None, $"{label} not clean: {nonDegen}");
            Assert.True(ConvexHull3.IsClosedMeshConvex(hull, out _), $"{label} not convex");

            // Independent Orient3d check: every vertex lies on or behind every face plane.
            var verts = new List<Vector3d>();
            foreach (int vid in hull.VertexIndices())
                verts.Add(hull.GetVertex(vid));
            foreach (int tid in hull.TriangleIndices()) {
                Index3i t = hull.GetTriangle(tid);
                Vector3d a = hull.GetVertex(t.a), b = hull.GetVertex(t.b), c = hull.GetVertex(t.c);
                for (int i = 0; i < verts.Count; ++i) {
                    int s = ExactPredicates.Orient3d(a, b, c, verts[i]);
                    Assert.True(s <= 0, $"{label} triangle {tid} has vertex strictly in front (Orient3d={s})");
                }
            }
        }

        internal static void AssertContainment(DMesh3 hullMesh, DMesh3 partMesh, string label)
        {
            var ch = new ConvexHull3(hullMesh) { BuildMesh = false };
            Assert.True(ch.Compute(), $"{label} hull rebuild failed");
            var seen = new HashSet<int>();
            foreach (int tid in partMesh.TriangleIndices()) {
                Index3i t = partMesh.GetTriangle(tid);
                if (seen.Add(t.a)) Assert.True(ch.PointLocation(partMesh.GetVertex(t.a)) <= 0, $"{label} vertex {t.a} lies outside its hull");
                if (seen.Add(t.b)) Assert.True(ch.PointLocation(partMesh.GetVertex(t.b)) <= 0, $"{label} vertex {t.b} lies outside its hull");
                if (seen.Add(t.c)) Assert.True(ch.PointLocation(partMesh.GetVertex(t.c)) <= 0, $"{label} vertex {t.c} lies outside its hull");
            }
        }

        public static double ComputeSignedVolume(DMesh3 mesh)
        {
            AxisAlignedBox3d b = mesh.GetBounds();
            Vector3d o = b.Center;
            double v6 = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a) - o;
                Vector3d c = mesh.GetVertex(t.b) - o;
                Vector3d d = mesh.GetVertex(t.c) - o;
                v6 += a.Dot(c.Cross(d));
            }
            return v6 / 6.0;
        }

        [Fact]
        public void OracleSelfCheck_RejectsDeliberatelyBrokenOutputs()
        {
            DMesh3 lbracket = MeshConvexDecompositionTests.BuildLBracket();
            var decomp = new MeshConvexDecomposition(lbracket) {
                ConcavityThreshold = 0.01,
                MctsIterations = 40
            };
            Assert.True(decomp.Compute(), decomp.Error);
            AssertValidDecomposition(lbracket, decomp, 0.01 * decomp.ReferenceScale);

            // 1. Rejects non-convex hull (indented vertex via pushed triangle center? Use L-bracket itself as fake hull)
            Assert.ThrowsAny<Exception>(() => AssertHullValidAndConvex(lbracket, "fake-convex-lbracket"));

            // 2. Rejects open hull (delete one triangle)
            DMesh3 openHull = new DMesh3(decomp.Hulls[0]);
            foreach (int tid in openHull.TriangleIndices()) {
                openHull.RemoveTriangle(tid);
                break;
            }
            Assert.ThrowsAny<Exception>(() => AssertHullValidAndConvex(openHull, "open-hull"));

            // 3. Rejects missing containment (shift part outside hull)
            DMesh3 shiftedPart = new DMesh3(decomp.Parts[0]);
            MeshTransforms.Translate(shiftedPart, new Vector3d(10, 0, 0));
            Assert.ThrowsAny<Exception>(() => AssertContainment(decomp.Hulls[0], shiftedPart, "shifted-part"));

            // 4. Rejects interior-overlapping hulls
            var ha = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0, 0, 0, 1, 1, 1)) { BuildMesh = false };
            var hb = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)) { BuildMesh = false };
            Assert.True(ha.Compute() && hb.Compute());
            Assert.True(MeshConvexDecomposition.HullsOverlapInteriorExact(ha, hb));

            // 5. Accepts face-touching hulls (boundary contact is NOT interior overlap)
            var hc = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(1, 0, 0, 2, 1, 1)) { BuildMesh = false };
            Assert.True(hc.Compute());
            Assert.False(MeshConvexDecomposition.HullsOverlapInteriorExact(ha, hc));

            // 6. Rejects volume mismatch (pass scaled input)
            DMesh3 doubleBox = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 5, 5, 5);
            Assert.ThrowsAny<Exception>(() => AssertValidDecomposition(doubleBox, decomp));
        }
    }
}
