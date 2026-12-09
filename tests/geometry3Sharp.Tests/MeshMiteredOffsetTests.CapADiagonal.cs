// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, permutation, determinism, and reuse tests for #2363 Cause 1
    /// (<see cref="MeshMiteredOffset"/> CreateExtrudedPrism capA fan-diagonal mismatch at interior
    /// vertices of subdivided convex creases). Uses public APIs only so new_tests_on_base.py
    /// runs cleanly against origin/master and observes failure on the unpatched library.
    /// </summary>
    public class MeshMiteredOffsetTests_CapADiagonal
    {
        static Quaterniond PortableRotation(int seed)
        {
            Vector3d axis = new Vector3d(seed * 0.37, (seed % 7) - 3.1, (seed % 5) + 0.7).Normalized;
            double halfRad = (seed * 17.3) * (Math.PI / 360.0);
            double s = PortableMath.Sin(halfRad);
            double c = PortableMath.Cos(halfRad);
            return new Quaterniond(axis.x * s, axis.y * s, axis.z * s, c);
        }

        // 7-vertex / 10-triangle hip-roof prism with subdivided convex ridge A(0,0,2) -- M(mX,0,2) -- B(1.5,0,2)
        // and base [0,4] x [-1,1] at z=0. At B the shallow hip face (b1, b2, vB) violates the ridge miter,
        // so W(M, B) enters CreateExtrudedPrism while W(A, M) stays on the unclipped fast path.
        // Without the #2363 Cause 1 fix, capA at M fans from k-1 instead of 0, creating crossing diagonals
        // on the ~0.5-ulp non-coplanar cap at M and opening a 0*d cavity in ~50% of 3D orientations.
        static DMesh3 MakeSubdividedHipRoof(double mX, bool swapRoofOrder, Quaterniond rot)
        {
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(0, -1, 0));
            int b1 = m.AppendVertex(new Vector3d(4, -1, 0));
            int b2 = m.AppendVertex(new Vector3d(4, 1, 0));
            int b3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int vA = m.AppendVertex(new Vector3d(0, 0, 2));
            int vM = m.AppendVertex(new Vector3d(mX, 0, 2));
            int vB = m.AppendVertex(new Vector3d(1.5, 0, 2));

            m.AppendTriangle(b0, b3, b2);
            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(b0, vA, b3);
            m.AppendTriangle(b1, b2, vB);
            Action addSouth = () => {
                m.AppendTriangle(b0, b1, vM);
                m.AppendTriangle(b0, vM, vA);
                m.AppendTriangle(b1, vB, vM);
            };
            Action addNorth = () => {
                m.AppendTriangle(b3, vM, b2);
                m.AppendTriangle(b3, vA, vM);
                m.AppendTriangle(b2, vM, vB);
            };
            if (!swapRoofOrder) { addSouth(); addNorth(); } else { addNorth(); addSouth(); }
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, rot * m.GetVertex(vid));
            return m;
        }

        static DMesh3 PermuteMesh(DMesh3 src, int seed)
        {
            var rng = new Random(seed);
            int[] vids = src.VertexIndices().ToArray();
            int[] tids = src.TriangleIndices().ToArray();
            for (int i = vids.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (vids[i], vids[j]) = (vids[j], vids[i]);
            }
            for (int i = tids.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (tids[i], tids[j]) = (tids[j], tids[i]);
            }
            var dst = new DMesh3();
            var vmap = new Dictionary<int, int>(vids.Length);
            foreach (int v in vids)
                vmap[v] = dst.AppendVertex(src.GetVertex(v));
            foreach (int t in tids) {
                Index3i f = src.GetTriangle(t);
                int rot = rng.Next(3);
                int a = vmap[f[rot]], b = vmap[f[(rot + 1) % 3]], c = vmap[f[(rot + 2) % 3]];
                dst.AppendTriangle(a, b, c);
            }
            return dst;
        }

        static void AssertCleanOutwardResult(DMesh3 input, MeshMiteredOffset op, double d, double ml, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: {op.Status} {op.Error}");
            DMesh3 res = op.Result;
            Assert.NotNull(res);
            Assert.True(res.TriangleCount > 0, label);
            Assert.True(res.IsClosed(), $"{label}: not closed");
            Assert.True(res.CheckValidity(false, FailMode.ReturnOnly), $"{label}: invalid topology");
            Assert.True(Invariance.AllFinite(res), $"{label}: non-finite vertices");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
            Assert.True(op.RoundingClean, $"{label}: RoundingClean false");
            Assert.True(Invariance.Volume(res) > Invariance.Volume(input), $"{label}: outward volume must grow");

            double lo = 0.90 * d;
            double hi = ml * Math.Sqrt(3.0) * 1.05 * d;
            var tree = new DMeshAABBTree3(input, autoBuild: true);
            foreach (int vid in res.VertexIndices()) {
                tree.FindNearestTriangleByClosestPoint(res.GetVertex(vid), out double dist);
                Assert.True(dist >= lo, $"{label}: vertex {vid} at {dist / d:G4}*d < 0.9*d");
                Assert.True(dist <= hi, $"{label}: vertex {vid} at {dist / d:G4}*d > upper bound");
            }
        }

        [Theory]
        [InlineData(4, true)]
        [InlineData(4, false)]
        [InlineData(1, true)]
        [InlineData(2, false)]
        [InlineData(7, true)]
        [InlineData(11, false)]
        public void SubdividedHipRoof_Outward_EliminatesZeroDistanceCapCavity(int rotSeed, bool swapRoofOrder)
        {
            DMesh3 mesh = MakeSubdividedHipRoof(0.75, swapRoofOrder, PortableRotation(rotSeed));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            const double d = 0.1;
            const double ml = 3.0;
            var op = new MeshMiteredOffset {
                Mesh = mesh,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(op.Compute(), $"rot={rotSeed} swap={swapRoofOrder}: {op.Status} {op.Error}");
            AssertCleanOutwardResult(mesh, op, d, ml, $"rot={rotSeed} swap={swapRoofOrder}");
        }

        [Fact]
        public void SubdividedHipRoof_BevelClamped_EliminatesZeroDistanceCapCavity()
        {
            // Use ml = 1.6 in (1.001*sqrt(41)/5, sqrt(5)) ≈ (1.282, 2.236) so the ridge gets a k=5 bevel-clamped
            // profile (miterRatio = sqrt(5) > 1.6) AND n_hip . (1.6 * u) ≈ 1.249 > 1.001 genuinely enters
            // CreateExtrudedPrism on W(M, B), exercising capA's i = k-1..1 loop for k=5.
            const double d = 0.1;
            const double ml = 1.6;
            for (int rotSeed = 1; rotSeed <= 6; ++rotSeed) {
                DMesh3 mesh = MakeSubdividedHipRoof(0.75, rotSeed % 2 == 0, PortableRotation(rotSeed));
                var op = new MeshMiteredOffset {
                    Mesh = mesh,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(op.Compute(), $"bevel rot={rotSeed}: {op.Status} {op.Error}");
                AssertCleanOutwardResult(mesh, op, d, ml, $"bevel rot={rotSeed}");
            }
        }

        [Fact]
        public void SubdividedHipRoof_SimilarityAll_CleanAndPow2BitIdentical()
        {
            DMesh3 baseMesh = MakeSubdividedHipRoof(0.75, true, PortableRotation(4));
            const double baseD = 0.1;
            const double ml = 3.0;

            var refOp = new MeshMiteredOffset {
                Mesh = new DMesh3(baseMesh),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = baseD,
                MiterLimit = ml
            };
            Assert.True(refOp.Compute(), $"{refOp.Status}: {refOp.Error}");
            AssertCleanOutwardResult(baseMesh, refOp, baseD, ml, "ref");
            double refVol = Invariance.Volume(refOp.Result);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 framed = Invariance.Transformed(baseMesh, sim);
                double ds = sim.ApplyLength(baseD);
                var op = new MeshMiteredOffset {
                    Mesh = framed,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = ds,
                    MiterLimit = ml
                };
                Assert.True(op.Compute(), $"{sim.Name}: {op.Status} {op.Error}");
                AssertCleanOutwardResult(framed, op, ds, ml, sim.Name);

                DMesh3 back = Invariance.MappedBack(op.Result, sim);
                double volBack = Invariance.Volume(back);
                Assert.InRange(volBack, refVol * (1.0 - 1e-4), refVol * (1.0 + 1e-4));
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(refOp.Result, back));
            }
        }

        [Fact]
        public void SubdividedHipRoof_PermutationDeterminismSerialReuseAndPostCancel()
        {
            DMesh3 baseMesh = MakeSubdividedHipRoof(0.75, true, PortableRotation(4));
            const double d = 0.1;
            const double ml = 3.0;

            var op1 = new MeshMiteredOffset {
                Mesh = new DMesh3(baseMesh),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(op1.Compute(), $"{op1.Status}: {op1.Error}");
            AssertCleanOutwardResult(baseMesh, op1, d, ml, "run1");
            double refVol = Invariance.Volume(op1.Result);
            DMesh3 refResult = new DMesh3(op1.Result);

            // Reuse across a distinct input/parameter (A: k=5 bevel at rotSeed=2, ml=1.6) then back to B (baseMesh, ml=3.0)
            // must be bit-identical to the fresh run on B.
            DMesh3 otherMesh = MakeSubdividedHipRoof(0.75, true, PortableRotation(2));
            op1.Mesh = otherMesh;
            op1.MiterLimit = 1.6;
            Assert.True(op1.Compute(), $"reuse A: {op1.Status} {op1.Error}");
            AssertCleanOutwardResult(otherMesh, op1, d, 1.6, "reuse A");

            op1.Mesh = new DMesh3(baseMesh);
            op1.MiterLimit = ml;
            Assert.True(op1.Compute(), $"reuse B: {op1.Status} {op1.Error}");
            Assert.Equal("", Invariance.Difference(refResult, op1.Result));

            // Pre-cancelled run followed by clean recovery on the same instance
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                op1.Cancellation = cts.Token;
                Assert.False(op1.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op1.Status);
                Assert.Null(op1.Result);
            }
            op1.Cancellation = CancellationToken.None;
            op1.Mesh = new DMesh3(baseMesh);
            Assert.True(op1.Compute(), $"{op1.Status}: {op1.Error}");
            Assert.Equal("", Invariance.Difference(refResult, op1.Result));

            // Serial == parallel bit-identical
            var opSer = new MeshMiteredOffset {
                Mesh = new DMesh3(baseMesh),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml
            };
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(opSer.Compute(), $"{opSer.Status}: {opSer.Error}");
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.Equal("", Invariance.Difference(refResult, opSer.Result));

            // Vertex/triangle/cyclic permutation invariance
            for (int pSeed = 1; pSeed <= 3; ++pSeed) {
                DMesh3 perm = PermuteMesh(baseMesh, pSeed * 97);
                var opPerm = new MeshMiteredOffset {
                    Mesh = perm,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(opPerm.Compute(), $"perm {pSeed}: {opPerm.Status} {opPerm.Error}");
                AssertCleanOutwardResult(perm, opPerm, d, ml, $"perm {pSeed}");
                Assert.InRange(Invariance.Volume(opPerm.Result), refVol * (1.0 - 1e-4), refVol * (1.0 + 1e-4));
            }
        }

        [Fact]
        public void NightlyChain_1013621_Shrunk_SucceedsCleanly()
        {
            PipelineChain chain = PipelineChain.Parse(
                "profile 6 0 | SimilarityTransform 130047 | SimilarityTransform 23952 | SolidBoolean 135793 | MiteredOffset 333235");
            PipelineFailure f = PipelineFuzzer.Run(chain, new PipelineOptions { InvarianceRate = 0.0 });
            Assert.True(f == null, f?.ToString() ?? "");
        }
    }
}
