using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The choice of the pair path per coplanar plane (#2293, B2 lever 1; docs/internal/design/COPLANAR_REGION_CLIPPING.md "Choosing the pair
    /// path"): a plane is put up for the Stage 5 proxy path iff S + 300 kmin &gt;= K N (S: the corner degrees of its triangles, kmin: the
    /// smaller side of two meshes' overlap on it, N: its triangles, K = LinearProxyCostRatio), decided before Step 2. Every case checks
    /// that the arrangement is the legacy one: the choice changes the work only.
    /// </summary>
    public class ExactMeshArrangementPathChoiceTests
    {
        static ExactMeshArrangement Arr(List<DMesh3> inputs, int ratio = ExactMeshArrangement.DefaultLinearProxyCostRatio, bool linear = true)
        {
            var arr = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = linear, LinearProxyCostRatio = ratio };
            arr.Compute();
            return arr;
        }

        static string Legacy(List<DMesh3> inputs) => PathChoiceCases.ArrangementHash(Arr(inputs, linear: false));

        // the mean corner degree sum of the cap triangles of FanCylinder(n): hub n, rim points 2 cap + 3 side triangles
        static long CapMean(DMesh3 cyl, int n)
        {
            long S = 0, N = 0;
            foreach (int tid in cyl.TriangleIndices()) {
                Index3i t = cyl.GetTriangle(tid);
                Vector3d na = cyl.GetTriNormal(tid);
                if (Math.Abs(na.z) < 0.5)
                    continue;
                S += cyl.GetVtxTriangleCount(t.a) + cyl.GetVtxTriangleCount(t.b) + cyl.GetVtxTriangleCount(t.c);
                N++;
            }
            Assert.Equal(2 * n, N);
            Assert.Equal(0, S % N);
            return S / N;
        }

        [Theory, InlineData(64), InlineData(96)]
        public void FanCylinder_CertifiesTheCapsExactlyFromTheThreshold(int n)
        {
            List<DMesh3> inputs = new List<DMesh3> { PathChoiceCases.FanCylinder(n) };
            long mean = CapMean(inputs[0], n);
            Assert.Equal(n + 10, mean);
            string hLeg = Legacy(inputs);

            // at K = the mean both caps pass (S = K N): the threshold is inclusive
            var at = Arr(inputs, (int)mean);
            Assert.False(at.PathChoiceEarlyExit);
            Assert.False(at.PathChoiceFallback);
            Assert.Equal(2, at.PathChoiceCandidatePlanes);
            Assert.Equal(2, at.PathChoiceSelectedPlanes);
            Assert.Equal(2 * n, at.PathChoiceSelectedTriangles);
            Assert.True(at.UsedLinearCoplanarPairs);
            Assert.Equal(2, at.Stage5EntriesCertified);
            Assert.Equal(hLeg, PathChoiceCases.ArrangementHash(at));

            // one above: no triangle reaches it, no plane is put up and the proxy path is left before Step 2
            var above = Arr(inputs, (int)mean + 1);
            Assert.True(above.PathChoiceEarlyExit);
            Assert.Equal(0, above.PathChoiceCandidatePlanes);
            Assert.False(above.UsedLinearCoplanarPairs);
            Assert.Equal(hLeg, PathChoiceCases.ArrangementHash(above));

            // the default K = 100: n = 64 stays legacy (mean 74), n = 96 is certified (mean 106)
            var def = Arr(inputs);
            Assert.Equal(mean >= 100, def.UsedLinearCoplanarPairs);
            Assert.Equal(mean >= 100 ? 2 : 0, def.Stage5EntriesCertified);
            Assert.Equal(hLeg, PathChoiceCases.ArrangementHash(def));
        }

        [Fact]
        public void HubFreeInputs_LeaveTheProxyPathBeforeStep2()
        {
            List<DMesh3> inputs = PathChoiceCases.BlobPair();
            var arr = Arr(inputs);
            Assert.True(arr.PathChoiceEarlyExit);
            Assert.Equal(0, arr.PathChoiceCandidatePlanes);
            Assert.False(arr.UsedLinearCoplanarPairs);
            Assert.Equal(Legacy(inputs), PathChoiceCases.ArrangementHash(arr));
        }

        // a cone of 300 wedges: its apex has degree 300, but each wedge is on a plane of its own (no flat neighbour) and none is a
        // candidate; the base, a flat fan around a hub of degree 300, is the one candidate and is put up (without the neighbour test the
        // wedges' 300 planes would pass the candidate cap and fall back to every plane)
        [Fact]
        public void TheWedgesAroundAConeApex_AreNoCandidates()
        {
            int n = 300;
            var cone = new DMesh3();
            int apex = cone.AppendVertex(new Vector3d(0, 0, 3)), bc = cone.AppendVertex(Vector3d.Zero);
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                ring[i] = cone.AppendVertex(new Vector3d(PortableMath.Cos(a), PortableMath.Sin(a), 0));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                cone.AppendTriangle(apex, ring[i], ring[j]);
                cone.AppendTriangle(bc, ring[j], ring[i]);
            }
            var inputs = new List<DMesh3> { cone, PathChoiceCases.Blob(8, 0.6, new Vector3d(0.2, 0.1, 0.1), 37) };
            var arr = Arr(inputs);
            Assert.False(arr.PathChoiceFallback);
            Assert.Equal(1, arr.PathChoiceCandidatePlanes);
            Assert.Equal(1, arr.PathChoiceSelectedPlanes);
            Assert.Equal(n, arr.PathChoiceSelectedTriangles);
            Assert.Equal(Legacy(inputs), PathChoiceCases.ArrangementHash(arr));
        }

        // two hub-free grid sheets on one plane: overlapping, the overlap term puts the plane up (kmin ~ N / 2: S + 300 kmin >= 100 N);
        // side by side (common box empty, kmin 0) it stays legacy
        [Theory, InlineData(true), InlineData(false)]
        public void TwoSheetsOnOnePlane_TheOverlapTermDecides(bool overlap)
        {
            double dx = overlap ? 0.37 : 16.5;
            var inputs = new List<DMesh3> {
                PathChoiceCases.GridSheetZ(0, 0, 16, 16, 0.0, 20, 20), PathChoiceCases.GridSheetZ(dx, 0.23, 16 + dx, 16.23, 0.0, 20, 20)
            };
            var arr = Arr(inputs);
            Assert.Equal(1, arr.PathChoiceCandidatePlanes);
            Assert.Equal(overlap, arr.PathChoiceEarlyExit == false);
            Assert.Equal(overlap ? 1 : 0, arr.PathChoiceSelectedPlanes);
            Assert.Equal(overlap ? 1600 : 0, arr.PathChoiceSelectedTriangles);
            Assert.Equal(overlap, arr.UsedLinearCoplanarPairs);
            Assert.Equal(Legacy(inputs), PathChoiceCases.ArrangementHash(arr));
        }

        // the overlap term counts the smaller side: a fine sheet (3200 triangles) under a coarse one (8) that covers it has kmin 8, not
        // 3200, and stays legacy (the coarse sheet's triangles meet few pairs)
        [Fact]
        public void TheOverlapTermCountsTheSmallerSide()
        {
            var inputs = new List<DMesh3> {
                PathChoiceCases.GridSheetZ(0, 0, 16, 16, 0.0, 40, 40), PathChoiceCases.GridSheetZ(-0.31, -0.17, 16.29, 16.23, 0.0, 2, 2)
            };
            var arr = Arr(inputs);
            Assert.Equal(1, arr.PathChoiceCandidatePlanes);
            Assert.True(arr.PathChoiceEarlyExit);
            Assert.Equal(0, arr.PathChoiceSelectedPlanes);
            Assert.Equal(Legacy(inputs), PathChoiceCases.ArrangementHash(arr));
        }

        // a plane is put up with all its triangles: the hub fan of mesh 0, a grid sheet of mesh 1 apart from it on the same plane and a
        // grid sheet of mesh 0 apart from both (other components of the plane, without a hub); a blob crosses all three
        [Fact]
        public void APlaneIsPutUpWithAllItsTriangles()
        {
            DMesh3 a = PathChoiceCases.RadialFanSheetZ(600, 2.0, 0.0, 0, 0);
            MeshEditor.Append(a, PathChoiceCases.GridSheetZ(-2, 2.5, 2, 4.5, 0.0, 8, 4));
            var inputs = new List<DMesh3> {
                a, PathChoiceCases.GridSheetZ(-2, -4.5, 2, -2.5, 0.0, 8, 4), PathChoiceCases.Blob(10, 4.2, new Vector3d(0.1, 0.05, 0.3), 37)
            };
            var arr = Arr(inputs);
            Assert.Equal(1, arr.PathChoiceSelectedPlanes);
            Assert.Equal(600 + 64 + 64, arr.PathChoiceSelectedTriangles);
            Assert.True(arr.UsedLinearCoplanarPairs);
            string hLeg = Legacy(inputs);
            Assert.Equal(hLeg, PathChoiceCases.ArrangementHash(arr));
            Assert.Equal(hLeg, PathChoiceCases.ArrangementHash(Arr(inputs, 0)));
        }

        // more candidate planes than LinearProxyMaxCandidatePlanes: the choice falls back to the path before it (every plane put up)
        [Fact]
        public void ManyCandidatePlanes_FallBackToThePathBeforeTheChoice()
        {
            int planes = ExactMeshArrangement.LinearProxyMaxCandidatePlanes + 4;
            DMesh3 a = new DMesh3(), b = new DMesh3();
            for (int k = 0; k < planes; ++k) {
                MeshEditor.Append(a, PathChoiceCases.GridSheetZ(0, 0, 1, 1, 0.01 * k, 1, 1));
                MeshEditor.Append(b, PathChoiceCases.GridSheetZ(0.5, 0.25, 1.5, 1.25, 0.01 * k, 1, 1));
            }
            // (and a hub-free grid sheet across all of them in x = 0.75, which #2282's single-mesh rule skips: the fallback is the path
            // before the choice, rules included)
            DMesh3 c = PathChoiceCases.GridSheetZ(-0.1, 0, 2.7, 1.25, 0.0, 20, 20);
            MeshTransforms.PerVertexTransform(c, (Vector3d p) => new Vector3d(0.75, p.y, p.x));
            var inputs = new List<DMesh3> { a, b, c };
            var arr = Arr(inputs);
            Assert.True(arr.PathChoiceFallback);
            Assert.False(arr.PathChoiceEarlyExit);
            var ungated = Arr(inputs, 0);
            Assert.Equal(PathChoiceCases.ArrangementHash(ungated), PathChoiceCases.ArrangementHash(arr));
            Assert.Equal(ungated.Stage5EntriesCertified, arr.Stage5EntriesCertified);
            Assert.Equal(Legacy(inputs), PathChoiceCases.ArrangementHash(arr));
        }

        // the fan cylinder with its ball (hub planes) and two overlapping grid boxes beside it that share their top and bottom planes
        // (overlap planes), all closed
        static List<DMesh3> Mixed() => PathChoiceCases.FanCylinderAndBall(128).Concat(new[] {
            PathChoiceCases.FineBox(-60, -60, 2, -40, -40, 12, 10), PathChoiceCases.FineBox(-57, -58, 2, -37, -38, 12, 10)
        }).ToList();

        public static IEnumerable<object[]> ChoiceCases()
        {
            foreach (string c in new[] { "fan", "platehub", "twoplates", "boxgrid" })
                yield return new object[] { c };
        }

        static List<DMesh3> ChoiceCase(string name)
        {
            switch (name) {
                case "fan": return PathChoiceCases.FanCylinderAndBall(128);
                case "platehub": return PathChoiceCases.PlateWithHub(40, 600);
                case "twoplates": return new List<DMesh3> {
                    PathChoiceCases.GridSheetZ(0, 0, 16, 16, 0.0, 20, 20), PathChoiceCases.GridSheetZ(0.37, 0.23, 16.37, 16.23, 0.0, 20, 20) };
                default: return new List<DMesh3> {
                    PathChoiceCases.FineBox(0, 0, 0, 3, 3, 2, 6), PathChoiceCases.FineBox(0.5, 0.5, 0, 3.5, 3.5, 2, 6),
                    PathChoiceCases.FineBox(3, 0, 0, 6, 3, 2, 6), PathChoiceCases.Blob(10, 1.2, new Vector3d(1.7, 1.6, 1.1), 37) };
            }
        }

        // the choice decides the work only: the candidates and the planes put up forced to every extreme (every candidate passes, none
        // does, the path before the choice, the floating-point flat tests that call nothing flat or everything flat) give the arrangement
        // of the rule's choice and of the legacy path, bit for bit. So a candidate missed or taken wrongly by the 2^-40 tests costs time,
        // never the result
        [Theory, MemberData(nameof(ChoiceCases))]
        public void ForcedChoices_GiveTheSameArrangement(string name)
        {
            List<DMesh3> inputs = ChoiceCase(name);
            string h = PathChoiceCases.ArrangementHash(Arr(inputs));
            Assert.Equal(Legacy(inputs), h);
            var selections = new HashSet<int>();
            foreach (var (ratio, tol) in new[] { (1, ExactMeshArrangement.DefaultFlatNeighbourTolerance), (int.MaxValue, ExactMeshArrangement.DefaultFlatNeighbourTolerance),
                (0, ExactMeshArrangement.DefaultFlatNeighbourTolerance), (ExactMeshArrangement.DefaultLinearProxyCostRatio, 0.0),
                (ExactMeshArrangement.DefaultLinearProxyCostRatio, 1e30), (1, 1e30) }) {
                var arr = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = ratio, FlatNeighbourTolerance = tol };
                arr.Compute();
                Assert.True(h == PathChoiceCases.ArrangementHash(arr), $"{name}: ratio {ratio}, tolerance {tol}");
                selections.Add(arr.PathChoiceSelectedTriangles * 4 + (arr.UsedLinearCoplanarPairs ? 2 : 0) + (arr.PathChoiceFallback ? 1 : 0));
            }
            // (the extremes do choose differently)
            Assert.True(selections.Count >= 2, $"{name}: {selections.Count} distinct choices");
        }

        // more triangles than three blocks of the choice's parallel loops (ChoiceBlock 4096): two overlapping grid sheets of 7200
        // triangles each on one plane, crossed by a blob. The plane passes by the overlap term and is put up with all 14400 triangles of
        // both meshes, in serial orders as in parallel; the arrangement is the legacy one (a member lost at a block end leaves the
        // shared plane half put up: a different arrangement)
        [Fact]
        public void ASharedPlaneOverSeveralBlocks_IsPutUpWithAllItsTriangles()
        {
            var inputs = new List<DMesh3> {
                PathChoiceCases.GridSheetZ(0, 0, 16, 16, 0.0, 60, 60), PathChoiceCases.GridSheetZ(0.37, 0.23, 16.37, 16.23, 0.0, 60, 60),
                PathChoiceCases.Blob(12, 3.0, new Vector3d(8, 8, 0.4), 37)
            };
            Assert.True(inputs.Sum(m => m.TriangleCount) > 3 * 4096);
            var par = Arr(inputs);
            Assert.Equal(1, par.PathChoiceSelectedPlanes);
            Assert.Equal(14400, par.PathChoiceSelectedTriangles);
            string h = PathChoiceCases.ArrangementHash(par);
            Assert.Equal(Legacy(inputs), h);
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = Arr(inputs);
                    Assert.Equal(h, PathChoiceCases.ArrangementHash(ser));
                    Assert.Equal(14400, ser.PathChoiceSelectedTriangles);
                    Assert.Equal(par.PathChoiceCandidatePlanes, ser.PathChoiceCandidatePlanes);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        // the parallel membership loop of the choice (gParallel.ForRange in select_proxy_planes) in serial orders: the same planes and the
        // same arrangement
        [Fact]
        public void PathChoice_SerialOrdersEqualParallel()
        {
            List<DMesh3> inputs = Mixed();
            var par = Arr(inputs);
            Assert.True(par.PathChoiceSelectedPlanes >= 4, $"{par.PathChoiceSelectedPlanes} planes selected");
            string h = PathChoiceCases.ArrangementHash(par);
            Assert.Equal(Legacy(inputs), h);
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = Arr(inputs);
                    Assert.Equal(h, PathChoiceCases.ArrangementHash(ser));
                    Assert.Equal(par.PathChoiceCandidatePlanes, ser.PathChoiceCandidatePlanes);
                    Assert.Equal(par.PathChoiceSelectedPlanes, ser.PathChoiceSelectedPlanes);
                    Assert.Equal(par.PathChoiceSelectedTriangles, ser.PathChoiceSelectedTriangles);
                    Assert.Equal(par.Stage5EntriesCertified, ser.Stage5EntriesCertified);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Fact]
        public void PathChoice_ComputeTwice_SameResultAndCounters()
        {
            foreach (List<DMesh3> inputs in new[] { Mixed(), PathChoiceCases.BlobPair() }) {
                var arr = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true };
                arr.Compute();
                string h = PathChoiceCases.ArrangementHash(arr);
                var c = (arr.PathChoiceEarlyExit, arr.PathChoiceFallback, arr.PathChoiceCandidatePlanes, arr.PathChoiceSelectedPlanes,
                    arr.PathChoiceSelectedTriangles, arr.Stage5EntriesCertified);
                arr.Compute();
                Assert.Equal(h, PathChoiceCases.ArrangementHash(arr));
                Assert.Equal(c, (arr.PathChoiceEarlyExit, arr.PathChoiceFallback, arr.PathChoiceCandidatePlanes, arr.PathChoiceSelectedPlanes,
                    arr.PathChoiceSelectedTriangles, arr.Stage5EntriesCertified));
                // the proxy path switched off on the same instance: the choice is not made, and its counters are cleared
                arr.LinearCoplanarPairs = false;
                arr.Compute();
                Assert.Equal(h, PathChoiceCases.ArrangementHash(arr));
                Assert.False(arr.PathChoiceEarlyExit);
                Assert.Equal(0, arr.PathChoiceCandidatePlanes + arr.PathChoiceSelectedPlanes + arr.PathChoiceSelectedTriangles);
            }
        }

        // the boolean in every frame of Similarity.All() is the legacy one; in the exact frames (2^k) it is the same bit for bit, mapped
        // back, with the same planes chosen
        [Fact]
        public void PathChoice_Boolean_IsInvariantUnderTheSimilarities()
        {
            List<DMesh3> inputs = Mixed();
            var b0 = new ExactMeshBoolean(inputs, Ops.Union);
            Assert.True(b0.Compute(), b0.Error);
            ResultChecks.AssertClean(b0.Result);
            string h0 = PathChoiceCases.MeshHash(b0.Result);
            int sel0 = b0.Arrangement.PathChoiceSelectedTriangles, cert0 = b0.Arrangement.Stage5EntriesCertified;
            int planes0 = b0.Arrangement.PathChoiceSelectedPlanes, cand0 = b0.Arrangement.PathChoiceCandidatePlanes;
            Assert.True(sel0 > 0);
            foreach (Similarity s in Similarity.All()) {
                var xInputs = inputs.Select(m => Invariance.Transformed(m, s)).ToList();
                var x = new ExactMeshBoolean(xInputs, Ops.Union);
                var xLeg = new ExactMeshBoolean(xInputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
                Assert.True(x.Compute(), $"{s.Name}: {x.Error}");
                Assert.True(xLeg.Compute(), $"{s.Name} legacy: {xLeg.Error}");
                ResultChecks.AssertClean(x.Result);
                Assert.Equal(PathChoiceCases.MeshHash(xLeg.Result), PathChoiceCases.MeshHash(x.Result));
                // the floating-point tests of the choice (relative tolerance 2^-40) find the same candidate and selected planes in
                // every frame, the rotated ones included, where the planes are no longer exact in doubles
                // (not the candidates in the frame far from the origin at millimetre scale: there the rounding of the coordinates is above
                // 2^-40 of the triangles' sizes, and the tests take more candidates: the cost only, the result is checked above)
                if (s != Similarity.RotatedUtmMillimetre)
                    Assert.True(cand0 == x.Arrangement.PathChoiceCandidatePlanes, $"{s.Name}: {x.Arrangement.PathChoiceCandidatePlanes} candidates, {cand0} in the identity");
                Assert.True(planes0 == x.Arrangement.PathChoiceSelectedPlanes, $"{s.Name}: {x.Arrangement.PathChoiceSelectedPlanes} planes selected, {planes0} in the identity");
                if (s.IsExact) {
                    Assert.Equal(h0, PathChoiceCases.MeshHash(Invariance.MappedBack(x.Result, s)));
                    Assert.Equal(sel0, x.Arrangement.PathChoiceSelectedTriangles);
                    Assert.Equal(cert0, x.Arrangement.Stage5EntriesCertified);
                }
            }
        }
    }
}
