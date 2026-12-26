using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class OpenWindingPropagationTests
    {
        static DMesh3 OpenSphere(double radius, int edgeVertices, double zClip, double zShift = 0)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            foreach (int tid in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(tid).z > zClip)
                    m.RemoveTriangle(tid, false, false);
            m = new DMesh3(m, true);
            if (zShift != 0) {
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, m.GetVertex(vid) + new Vector3d(0, 0, zShift));
            }
            return m;
        }

        static DMesh3 OpenBox(double size, double zCut)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();
            foreach (int tid in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(tid).z > zCut)
                    m.RemoveTriangle(tid, false, false);
            return new DMesh3(m, true);
        }

        class FieldFuncImplicit : ImplicitFunction3d
        {
            readonly WindingContouring owner;
            public FieldFuncImplicit(WindingContouring owner) { this.owner = owner; }
            public double Value(ref Vector3d pt) { return owner.Field(pt); }
        }

        static DMesh3 BoxWithFlippedTopFace(double size, out DMesh3 topOnly)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 top = new DMesh3();
            var vidMap = new Dictionary<int, int>();
            double zCut = 0.5 * size - 1e-3;
            foreach (int tid in m.TriangleIndices().ToArray()) {
                if (m.GetTriCentroid(tid).z > zCut) {
                    Index3i tri = m.GetTriangle(tid);
                    int map(int v) {
                        if (!vidMap.TryGetValue(v, out int nv)) {
                            nv = top.AppendVertex(m.GetVertex(v));
                            vidMap[v] = nv;
                        }
                        return nv;
                    }
                    top.AppendTriangle(map(tri.a), map(tri.b), map(tri.c));
                    m.ReverseTriOrientation(tid);
                }
            }
            topOnly = top;
            return m;
        }

        static DMesh3 ConcentricOpenCup(double rOuter, double rInner, int edgeVertices, double zClip)
        {
            DMesh3 outer = OpenSphere(rOuter, edgeVertices, zClip);
            DMesh3 inner = OpenSphere(rInner, edgeVertices, zClip);
            inner.ReverseOrientation(false);
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static string MeshHash(DMesh3 mesh)
        {
            using (var sha = SHA256.Create())
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(mesh.VertexCount);
                bw.Write(mesh.TriangleCount);
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    bw.Write(BitConverter.DoubleToInt64Bits(v.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.z));
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    bw.Write(t.a); bw.Write(t.b); bw.Write(t.c);
                }
                bw.Flush();
                return BitConverter.ToString(sha.ComputeHash(ms.ToArray())).Replace("-", "");
            }
        }

        static DMesh3 GridSheet(int nx, int ny, int extraDisjointTris, bool attachExtraEdgeTri)
        {
            var m = new DMesh3();
            int[,] verts = new int[nx + 1, ny + 1];
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    verts[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    m.AppendTriangle(verts[i, j], verts[i + 1, j], verts[i + 1, j + 1]);
                    m.AppendTriangle(verts[i, j], verts[i + 1, j + 1], verts[i, j + 1]);
                }
            }
            for (int k = 0; k < extraDisjointTris; ++k) {
                double x = k * 0.5;
                int a = m.AppendVertex(new Vector3d(x, 0, 2));
                int b = m.AppendVertex(new Vector3d(x + 0.3, 0, 2));
                int c = m.AppendVertex(new Vector3d(x, 0.3, 2));
                m.AppendTriangle(a, b, c);
            }
            if (attachExtraEdgeTri) {
                int a = m.AppendVertex(new Vector3d(10, 10, 4));
                int b = m.AppendVertex(new Vector3d(11, 10, 4));
                int c = m.AppendVertex(new Vector3d(10, 11, 4));
                int d = m.AppendVertex(new Vector3d(11, 11, 4));
                m.AppendTriangle(a, b, c);
                // Shares edge (b, c) with the first triangle: net +1 open edge relative to 3.
                m.AppendTriangle(c, b, d);
            }
            return m;
        }

        static T Serial<T>(int order, Func<T> f)
        {
            bool serial = gParallel.SerialOnThisThread;
            int savedOrder = gParallel.SerialOrderOnThisThread;
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = order;
            try { return f(); }
            finally { gParallel.SerialOrderOnThisThread = savedOrder; gParallel.SerialOnThisThread = serial; }
        }

        sealed class ParallelWitness
        {
            static readonly TimeSpan Timeout = TimeSpan.FromSeconds(4);
            readonly HashSet<int> threads = new HashSet<int>();
            readonly ManualResetEventSlim second = new ManualResetEventSlim(false);
            int rootSize;
            bool gaveUp;

            public int Threads { get { lock (threads) return threads.Count; } }

            public bool Region(Vector3i min, int size)
            {
                bool wait;
                lock (threads) {
                    threads.Add(Environment.CurrentManagedThreadId);
                    if (threads.Count > 1)
                        second.Set();
                    rootSize = Math.Max(rootSize, size);
                    wait = !gaveUp && !second.IsSet && size == rootSize / 2;
                }
                if (wait && !second.Wait(Timeout))
                    lock (threads) gaveUp = true;
                return true;
            }
        }

        static DMesh3 ContourWithOpenSetting(
            DMesh3 mesh, int resolution, bool propagateValues, int minTris = 1, bool useLazyAndUnpropagated = true, double beta = 2.0)
        {
            DMesh3 copy = WindingContouring.OrientedCopy(mesh);
            var tree = new DMeshAABBTree3(copy, true);
            tree.FWNBeta = beta;
            tree.FastWindingNumber(Vector3d.Zero);
            double diag = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength;
            double coarse = diag / resolution;

            var wc = new WindingContouring(new[] { copy }, null, beta, false) {
                Iso = 0.5, MaxEdgeHits = 8, LocalRefinement = true, SkipFinalGapCheck = true
            };
            var octree = new WindingNumberOctree(new[] { copy }, new[] { tree }, null) {
                TargetLeafCellSize = coarse,
                WindingIso = 0.5,
                GridOffset = new Vector3d(0.1371, 0.2713, 0.3891),
                PropagateValues = propagateValues,
                OpenPropagateMinTriangles = minTris
            };
            octree.Build();
            var dc = new DualContouring() {
                Implicit = new FieldFuncImplicit(wc),
                IsoValue = 0.5,
                CellSize = octree.LeafCellSize,
                QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,
                Simplify = false,
                Bounds = new AxisAlignedBox3d(octree.Origin, octree.Origin + octree.LeafCount * octree.LeafCellSize * Vector3d.One),
                CandidateCells = octree.SurfaceCells,
                NodeValueF = octree.NodeValue,
                UnpropagatedNodeValueF = useLazyAndUnpropagated ? (Func<Vector3i, double>)octree.UnpropagatedNodeValue : null
            };
            dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) =>
                wc.Hermite(WindingContouring.EdgeLength(a, b), a, b, p, out pt, out n);
            if (useLazyAndUnpropagated) {
                dc.HermiteLazyF = (Vector3d a, Vector3d b, Func<Vector3d> pf, out Vector3d pt, out Vector3d n) =>
                    wc.HermiteLazy(WindingContouring.EdgeLength(a, b), a, b, pf, out pt, out n);
            }
            dc.HiddenGapF = (a, b) => wc.HiddenGap(WindingContouring.EdgeLength(a, b), a, b);
            dc.HiddenWallF = (a, b) => wc.HiddenWall(WindingContouring.EdgeLength(a, b), a, b);
            dc.Generate();
            int unused;
            WindingContouring.FinishHoles(dc.Mesh, dc.NonManifoldTriangles, dc.SelfIntersectionFree, out unused);
            return dc.Mesh;
        }

        static DMesh3 ContourWithLocalRefinementOpenSetting(
            DMesh3 mesh, int resolution, bool propagateValues, int minTris, bool useLazyAndUnpropagated,
            out bool coarseActive, out bool fineActive, out int finePropagated, out int refineFactor, double beta = 2.0)
        {
            DMesh3 copy = WindingContouring.OrientedCopy(mesh);
            var tree = new DMeshAABBTree3(copy, true);
            tree.FWNBeta = beta;
            tree.FastWindingNumber(Vector3d.Zero);
            double diag = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength;
            double coarse = diag / resolution;

            var wc = new WindingContouring(new[] { copy }, null, beta, false) {
                Iso = 0.5, MaxEdgeHits = 8, LocalRefinement = true, SkipFinalGapCheck = true
            };
            var octree = new WindingNumberOctree(new[] { copy }, new[] { tree }, null) {
                TargetLeafCellSize = coarse,
                WindingIso = 0.5,
                GridOffset = new Vector3d(0.1371, 0.2713, 0.3891),
                PropagateValues = propagateValues,
                OpenPropagateMinTriangles = minTris
            };
            octree.Build();
            coarseActive = octree.OpenPropagationActive;

            var dc = new DualContouring() {
                Implicit = new FieldFuncImplicit(wc),
                IsoValue = 0.5,
                CellSize = octree.LeafCellSize,
                QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,
                Simplify = false,
                Bounds = new AxisAlignedBox3d(octree.Origin, octree.Origin + octree.LeafCount * octree.LeafCellSize * Vector3d.One),
                CandidateCells = octree.SurfaceCells,
                NodeValueF = octree.NodeValue,
                UnpropagatedNodeValueF = useLazyAndUnpropagated ? (Func<Vector3i, double>)octree.UnpropagatedNodeValue : null
            };
            dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) =>
                wc.Hermite(WindingContouring.EdgeLength(a, b), a, b, p, out pt, out n);
            if (useLazyAndUnpropagated) {
                dc.HermiteLazyF = (Vector3d a, Vector3d b, Func<Vector3d> pf, out Vector3d pt, out Vector3d n) =>
                    wc.HermiteLazy(WindingContouring.EdgeLength(a, b), a, b, pf, out pt, out n);
            }
            dc.HiddenGapF = (a, b) => wc.HiddenGap(WindingContouring.EdgeLength(a, b), a, b);
            dc.HiddenWallF = (a, b) => wc.HiddenWall(WindingContouring.EdgeLength(a, b), a, b);
            dc.FindCrossings();

            // Select cells around hidden gaps/walls (plus 1-ring) for F = 2 refinement, falling back to
            // a half-space strip of coarse surface cells so coarse-fine interfaces impose edges/faces.
            var region = new HashSet<Vector3i>();
            foreach (DualContouring.HiddenEdge he in dc.HiddenEdges) {
                Vector3d mid = 0.5 * (he.A + he.B) - octree.Origin;
                Vector3i cell = new Vector3i(
                    (int)Math.Floor(mid.x / octree.LeafCellSize),
                    (int)Math.Floor(mid.y / octree.LeafCellSize),
                    (int)Math.Floor(mid.z / octree.LeafCellSize));
                for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx)
                            region.Add(cell + new Vector3i(dx, dy, dz));
            }
            if (region.Count == 0) {
                foreach (Vector3i c in octree.SurfaceCells)
                    if (c.x >= octree.LeafCount / 2)
                        region.Add(c);
            }

            const int F = 2;
            var fine = new WindingNumberOctree(new[] { copy }, new[] { tree }, null) {
                WindingIso = 0.5,
                PropagateValues = propagateValues,
                OpenPropagateMinTriangles = minTris,
                RegionF = (min, size) => {
                    Vector3i fmax = new Vector3i((min.x + size - 1) >> 1, (min.y + size - 1) >> 1, (min.z + size - 1) >> 1);
                    Vector3i fmin = new Vector3i(min.x >> 1, min.y >> 1, min.z >> 1);
                    foreach (Vector3i c in region)
                        if (c.x >= fmin.x && c.x <= fmax.x && c.y >= fmin.y && c.y <= fmax.y && c.z >= fmin.z && c.z <= fmax.z)
                            return true;
                    return false;
                }
            };
            fine.BuildOnGrid(octree.Origin, octree.LeafCellSize / F, octree.MaxDepth + 1);
            fineActive = fine.OpenPropagationActive;

            dc.SetRefinement(F, region, fine.SurfaceCells, fine.NodeValue);
            dc.UnpropagatedFineNodeValueF = useLazyAndUnpropagated ? (Func<Vector3i, double>)fine.UnpropagatedNodeValue : null;
            dc.FindCrossings();
            dc.Generate();
            finePropagated = fine.OpenPropagatedNodes;
            refineFactor = F;
            int unused;
            WindingContouring.FinishHoles(dc.Mesh, dc.NonManifoldTriangles, dc.SelfIntersectionFree, out unused);
            return dc.Mesh;
        }

        [Fact]
        public void OpenMesh_BoundaryGuardedPropagation_ZeroSignLeaks_AndUnguardedLeaks()
        {
            DMesh3 open = OpenSphere(5.0, 10, 4.2);
            var tree = new DMeshAABBTree3(open, true);
            tree.FastWindingNumber(Vector3d.Zero);

            var refOct = new WindingNumberOctree(open, tree) { MaxDepth = 5, PropagateValues = false };
            var guarded = new WindingNumberOctree(open, tree) { MaxDepth = 5, PropagateValues = true, OpenPropagateMinTriangles = 1 };
            refOct.Build();
            guarded.Build();

            Assert.True(guarded.OpenPropagationActive);
            Assert.Equal(refOct.SurfaceCells.Count, guarded.SurfaceCells.Count);

            // Evaluate surface cell corners and a dense shaft straight through the open hole at the top
            var probeNodes = new HashSet<Vector3i>();
            foreach (Vector3i c in guarded.SurfaceCells)
                for (int lc = 0; lc < 8; ++lc)
                    probeNodes.Add(c + new Vector3i(lc & 1, (lc >> 1) & 1, (lc >> 2) & 1));
            int n = guarded.LeafCount;
            for (int k = 0; k <= n; ++k)
                for (int j = n / 4; j <= 3 * n / 4; j += 2)
                    for (int i = n / 4; i <= 3 * n / 4; i += 2)
                        probeNodes.Add(new Vector3i(i, j, k));

            var refVals = new Dictionary<Vector3i, double>(probeNodes.Count);
            var guardedVals = new Dictionary<Vector3i, double>(probeNodes.Count);
            foreach (Vector3i node in probeNodes) {
                refVals[node] = refOct.NodeValue(node);
                guardedVals[node] = guarded.NodeValue(node);
            }

            Assert.True(guarded.OpenPropagatedNodes > 0);
            Assert.True(guarded.WindingEvaluations < guarded.NodeCount);

            int guardedMismatches = 0;
            foreach (Vector3i node in probeNodes) {
                if ((guardedVals[node] > 0.5) != (refVals[node] > 0.5))
                    guardedMismatches++;
            }
            Assert.Equal(0, guardedMismatches);

            // Now simulate unguarded triangle-free propagation across the same open mesh:
            // copying from high-confidence inside seeds (|w - 0.5| > 0.3) across triangle-free grid edges
            // MUST leak wrong signs through the open cap!
            Vector3i[] dirs = {
                new Vector3i(-1, 0, 0), new Vector3i(1, 0, 0), new Vector3i(0, -1, 0),
                new Vector3i(0, 1, 0), new Vector3i(0, 0, -1), new Vector3i(0, 0, 1)
            };
            var unguarded = new Dictionary<Vector3i, bool>();
            var queue = new Queue<Vector3i>();
            foreach (Vector3i node in probeNodes) {
                if (Math.Abs(refVals[node] - 0.5) > 0.3 && refVals[node] > 0.5) {
                    unguarded[node] = true;
                    queue.Enqueue(node);
                }
            }
            double h = guarded.LeafCellSize;
            while (queue.Count > 0) {
                Vector3i cur = queue.Dequeue();
                Vector3d curPos = guarded.Origin + h * new Vector3d(cur.x, cur.y, cur.z);
                for (int k = 0; k < 6; ++k) {
                    Vector3i nb = cur + dirs[k];
                    if (!probeNodes.Contains(nb) || unguarded.ContainsKey(nb))
                        continue;
                    Vector3d nbPos = guarded.Origin + h * new Vector3d(nb.x, nb.y, nb.z);
                    Vector3d center = 0.5 * (curPos + nbPos);
                    Vector3d halfExt = 1e-3 * h * Vector3d.One;
                    halfExt[k / 2] = 0.5 * h * (1 + 1e-3);
                    var box = new AxisAlignedBox3d(center - halfExt, center + halfExt);
                    bool crossed = false;
                    tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                        NextBoxDF = (tb, d) => !crossed && box.Intersects(tb),
                        NextTriangleF = (tid) => {
                            if (crossed) return;
                            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                            open.GetTriVertices(tid, ref a, ref b, ref c);
                            if (WindingNumberOctree.TriangleBoxOverlap(a - center, b - center, c - center, halfExt))
                                crossed = true;
                        }
                    });
                    if (!crossed) {
                        unguarded[nb] = true;
                        queue.Enqueue(nb);
                    }
                }
            }
            int unguardedLeaks = probeNodes.Count(node => unguarded.TryGetValue(node, out bool s) && s != (refVals[node] > 0.5));
            Assert.True(unguardedLeaks > 0, "Expected unguarded triangle-free propagation to leak signs across the open hole");
        }

        [Fact]
        public void InconsistentlyOrientedMesh_UsesWeightTwo_AndZeroSignLeaks()
        {
            DMesh3 topOnly;
            DMesh3 flippedBox = BoxWithFlippedTopFace(10.0, out topOnly);
            Assert.True(flippedBox.IsClosed());

            var tree = new DMeshAABBTree3(flippedBox, true);
            tree.FastWindingNumber(Vector3d.Zero);
            var refOct = new WindingNumberOctree(flippedBox, tree) { MaxDepth = 5, PropagateValues = false };
            var openOct = new WindingNumberOctree(flippedBox, tree) { MaxDepth = 5, PropagateValues = true, OpenPropagateMinTriangles = 1 };
            refOct.Build();
            openOct.Build();

            Assert.True(openOct.OpenPropagationActive);
            int wrong = 0, tested = 0;
            int n = openOct.LeafCount;
            for (int k = 0; k <= n; k += 2)
                for (int j = 0; j <= n; j += 2)
                    for (int i = 0; i <= n; i += 2) {
                        var node = new Vector3i(i, j, k);
                        double rw = refOct.NodeValue(node);
                        double ow = openOct.NodeValue(node);
                        tested++;
                        if ((rw > 0.5) != (ow > 0.5))
                            wrong++;
                    }
            Assert.True(openOct.OpenPropagatedNodes > 0);
            Assert.Equal(0, wrong);
            Assert.True(tested > 100);

            // Weight verification: flippedBox has 4 inconsistent perimeter edges on z=+5 and 0 boundary edges;
            // topOnly has the exact same 4 edges as weight-1 boundary edges (so EdgeOpenBound must be 2.0x).
            var octBox = new WindingNumberOctree(flippedBox, tree) { OpenPropagateMinTriangles = 1, RegionF = (_, _) => false };
            var octTop = new WindingNumberOctree(topOnly, new DMeshAABBTree3(topOnly, true)) { OpenPropagateMinTriangles = 1, RegionF = (_, _) => false };
            octBox.BuildOnGrid(new Vector3d(-10, -10, -10), 0.5, 5);
            octTop.BuildOnGrid(new Vector3d(-10, -10, -10), 0.5, 5);

            Vector3d probe = new Vector3d(12.0, -7.0, 15.0);
            double bFlipped = octBox.EdgeOpenBoundForTests(probe);
            double bSingle = octTop.EdgeOpenBoundForTests(probe);
            Assert.True(bSingle > 0 && !double.IsInfinity(bSingle));
            Assert.Equal(2.0 * bSingle, bFlipped, 14);
        }

        [Fact]
        public void EdgeOpenBound_MatchesAnalyticFormula_ConservativeNearBoundary_AndScaleFreeAtExtreme2k()
        {
            // Single right-triangle boundary segment of length 1 on [0,0,0]..[1,0,0] plus 2 diagonal/y edges;
            // construct a clean 1-triangle mesh for simple closed-form verification.
            DMesh3 tri = new DMesh3();
            Vector3d v0 = new Vector3d(0, 0, 0), v1 = new Vector3d(1, 0, 0), v2 = new Vector3d(0, 1, 0);
            int i0 = tri.AppendVertex(v0), i1 = tri.AppendVertex(v1), i2 = tri.AppendVertex(v2);
            tri.AppendTriangle(i0, i1, i2);

            double h = 0.25;
            var oct = new WindingNumberOctree(tri, new DMeshAABBTree3(tri, true)) {
                OpenPropagateMinTriangles = 1,
                RegionF = (_, _) => false
            };
            oct.BuildOnGrid(new Vector3d(-2, -2, -2), h, 5);
            Assert.True(oct.OpenPropagationActive);

            // Far query: compare EdgeOpenBoundForTests against direct analytic (h / 4pi) * sum(L_k / d_k^2)
            Vector3d mid = new Vector3d(0.25, 0.25, 4.0);
            double got = oct.EdgeOpenBoundForTests(mid);

            double DistSeg(Vector3d a, Vector3d b, Vector3d p)
            {
                Vector3d ab = b - a;
                double t = Math.Max(0, Math.Min(1, (p - a).Dot(ab) / ab.LengthSquared));
                return p.Distance(a + t * ab);
            }
            (Vector3d A, Vector3d B)[] segs = { (v0, v1), (v1, v2), (v2, v0) };
            double analytic = 0;
            foreach (var s in segs) {
                double dExact = DistSeg(s.A, s.B, mid) - 0.5 * h;
                analytic += s.A.Distance(s.B) / (dExact * dExact);
            }
            analytic *= h / (4.0 * Math.PI);
            Assert.True(got >= analytic, $"bound {got} < analytic {analytic}");
            Assert.InRange(got, analytic, analytic * 1.0001);

            // Near boundary (within <= 0.5 * h of edge v0-v1): must be +Infinity
            Assert.True(double.IsPositiveInfinity(oct.EdgeOpenBoundForTests(new Vector3d(0.5, 0.0, 0.4 * h))));

            // Finite-budget O(1) openBounds shortcut returns a conservative upper bound <= 0.25 * maxAllowed
            Vector3d farMid = new Vector3d(20.0, 20.0, 20.0);
            double farBox = oct.EdgeOpenBoundForTests(farMid, maxAllowed: 1.0);
            double farExact = oct.EdgeOpenBoundForTests(farMid, maxAllowed: double.PositiveInfinity);
            Assert.True(farBox >= farExact, $"box shortcut {farBox} < per-edge sum {farExact}");
            Assert.True(farBox <= 0.25);

            // Kills mutant MA (removing -halfSpan from dBox in the O(1) openBounds shortcut):
            // at boxDist = 2*h above [0,1]^2 x {0}, omitting halfSpan drops the shortcut by (1.5/2)^2 = 0.5625x.
            Vector3d nearBoxMid = new Vector3d(1.0, 1.0, 2.0 * h);
            double totalLen = 1.0 + 1.0 + Math.Sqrt(2.0);
            double dBoxAnalytic = 2.0 * h - 0.5 * h;
            double analyticBoxWithHalfSpan = (h / dBoxAnalytic) * (totalLen / dBoxAnalytic) / (4.0 * Math.PI);
            double gotBoxShortcut = oct.EdgeOpenBoundForTests(nearBoxMid, maxAllowed: 100.0);
            Assert.True(gotBoxShortcut >= analyticBoxWithHalfSpan,
                $"box shortcut {gotBoxShortcut} < analytic box bound with halfSpan {analyticBoxWithHalfSpan} (MA)");
            Assert.True(gotBoxShortcut <= 25.0);

            // Extreme 2^-600 .. 2^+600 scales (where d*d underflows/overflows, ratio stays finite and exact)
            foreach (int exp in new[] { -600, -200, 200, 600 }) {
                double s = ExactPoint3.ScaleB(1.0, exp);
                DMesh3 scaled = new DMesh3(tri);
                foreach (int vid in scaled.VertexIndices())
                    scaled.SetVertex(vid, scaled.GetVertex(vid) * s);
                var octS = new WindingNumberOctree(scaled, new DMeshAABBTree3(scaled, true)) {
                    OpenPropagateMinTriangles = 1,
                    RegionF = (_, _) => false
                };
                octS.BuildOnGrid(new Vector3d(-2, -2, -2) * s, h * s, 5);
                double gotS = octS.EdgeOpenBoundForTests(mid * s);
                Assert.True(!double.IsNaN(gotS) && !double.IsInfinity(gotS));
                Assert.Equal(got, gotS, 14);
                Assert.True(double.IsPositiveInfinity(octS.EdgeOpenBoundForTests(new Vector3d(0.5, 0.0, 0.4 * h) * s)));
            }
        }

        [Fact]
        public void OpenMesh_Solidify_BitIdenticalToMaster_IncludingHoleMultiHitAndLocalRefinement()
        {
            // 1. Coarse multi-hit open cup at FWNBeta = 2.0: HermiteLazyF+openProp vs HermiteLazyF+noProp vs HermiteF-only+noProp
            DMesh3 cup = ConcentricOpenCup(5.0, 4.3, 8, 3.6);
            DMesh3 outProp = ContourWithOpenSetting(cup, 24, propagateValues: true, minTris: 1, useLazyAndUnpropagated: true, beta: 2.0);
            DMesh3 outRefLazy = ContourWithOpenSetting(cup, 24, propagateValues: false, minTris: 1, useLazyAndUnpropagated: true, beta: 2.0);
            DMesh3 outRefHermiteOnly = ContourWithOpenSetting(cup, 24, propagateValues: false, minTris: 1, useLazyAndUnpropagated: false, beta: 2.0);

            Assert.True(outRefHermiteOnly.TriangleCount > 100);
            Assert.Equal("", Invariance.Difference(outRefHermiteOnly, outProp));
            Assert.Equal("", Invariance.Difference(outRefHermiteOnly, outRefLazy));
            Assert.Equal(MeshHash(outRefHermiteOnly), MeshHash(outProp));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(outProp));

            // 2. True F = 2 local refinement at FWNBeta = 2.0 with open propagation active on both coarse and fine octrees
            // (exercises UnpropagatedFineNodeValueF, edge_decision, face_decision, and HermiteF-only vs HermiteLazyF equivalence)
            DMesh3 locProp = ContourWithLocalRefinementOpenSetting(
                cup, 12, propagateValues: true, minTris: 1, useLazyAndUnpropagated: true,
                out bool coarseActP, out bool fineActP, out int finePropP, out int fP, beta: 2.0);
            DMesh3 locRefLazy = ContourWithLocalRefinementOpenSetting(
                cup, 12, propagateValues: false, minTris: 1, useLazyAndUnpropagated: true,
                out bool coarseActRL, out bool fineActRL, out int finePropRL, out int fRL, beta: 2.0);
            DMesh3 locRefMaster = ContourWithLocalRefinementOpenSetting(
                cup, 12, propagateValues: false, minTris: 1, useLazyAndUnpropagated: false,
                out bool coarseActRM, out bool fineActRM, out int finePropRM, out int fRM, beta: 2.0);

            Assert.Equal(2, fP);
            Assert.Equal(2, fRL);
            Assert.Equal(2, fRM);
            Assert.True(coarseActP && fineActP);
            Assert.False(coarseActRL || fineActRL || coarseActRM || fineActRM);
            Assert.True(finePropP > 0);
            Assert.Equal(0, finePropRL + finePropRM);
            Assert.Equal("", Invariance.Difference(locRefMaster, locProp));
            Assert.Equal("", Invariance.Difference(locRefMaster, locRefLazy));
            Assert.Equal(MeshHash(locRefMaster), MeshHash(locProp));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(locProp));

            // 3. Pin F = 2 ContourRefined hash & counts at default beta = 1.5
            DMesh3 cupCopy = WindingContouring.OrientedCopy(cup);
            var wcCup = new WindingContouring(new[] { cupCopy }, null, 1.5, false) { LocalRefinement = true, Iso = 0.5, MaxEdgeHits = 8 };
            double cupCell = MeshRepairMetrics.TriangleBounds(cupCopy).DiagonalLength / 12.0;
            DMesh3 cupRefined = wcCup.ContourRefined(ref cupCell, maxLevels: 1, minEdges: 1);
            Assert.Equal(2, wcCup.RefineFactor);
            // The hash is newer (#3898, exact distances to triangles): two crossings at the open rim lie exactly as near to one triangle as to
            // its neighbour across an edge, and rounding decides whose normal counts. Six vertices depend on it, by up to 0.29. The old code gave
            // both results too, when the input moved by single rounding steps
            Assert.Equal(1607, cupRefined.VertexCount);
            Assert.Equal(3394, cupRefined.TriangleCount);
            Assert.Equal("AC56C758CDEA7ED7B63B54AD5C216657465596ED693143310EE0511F22947ACA", MeshHash(cupRefined));

            // 4. Production WindingContouring + MeshWindingNumberSolidify at default size gate (>= 32768 tris):
            //    (a) beta = 2.0 activates certified open propagation and matches PropagateValues = false bit-for-bit
            //    (b) beta = 1.5 stays gated off and matches origin/master (0ca496771) hashes bit-for-bit
            DMesh3 largeOpen = OpenSphere(0.5, 56, 0.47); // 35,170 tris -> >= DefaultOpenPropagateMinTriangles
            Assert.True(largeOpen.TriangleCount >= WindingNumberOctree.DefaultOpenPropagateMinTriangles);
            double largeCell = MeshRepairMetrics.TriangleBounds(largeOpen).DiagonalLength / 24.0;

            var wcProd20 = new WindingContouring(new[] { largeOpen }, null, 2.0, false);
            DMesh3 wcProp20 = wcProd20.ContourAdaptive(largeCell);
            DMesh3 largeRef20 = ContourWithOpenSetting(largeOpen, 24, propagateValues: false, minTris: WindingNumberOctree.DefaultOpenPropagateMinTriangles, useLazyAndUnpropagated: false, beta: 2.0);
            Assert.Equal("", Invariance.Difference(largeRef20, wcProp20));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wcProp20));

            var sol20 = new MeshWindingNumberSolidify(largeOpen) { Adaptive = true, LocalRefinement = true, GridResolution = 24, FastWindingBeta = 2.0 };
            Assert.True(sol20.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sol20.Result));

            var wcProd15 = new WindingContouring(new[] { largeOpen }, null, 1.5, false);
            DMesh3 wcProp15 = wcProd15.ContourAdaptive(largeCell);
            DMesh3 largeRef15 = ContourWithOpenSetting(largeOpen, 24, propagateValues: false, minTris: WindingNumberOctree.DefaultOpenPropagateMinTriangles, useLazyAndUnpropagated: false, beta: 1.5);
            Assert.Equal("", Invariance.Difference(largeRef15, wcProp15));
            Assert.Equal(904, wcProp15.VertexCount);
            Assert.Equal(1804, wcProp15.TriangleCount);
            Assert.Equal("E48D5844D998F3ED694CF0D40D4155FEB3129C910C759E0E9E1B6CBF8FA405A4", MeshHash(wcProp15));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wcProp15));

            var sol15 = new MeshWindingNumberSolidify(largeOpen) { Adaptive = true, LocalRefinement = true, GridResolution = 24 };
            Assert.True(sol15.Compute());
            Assert.Equal(684, sol15.Result.VertexCount);
            Assert.Equal(1364, sol15.Result.TriangleCount);
            Assert.Equal("726923A3F51E1EE1A25D2FEAC99B69F0662D0412BA525ED28B5C42763F1F52D7", MeshHash(sol15.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sol15.Result));
        }

        [Fact]
        public void OpenMesh_SizeGates_SkipSmallAndHighBoundary_ActivateOnLarge()
        {
            // 1. Small/medium open meshes (< 32768 tris): keep direct evaluation path (OpenPropagationActive == false)
            DMesh3 smallOpen = OpenSphere(5.0, 8, 4.2);
            Assert.True(smallOpen.TriangleCount < WindingNumberOctree.DefaultOpenPropagateMinTriangles);
            var octSmall = new WindingNumberOctree(smallOpen, new DMeshAABBTree3(smallOpen, true)) { MaxDepth = 5 };
            octSmall.Build();
            Assert.False(octSmall.OpenPropagationActive);
            Assert.Equal(0, octSmall.OpenPropagatedNodes);

            DMesh3 midOpen = OpenSphere(5.0, 45, 4.5); // ~24,000 tris (< 32768)
            Assert.True(midOpen.TriangleCount > 20000 && midOpen.TriangleCount < WindingNumberOctree.DefaultOpenPropagateMinTriangles);
            var octMid = new WindingNumberOctree(midOpen, new DMeshAABBTree3(midOpen, true)) { MaxDepth = 4 };
            octMid.Build();
            Assert.False(octMid.OpenPropagationActive);
            Assert.Equal(0, octMid.OpenPropagatedNodes);

            // 2. Large open mesh (>= 32768 tris, moderate open edges <= 1024): activates default propagation
            DMesh3 largeOpen = OpenSphere(5.0, 56, 4.7);
            Assert.True(largeOpen.TriangleCount >= WindingNumberOctree.DefaultOpenPropagateMinTriangles);
            var largeTree = new DMeshAABBTree3(largeOpen, true);
            var octLargeRef = new WindingNumberOctree(largeOpen, largeTree) { MaxDepth = 4, PropagateValues = false };
            var octLargeProp = new WindingNumberOctree(largeOpen, largeTree) { MaxDepth = 4 };
            octLargeRef.Build();
            octLargeProp.Build();
            Assert.True(octLargeProp.OpenPropagationActive);
            foreach (Vector3i cell in octLargeProp.SurfaceCells)
                for (int c = 0; c < 8; ++c) {
                    Vector3i node = cell + new Vector3i(c & 1, (c >> 1) & 1, (c >> 2) & 1);
                    Assert.Equal(octLargeRef.NodeValue(node) > 0.5, octLargeProp.NodeValue(node) > 0.5);
                }
            Assert.True(octLargeProp.OpenPropagatedNodes > 0);
            Assert.True(octLargeProp.WindingEvaluations < octLargeRef.WindingEvaluations);

            // 3. Exceeding OpenPropagateMaxOpenEdges skips open propagation
            var octCapped = new WindingNumberOctree(smallOpen, new DMeshAABBTree3(smallOpen, true)) {
                MaxDepth = 5,
                OpenPropagateMinTriangles = 1,
                OpenPropagateMaxOpenEdges = 4
            };
            octCapped.Build();
            Assert.False(octCapped.OpenPropagationActive);
            Assert.Equal(0, octCapped.OpenPropagatedNodes);

            // 4. Exact shipped gate boundaries: 32767 vs 32768 tris, and 1024 vs 1025 open edges
            DMesh3 exact32768 = GridSheet(256, 64, 0, false); // 32768 tris, 640 open edges
            Assert.Equal(WindingNumberOctree.DefaultOpenPropagateMinTriangles, exact32768.TriangleCount);
            var oct32768 = new WindingNumberOctree(exact32768, new DMeshAABBTree3(exact32768, true)) {
                MaxDepth = 3, RegionF = (_, _) => false
            };
            oct32768.Build();
            Assert.True(oct32768.OpenPropagationActive);

            DMesh3 exact32767 = GridSheet(256, 64, 0, false);
            exact32767.RemoveTriangle(0, false, false);
            Assert.Equal(WindingNumberOctree.DefaultOpenPropagateMinTriangles - 1, exact32767.TriangleCount);
            var oct32767 = new WindingNumberOctree(exact32767, new DMeshAABBTree3(exact32767, true)) {
                MaxDepth = 3, RegionF = (_, _) => false
            };
            oct32767.Build();
            Assert.False(oct32767.OpenPropagationActive);

            // 256x64 sheet (640 open edges) + 128 disjoint tris (384 open edges) = 1024 open edges -> active
            DMesh3 exact1024 = GridSheet(256, 64, 128, false);
            var oct1024 = new WindingNumberOctree(exact1024, new DMeshAABBTree3(exact1024, true)) {
                MaxDepth = 3, RegionF = (_, _) => false
            };
            oct1024.Build();
            Assert.True(oct1024.OpenPropagationActive);

            // Same 1024-edge base minus 1 disjoint tri (+0 + replace 3 with 4 open edges via 2-tri pair = 1025 open edges) -> skipped
            DMesh3 exact1025 = GridSheet(256, 64, 127, true);
            var oct1025 = new WindingNumberOctree(exact1025, new DMeshAABBTree3(exact1025, true)) {
                MaxDepth = 3, RegionF = (_, _) => false
            };
            oct1025.Build();
            Assert.False(oct1025.OpenPropagationActive);
        }

        [Fact]
        public void OpenMesh_SerialEqualsParallel_BitIdentical()
        {
            DMesh3 open = OpenSphere(5.0, 10, 4.2);
            DMesh3 copy = WindingContouring.OrientedCopy(open);
            var tree = new DMeshAABBTree3(copy, true);
            tree.FWNBeta = 2.0;
            tree.FastWindingNumber(Vector3d.Zero);
            double cellSize = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength / 24.0;

            DMesh3 RunOnce(bool serial, ParallelWitness witness)
            {
                var oct = new WindingNumberOctree(copy, tree) {
                    TargetLeafCellSize = cellSize,
                    GridOffset = new Vector3d(0.1371, 0.2713, 0.3891),
                    OpenPropagateMinTriangles = 1
                };
                if (witness != null)
                    oct.RegionF = witness.Region;
                oct.Build();
                Assert.True(oct.OpenPropagationActive);
                var wc = new WindingContouring(new[] { copy }, null, 2.0, false) { Iso = 0.5, MaxEdgeHits = 8 };
                var dc = new DualContouring() {
                    Implicit = new FieldFuncImplicit(wc),
                    IsoValue = 0.5,
                    CellSize = oct.LeafCellSize,
                    QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,
                    Simplify = false,
                    ParallelCompute = !serial,
                    Bounds = new AxisAlignedBox3d(oct.Origin, oct.Origin + oct.LeafCount * oct.LeafCellSize * Vector3d.One),
                    CandidateCells = oct.SurfaceCells,
                    NodeValueF = oct.NodeValue,
                    UnpropagatedNodeValueF = oct.UnpropagatedNodeValue
                };
                dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) =>
                    wc.Hermite(WindingContouring.EdgeLength(a, b), a, b, p, out pt, out n);
                dc.HermiteLazyF = (Vector3d a, Vector3d b, Func<Vector3d> pf, out Vector3d pt, out Vector3d n) =>
                    wc.HermiteLazy(WindingContouring.EdgeLength(a, b), a, b, pf, out pt, out n);
                dc.Generate();
                return dc.Mesh;
            }

            DMesh3 serialDefault = Serial(0, () => RunOnce(true, null));
            Assert.True(serialDefault.TriangleCount > 100);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(serialDefault));

            foreach (int order in new[] { -1, 1, 2, 3 }) {
                DMesh3 permuted = Serial(order, () => RunOnce(true, null));
                Assert.Equal("", Invariance.Difference(serialDefault, permuted));
            }

            var witness1 = new ParallelWitness();
            DMesh3 par1 = RunOnce(false, witness1);
            DMesh3 par2 = RunOnce(false, null);
            if (Environment.ProcessorCount >= 2)
                Assert.True(witness1.Threads >= 2, "Expected parallel octree build to use at least 2 threads");
            Assert.Equal("", Invariance.Difference(serialDefault, par1));
            Assert.Equal("", Invariance.Difference(serialDefault, par2));
        }

        [Fact]
        public void OpenMesh_SimilarityAll_And2kFrames_BitIdentical()
        {
            DMesh3 baseOpen = OpenSphere(5.0, 10, 4.1);
            DMesh3 solidBase = null;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 input = Invariance.Transformed(baseOpen, sim);
                DMesh3 res = ContourWithOpenSetting(input, 20, propagateValues: true, minTris: 1);
                DMesh3 resRef = ContourWithOpenSetting(input, 20, propagateValues: false, minTris: 1);
                Assert.True(res.TriangleCount > 50, sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(res));
                Assert.Equal("", Invariance.Difference(resRef, res));
                DMesh3 back = Invariance.MappedBack(res, sim);
                if (sim == Similarity.Identity) {
                    solidBase = back;
                } else if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(solidBase, back));
                } else {
                    double cellSize = MeshRepairMetrics.TriangleBounds(baseOpen).DiagonalLength / 20.0;
                    double tol = Math.Max(1.5 * cellSize, sim.DistanceResolution(10.0) * 10);
                    Assert.True(Invariance.VertexDistance(solidBase, back) < tol, $"{sim.Name}: dist > tol");
                }
            }
        }

        [Fact]
        public void OpenMesh_ReuseBuildAndBuildOnGrid_EdgeCasesHandled()
        {
            DMesh3 open = OpenBox(8.0, 3.9);
            var tree = new DMeshAABBTree3(open, true);
            var oct = new WindingNumberOctree(open, tree) { MaxDepth = 4, OpenPropagateMinTriangles = 1 };

            // Reuse Build() twice -> identical surface cells and node values
            oct.Build();
            Assert.True(oct.OpenPropagationActive);
            List<Vector3i> firstCells = oct.SurfaceCells.ToList();
            double firstVal = oct.NodeValue(new Vector3i(4, 4, 4));
            oct.Build();
            Assert.Equal(firstCells, oct.SurfaceCells);
            Assert.Equal(firstVal, oct.NodeValue(new Vector3i(4, 4, 4)));

            // BuildOnGrid with changed Spatial.FWNBeta or FWNApproxOrder invalidates openNodes cache
            Assert.True(oct.NodeCount > 0 && oct.WindingEvaluations > 0);
            tree.FWNBeta = 2.5;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.True(oct.OpenPropagationActive);
            Assert.Equal(0, oct.NodeCount);
            Assert.Equal(0, oct.WindingEvaluations);
            Assert.Equal(0, oct.OpenPropagatedNodes);

            oct.RegionF = null;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.NodeCount > 0);
            tree.FWNBeta = 1.5;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.False(oct.OpenPropagationActive);
            Assert.Equal(0, oct.NodeCount);

            tree.FWNBeta = 2.0;
            oct.RegionF = null;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.OpenPropagationActive);
            tree.FWNApproxOrder = 1;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.False(oct.OpenPropagationActive);
            Assert.Equal(0, oct.NodeCount);
            tree.FWNApproxOrder = 2;

            // Switch to PropagateValues = false drops openPropagation cleanly, then false -> true re-enables and clears
            oct.PropagateValues = false;
            oct.RegionF = null;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.False(oct.OpenPropagationActive);
            Assert.Equal(0, oct.OpenPropagatedNodes);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.WindingEvaluations > 0);

            oct.PropagateValues = true;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.True(oct.OpenPropagationActive);
            Assert.Equal(0, oct.NodeCount);
            Assert.Equal(0, oct.WindingEvaluations);

            // Changing WindingIso, OpenPropagateMinTriangles, OpenPropagateMaxOpenEdges, or UseExactWinding invalidates cache
            oct.RegionF = null;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.NodeCount > 0 && oct.WindingEvaluations > 0);
            oct.WindingIso = 0.4;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.Equal(0, oct.NodeCount);
            Assert.Equal(0, oct.WindingEvaluations);

            oct.WindingIso = 0.5;
            oct.RegionF = null;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.OpenPropagationActive);
            oct.OpenPropagateMinTriangles = 100000;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.False(oct.OpenPropagationActive);
            Assert.Equal(0, oct.NodeCount);

            oct.OpenPropagateMinTriangles = 1;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.OpenPropagationActive);
            oct.OpenPropagateMaxOpenEdges = 1;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.False(oct.OpenPropagationActive);

            oct.OpenPropagateMaxOpenEdges = 1024;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            oct.NodeValue(new Vector3i(4, 4, 4));
            Assert.True(oct.OpenPropagationActive);
            oct.UseExactWinding = true;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.False(oct.OpenPropagationActive);
            Assert.Equal(0, oct.NodeCount);

            // Degenerate zero-length open edge does not NaN or fail
            DMesh3 degen = new DMesh3();
            int v0 = degen.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = degen.AppendVertex(new Vector3d(0, 0, 0)); // duplicate point -> zero-length open edge
            int v2 = degen.AppendVertex(new Vector3d(1, 0, 0));
            degen.AppendTriangle(v0, v1, v2);
            var octDegen = new WindingNumberOctree(degen, new DMeshAABBTree3(degen, true)) {
                MaxDepth = 4, OpenPropagateMinTriangles = 1
            };
            octDegen.Build();
            Assert.True(octDegen.OpenPropagationActive);
            double bDegen = octDegen.EdgeOpenBoundForTests(new Vector3d(2, 2, 2));
            Assert.False(double.IsNaN(bDegen));

            // Non-finite vertex disables open propagation safely
            DMesh3 nanMesh = new DMesh3();
            int nv0 = nanMesh.AppendVertex(new Vector3d(0, 0, 0));
            int nv1 = nanMesh.AppendVertex(new Vector3d(1, 0, 0));
            int nv2 = nanMesh.AppendVertex(new Vector3d(double.NaN, 1, 0));
            nanMesh.AppendTriangle(nv0, nv1, nv2);
            var octNan = new WindingNumberOctree(nanMesh, new DMeshAABBTree3(nanMesh, true)) {
                OpenPropagateMinTriangles = 1, RegionF = (_, _) => false
            };
            octNan.BuildOnGrid(Vector3d.Zero, 0.5, 3);
            Assert.False(octNan.OpenPropagationActive);
        }

        [Fact]
        public void OpenMesh_NonStandardAndExtremeWindingIso_BitIdenticalAndNoOverflow()
        {
            DMesh3 open = OpenSphere(5.0, 10, 4.2);
            DMesh3 copy = WindingContouring.OrientedCopy(open);
            var tree = new DMeshAABBTree3(copy, true);
            tree.FWNBeta = 2.0;
            tree.FastWindingNumber(Vector3d.Zero);
            double cellSize = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength / 18.0;

            foreach (double iso in new[] { 0.2, 0.8, -0.5 }) {
                DMesh3 RunIso(bool propagate)
                {
                    var wc = new WindingContouring(new[] { copy }, null, 2.0, false) { Iso = iso, MaxEdgeHits = 8 };
                    var oct = new WindingNumberOctree(copy, tree) {
                        TargetLeafCellSize = cellSize,
                        WindingIso = iso,
                        GridOffset = new Vector3d(0.1371, 0.2713, 0.3891),
                        PropagateValues = propagate,
                        OpenPropagateMinTriangles = 1
                    };
                    oct.Build();
                    Assert.Equal(propagate, oct.OpenPropagationActive);
                    var dc = new DualContouring() {
                        Implicit = new FieldFuncImplicit(wc),
                        IsoValue = iso,
                        CellSize = oct.LeafCellSize,
                        QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,
                        Simplify = false,
                        Bounds = new AxisAlignedBox3d(oct.Origin, oct.Origin + oct.LeafCount * oct.LeafCellSize * Vector3d.One),
                        CandidateCells = oct.SurfaceCells,
                        NodeValueF = oct.NodeValue,
                        UnpropagatedNodeValueF = oct.UnpropagatedNodeValue
                    };
                    dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) =>
                        wc.Hermite(WindingContouring.EdgeLength(a, b), a, b, p, out pt, out n);
                    dc.HermiteLazyF = (Vector3d a, Vector3d b, Func<Vector3d> pf, out Vector3d pt, out Vector3d n) =>
                        wc.HermiteLazy(WindingContouring.EdgeLength(a, b), a, b, pf, out pt, out n);
                    dc.Generate();
                    if (propagate)
                        Assert.True(oct.OpenPropagatedNodes > 0, $"iso={iso}");
                    return dc.Mesh;
                }

                DMesh3 mRef = RunIso(false);
                DMesh3 mProp = RunIso(true);
                Assert.Equal("", Invariance.Difference(mRef, mProp));
            }

            // Huge finite WindingIso >= float.MaxValue / 4 must disable openProp so sentinel_value cannot overflow to +Infinity
            foreach (double hugeIso in new[] { 0.25 * float.MaxValue, 1e100 }) {
                var octHuge = new WindingNumberOctree(copy, tree) {
                    MaxDepth = 3, WindingIso = hugeIso, OpenPropagateMinTriangles = 1, RegionF = (_, _) => false
                };
                octHuge.Build();
                Assert.False(octHuge.OpenPropagationActive);
                double val = octHuge.NodeValue(new Vector3i(4, 4, 4));
                Assert.False(double.IsNaN(val) || double.IsInfinity(val));
            }
        }

        [Fact]
        public void DualContouring_IncrementalSetRefinement_InvalidatesWhenUnpropagatedFineNodeValueFChanges()
        {
            // Bounded coarse cells around (1,1,1) and (2,1,1) with F = 2 and Bounds = [0, 6]^3.
            // On fine edge (2..4, 2, 2) = coarse edge E=(1,1,1) along x, endpoints are +1 and midpoint (3,2,2)
            // is -0.25, triggering an imposed edge decision whose impose_step uses UnpropagatedFineNodeValueF.
            // Changing ONLY UnpropagatedFineNodeValueF across an incremental SetRefinement call must invalidate
            // can_update_incrementally and recompute the output mesh (kills Finding #5 mutant).
            var candidates = new List<Vector3i> { new Vector3i(1, 1, 1), new Vector3i(2, 1, 1) };
            var r1 = new HashSet<Vector3i> { new Vector3i(1, 1, 1) };
            var r2 = new HashSet<Vector3i> { new Vector3i(1, 1, 1), new Vector3i(2, 1, 1) };
            var fineCells = new List<Vector3i>();
            for (int z = 2; z < 4; ++z)
                for (int y = 2; y < 4; ++y)
                    for (int x = 2; x < 6; ++x)
                        fineCells.Add(new Vector3i(x, y, z));

            double NodeVal(Vector3i n) => (n.y == 1 && n.z == 1 && (n.x == 1 || n.x == 2)) ? 1.0 : -1.0;
            double FineVal(Vector3i f)
            {
                if (f.x == 3 && f.y == 2 && f.z == 2)
                    return -0.25; // negative between +1 coarse endpoints (2,2,2) and (4,2,2) -> imposed edge!
                return (f.y == 2 && f.z == 2 && f.x >= 2 && f.x <= 4) ? 1.0 : -1.0;
            }
            double MakeUnpropagatedFine(Vector3i f, double mag)
            {
                if (f.x == 3 && f.y == 2 && f.z == 2)
                    return -mag; // same sign (-), different magnitude -> changes impose_step & cell (1,1,1) crossings
                return FineVal(f);
            }
            Func<Vector3i, double> nodeF = NodeVal;
            Func<Vector3i, double> fineF = FineVal;
            Func<Vector3i, double> unprop1 = (f) => MakeUnpropagatedFine(f, 0.01);
            Func<Vector3i, double> unprop2 = (f) => MakeUnpropagatedFine(f, 50.0);

            DualContouring MakeDc() => new DualContouring() {
                IsoValue = 0.0,
                CellSize = 1.0,
                Simplify = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(6, 6, 6)),
                CandidateCells = candidates,
                NodeValueF = nodeF,
                UnpropagatedNodeValueF = nodeF,
                HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) => {
                    pt = p;
                    n = (p - new Vector3d(2.0, 1.5, 1.5)).Normalized;
                    if (n.LengthSquared < 0.5) n = Vector3d.AxisY;
                    return true;
                }
            };

            var fresh1 = MakeDc();
            fresh1.SetRefinement(2, r2, fineCells, fineF);
            fresh1.UnpropagatedFineNodeValueF = unprop1;
            fresh1.Generate();

            var fresh2 = MakeDc();
            fresh2.SetRefinement(2, r2, fineCells, fineF);
            fresh2.UnpropagatedFineNodeValueF = unprop2;
            fresh2.Generate();
            Assert.NotEqual("", Invariance.Difference(fresh1.Mesh, fresh2.Mesh));

            // Incremental update from r1+unprop1 -> r2+unprop2 MUST match fresh2 (not reuse stale imposed decision from unprop1)
            var inc = MakeDc();
            inc.SetRefinement(2, r1, fineCells, fineF);
            inc.UnpropagatedFineNodeValueF = unprop1;
            inc.Generate();
            inc.SetRefinement(2, r2, fineCells, fineF);
            inc.UnpropagatedFineNodeValueF = unprop2;
            inc.Generate();
            Assert.Equal("", Invariance.Difference(fresh2.Mesh, inc.Mesh));
        }

        static DMesh3 TwoParallelPatches(double areaTotal, int nx = 4)
        {
            var m = new DMesh3();
            int nPairs = 1;
            while ((areaTotal / (2.0 * nPairs)) > 0.25 * Math.PI) nPairs++;
            double sqArea = areaTotal / (2.0 * nPairs);
            double side = Math.Sqrt(sqArea);
            double h = 0.5 * side;
            for (int k = 0; k < nPairs; ++k) {
                double dz = (nPairs == 1) ? 0.0 : (-0.02 + 0.04 * k / (nPairs - 1.0));
                foreach (double zSign in new[] { -1.0, 1.0 }) {
                    double z = zSign * 0.90 + dz;
                    int[,] vids = new int[nx + 1, nx + 1];
                    for (int iy = 0; iy <= nx; ++iy)
                        for (int ix = 0; ix <= nx; ++ix)
                            vids[ix, iy] = m.AppendVertex(new Vector3d(-h + side * ix / nx, -h + side * iy / nx, z));
                    for (int iy = 0; iy < nx; ++iy)
                        for (int ix = 0; ix < nx; ++ix) {
                            m.AppendTriangle(vids[ix, iy], vids[ix + 1, iy], vids[ix + 1, iy + 1]);
                            m.AppendTriangle(vids[ix, iy], vids[ix + 1, iy + 1], vids[ix, iy + 1]);
                        }
                }
            }
            return m;
        }

        [Fact]
        public void OpenMesh_LowFastWindingBeta_BehavesLikeMaster_AndDeterministicAcrossRepeats()
        {
            // At FastWindingBeta <= 0.8 on open spheres, uncertified parallel propagation gave 3 different hashes.
            // Certified open propagation is gated to FWNBeta >= 2.0 && FWNApproxOrder == 2; below 2.0, every run
            // behaves identically to master and repeats bit-for-bit across parallel executions.
            DMesh3 open = OpenSphere(5.0, 10, 4.2);
            foreach (double beta in new[] { 0.5, 0.8, 1.0, 1.5 }) {
                var tree = new DMeshAABBTree3(open, true) { FWNBeta = beta };
                var oct = new WindingNumberOctree(open, tree) { MaxDepth = 4, OpenPropagateMinTriangles = 1 };
                oct.Build();
                Assert.False(oct.OpenPropagationActive, $"beta={beta} must disable open propagation");
                Assert.Equal(0, oct.OpenPropagatedNodes);

                DMesh3 refMesh = ContourWithOpenSetting(open, 18, propagateValues: false, minTris: 1, useLazyAndUnpropagated: false, beta: beta);
                string firstHash = null;
                for (int r = 0; r < 5; ++r) {
                    DMesh3 runMesh = ContourWithOpenSetting(open, 18, propagateValues: true, minTris: 1, useLazyAndUnpropagated: true, beta: beta);
                    string h = MeshHash(runMesh);
                    if (firstHash == null) firstHash = h;
                    else Assert.Equal(firstHash, h);
                    Assert.Equal("", Invariance.Difference(refMesh, runMesh));
                }
            }

            // Large open sphere (>= 32768 tris, default gate) with Solidify at FastWindingBeta = 0.8:
            // repeat parallel runs must be bit-identical.
            DMesh3 largeOpen = OpenSphere(0.5, 56, 0.47);
            string solHash0 = null;
            for (int r = 0; r < 5; ++r) {
                var sol = new MeshWindingNumberSolidify(largeOpen) {
                    Adaptive = true, LocalRefinement = true, GridResolution = 16, FastWindingBeta = 0.8
                };
                Assert.True(sol.Compute());
                string h = MeshHash(sol.Result);
                if (solHash0 == null) solHash0 = h;
                else Assert.Equal(solHash0, h);
            }

            // FWNApproxOrder == 1 at FWNBeta = 2.0 must also disable open propagation
            var treeOrder1 = new DMeshAABBTree3(open, true) { FWNBeta = 2.0, FWNApproxOrder = 1 };
            var octOrder1 = new WindingNumberOctree(open, treeOrder1) { MaxDepth = 4, OpenPropagateMinTriangles = 1 };
            octOrder1.Build();
            Assert.False(octOrder1.OpenPropagationActive);
            Assert.Equal(0, octOrder1.OpenPropagatedNodes);
        }

        [Fact]
        public void OpenMesh_NeighbourEdgeOverlapPadding_KillsMutantMG()
        {
            // Construct an open box spanning x,y in [-10, 15], z in [-10, 2.0003], missing ONLY its bottom face z = -10.
            // Open edges lie at z = -10 (distance >= 11.5 from the probe edges near z = 2), so edge_open_bound is tiny
            // (< 0.05 << certified margin ~0.49). The closed top face at z = 2.0003 lies strictly outside the
            // zero-thickness grid edges [(2,2,2)-(3,2,2)] (transverse offset 3e-4 * h) and [(2,2,1)-(2,2,2)]
            // (longitudinal offset 3e-4 * h past endpoint z = 2), but strictly inside the 1e-3 * h padded overlap box.
            // Dropping the 1e-3 * h padding (mutant MG) lets propagation cross those edges -> OpenPropagatedNodes > 0 -> FAIL.
            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(2.5, 2.5, -3.99985), new Vector3d(12.5, 12.5, 6.00015))
            }.Generate().MakeDMesh();
            foreach (int tid in box.TriangleIndices().ToArray())
                if (box.GetTriCentroid(tid).z < -9.9)
                    box.RemoveTriangle(tid, false, false);
            box = new DMesh3(box, true);

            // 1. Transverse grazing edge: a=(2,2,2) -> b=(3,2,2) at z = 2.0, 3e-4*h below closed top face z = 2.0003
            var treeT = new DMeshAABBTree3(box, true) { FWNBeta = 2.0 };
            var octT = new WindingNumberOctree(box, treeT) { OpenPropagateMinTriangles = 1, RegionF = (_, _) => false };
            octT.BuildOnGrid(Vector3d.Zero, 1.0, 4);
            Assert.True(octT.OpenPropagationActive);
            Assert.True(octT.EdgeOpenBoundForTests(new Vector3d(2.5, 2.0, 2.0)) < 0.05);
            double wa = octT.NodeValue(new Vector3i(2, 2, 2));
            Assert.True(wa > 0.5);
            Assert.Equal(0, octT.OpenPropagatedNodes);
            octT.NodeValue(new Vector3i(3, 2, 2));
            Assert.Equal(0, octT.OpenPropagatedNodes);

            // Control: one cell deeper inside at z = 1.0 (far from z = 2.0003), transverse propagation MUST succeed
            double waDeep = octT.NodeValue(new Vector3i(2, 2, 1));
            Assert.True(waDeep > 0.5);
            octT.NodeValue(new Vector3i(3, 2, 1));
            Assert.Equal(1, octT.OpenPropagatedNodes);

            // 2. Longitudinal endpoint-grazing edge: a=(2,2,1) -> b=(2,2,2), top face at z = 2.0003 is 3e-4*h past b
            var treeL = new DMeshAABBTree3(box, true) { FWNBeta = 2.0 };
            var octL = new WindingNumberOctree(box, treeL) { OpenPropagateMinTriangles = 1, RegionF = (_, _) => false };
            octL.BuildOnGrid(Vector3d.Zero, 1.0, 4);
            Assert.True(octL.OpenPropagationActive);
            double waL = octL.NodeValue(new Vector3i(2, 2, 1));
            Assert.True(waL > 0.5);
            octL.NodeValue(new Vector3i(2, 2, 2));
            Assert.Equal(0, octL.OpenPropagatedNodes);
        }

        [Fact]
        public void OpenMesh_TwoParallelPatchesCanary_BoundSound_AndFixedMarginFails()
        {
            // Canary from the analytical FWN bound review: two parallel patches at A = pi and 4*pi.
            // Verifies: (1) B_signed3_split2 never under-bounds |wCert - wExact| at beta = 2.0;
            // (2) scale-free 2^k invariance at 2^-100 and 2^+100; (3) split2 reduces the bound;
            // (4) FastWindingForceScalar matches default; (5) fixed 1e-9 / 0.001 margin (mutant MC) fails on an
            // adversarial stacked-patch query where |w_FWN - w_exact| > |w_FWN - iso| while B_signed3_split2 refuses.
            foreach (double area in new[] { Math.PI, 4.0 * Math.PI }) {
                DMesh3 m = TwoParallelPatches(area);
                var tree20 = new DMeshAABBTree3(m, true) { FWNBeta = 2.0 };
                tree20.FastWindingNumber(Vector3d.Zero);

                // Find lowest-z cached cluster center & radius
                double bestMinZ = double.MaxValue, r0 = 0;
                Vector3d cen = Vector3d.Zero;
                for (int i = 0; i < tree20.BoxCountForTests; ++i) {
                    if (tree20.TryGetFastWindingCoefficients(i, out Vector3d c, out double r, out _, out _) && c.z < bestMinZ) {
                        bestMinZ = c.z; cen = c; r0 = r;
                    }
                }

                Vector3d qOut = cen + new Vector3d(0, 0, -1.02 * 2.0 * r0);
                double wExact = tree20.WindingNumber(qOut);
                double wFast = tree20.FastWindingNumber(qOut);
                double bound = tree20.FastWindingErrorBoundForTests(qOut, 0.5, out double wOrig, out double wCert, out int rounds);
                Assert.Equal(wFast, wOrig);
                Assert.True(bound >= Math.Abs(wCert - wExact), $"A={area}: |err|={Math.Abs(wCert - wExact)} > bound={bound}");
                if (Math.Abs(wCert - 0.5) > bound)
                    Assert.Equal(wExact > 0.5, wCert > 0.5);

                // FastWindingForceScalar parity
                tree20.FastWindingForceScalar = true;
                double boundScalar = tree20.FastWindingErrorBoundForTests(qOut, 0.5, out double wOrigS, out double wCertS, out int roundsS);
                tree20.FastWindingForceScalar = false;
                Assert.Equal(wOrig, wOrigS);
                Assert.Equal(wCert, wCertS);
                Assert.Equal(bound, boundScalar);
                Assert.Equal(rounds, roundsS);

                // Verify split2 triggers when iso is near wOrig (e.g. A = pi near 0.5)
                if (area < 4.0)
                    Assert.True(rounds >= 1, "Expected split2 to refine near-cutoff cluster on A = pi canary");

                // 2^k scale invariance of certified bound at 2^-100 and 2^+100 (where unnormalized M3/d^5 overflows/underflows)
                foreach (int exp in new[] { -100, 100 }) {
                    double s = ExactPoint3.ScaleB(1.0, exp);
                    DMesh3 scaled = new DMesh3(m);
                    foreach (int vid in scaled.VertexIndices())
                        scaled.SetVertex(vid, scaled.GetVertex(vid) * s);
                    var treeS = new DMeshAABBTree3(scaled, true) { FWNBeta = 2.0 };
                    double bS = treeS.FastWindingErrorBoundForTests(qOut * s, 0.5, out double wOrigSc, out double wCertSc, out _);
                    Assert.True(MathUtil.IsFinite(bS));
                    Assert.Equal(bound, bS, 12);
                    Assert.Equal(wOrig, wOrigSc, 12);
                    Assert.Equal(wCert, wCertSc, 12);
                }

                // beta = 1.5 must stay gated off and return +Infinity bound
                var tree15 = new DMeshAABBTree3(m, true) { FWNBeta = 1.5 };
                double b15 = tree15.FastWindingErrorBoundForTests(qOut, 0.5, out _, out _, out _);
                Assert.True(double.IsPositiveInfinity(b15));
            }

            // Kills mutant MC (fixed tiny margin like 1e-9 or 0.001 instead of B_signed3_split2):
            // On TwoParallelPatches(4*pi) at qOut, wFast = 1.00442 < wExact = 1.00784 (|err| = 0.00342).
            // Setting iso = 0.5*(wFast + wExact) puts wFast and wExact on OPPOSITE sides of iso with
            // |wFast - iso| ~ 0.00171 >> 1e-9. A fixed 1e-9 margin certifies the WRONG (wFast) sign and
            // propagates it to a neighbour; B_signed3_split2 refuses to certify the wrong sign.
            DMesh3 m4 = TwoParallelPatches(4.0 * Math.PI);
            var t4 = new DMeshAABBTree3(m4, true) { FWNBeta = 2.0 };
            t4.FastWindingNumber(Vector3d.Zero);
            double minZ4 = double.MaxValue, r4 = 0;
            Vector3d cen4 = Vector3d.Zero;
            for (int i = 0; i < t4.BoxCountForTests; ++i) {
                if (t4.TryGetFastWindingCoefficients(i, out Vector3d c, out double r, out _, out _) && c.z < minZ4) {
                    minZ4 = c.z; cen4 = c; r4 = r;
                }
            }
            Vector3d qAdv = cen4 + new Vector3d(0, 0, -1.02 * 2.0 * r4);
            double wfAdv = t4.FastWindingNumber(qAdv);
            double weAdv = t4.WindingNumber(qAdv);
            Assert.True(Math.Abs(wfAdv - weAdv) > 1e-3);
            double advIso = 0.5 * (wfAdv + weAdv);
            Assert.NotEqual(wfAdv > advIso, weAdv > advIso);
            Assert.True(Math.Abs((float)wfAdv - advIso) > 1e-4, "Adversarial margin must exceed 1e-9 (MC)");

            // Place a grid so node (2,2,2) sits at qAdv and neighbour (2,2,1) is 1 small step away along -z
            double hSmall = 1e-4;
            var octAdv = new WindingNumberOctree(m4, t4) {
                WindingIso = advIso,
                OpenPropagateMinTriangles = 1,
                RegionF = (_, _) => false
            };
            octAdv.BuildOnGrid(qAdv - new Vector3d(2, 2, 2) * hSmall, hSmall, 4);
            Assert.True(octAdv.OpenPropagationActive);
            Assert.True(octAdv.EdgeOpenBoundForTests(qAdv - new Vector3d(0, 0, 0.5 * hSmall)) < Math.Abs((float)wfAdv - advIso) - 1e-9);

            double valSeed = octAdv.NodeValue(new Vector3i(2, 2, 2));
            double valNb = octAdv.NodeValue(new Vector3i(2, 2, 1));
            // Seed has |w_FWN - advIso| << B_signed3_split2; split2 refuses propagation (0 propagated nodes)
            Assert.Equal(0, octAdv.OpenPropagatedNodes);
            double bAdv = t4.FastWindingErrorBoundForTests(qAdv, advIso, out _, out double wCertAdv, out _);
            Assert.True(bAdv >= Math.Abs(wCertAdv - weAdv));
            if (Math.Abs(wCertAdv - advIso) > bAdv)
                Assert.Equal(weAdv > advIso, wCertAdv > advIso);
            else
                Assert.Equal((float)wfAdv, (float)valSeed);
            Assert.True(MathUtil.IsFinite(valNb));
        }

        [Fact]
        public void FastWindingErrorBound_RandomProceduralOpenMeshes_ZeroViolations_AndExactSignCertification()
        {
            // Verify B_signed3_split2 against exact DMeshAABBTree3.WindingNumber across multiple procedural
            // open shapes (open sphere, concentric open cup, open box) at beta = 2.0 and 2.5.
            DMesh3[] shapes = {
                OpenSphere(5.0, 10, 4.2),
                ConcentricOpenCup(5.0, 4.3, 8, 3.6),
                OpenBox(8.0, 3.9)
            };
            var rng = new Random(20261213);
            int totalCertified = 0, totalQueries = 0, totalSplit2 = 0;

            foreach (DMesh3 shape in shapes) {
                AxisAlignedBox3d bb = MeshRepairMetrics.TriangleBounds(shape);
                foreach (double beta in new[] { 2.0, 2.5 }) {
                    var tree = new DMeshAABBTree3(shape, true) { FWNBeta = beta };
                    tree.EnsureFastWindingBoundCache();
                    for (int i = 0; i < 120; ++i) {
                        Vector3d p = new Vector3d(
                            bb.Min.x + (bb.Width * 1.4) * (rng.NextDouble() - 0.2),
                            bb.Min.y + (bb.Height * 1.4) * (rng.NextDouble() - 0.2),
                            bb.Min.z + (bb.Depth * 1.4) * (rng.NextDouble() - 0.2));
                        double wExact = tree.WindingNumber(p);
                        double wFast = tree.FastWindingNumber(p);
                        double b = tree.FastWindingErrorBoundForTests(p, 0.5, out double wOrig, out double wCert, out int rounds);
                        Assert.Equal(wFast, wOrig);
                        Assert.True(b + 1e-12 >= Math.Abs(wCert - wExact),
                            $"Bound violation: |{wCert} - {wExact}| = {Math.Abs(wCert - wExact)} > {b}");
                        totalQueries++;
                        if (rounds > 0) totalSplit2++;
                        if (Math.Abs(wCert - 0.5) > b) {
                            totalCertified++;
                            Assert.Equal(wExact > 0.5, wCert > 0.5);
                        }
                    }
                }
            }
            Assert.True(totalCertified > totalQueries / 2, $"Expected > 50% certified, got {totalCertified}/{totalQueries}");
            Assert.True(totalSplit2 > 0, "Expected split2 to trigger on at least some borderline points");
        }

        [Fact]
        public void FastWindingErrorBound_FarAsymmetricPatch_RequiresSignedOctupoleTerm()
        {
            // At moderate/far distances (rho ~ 0.08..0.2), the signed octupole error |T3| ~ rho^4
            // dominates the order-4 Legendre remainder B4 ~ rho^5. Both T3 and its -2*suc term
            // are necessary for soundness (kills M_T3zero and M_T3term).
            var m = new DMesh3();
            int n = 4;
            int[,] vid = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j) {
                double y = -0.5 + (double)j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = -0.5 + (double)i / n;
                    double z = 0.25 * (x * x - 0.5 * y * y + 0.8 * x * y) + 0.15 * x * x * y;
                    vid[i, j] = m.AppendVertex(new Vector3d(x + 0.2 * z, y - 0.15 * z, z));
                }
            }
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            }

            var tree = new DMeshAABBTree3(m, true) { FWNBeta = 2.0 };
            tree.EnsureFastWindingBoundCache();
            double[] radii = { 4.0, 6.0, 9.0, 14.0 };
            int tested = 0;
            foreach (double r in radii) {
                for (int iz = -1; iz <= 1; ++iz) {
                    for (int iy = -1; iy <= 1; ++iy) {
                        for (int ix = -1; ix <= 1; ++ix) {
                            if (ix == 0 && iy == 0 && iz == 0) continue;
                            Vector3d p = new Vector3d(ix, iy, iz).Normalized * r;
                            double wExact = tree.WindingNumber(p);
                            double b = tree.FastWindingErrorBoundForTests(p, 100.0, out double wOrig, out double wCert, out int rounds);
                            Assert.Equal(0, rounds);
                            double err = Math.Abs(wCert - wExact);
                            Assert.True(b + 1e-15 >= err,
                                $"Far octupole bound violation at r={r} dir=({ix},{iy},{iz}): |{wCert} - {wExact}| = {err} > {b}");
                            tested++;
                        }
                    }
                }
            }
            Assert.Equal(26 * radii.Length, tested);

            // Second case: place both +X-normal quads inside one cached depth-1 child box (forced by a
            // tiny area-1e-12 dummy pair far away on +X). Then S_1 = S_2 = 0, S_{0,xy} > 0, and u_x = 0
            // along +/-Y so uc*(5*uSu - trS) vanishes while -2*suc carries the entire leading error
            // between W_exact != 0 and W_Order2 = 0 (kills M_T3term).
            var step = new DMesh3();
            int a0 = step.AppendVertex(new Vector3d(0.4, 0.1, -0.4));
            int a1 = step.AppendVertex(new Vector3d(0.4, 0.5, -0.4));
            int a2 = step.AppendVertex(new Vector3d(0.4, 0.5, 0.4));
            int a3 = step.AppendVertex(new Vector3d(0.4, 0.1, 0.4));
            step.AppendTriangle(a0, a1, a2);
            step.AppendTriangle(a0, a2, a3);
            int b0v = step.AppendVertex(new Vector3d(-0.4, -0.5, -0.4));
            int b1v = step.AppendVertex(new Vector3d(-0.4, -0.1, -0.4));
            int b2v = step.AppendVertex(new Vector3d(-0.4, -0.1, 0.4));
            int b3v = step.AppendVertex(new Vector3d(-0.4, -0.5, 0.4));
            step.AppendTriangle(b0v, b1v, b2v);
            step.AppendTriangle(b0v, b2v, b3v);
            int d0 = step.AppendVertex(new Vector3d(200.0, 0.0, 0.0));
            int d1 = step.AppendVertex(new Vector3d(200.0, 1e-6, 0.0));
            int d2 = step.AppendVertex(new Vector3d(200.0, 1e-6, 1e-6));
            int d3 = step.AppendVertex(new Vector3d(200.0, 0.0, 1e-6));
            step.AppendTriangle(d0, d1, d2);
            step.AppendTriangle(d0, d2, d3);

            var stepTree = new DMeshAABBTree3(step, true) { FWNBeta = 2.0 };
            stepTree.EnsureFastWindingBoundCache();
            foreach (double y in new[] { 4.0, -4.0, 6.0, -6.0 }) {
                Vector3d p = new Vector3d(0.0, y, 0.0);
                double wExact = stepTree.WindingNumber(p);
                double b = stepTree.FastWindingErrorBoundForTests(p, 100.0, out double wOrig, out double wCert, out int rounds);
                Assert.Equal(0, rounds);
                double err = Math.Abs(wCert - wExact);
                Assert.True(b + 1e-15 >= err,
                    $"Axis-normal octupole bound violation at y={y}: |{wCert} - {wExact}| = {err} > {b}");
            }
        }

        [Fact]
        public void OpenMesh_CrossingSpheresAtBeta2_NodeValueSignsMatchSerialAndParallel()
        {
            // Open-mode NodeValue magnitudes are sign-only over surface-cell corners; on crossing open spheres
            // at the default FWNBeta = 2.0 above DefaultOpenPropagateMinTriangles, NodeValue signs at every
            // SurfaceCells corner must match between serial (multiple traversal orders) and parallel builds.
            DMesh3 m = OpenSphere(5.0, 40, 4.7);
            DMesh3 s2 = OpenSphere(5.0, 40, 4.7);
            foreach (int vid in s2.VertexIndices())
                s2.SetVertex(vid, s2.GetVertex(vid) + new Vector3d(4.0, 0.0, 0.5));
            MeshEditor.Append(m, s2);
            Assert.True(m.TriangleCount >= WindingNumberOctree.DefaultOpenPropagateMinTriangles);

            var tree = new DMeshAABBTree3(m, true) { FWNBeta = 2.0 };
            (List<Vector3i> cells, Dictionary<Vector3i, bool> signs, int propCount) BuildAndRead(bool serial, int order)
            {
                (List<Vector3i>, Dictionary<Vector3i, bool>, int) EvalOnce()
                {
                    var oct = new WindingNumberOctree(m, tree) { MaxDepth = 5 };
                    oct.Build();
                    Assert.True(oct.OpenPropagationActive);
                    var map = new Dictionary<Vector3i, bool>();
                    foreach (Vector3i c in oct.SurfaceCells) {
                        for (int k = 0; k < 8; ++k) {
                            Vector3i corner = c + new Vector3i(k & 1, (k >> 1) & 1, (k >> 2) & 1);
                            if (!map.ContainsKey(corner))
                                map[corner] = oct.NodeValue(corner) > oct.WindingIso;
                        }
                    }
                    return (oct.SurfaceCells, map, oct.OpenPropagatedNodes);
                }
                return serial ? Serial(order, EvalOnce) : EvalOnce();
            }

            var refRun = BuildAndRead(true, 0);
            Assert.True(refRun.propCount > 0);
            foreach (int order in new[] { -1, 1 }) {
                var serRun = BuildAndRead(true, order);
                Assert.Equal(refRun.cells, serRun.cells);
                Assert.Equal(refRun.signs.Count, serRun.signs.Count);
                foreach (var kv in refRun.signs)
                    Assert.Equal(kv.Value, serRun.signs[kv.Key]);
            }
            for (int r = 0; r < 3; ++r) {
                var parRun = BuildAndRead(false, 0);
                Assert.True(parRun.propCount > 0);
                Assert.Equal(refRun.cells, parRun.cells);
                Assert.Equal(refRun.signs.Count, parRun.signs.Count);
                foreach (var kv in refRun.signs)
                    Assert.Equal(kv.Value, parRun.signs[kv.Key]);
            }
        }

        [Fact]
        public void OpenMesh_SplitCertifiedSeed_UsesCertifiedWindingSign_KillsMSeedFv()
        {
            // Force a query where Pass 0 does not certify around WindingIso (|wOrig - iso| <= b0),
            // split2 refines and certifies (wCert != wOrig), and wCert lies strictly on the opposite
            // side of iso from (float)wOrig. Seed must store wCert > iso (kills MSeedFv).
            bool found = false;
            DMesh3 foundMesh = null;
            DMeshAABBTree3 foundTree = null;
            Vector3d foundQ = Vector3d.Zero;
            double foundIso = 0.0, foundWOrig = 0.0, foundWCert = 0.0, foundR0 = 1.0;

            foreach (double area in new[] { Math.PI, 4.0 * Math.PI }) {
                DMesh3 m = TwoParallelPatches(area);
                var t = new DMeshAABBTree3(m, true) { FWNBeta = 2.0 };
                t.FastWindingNumber(Vector3d.Zero);
                for (int i = 0; i < t.BoxCountForTests && !found; ++i) {
                    if (!t.TryGetFastWindingCoefficients(i, out Vector3d c, out double r, out _, out _) || r <= 0.0)
                        continue;
                    foreach (double k in new[] { 1.005, 1.01, 1.02, 1.04, 1.08 }) {
                        foreach (Vector3d offset in new[] {
                            new Vector3d(0, 0, -k * 2.0 * r),
                            new Vector3d(0.2 * r, 0, -k * 2.0 * r),
                            new Vector3d(0, 0.2 * r, -k * 2.0 * r)
                        }) {
                            Vector3d q = c + offset;
                            double wFast = t.FastWindingNumber(q);
                            double bPass0 = t.FastWindingErrorBoundForTests(q, 100.0, out double wP0, out _, out int r0Rounds);
                            if (r0Rounds != 0) continue;
                            double bSplit = t.FastWindingErrorBoundForTests(q, wFast, out double wOrig, out double wCert, out int rounds);
                            if (rounds < 1 || wCert == wOrig) continue;
                            double diff = wCert - wOrig;
                            if (Math.Abs(diff) <= 1.25 * bSplit) continue;
                            double candIso = wOrig + 0.1 * diff;
                            if (Math.Abs(wOrig - candIso) > bPass0) continue;
                            if (Math.Abs(wCert - candIso) <= bSplit) continue;
                            float fv = (float)wOrig;
                            if ((fv > candIso) == (wCert > candIso)) continue;
                            found = true;
                            foundMesh = m;
                            foundTree = t;
                            foundQ = q;
                            foundIso = candIso;
                            foundWOrig = wOrig;
                            foundWCert = wCert;
                            foundR0 = r;
                            break;
                        }
                        if (found) break;
                    }
                }
                if (found) break;
            }

            Assert.True(found, "Expected at least one TwoParallelPatches cluster query where split2 shifts certified side across WindingIso");
            double h = 0.05 * foundR0;
            var oct = new WindingNumberOctree(foundMesh, foundTree) {
                WindingIso = foundIso,
                OpenPropagateMinTriangles = 1,
                RegionF = (_, _) => false
            };
            oct.BuildOnGrid(foundQ - 2.0 * h * Vector3d.One, h, 4);
            Assert.True(oct.OpenPropagationActive);

            double val = oct.NodeValue(new Vector3i(2, 2, 2));
            bool certInside = foundWCert > foundIso;
            bool fvInside = (float)foundWOrig > foundIso;
            Assert.NotEqual(certInside, fvInside);
            Assert.Equal(certInside, val > foundIso);
            Assert.NotEqual((double)(float)foundWOrig, val);
        }
    }
}
