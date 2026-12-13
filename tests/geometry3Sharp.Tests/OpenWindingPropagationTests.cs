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
            DMesh3 mesh, int resolution, bool propagateValues, int minTris = 1, bool useLazyAndExact = true)
        {
            DMesh3 copy = WindingContouring.OrientedCopy(mesh);
            var tree = new DMeshAABBTree3(copy, true);
            tree.FWNBeta = 1.5;
            tree.FastWindingNumber(Vector3d.Zero);
            double diag = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength;
            double coarse = diag / resolution;

            var wc = new WindingContouring(new[] { copy }, null, 1.5, false) {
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
                ExactNodeValueF = useLazyAndExact ? (Func<Vector3i, double>)octree.ExactNodeValue : null
            };
            dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) =>
                wc.Hermite(WindingContouring.EdgeLength(a, b), a, b, p, out pt, out n);
            if (useLazyAndExact) {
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
            DMesh3 mesh, int resolution, bool propagateValues, int minTris, bool useLazyAndExact,
            out bool coarseActive, out bool fineActive, out int finePropagated, out int refineFactor)
        {
            DMesh3 copy = WindingContouring.OrientedCopy(mesh);
            var tree = new DMeshAABBTree3(copy, true);
            tree.FWNBeta = 1.5;
            tree.FastWindingNumber(Vector3d.Zero);
            double diag = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength;
            double coarse = diag / resolution;

            var wc = new WindingContouring(new[] { copy }, null, 1.5, false) {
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
                ExactNodeValueF = useLazyAndExact ? (Func<Vector3i, double>)octree.ExactNodeValue : null
            };
            dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) =>
                wc.Hermite(WindingContouring.EdgeLength(a, b), a, b, p, out pt, out n);
            if (useLazyAndExact) {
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
            dc.ExactFineNodeValueF = useLazyAndExact ? (Func<Vector3i, double>)fine.ExactNodeValue : null;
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
            // 1. Coarse multi-hit open cup: HermiteLazyF+openProp vs HermiteLazyF+noProp vs HermiteF-only+noProp (master path)
            DMesh3 cup = ConcentricOpenCup(5.0, 4.3, 8, 3.6);
            DMesh3 outProp = ContourWithOpenSetting(cup, 24, propagateValues: true, minTris: 1, useLazyAndExact: true);
            DMesh3 outRefLazy = ContourWithOpenSetting(cup, 24, propagateValues: false, minTris: 1, useLazyAndExact: true);
            DMesh3 outRefHermiteOnly = ContourWithOpenSetting(cup, 24, propagateValues: false, minTris: 1, useLazyAndExact: false);

            Assert.True(outRefHermiteOnly.TriangleCount > 100);
            Assert.Equal("", Invariance.Difference(outRefHermiteOnly, outProp));
            Assert.Equal("", Invariance.Difference(outRefHermiteOnly, outRefLazy));
            Assert.Equal(MeshHash(outRefHermiteOnly), MeshHash(outProp));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(outProp));

            // 2. True F = 2 local refinement with open propagation active on both coarse and fine octrees
            // (exercises ExactFineNodeValueF, edge_decision, face_decision, and HermiteF-only vs HermiteLazyF equivalence)
            DMesh3 locProp = ContourWithLocalRefinementOpenSetting(
                cup, 12, propagateValues: true, minTris: 1, useLazyAndExact: true,
                out bool coarseActP, out bool fineActP, out int finePropP, out int fP);
            DMesh3 locRefLazy = ContourWithLocalRefinementOpenSetting(
                cup, 12, propagateValues: false, minTris: 1, useLazyAndExact: true,
                out bool coarseActRL, out bool fineActRL, out int finePropRL, out int fRL);
            DMesh3 locRefMaster = ContourWithLocalRefinementOpenSetting(
                cup, 12, propagateValues: false, minTris: 1, useLazyAndExact: false,
                out bool coarseActRM, out bool fineActRM, out int finePropRM, out int fRM);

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

            // 3. Pin exact origin/master (0ca496771) F = 2 ContourRefined hash & counts on ConcentricOpenCup
            DMesh3 cupCopy = WindingContouring.OrientedCopy(cup);
            var wcCup = new WindingContouring(new[] { cupCopy }, null, 1.5, false) { LocalRefinement = true, Iso = 0.5, MaxEdgeHits = 8 };
            double cupCell = MeshRepairMetrics.TriangleBounds(cupCopy).DiagonalLength / 12.0;
            DMesh3 cupRefined = wcCup.ContourRefined(ref cupCell, maxLevels: 1, minEdges: 1);
            Assert.Equal(2, wcCup.RefineFactor);
            Assert.Equal(1607, cupRefined.VertexCount);
            Assert.Equal(3394, cupRefined.TriangleCount);
            Assert.Equal("C19098E52F1229D2B2306F89EBDAD978001DFBD1C45E39BFA0E88FA5D8BD380C", MeshHash(cupRefined));

            // 4. Production WindingContouring + MeshWindingNumberSolidify at default size gate (>= 32768 tris),
            // pinned bit-for-bit to origin/master (0ca496771) hashes and vertex/triangle counts
            DMesh3 largeOpen = OpenSphere(0.5, 56, 0.47); // 35,170 tris -> activates default gate
            Assert.True(largeOpen.TriangleCount >= WindingNumberOctree.DefaultOpenPropagateMinTriangles);
            double largeCell = MeshRepairMetrics.TriangleBounds(largeOpen).DiagonalLength / 24.0;
            var wcProd = new WindingContouring(new[] { largeOpen }, null, 1.5, false);
            DMesh3 wcProp = wcProd.ContourAdaptive(largeCell);
            DMesh3 largeRef = ContourWithOpenSetting(largeOpen, 24, propagateValues: false, minTris: WindingNumberOctree.DefaultOpenPropagateMinTriangles, useLazyAndExact: false);
            Assert.Equal("", Invariance.Difference(largeRef, wcProp));
            Assert.Equal(904, wcProp.VertexCount);
            Assert.Equal(1804, wcProp.TriangleCount);
            Assert.Equal("E48D5844D998F3ED694CF0D40D4155FEB3129C910C759E0E9E1B6CBF8FA405A4", MeshHash(wcProp));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wcProp));

            var sol = new MeshWindingNumberSolidify(largeOpen) { Adaptive = true, LocalRefinement = true, GridResolution = 24 };
            Assert.True(sol.Compute());
            Assert.Equal(684, sol.Result.VertexCount);
            Assert.Equal(1364, sol.Result.TriangleCount);
            Assert.Equal("726923A3F51E1EE1A25D2FEAC99B69F0662D0412BA525ED28B5C42763F1F52D7", MeshHash(sol.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sol.Result));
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
            tree.FWNBeta = 1.5;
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
                var wc = new WindingContouring(new[] { copy }, null, 1.5, false) { Iso = 0.5, MaxEdgeHits = 8 };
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
                    ExactNodeValueF = oct.ExactNodeValue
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

            // BuildOnGrid with changed OpenPropagateSafetyMargin invalidates openNodes cache (and RegionF=false leaves 0 nodes)
            Assert.True(oct.NodeCount > 0 && oct.WindingEvaluations > 0);
            oct.OpenPropagateSafetyMargin = 0.45;
            oct.RegionF = (_, _) => false;
            oct.BuildOnGrid(oct.Origin, oct.LeafCellSize, oct.MaxDepth);
            Assert.Equal(0, oct.NodeCount);
            Assert.Equal(0, oct.WindingEvaluations);
            Assert.Equal(0, oct.OpenPropagatedNodes);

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
            tree.FWNBeta = 1.5;
            tree.FastWindingNumber(Vector3d.Zero);
            double cellSize = MeshRepairMetrics.TriangleBounds(copy).DiagonalLength / 18.0;

            foreach (double iso in new[] { 0.2, 0.8, -0.5 }) {
                DMesh3 RunIso(bool propagate)
                {
                    var wc = new WindingContouring(new[] { copy }, null, 1.5, false) { Iso = iso, MaxEdgeHits = 8 };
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
                        ExactNodeValueF = oct.ExactNodeValue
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
        public void DualContouring_IncrementalSetRefinement_InvalidatesWhenExactFineNodeValueFChanges()
        {
            // Bounded coarse cells around (1,1,1) and (2,1,1) with F = 2 and Bounds = [0, 6]^3.
            // On fine edge (2..4, 2, 2) = coarse edge E=(1,1,1) along x, endpoints are +1 and midpoint (3,2,2)
            // is -0.25, triggering an imposed edge decision whose impose_step uses ExactFineNodeValueF.
            // Changing ONLY ExactFineNodeValueF across an incremental SetRefinement call must invalidate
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
            double MakeExactFine(Vector3i f, double mag)
            {
                if (f.x == 3 && f.y == 2 && f.z == 2)
                    return -mag; // same sign (-), different magnitude -> changes impose_step & cell (1,1,1) crossings
                return FineVal(f);
            }
            Func<Vector3i, double> nodeF = NodeVal;
            Func<Vector3i, double> fineF = FineVal;
            Func<Vector3i, double> exact1 = (f) => MakeExactFine(f, 0.01);
            Func<Vector3i, double> exact2 = (f) => MakeExactFine(f, 50.0);

            DualContouring MakeDc() => new DualContouring() {
                IsoValue = 0.0,
                CellSize = 1.0,
                Simplify = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(6, 6, 6)),
                CandidateCells = candidates,
                NodeValueF = nodeF,
                ExactNodeValueF = nodeF,
                HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d pt, out Vector3d n) => {
                    pt = p;
                    n = (p - new Vector3d(2.0, 1.5, 1.5)).Normalized;
                    if (n.LengthSquared < 0.5) n = Vector3d.AxisY;
                    return true;
                }
            };

            var fresh1 = MakeDc();
            fresh1.SetRefinement(2, r2, fineCells, fineF);
            fresh1.ExactFineNodeValueF = exact1;
            fresh1.Generate();

            var fresh2 = MakeDc();
            fresh2.SetRefinement(2, r2, fineCells, fineF);
            fresh2.ExactFineNodeValueF = exact2;
            fresh2.Generate();
            Assert.NotEqual("", Invariance.Difference(fresh1.Mesh, fresh2.Mesh));

            // Incremental update from r1+exact1 -> r2+exact2 MUST match fresh2 (not reuse stale imposed decision from exact1)
            var inc = MakeDc();
            inc.SetRefinement(2, r1, fineCells, fineF);
            inc.ExactFineNodeValueF = exact1;
            inc.Generate();
            inc.SetRefinement(2, r2, fineCells, fineF);
            inc.ExactFineNodeValueF = exact2;
            inc.Generate();
            Assert.Equal("", Invariance.Difference(fresh2.Mesh, inc.Mesh));
        }
    }
}
