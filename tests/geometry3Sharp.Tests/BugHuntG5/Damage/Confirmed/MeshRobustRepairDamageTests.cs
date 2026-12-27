using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Damage.Confirmed
{
    public class MeshRobustRepairDamageTests
    {
        private static DMesh3 MakeStarPrism(int lobes, double rOuter, double rInner, double height, int zSlices)
        {
            int n = lobes * 2;
            var m = new DMesh3();
            int[,] ring = new int[zSlices + 1, n];
            for (int k = 0; k <= zSlices; ++k)
            {
                double z = height * k / zSlices;
                for (int i = 0; i < n; ++i)
                {
                    double a = 2.0 * Math.PI * i / n;
                    double r = (i % 2 == 0) ? rOuter : rInner;
                    ring[k, i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
                }
            }
            for (int k = 0; k < zSlices; ++k)
            {
                for (int i = 0; i < n; ++i)
                {
                    int i1 = (i + 1) % n;
                    m.AppendTriangle(ring[k, i], ring[k, i1], ring[k + 1, i1]);
                    m.AppendTriangle(ring[k, i], ring[k + 1, i1], ring[k + 1, i]);
                }
            }
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < n; ++i)
            {
                int i1 = (i + 1) % n;
                m.AppendTriangle(cBot, ring[0, i1], ring[0, i]);
                m.AppendTriangle(cTop, ring[zSlices, i], ring[zSlices, i1]);
            }
            return m;
        }

        private static DMesh3 MakeTorus(double majorR, double minorR, int slices, int stacks)
        {
            var m = new DMesh3();
            int[,] vid = new int[slices, stacks];
            for (int i = 0; i < slices; ++i)
            {
                double u = 2.0 * Math.PI * i / slices;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < stacks; ++j)
                {
                    double v = 2.0 * Math.PI * j / stacks;
                    double r = majorR + minorR * Math.Cos(v);
                    vid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < slices; ++i)
            {
                int i1 = (i + 1) % slices;
                for (int j = 0; j < stacks; ++j)
                {
                    int j1 = (j + 1) % stacks;
                    m.AppendTriangle(vid[i, j], vid[i1, j], vid[i1, j1]);
                    m.AppendTriangle(vid[i, j], vid[i1, j1], vid[i, j1]);
                }
            }
            return m;
        }

        private static DMesh3 MakeThinWavyDome(double innerR, double thick, double maxPhi, int slices, int rings, double waveAmp)
        {
            var m = new DMesh3();
            int[,] inn = new int[rings, slices];
            int[,] outt = new int[rings, slices];
            int poleIn = m.AppendVertex(new Vector3d(0, 0, innerR));
            int poleOut = m.AppendVertex(new Vector3d(0, 0, innerR + thick));
            for (int r = 0; r < rings; ++r)
            {
                double phi = maxPhi * (r + 1) / rings;
                double sp = Math.Sin(phi), cp = Math.Cos(phi);
                for (int s = 0; s < slices; ++s)
                {
                    double th = 2.0 * Math.PI * s / slices;
                    double ct = Math.Cos(th), st = Math.Sin(th);
                    double w = waveAmp * Math.Sin(phi * 3.0) * Math.Cos(th * 3.0);
                    double ri = innerR + w;
                    double ro = ri + thick;
                    inn[r, s] = m.AppendVertex(new Vector3d(ri * sp * ct, ri * sp * st, ri * cp));
                    outt[r, s] = m.AppendVertex(new Vector3d(ro * sp * ct, ro * sp * st, ro * cp));
                }
            }
            for (int s = 0; s < slices; ++s)
            {
                int s1 = (s + 1) % slices;
                m.AppendTriangle(poleOut, outt[0, s], outt[0, s1]);
                m.AppendTriangle(poleIn, inn[0, s1], inn[0, s]);
            }
            for (int r = 0; r < rings - 1; ++r)
            {
                for (int s = 0; s < slices; ++s)
                {
                    int s1 = (s + 1) % slices;
                    m.AppendTriangle(outt[r, s], outt[r + 1, s], outt[r + 1, s1]);
                    m.AppendTriangle(outt[r, s], outt[r + 1, s1], outt[r, s1]);
                    m.AppendTriangle(inn[r, s], inn[r + 1, s1], inn[r + 1, s]);
                    m.AppendTriangle(inn[r, s], inn[r, s1], inn[r + 1, s1]);
                }
            }
            int rr = rings - 1;
            for (int s = 0; s < slices; ++s)
            {
                int s1 = (s + 1) % slices;
                m.AppendTriangle(outt[rr, s], inn[rr, s], inn[rr, s1]);
                m.AppendTriangle(outt[rr, s], inn[rr, s1], outt[rr, s1]);
            }
            return m;
        }

        private static double TriArea(DMesh3 m, int tid)
        {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a);
            Vector3d b = m.GetVertex(t.b);
            Vector3d c = m.GetVertex(t.c);
            return 0.5 * (b - a).Cross(c - a).Length;
        }

        private static double TotalArea(DMesh3 m)
        {
            double sum = 0.0;
            foreach (int tid in m.TriangleIndices())
                sum += TriArea(m, tid);
            return sum;
        }

        private static bool[] SelectScattered(DMesh3 m, double targetShare, Random rng)
        {
            int n = m.MaxTriangleID;
            bool[] sel = new bool[n];
            int[] order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            for (int i = n - 1; i > 0; --i)
            {
                int j = rng.Next(i + 1);
                int tmp = order[i];
                order[i] = order[j];
                order[j] = tmp;
            }
            double targetArea = targetShare * TotalArea(m);
            double actualArea = 0.0;
            bool[] vertUsed = new bool[m.MaxVertexID];
            for (int i = 0; i < n && actualArea < targetArea; ++i)
            {
                int t = order[i];
                Index3i tv = m.GetTriangle(t);
                if (vertUsed[tv.a] || vertUsed[tv.b] || vertUsed[tv.c])
                    continue;
                sel[t] = true;
                vertUsed[tv.a] = vertUsed[tv.b] = vertUsed[tv.c] = true;
                actualArea += TriArea(m, t);
            }
            for (int i = 0; i < n && actualArea < targetArea; ++i)
            {
                int t = order[i];
                if (sel[t])
                    continue;
                sel[t] = true;
                actualArea += TriArea(m, t);
            }
            return sel;
        }

        private static bool[] SelectBfsPatch(DMesh3 m, double targetShare, Random rng)
        {
            int n = m.MaxTriangleID;
            var adj = new List<int>[n];
            for (int t = 0; t < n; ++t) adj[t] = new List<int>(3);
            var edgeOwner = new Dictionary<long, int>(n * 3);
            for (int t = 0; t < n; ++t)
            {
                Index3i tv = m.GetTriangle(t);
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k)
                {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    long key = u < v ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);
                    int other;
                    if (edgeOwner.TryGetValue(key, out other))
                    {
                        adj[t].Add(other);
                        adj[other].Add(t);
                    }
                    else
                    {
                        edgeOwner[key] = t;
                    }
                }
            }
            bool[] sel = new bool[n];
            double targetArea = targetShare * TotalArea(m);
            int start = rng.Next(n);
            var q = new Queue<int>();
            sel[start] = true;
            q.Enqueue(start);
            double actualArea = TriArea(m, start);
            while (q.Count > 0 && actualArea < targetArea)
            {
                int cur = q.Dequeue();
                List<int> nbrs = adj[cur];
                for (int i = 0; i < nbrs.Count && actualArea < targetArea; ++i)
                {
                    int nb = nbrs[i];
                    if (!sel[nb])
                    {
                        sel[nb] = true;
                        q.Enqueue(nb);
                        actualArea += TriArea(m, nb);
                    }
                }
            }
            return sel;
        }

        private static int CountShellComponents(DMesh3 mesh, out double minSignedVol)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            minSignedVol = double.PositiveInfinity;
            for (int i = 0; i < comps.Count; ++i)
            {
                DMesh3 sub = new DSubmesh3(mesh, comps[i].Indices).SubMesh;
                Vector2d vm = MeshMeasurements.VolumeArea(sub, sub.TriangleIndices(), sub.GetVertex);
                if (vm.x < minSignedVol)
                    minSignedVol = vm.x;
            }
            return comps.Count;
        }

        [Fact]
        public void BentTJunctionLoops_ExactResolveEmitsInvertedSpuriousBodyUnmarked()
        {
            DMesh3 clean = MakeStarPrism(5, 10.0, 4.0, 8.0, 4);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(clean, true));

            bool[] split = SelectScattered(clean, 0.25, new Random(4));
            var damaged = new DMesh3();
            for (int v = 0; v < clean.MaxVertexID; ++v)
                damaged.AppendVertex(clean.GetVertex(v));
            for (int t = 0; t < clean.MaxTriangleID; ++t)
            {
                Index3i tv = clean.GetTriangle(t);
                if (split[t])
                {
                    Vector3d pa = damaged.GetVertex(tv.a);
                    Vector3d pb = damaged.GetVertex(tv.b);
                    Vector3d pc = damaged.GetVertex(tv.c);
                    int mab = damaged.AppendVertex(0.5 * (pa + pb));
                    int mbc = damaged.AppendVertex(0.5 * (pb + pc));
                    int mca = damaged.AppendVertex(0.5 * (pc + pa));
                    damaged.AppendTriangle(tv.a, mab, mca);
                    damaged.AppendTriangle(mab, tv.b, mbc);
                    damaged.AppendTriangle(mca, mbc, tv.c);
                    damaged.AppendTriangle(mab, mbc, mca);
                }
                else
                {
                    damaged.AppendTriangle(tv.a, tv.b, tv.c);
                }
            }

            var repair = new MeshRobustRepair(damaged);
            bool ok = repair.Apply();
            Assert.True(ok);
            if (repair.ResultLosses == MeshRobustRepair.Losses.None)
            {
                double minVol;
                int comps = CountShellComponents(repair.Mesh, out minVol);
                Assert.Equal(1, comps);
                Assert.True(minVol > 0.0);
            }
        }

        [Fact]
        public void MovedVerticesLocalFold_ExactResolveEmitsSpuriousBodiesUnmarked()
        {
            DMesh3 box = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 5.0, 5.0)),
                EdgeVertices = 10,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(box, true));

            var damaged = new DMesh3(box);
            damaged.SetVertex(205, new Vector3d(2.0644670975094916, -1.9125924985978546, 4.966759058351982));
            damaged.SetVertex(206, new Vector3d(0.29215192142301705, 0.8232570725864891, 5.001303804014485));
            damaged.SetVertex(214, new Vector3d(4.345117848817112, -0.281010180686204, 5.150255206762932));

            var repair = new MeshRobustRepair(damaged);
            bool ok = repair.Apply();
            Assert.True(ok);
            if (repair.ResultLosses == MeshRobustRepair.Losses.None)
            {
                double minVol;
                int comps = CountShellComponents(repair.Mesh, out minVol);
                Assert.Equal(1, comps);
            }
        }

        [Fact]
        public void OpenPatchHole_SolidifyEmitsFloatingIslandsAndVolumeErrorUnmarked()
        {
            DMesh3 torus = MakeTorus(10.0, 3.0, 20, 12);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(torus, true));
            double refVol = MeshMeasurements.VolumeArea(torus, torus.TriangleIndices(), torus.GetVertex).x;

            bool[] del = SelectBfsPatch(torus, 0.15, new Random(10));
            var damaged = new DMesh3();
            for (int v = 0; v < torus.MaxVertexID; ++v)
                damaged.AppendVertex(torus.GetVertex(v));
            for (int t = 0; t < torus.MaxTriangleID; ++t)
            {
                if (!del[t])
                {
                    Index3i tv = torus.GetTriangle(t);
                    damaged.AppendTriangle(tv.a, tv.b, tv.c);
                }
            }
            var dmgComps = new MeshConnectedComponents(damaged);
            dmgComps.FindConnectedT();
            Assert.Equal(1, dmgComps.Count);

            var repair = new MeshRobustRepair(damaged);
            bool ok = repair.Apply();
            Assert.True(ok);
            if (repair.ResultLosses == MeshRobustRepair.Losses.None)
            {
                double minVol;
                int comps = CountShellComponents(repair.Mesh, out minVol);
                double repVol = MeshMeasurements.VolumeArea(repair.Mesh, repair.Mesh.TriangleIndices(), repair.Mesh.GetVertex).x;
                double relVolErr = Math.Abs(repVol - refVol) / refVol;
                Assert.Equal(1, comps);
                Assert.True(relVolErr < 0.05);
            }
        }

        [Fact]
        public void DoubledTrianglesMixedWinding_DefaultRepairSkipsDropAndEmitsSpuriousHollowUnmarked()
        {
            DMesh3 torus = MakeTorus(10.0, 3.0, 16, 10);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(torus, true));

            var damaged = new DMesh3(torus);
            var visited = new HashSet<int>();
            var q = new Queue<int>();
            q.Enqueue(45);
            visited.Add(45);
            var chosen = new List<int>();
            while (q.Count > 0 && chosen.Count < 40)
            {
                int t = q.Dequeue();
                chosen.Add(t);
                Index3i nbrs = torus.GetTriNeighbourTris(t);
                for (int k = 0; k < 3; ++k)
                {
                    int nt = nbrs[k];
                    if (nt != DMesh3.InvalidID && visited.Add(nt))
                        q.Enqueue(nt);
                }
            }
            for (int idx = 0; idx < chosen.Count; ++idx)
            {
                Index3i tv = torus.GetTriangle(chosen[idx]);
                int na = damaged.AppendVertex(torus.GetVertex(tv.a));
                int nb = damaged.AppendVertex(torus.GetVertex(tv.b));
                int nc = damaged.AppendVertex(torus.GetVertex(tv.c));
                if ((idx & 1) == 0)
                    damaged.AppendTriangle(na, nc, nb);
                else
                    damaged.AppendTriangle(na, nb, nc);
            }

            var repair = new MeshRobustRepair(damaged);
            bool ok = repair.Apply();
            Assert.True(ok);
            if (repair.ResultLosses == MeshRobustRepair.Losses.None)
            {
                double minVol;
                int comps = CountShellComponents(repair.Mesh, out minVol);
                Assert.Equal(1, comps);
            }
        }

        [Fact]
        public void SmallOuterHoleOnThinCurvedShell_KeepIntersectingFillsPunchesThroughIntactWallUnmarked()
        {
            double thick = 0.12;
            double wave = 0.25;
            DMesh3 dome = MakeThinWavyDome(10.0, thick, Math.PI * 0.65, 24, 12, wave);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(dome, true));
            Assert.Equal(2, dome.VertexCount - dome.EdgeCount + dome.TriangleCount);

            var damaged = new DMesh3(dome);
            var del = new List<int>();
            foreach (int tid in damaged.TriangleIndices())
            {
                Vector3d c = damaged.GetTriCentroid(tid);
                double rad = c.Length;
                double rxy = Math.Sqrt(c.x * c.x + c.y * c.y);
                double th = Math.Atan2(c.y, c.x);
                double phi = Math.Acos(Math.Max(-1.0, Math.Min(1.0, c.z / rad)));
                double w = wave * Math.Sin(phi * 3.0) * Math.Cos(th * 3.0);
                if (rad > 10.0 + w + thick * 0.5 && c.z > 0.0 && rxy < 2.2)
                    del.Add(tid);
            }
            foreach (int tid in del)
                damaged.RemoveTriangle(tid, true, false);
            damaged = new DMesh3(damaged, true);

            var autoRepair = new MeshAutoRepair(new DMesh3(damaged));
            Assert.True(autoRepair.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(autoRepair.Mesh, true));
            Assert.Equal(2, autoRepair.Mesh.VertexCount - autoRepair.Mesh.EdgeCount + autoRepair.Mesh.TriangleCount);

            var repair = new MeshRobustRepair(damaged);
            bool ok = repair.Apply();
            Assert.True(ok);
            if (repair.ResultLosses == MeshRobustRepair.Losses.None)
            {
                int euler = repair.Mesh.VertexCount - repair.Mesh.EdgeCount + repair.Mesh.TriangleCount;
                Assert.Equal(2, euler);
            }
        }
    }
}
