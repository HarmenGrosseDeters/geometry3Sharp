using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshStitchLoops_A_Tests
    {
        const int N = 8;

        static int[] AddTube(DMesh3 m, double z0, double z1)
        {
            int[] v = new int[2 * N];
            for (int k = 0; k < 2 * N; ++k) {
                double a = 2 * Math.PI * (k % N) / N;
                v[k] = m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), k < N ? z0 : z1));
            }
            for (int i = 0; i < N; ++i) {
                int j = (i + 1) % N;
                m.AppendTriangle(v[i], v[j], v[N + j]);
                m.AppendTriangle(v[i], v[N + j], v[N + i]);
            }
            return v;
        }

        static EdgeLoop LoopWith(DMesh3 m, int vid)
        {
            var loops = new MeshBoundaryLoops(m);
            return loops[loops.FindLoopContainingVertex(vid)];
        }

        static bool RunsForward(DMesh3 m, int tid, int a, int b)
        {
            Index3i t = m.GetTriangle(tid);
            return (t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b);
        }

        static int InconsistentEdges(DMesh3 m)
        {
            int count = 0;
            foreach (int eid in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(eid);
                Index2i ev = m.GetEdgeV(eid);
                if (et.b != DMesh3.InvalidID && RunsForward(m, et.a, ev.a, ev.b) == RunsForward(m, et.b, ev.a, ev.b))
                    count++;
            }
            return count;
        }

        [Fact]
        public void LoopsInBoundaryOrder_WithoutTrust_GiveConsistentOrientation()
        {
            var m = new DMesh3();
            int[] lower = AddTube(m, 0, 1), upper = AddTube(m, 2, 3);
            Assert.Equal(0, InconsistentEdges(m));
            var stitch = new MeshStitchLoops(m, LoopWith(m, lower[N]), LoopWith(m, upper[0])) { TrustLoopOrientations = false };
            stitch.AddKnownCorrespondences(new[] { lower[N], lower[N + 4] }, new[] { upper[0], upper[4] });
            bool ok = stitch.Stitch();
            int bad = InconsistentEdges(m);
            Assert.True(ok && bad == 0, "Stitch " + ok + ", edges between opposite triangles: " + bad);
        }

        [Fact]
        public void TwoCorrespondencesWithOneSharedVertex_TrueMeansBothLoopsAreClosed()
        {
            var m = new DMesh3();
            int[] lower = AddTube(m, 0, 1), upper = AddTube(m, 2, 3);
            EdgeLoop l0 = LoopWith(m, lower[N]), l1 = LoopWith(m, upper[0]);
            l1.Reverse();
            var stitch = new MeshStitchLoops(m, l0, l1) { TrustLoopOrientations = false };
            stitch.AddKnownCorrespondences(new[] { lower[N], lower[N + 1] }, new[] { upper[0], upper[0] });
            bool ok = stitch.Stitch();
            int open = l0.Edges.Concat(l1.Edges).Count(e => m.IsBoundaryEdge(e));
            Assert.True(!ok || open == 0, "Stitch " + ok + ", open edges of the two loops: " + open);
        }
    }
}
