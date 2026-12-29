using System;
using System.Collections.Generic;

namespace g3
{
    // the joint sample stage of the cure of leftovers (MovePointsAtOpenEdges) starts again at the first defect after every repair, with the same sequence of proposals. A defect that
    // failed is passed over while nothing changed in the space that its proposals can reach: they would fail again, one by one
    public partial class MeshRoundingRepair
    {
        sealed class SampleFailure
        {
            public AxisAlignedBox3d Region;
            public int Changes;         // of sampleChanges, those that are known not to touch the region
        }
        readonly Dictionary<string, SampleFailure> sampleFailed = new Dictionary<string, SampleFailure>();
        // the space of the triangles that each repair moved, before and after
        readonly List<AxisAlignedBox3d> sampleChanges = new List<AxisAlignedBox3d>();
        bool sampleRemembers;
        // a proposal was refused for a part of the mesh that need not be near (moves_to_wrong_side)
        bool sampleRefusedFar;
        // (check mode) what the proposals of a defect touch: their triangles where they are and where they would be
        AxisAlignedBox3d sampleReach;
        internal int SampleTriesSaved;
        // for tests: every defect is tried again after every repair
        [ThreadStatic] internal static bool NoSampleMemoryOnThisThread;

        bool sample_failed_before(string at)
        {
            SampleFailure f;
            if (sampleFailed.TryGetValue(at, out f) == false)
                return false;
            for (; f.Changes < sampleChanges.Count; ++f.Changes)
                if (closed_overlap(sampleChanges[f.Changes], f.Region))
                    return false;
            SampleTriesSaved++;
            return true;
        }

        // (tests, check mode) the tries that were passed over, made without charging them: none may succeed
        void sample_check_failure(List<int> corners, Dictionary<int, List<int>> crossed, HashSet<int> bad, int from, int to, bool contact)
        {
            long tests = ExactPairTests, near = enumeratedNeighbours, proposals = JointSampleProposals, scans = scanUnits, end = samplePairTestsEnd;
            samplePairTestsEnd = long.MaxValue / 2;
            if (sample_defect_core(corners, crossed, bad, from, to, contact))
                throw new InvalidOperationException("MeshRoundingRepair: a defect that was passed over can be repaired");
            ExactPairTests = tests; enumeratedNeighbours = near; JointSampleProposals = proposals; scanUnits = scans; samplePairTestsEnd = end;
        }

        // the triangles (and what stands for removed ones) at the corners and their neighbours, and as far as a point can go: within the bound of where it began, on either side
        AxisAlignedBox3d sample_region(List<int> corners)
        {
            var seen = new HashSet<int>();
            void add(int v)
            {
                sample_copies(v, sampleCopies);
                seen.UnionWith(sampleCopies);
            }
            foreach (int c in corners) {
                sample_copies(c, sampleCopies);
                foreach (int u in sampleCopies.ToArray()) {
                    add(u);
                    foreach (int n in Mesh.VtxVerticesItr(u))
                        add(n);
                }
            }
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            double most = 0;
            foreach (int v in seen) {
                most = Math.Max(most, maxLength_of(v));
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    b.Contain(box(Mesh.GetTriangle(t)));
                List<Ghost> list;
                if (ghostsAt.TryGetValue(v, out list))
                    foreach (Ghost g in list)
                        if (g.lost == false) {
                            b.Contain(Mesh.GetVertex(g.at.a)); b.Contain(Mesh.GetVertex(g.at.b)); b.Contain(Mesh.GetVertex(g.at.c));
                        }
            }
            b.Expand(2 * most);
            return b;
        }

        void sample_note_reach()
        {
            foreach (int t in sampleTris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p;
                    sampleReach.Contain(Mesh.GetVertex(tv[k]));
                    if (sampleAt.TryGetValue(tv[k], out p))
                        sampleReach.Contain(p);
                }
            }
        }

        void sample_note_change()
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            foreach (int v in sampleOrder)
                b.Contain(sampleAt[v]);
            foreach (int t in sampleTris)
                b.Contain(box(Mesh.GetTriangle(t)));
            sampleChanges.Add(b);
        }
    }
}
