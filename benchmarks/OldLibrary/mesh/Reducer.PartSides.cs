using System;
using System.Collections.Generic;

namespace g3
{
	public partial class Reducer
	{
        /// <summary>
        /// (internal) false: no check for jumped parts, as before issue 3698 (tests and benchmarks; passes that are checked as a whole at their end,
        /// ReduceToMaxQuadricErrorWithLocalizedReplay: there the surface may also cross a part and leave it again on the other side)
        /// </summary>
        internal bool PreventPartJumps = true;

        /// <summary> (tests, benchmarks) collapses refused because they would have jumped over a part, summed over all reductions of this instance </summary>
        internal long PartJumpsRefused;

        PartSides parts;                // null: at most one part, or the check is off
        // the box of all triangles around a and b after the collapse, from the self-intersection check that has just passed (saves a walk around both; with a twin edge
        // it is the box of both pairs of rings, whose ends lie at the positions of a and b)
        AxisAlignedBox3d newRingBox;
        bool newRingBoxValid;

        void ensure_parts()
        {
            parts = PreventSelfIntersections && PreventPartJumps ? PartSides.Of(mesh) : null;
        }

        /// <summary> (tests) "" if every part has a live triangle of its own as its probe and the point (and the grid) follow it, else the first difference </summary>
        internal string PartProbeDifference()
        {
            return parts == null ? "no parts" : parts.Difference();
        }

        // the moved vertices whose moves (from their positions in before) carried the surface past another part, into back
        void find_parts_passed(PartSides sides, DMesh3 before, Func<int, bool> moved, List<int> back)
        {
            var oldPos = new Vector3d[mesh.MaxVertexID];
            Vector3d longest = Vector3d.Zero;
            foreach (int v in mesh.VertexIndices()) {
                oldPos[v] = before.GetVertex(v);
                Vector3d now = mesh.GetVertex(v);
                for (int k = 0; k < 3; ++k)
                    longest[k] = Math.Max(longest[k], Math.Abs(now[k] - oldPos[v][k]));
            }
            if (longest.x == 0 && longest.y == 0 && longest.z == 0)
                return;
            double sum = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                sum += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
            }
            var grid = new TriangleHashGrid(mesh.CachedBounds.Min, Math.Max(GridCellEdgeLengths * sum / Math.Max(1, mesh.EdgeCount), MathUtil.ZeroTolerance));
            foreach (int tid in mesh.TriangleIndices())
                grid.Insert(tid, tri_box(tid));
            sides.FindPassed(oldPos, moved, longest, grid, back.Add);
        }

        // would collapsing (a, b) to newPos jump over another part of the mesh (or turn its own inside out)?
        bool collapse_jumps_part(int a, int b, Vector3d newPos)
        {
            return parts.CollapseJumps(a, b, newPos, newRingBoxValid ? newRingBox : (AxisAlignedBox3d?)null);
        }
	}
}
