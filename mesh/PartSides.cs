using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// The separate parts of a mesh that is being simplified or remeshed, to see before an edge collapse whether it would jump over one of them (Reducer and
    /// Remesher with PreventSelfIntersections, #3698, #3708). The owner reports every change of the mesh.
    /// </summary>
    internal sealed partial class PartSides
    {
        // A collapse can jump over a whole part of the mesh (a small hollow space, a small separate solid), which is
        // then on the other side of the surface, and no triangle crosses another one.
        //
        // Let C be the closed surface "triangles around a and b before the collapse, minus those after it" (closed if a and b are interior vertices). A part
        // that meets neither has one winding number with respect to C, the same for all of its points, and it is on another side of the surface
        // after the collapse exactly if that number is not 0. So one vertex per part decides. The same holds for the rest of the part that is being
        // collapsed, which hangs on the border of the rings: with a number other than 0 the collapse turns the part inside out there.
        //
        // Parts are connected by edges (parts that share only a vertex are two). Each has one of its triangles as its probe, found by the position of the
        // probe's first vertex: only parts with that point in the box of C are looked at, so a mesh of one part costs nothing.

        readonly DMesh3 mesh;
        int[] partOfTri;                        // per triangle id; -1: no triangle
        readonly int[] partProbe;               // per part: a triangle of it, -1 if none is left
        readonly Vector3d[] partPoint;          // per part: the first vertex of its probe
        readonly TriangleHashGrid partGrid;     // the same points by grid cell; null with few parts, which are compared one by one
        const int MaxPartsWithoutGrid = 32;
        readonly List<Triangle3d> jumpOld = new List<Triangle3d>(), jumpNew = new List<Triangle3d>();
        readonly List<int> jumpNear = new List<int>();
        Action<int> jumpCandidate;

        /// <summary> null if the mesh has at most one part </summary>
        public static PartSides Of(DMesh3 mesh)
        {
            var part = new int[mesh.MaxTriangleID];
            for (int t = 0; t < part.Length; ++t)
                part[t] = -1;
            var probes = new List<int>();
            var stack = new Stack<int>();
            foreach (int t0 in mesh.TriangleIndices()) {
                if (part[t0] >= 0)
                    continue;
                part[t0] = probes.Count;
                stack.Push(t0);
                while (stack.Count > 0) {
                    Index3i nbrs = mesh.GetTriNeighbourTris(stack.Pop());
                    for (int k = 0; k < 3; ++k)
                        if (nbrs[k] != DMesh3.InvalidID && part[nbrs[k]] < 0) {
                            part[nbrs[k]] = probes.Count;
                            stack.Push(nbrs[k]);
                        }
                }
                probes.Add(t0);
            }
            return probes.Count < 2 ? null : new PartSides(mesh, part, probes.ToArray());
        }

        PartSides(DMesh3 mesh, int[] part, int[] probes)
        {
            this.mesh = mesh;
            partOfTri = part;
            partProbe = probes;
            partPoint = new Vector3d[partProbe.Length];
            for (int p = 0; p < partProbe.Length; ++p)
                partPoint[p] = mesh.GetVertex(mesh.GetTriangle(partProbe[p]).a);
            if (partProbe.Length <= MaxPartsWithoutGrid)
                return;
            AxisAlignedBox3d bounds = mesh.CachedBounds;
            double cell = bounds.MaxDim / Math.Ceiling(Math.Pow(partProbe.Length, 1.0 / 3.0));
            partGrid = new TriangleHashGrid(bounds.Min, cell > 0 && MathUtil.IsFinite(cell) ? cell : 1);
            for (int p = 0; p < partProbe.Length; ++p)
                partGrid.Insert(p, new AxisAlignedBox3d(partPoint[p]));
        }

        /// <summary> (tests) "" if the triangles know their parts, every part has a live triangle of its own as its probe and the point (and the grid) follow it, else the first difference </summary>
        public string Difference()
        {
            for (int p = 0; p < partProbe.Length; ++p) {
                int tid = partProbe[p];
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                bool inGrid = partGrid != null && partGrid.TryGetBox(p, out box);
                if (tid < 0) {
                    if (inGrid)
                        return "part " + p + " has no triangle left and is still in the grid";
                    continue;
                }
                if (mesh.IsTriangle(tid) == false || partOfTri[tid] != p)
                    return "part " + p + " has the probe " + tid + ", which is not one of its triangles";
                Vector3d v = mesh.GetVertex(mesh.GetTriangle(tid).a);
                if (partPoint[p] != v || (partGrid != null && (inGrid == false || box.Min != v || box.Max != v)))
                    return "part " + p + " has a stale point";
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i nbrs = mesh.GetTriNeighbourTris(tid);
                for (int k = 0; k < 3; ++k)
                    if (partOfTri[tid] < 0 || (nbrs[k] != DMesh3.InvalidID && partOfTri[nbrs[k]] != partOfTri[tid]))
                        return "triangle " + tid + " has the part " + partOfTri[tid] + ", unlike its neighbour";
            }
            return "";
        }

        /// <summary>
        /// would collapsing the edge (a, b) to newPos jump over another part of the mesh (or turn its own inside out)? newRings: the box of all triangles around a and
        /// b after the collapse, if the caller has it (saves a walk around both)
        /// </summary>
        public bool CollapseJumps(int a, int b, Vector3d newPos, AxisAlignedBox3d? newRings = null)
        {
            AxisAlignedBox3d box;
            if (newRings.HasValue) {
                box = newRings.Value;
                box.Contain(mesh.GetVertex(a));
                box.Contain(mesh.GetVertex(b));
            } else {
                box = new AxisAlignedBox3d(newPos);
                box.Contain(mesh.GetVtxOneRingBounds(a));
                box.Contain(mesh.GetVtxOneRingBounds(b));
            }
            // (at the border of an open surface the rings before and after it enclose nothing)
            if (find_near(ref box) == false || mesh.IsBoundaryVertex(a) || mesh.IsBoundaryVertex(b))
                return false;
            collect_jump_surface(a, b, newPos);
            return encloses_near();
        }

        /// <summary> would flipping the edge (a, b) between two triangles with the third corners c and d to (c, d) jump over another part? </summary>
        public bool FlipJumps(int a, int b, int c, int d)
        {
            Vector3d vA = mesh.GetVertex(a), vB = mesh.GetVertex(b), vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            var box = new AxisAlignedBox3d(vA);
            box.Contain(vB); box.Contain(vC); box.Contain(vD);
            if (find_near(ref box) == false)
                return false;
            // (the surface of the tetrahedron, the new triangles reversed; which way round the mesh is does not matter)
            jumpOld.Clear(); jumpNew.Clear();
            jumpOld.Add(new Triangle3d(vA, vB, vC)); jumpOld.Add(new Triangle3d(vB, vA, vD));
            jumpNew.Add(new Triangle3d(vC, vD, vB)); jumpNew.Add(new Triangle3d(vD, vC, vA));
            return encloses_near();
        }

        // jumpNear: the parts whose probes lie completely in the box (a part that is jumped over does); false: none
        bool find_near(ref AxisAlignedBox3d box)
        {
            jumpNear.Clear();
            if (partGrid != null) {
                if (jumpCandidate == null) jumpCandidate = jumpNear.Add;
                partGrid.Query(box, jumpCandidate);
            } else {
                for (int p = 0; p < partPoint.Length; ++p)
                    if (box.Contains(ref partPoint[p]) && partProbe[p] >= 0)
                        jumpNear.Add(p);
            }
            int n = 0;
            for (int i = 0; i < jumpNear.Count; ++i) {
                Index3i t = mesh.GetTriangle(partProbe[jumpNear[i]]);
                if (box.Contains(mesh.GetVertex(t.b)) && box.Contains(mesh.GetVertex(t.c)))
                    jumpNear[n++] = jumpNear[i];
            }
            jumpNear.RemoveRange(n, jumpNear.Count - n);
            return n > 0;
        }

        // does the surface jumpOld minus jumpNew enclose one of the parts jumpNear?
        bool encloses_near()
        {
            for (int i = 0; i < jumpNear.Count; ++i)
                if (jump_encloses(mesh.GetTriangle(partProbe[jumpNear[i]])))
                    return true;
            return false;
        }

        void collect_jump_surface(int a, int b, Vector3d newPos)
        {
            jumpOld.Clear(); jumpNew.Clear();
            for (int k = 0; k < 2; ++k)
                foreach (int tid in mesh.VtxTrianglesFast(k == 0 ? a : b)) {
                    Index3i t = mesh.GetTriangle(tid);
                    bool hasA = t.a == a || t.b == a || t.c == a, hasB = t.a == b || t.b == b || t.c == b;
                    if (hasA && hasB) {
                        if (k == 0)
                            jumpOld.Add(new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)));
                        continue;   // removed by the collapse
                    }
                    jumpOld.Add(new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)));
                    jumpNew.Add(new Triangle3d(
                        t.a == a || t.a == b ? newPos : mesh.GetVertex(t.a), t.b == a || t.b == b ? newPos : mesh.GetVertex(t.b), t.c == a || t.c == b ? newPos : mesh.GetVertex(t.c)));
                }
        }

        // is the part with the triangle t on another side after the collapse? Its vertices agree unless the part touches the rings (a contact, a shared
        // vertex) or crosses them (an input with self-intersections): a vertex on the rings says nothing, and of the others all must say so
        bool jump_encloses(Index3i t)
        {
            bool any = false;
            for (int k = 0; k < 3; ++k) {
                Vector3d p = mesh.GetVertex(t[k]);
                int winding = 0;
                if (add_crossings(jumpOld, ref p, 1, ref winding) == false || add_crossings(jumpNew, ref p, -1, ref winding) == false)
                    continue;
                if (winding == 0)
                    return false;
                any = true;
            }
            return any;
        }

        // false: p lies on one of the triangles
        static bool add_crossings(List<Triangle3d> tris, ref Vector3d p, int sign, ref int winding)
        {
            for (int i = 0; i < tris.Count; ++i) {
                Triangle3d T = tris[i];
                if (ShellNesting.IsOnTriangle(ref T.V0, ref T.V1, ref T.V2, ref p))
                    return false;
                winding += sign * ShellNesting.RayCrossing(ref T.V0, ref T.V1, ref T.V2, ref p);
            }
            return true;
        }

        /// <summary> after a collapse that kept vKeep: the probes of the parts at it (their triangles have moved, two of them are gone) </summary>
        public void AfterCollapse(int vKeep, int removed0, int removed1)
        {
            for (int k = 0; k < 2; ++k) {
                int gone = k == 0 ? removed0 : removed1;
                if (gone == DMesh3.InvalidID)
                    continue;
                int part = partOfTri[gone];
                partOfTri[gone] = -1;       // (a later split can use the id again)
                if (partProbe[part] != gone)
                    continue;
                partProbe[part] = -1;
                foreach (int tid in mesh.VtxTrianglesFast(vKeep))
                    if (partOfTri[tid] == part) {
                        partProbe[part] = tid;
                        break;
                    }
                if (partProbe[part] < 0 && partGrid != null)
                    partGrid.Remove(part);
            }
            foreach (int tid in mesh.VtxTrianglesFast(vKeep))
                follow(tid);
        }

        /// <summary> after other changes of the triangles around v (a split that made it, a move); new triangles belong to the part of a neighbour </summary>
        public void AfterChangeAround(int v)
        {
            foreach (int tid in mesh.VtxTrianglesFast(v))
                AfterChange(tid);
        }

        /// <summary> after a change of the triangle (a flip) </summary>
        public void AfterChange(int tid)
        {
            if (tid >= partOfTri.Length) {
                int n = partOfTri.Length;
                Array.Resize(ref partOfTri, Math.Max(2 * n, tid + 1));
                for (int t = n; t < partOfTri.Length; ++t)
                    partOfTri[t] = -1;
            }
            if (partOfTri[tid] < 0) {
                Index3i nbrs = mesh.GetTriNeighbourTris(tid);
                for (int k = 0; k < 3 && partOfTri[tid] < 0; ++k)
                    if (nbrs[k] != DMesh3.InvalidID && nbrs[k] < partOfTri.Length)
                        partOfTri[tid] = partOfTri[nbrs[k]];
            }
            follow(tid);
        }

        void follow(int tid)
        {
            int part = partOfTri[tid];
            if (part < 0 || partProbe[part] != tid)
                return;
            partPoint[part] = mesh.GetVertex(mesh.GetTriangle(tid).a);
            if (partGrid != null)
                partGrid.Update(part, new AxisAlignedBox3d(partPoint[part]));
        }
    }
}
