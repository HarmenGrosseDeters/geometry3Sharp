// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// This class sorts a set of mesh components.
    /// </summary>
    public class MeshSpatialSort
    {
        // ComponentMesh is a wrapper around input meshes
        public List<ComponentMesh> Components;

        // a MeshSolid is an "Outer" mesh and a set of "Cavity" meshes 
        // (the cavity list includes contained open meshes, though)
        public List<MeshSolid> Solids;

        public bool AllowOpenContainers = false;
        public double FastWindingIso = 0.5f;


        public MeshSpatialSort()
        {
            Components = new List<ComponentMesh>();
        }


        public void AddMesh(DMesh3 mesh, object identifier, DMeshAABBTree3 spatial = null)
        {
            ComponentMesh comp = new ComponentMesh(mesh, identifier, spatial);
            if (spatial == null) {
                if (comp.IsClosed || AllowOpenContainers)
                    comp.Spatial = new DMeshAABBTree3(mesh, true);
            }

            Components.Add(comp);
        }




        public class ComponentMesh
        {
            public object Identifier;
            public DMesh3 Mesh;
            public bool IsClosed;
            public DMeshAABBTree3 Spatial;
            public AxisAlignedBox3d Bounds;

            // meshes that contain this one (a closed container: all vertices of the other mesh are inside, and no edge of one passes through a triangle of the other)
            public List<ComponentMesh> InsideOf = new List<ComponentMesh>();

            // meshes that are inside of this one
            public List<ComponentMesh> InsideSet = new List<ComponentMesh>();

            public ComponentMesh(DMesh3 mesh, object identifier, DMeshAABBTree3 spatial)
            {
                this.Mesh = mesh;
                this.Identifier = identifier;
                this.IsClosed = mesh.IsClosed();
                this.Spatial = spatial;
                Bounds = mesh.CachedBounds;
            }

            public bool Contains(ComponentMesh mesh2, double fIso = 0.5f)
            {
                if (this.Spatial == null)
                    return false;
                // make sure FWN is available
                this.Spatial.FastWindingNumber(Vector3d.Zero);

                // block-parallel iteration provides a reasonable speedup
                int NV = mesh2.Mesh.MaxVertexID;
                bool contained = true;
                gParallel.BlockStartEnd(0, NV - 1, (a, b) => {
                    if (contained == false)
                        return;
                    for (int vi = a; vi <= b && contained; vi++) {
                        if (!mesh2.Mesh.IsVertex(vi))     // (ids have gaps after removals)
                            continue;
                        Vector3d v = mesh2.Mesh.GetVertex(vi);
                        if ( Math.Abs(Spatial.FastWindingNumber(v)) < fIso) { 
                            contained = false;
                            break;
                        }
                    }
                }, 100);

                // vertices inside are not enough for a non-convex container: a coarse mesh can reach across a gap of it
                if (contained && IsClosed && Crosses(mesh2))
                    contained = false;

                return contained;
            }

            // whether an edge of one of the two meshes passes through the inside of a triangle of the other, from one side to the other. Touching is no crossing, and
            // neither is what the rounding of the input does to touching meshes (NearShare, RoundingShare); a passage through the sides or corners of the triangles
            // cannot be told from touching and does not count
            bool Crosses(ComponentMesh mesh2)
            {
                DMesh3 other = mesh2.Mesh;
                bool crosses = false;
                double near = NearShare * other.GetBounds().DiagonalLength;
                foreach (int t in other.TriangleIndices()) {
                    Triangle3d a = default;
                    other.GetTriVertices(t, ref a.V0, ref a.V1, ref a.V2);
                    var box = new AxisAlignedBox3d(a.V0);
                    box.Contain(a.V1);
                    box.Contain(a.V2);
                    Spatial.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                        NextBoxDF = (bx, depth) => !crosses && bx.Intersects(box),
                        NextTriangleF = tid => {
                            if (crosses)
                                return;
                            Triangle3d b = default;
                            Mesh.GetTriVertices(tid, ref b.V0, ref b.V1, ref b.V2);
                            crosses = EdgeCrosses(ref a, ref b, near) || EdgeCrosses(ref b, ref a, near);
                        }
                    });
                    if (crosses)
                        break;
                }
                return crosses;
            }

            // how far from a plane or a line a point must lie to count as beside it. NearShare, a part of the size of the inner mesh, covers coordinates stored
            // in floats or with three decimals and more; a crossing shallower than that was never what this test is for (a coarse mesh across a gap). RoundingShare, a part of the largest coordinate of the two triangles, covers turning or moving
            // touching meshes far from the origin, where the size says nothing about the last place. The size is that of the whole inner mesh: a far second part or a
            // long shape widens the tolerance. Float coordinates more than about 1e4 sizes away from the origin are not covered
            const double NearShare = 1.0 / (1 << 10), RoundingShare = 1.0 / (1L << 48);

            static bool EdgeCrosses(ref Triangle3d edges, ref Triangle3d tri, double near)
            {
                double k = Normalization(ref tri, ref edges);
                double slack = Math.Max(RoundingShare, k * near);          // (in the normalized units, where the largest coordinate is 1)
                int s0 = Side(ref tri, edges.V0, k, slack), s1 = Side(ref tri, edges.V1, k, slack), s2 = Side(ref tri, edges.V2, k, slack);
                return (s0 * s1 < 0 && PassesInside(edges.V0, edges.V1, ref tri, k, slack))
                    || (s1 * s2 < 0 && PassesInside(edges.V1, edges.V2, ref tri, k, slack))
                    || (s2 * s0 < 0 && PassesInside(edges.V2, edges.V0, ref tri, k, slack));
            }

            // the largest coordinate of the two triangles, as the factor that brings it to 1 (all differences and products below then neither overflow nor underflow)
            static double Normalization(ref Triangle3d a, ref Triangle3d b)
            {
                double largest = Math.Max(Math.Max(MaxAbs(a.V0), MaxAbs(a.V1)), Math.Max(MaxAbs(a.V2), MaxAbs(b.V0)));
                largest = Math.Max(largest, Math.Max(MaxAbs(b.V1), MaxAbs(b.V2)));
                return 1 / largest;
            }

            static double MaxAbs(Vector3d v) => Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));

            // the side of the triangle's plane p lies on (exact), 0 also within the slack of the plane
            static int Side(ref Triangle3d tri, Vector3d p, double k, double slack)
            {
                int side = ExactPredicates.Orient3d(tri.V0, tri.V1, tri.V2, p);
                if (side == 0)
                    return 0;
                Vector3d v0 = k * tri.V0, normal = (k * tri.V1 - v0).Cross(k * tri.V2 - v0);
                return Math.Abs(normal.Dot(k * p - v0)) > slack * normal.Length ? side : 0;
            }

            // the line through p and q passes inside the triangle, off its sides and corners by more than the slack
            static bool PassesInside(Vector3d p, Vector3d q, ref Triangle3d tri, double k, double slack)
            {
                int a = ExactPredicates.Orient3d(p, q, tri.V0, tri.V1);
                if (a == 0 || ExactPredicates.Orient3d(p, q, tri.V1, tri.V2) != a || ExactPredicates.Orient3d(p, q, tri.V2, tri.V0) != a)
                    return false;
                Vector3d a0 = k * p, a1 = k * q, u = k * tri.V0, v = k * tri.V1, w = k * tri.V2;
                return Clear(a0, a1, u, v, slack) && Clear(a0, a1, v, w, slack) && Clear(a0, a1, w, u, slack);
            }

            // the lines pq and uv pass each other farther apart than the slack
            static bool Clear(Vector3d p, Vector3d q, Vector3d u, Vector3d v, double slack)
            {
                Vector3d both = (q - p).Cross(v - u);
                return Math.Abs(both.Dot(u - p)) > slack * both.Length;
            }
        }




        public class MeshSolid
        {
            public ComponentMesh Outer;
            public List<ComponentMesh> Cavities = new List<ComponentMesh>();
        }







        /// <summary> Rebuild containment and solids, breaking ties in Components order, independently of thread scheduling. </summary>
        public void Sort()
        {
            int N = Components.Count;

            ComponentMesh[] comps = Components.ToArray();

            // Input order breaks ties; bbox containment is not a total ordering.
            foreach (ComponentMesh comp in comps) {
                comp.InsideOf.Clear();
                comp.InsideSet.Clear();
            }

            // containment sets
            bool[] bIsContained = new bool[N];
            Dictionary<int, List<int>> ContainSets = new Dictionary<int, List<int>>();
            Dictionary<int, List<int>> ContainedParents = new Dictionary<int, List<int>>();
            var children = new List<int>[N];

            // [TODO] this is 90% of compute time...
            //   - if I know X contains Y, and Y contains Z, then I don't have to check that X contains Z
            //   - can we exploit this somehow?
            //   - if j contains i, then it cannot be that i contains j. But we are
            //     not checking for this!  (although maybe bbox check still early-outs it?)

            // construct containment sets
            gParallel.ForRange(N, (i) => {
                ComponentMesh compi = comps[i];
                children[i] = new List<int>();

                if (compi.IsClosed == false && AllowOpenContainers == false)
                    return;

                for (int j = 0; j < N; ++j) {
                    if (i == j)
                        continue;
                    ComponentMesh compj = comps[j];

                    // cannot be contained if bounds are not contained
                    if (compi.Bounds.Contains(compj.Bounds) == false)
                        continue;

                    // any other early-outs??
                    if (compi.Contains(compj))
                        children[i].Add(j);
                }
            });
            for (int i = 0; i < N; ++i) {
                if (children[i].Count == 0)
                    continue;
                ContainSets.Add(i, children[i]);
                foreach (int j in children[i]) {
                    comps[j].InsideOf.Add(comps[i]);
                    comps[i].InsideSet.Add(comps[j]);
                    bIsContained[j] = true;
                    if (ContainedParents.ContainsKey(j) == false)
                        ContainedParents.Add(j, new List<int>());
                    ContainedParents[j].Add(i);
                }
            }


            List<MeshSolid> solids = new List<MeshSolid>();
            HashSet<ComponentMesh> used = new HashSet<ComponentMesh>();

            Dictionary<ComponentMesh, int> CompToOuterIndex = new Dictionary<ComponentMesh, int>();

            List<int> ParentsToProcess = new List<int>();


            // The following is a lot of code but it is very similar, just not clear how
            // to refactor out the common functionality
            //   1) we find all the top-level uncontained polys and add them to the final polys list
            //   2a) for any poly contained in those parent-polys, that is not also contained in anything else,
            //       add as hole to that poly
            //   2b) remove all those used parents & holes from consideration
            //   2c) now find all the "new" top-level polys
            //   3) repeat 2a-c until done all polys
            //   4) any remaining polys must be interior solids w/ no holes
            //          **or** weird leftovers like intersecting polys...

            // add all top-level uncontained polys
            for (int i = 0; i < N; ++i) {
                ComponentMesh compi = comps[i];
                if (bIsContained[i])
                    continue;

                MeshSolid g = new MeshSolid() { Outer = compi };

                int idx = solids.Count;
                CompToOuterIndex[compi] = idx;
                used.Add(compi);

                if (ContainSets.ContainsKey(i))
                    ParentsToProcess.Add(i);

                solids.Add(g);
            }


            // keep iterating until we processed all parents
            while (ParentsToProcess.Count > 0) {
                List<int> ContainersToRemove = new List<int>();

                // now for all top-level components that contain children, add those children
                // as long as they do not have multiple contain-parents
                foreach (int i in ParentsToProcess) {
                    ComponentMesh parentComp = comps[i];
                    int outer_idx = CompToOuterIndex[parentComp];

                    List<int> childIndices = ContainSets[i];
                    foreach (int childj in childIndices) {
                        ComponentMesh childComp = comps[childj];
                        Util.gDevAssert(used.Contains(childComp) == false);

                        // skip multiply-contained children
                        List<int> parents = ContainedParents[childj];
                        if (parents.Count > 1)
                            continue;

                        solids[outer_idx].Cavities.Add(childComp);

                        used.Add(childComp);
                        if (ContainSets.ContainsKey(childj))
                            ContainersToRemove.Add(childj);
                    }
                    ContainersToRemove.Add(i);
                }

                // remove all containers that are no longer valid
                foreach (int ci in ContainersToRemove) {
                    ContainSets.Remove(ci);

                    // have to remove from each ContainedParents list
                    List<int> keys = new List<int>(ContainedParents.Keys);
                    foreach (int j in keys) {
                        if (ContainedParents[j].Contains(ci))
                            ContainedParents[j].Remove(ci);
                    }
                }

                ParentsToProcess.Clear();

                // ok now find next-level uncontained parents...
                for (int i = 0; i < N; ++i) {
                    ComponentMesh compi = comps[i];
                    if (used.Contains(compi))
                        continue;
                    if (ContainSets.ContainsKey(i) == false)
                        continue;
                    List<int> parents = ContainedParents[i];
                    if (parents.Count > 0)
                        continue;

                    MeshSolid g = new MeshSolid() { Outer = compi };

                    int idx = solids.Count;
                    CompToOuterIndex[compi] = idx;
                    used.Add(compi);

                    if (ContainSets.ContainsKey(i))
                        ParentsToProcess.Add(i);

                    solids.Add(g);
                }
            }


            // any remaining components must be top-level
            for (int i = 0; i < N; ++i) {
                ComponentMesh compi = comps[i];
                if (used.Contains(compi))
                    continue;
                MeshSolid g = new MeshSolid() { Outer = compi };
                solids.Add(g);
            }

            Solids = solids;
        }


    }
}
