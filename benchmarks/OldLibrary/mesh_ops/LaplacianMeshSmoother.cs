using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Global Laplacian smoothing by a sparse least-squares solve: finds vertex positions x that minimize
    /// |L x|^2 + sum over constrained vertices of (w_i |x_i - p_i|)^2, where L is a (uniform-like) graph
    /// Laplacian of the mesh and p_i, w_i are soft constraints set with SetConstraint(). The target Laplacian
    /// is zero, so unconstrained regions become as smooth (flat/minimal) as the constraints allow; the weights
    /// control how strongly vertices are held. Without any constraints the problem is singular and the
    /// result degenerates, so always constrain some vertices (eg the boundary, or all vertices with a small
    /// weight to their current position for mild smoothing).
    ///
    /// Solve() writes the result to an array; SolveAndUpdateMesh() writes it to the mesh in place. Both return
    /// false if the conjugate-gradient solve does not converge (the mesh is then not changed). Initialize()
    /// (called automatically by the first solve) captures the mesh topology and positions, so do not change
    /// the mesh topology afterwards. RegionSmooth() smooths a set of triangles with a fixed border.
    /// For simple local smoothing with a fixed number of steps see <see cref="MeshIterativeSmooth"/>.
    /// </summary>
    public class LaplacianMeshSmoother
    {
        /// <summary> the mesh (SolveAndUpdateMesh() modifies it in place) </summary>
        public DMesh3 Mesh;

        /// <summary> a soft position constraint (see SetConstraint) </summary>
        public struct SoftConstraintV
        {
            public Vector3d Position;
            public double Weight;
            public bool PostFix;
        }

        readonly LaplacianConstraintSystem system = new LaplacianConstraintSystem();


        /// <summary>
        /// Solve the normal equations (L^T L + W^2) x = W^2 p of the least-squares problem (default). Appendix C from
        /// http://sites.fas.harvard.edu/~cs277/papers/deformation_survey.pdf . Counts when Initialize() runs (the first
        /// solve calls it): the matrix is built for one of the two forms.
        /// </summary>
        public bool UseSoftConstraintNormalEquations = true;


        /// <summary> smoother for mesh; set constraints, then call Solve() or SolveAndUpdateMesh() </summary>
        public LaplacianMeshSmoother(DMesh3 mesh)
        {
            Mesh = mesh;
        }


        /// <summary>
        /// Soft constraint: pull vertex vID towards targetPos with the given weight (larger = stronger; 0 = none).
        /// If bForceToFixedPos, the vertex is also set exactly to targetPos after the solve.
        /// Replaces an existing constraint of the vertex.
        /// </summary>
        public void SetConstraint(int vID, Vector3d targetPos, double weight, bool bForceToFixedPos = false)
        {
            system.SetConstraint(vID, targetPos, weight, bForceToFixedPos);
        }

        /// <summary> true if SetConstraint() was called for vertex vID </summary>
        public bool IsConstrained(int vID) {
            return system.IsConstrained(vID);
        }

        /// <summary> remove all soft constraints </summary>
        public void ClearConstraints()
        {
            system.ClearConstraints();
        }


        /// <summary>
        /// Build the Laplacian system from the current mesh topology and vertex positions (the CG start values).
        /// Called by the first solve if not called explicitly; call again if the mesh changed.
        /// </summary>
        public void Initialize()
        {
            // (keepShape false: the target Laplacian is zero. This is the smoothing)
            system.Initialize(Mesh, UseSoftConstraintNormalEquations, false);
        }


        /// <summary>
        /// Solve with three separate preconditioned CG solves (x, y, z in parallel) and write the new position of
        /// each vertex to Result[vid]. Result must be as large as Mesh.MaxVertexID. Returns false if a solve
        /// does not converge (Result is then not written). Does not modify the mesh.
        /// </summary>
        public bool SolveMultipleCG(Vector3d[] Result)
        {
            return system.SolveMultipleCG(Initialize, Result, new bool[] { true, true, true });
        }


        /// <summary>
        /// Same as SolveMultipleCG(), with one CG solver for the three right-hand sides.
        /// Result must be as large as Mesh.MaxVertexID. Does not modify the mesh.
        /// </summary>
        public bool SolveMultipleRHS(Vector3d[] Result)
        {
            return system.SolveMultipleRHS(Initialize, Result);
        }


        /// <summary>
        /// Solve for the smoothed positions into Result (indexed by vertex id, size at least Mesh.MaxVertexID),
        /// using SolveMultipleCG() below 10000 vertices and SolveMultipleRHS() above. Returns false if the
        /// solve does not converge. Does not modify the mesh.
        /// </summary>
        public bool Solve(Vector3d[] Result)
        {
            // for small problems, faster to use separate CGs?
            if ( Mesh.VertexCount < 10000 )
                return SolveMultipleCG(Result);
            else
                return SolveMultipleRHS(Result);
        }




        /// <summary>
        /// Solve() and set the mesh vertices to the result (in place). Returns false, leaving the mesh
        /// unchanged, if the solve does not converge.
        /// </summary>
        public bool SolveAndUpdateMesh()
        {
            int N = Mesh.MaxVertexID;
            Vector3d[] Result = new Vector3d[N];
            if ( Solve(Result) == false )
                return false;
            for (int i = 0; i < N; ++i ) {
                if ( Mesh.IsVertex(i) ) {
                    Mesh.SetVertex(i, Result[i]);
                }
            }
            return true;
        }




        /// <summary>
        /// Apply LaplacianMeshSmoother to subset of mesh triangles. 
        /// border of subset always has soft constraint with borderWeight, 
        /// but is then snapped back to original vtx pos after solve.
        /// nConstrainLoops inner loops are also soft-constrained, with weight falloff via square roots (defines continuity)
        /// interiorWeight is soft constraint added to all vertices, also to those of the border and the loops.
        /// nIncludeExteriorRings expands the region by that many one-rings first; if bPreserveExteriorRings, the
        /// added vertices are snapped back to their original positions after the solve.
        /// The mesh is modified in place (only the region's vertex positions). If the solve fails the mesh stays as it was, without
        /// a message: use <see cref="TryRegionSmooth"/> to see that.
        /// </summary>
        public static void RegionSmooth(DMesh3 mesh, IEnumerable<int> triangles, 
            int nConstrainLoops, 
            int nIncludeExteriorRings,
            bool bPreserveExteriorRings,
            double borderWeight = 10.0, double interiorWeight = 0.0)
        {
            TryRegionSmooth(mesh, triangles, nConstrainLoops, nIncludeExteriorRings, bPreserveExteriorRings, borderWeight, interiorWeight);
        }


        /// <summary>
        /// <see cref="RegionSmooth"/> that returns whether the solve succeeded. false: the mesh is as it was. That happens if
        /// a position or weight is not finite, or if the system is too close to singular (<see cref="SolveAndUpdateMesh"/>).
        /// </summary>
        public static bool TryRegionSmooth(DMesh3 mesh, IEnumerable<int> triangles, 
            int nConstrainLoops, 
            int nIncludeExteriorRings,
            bool bPreserveExteriorRings,
            double borderWeight = 10.0, double interiorWeight = 0.0)
        {
            return TryRegionSmooth(mesh, triangles, nConstrainLoops, nIncludeExteriorRings, bPreserveExteriorRings, borderWeight, interiorWeight, false);
        }

        // keepOpenings: the vertices at the boundary edges of the mesh stay where they are, as those at the border of the region do
        internal static bool TryRegionSmooth(DMesh3 mesh, IEnumerable<int> triangles, int nConstrainLoops, int nIncludeExteriorRings,
            bool bPreserveExteriorRings, double borderWeight, double interiorWeight, bool keepOpenings)
        {
            HashSet<int> fixedVerts = new HashSet<int>();
            if ( nIncludeExteriorRings > 0 ) {
                MeshFaceSelection expandTris = new MeshFaceSelection(mesh);
                expandTris.Select(triangles);
                if (bPreserveExteriorRings) {
                    MeshEdgeSelection bdryEdges = new MeshEdgeSelection(mesh);
                    bdryEdges.SelectBoundaryTriEdges(expandTris);
                    expandTris.ExpandToOneRingNeighbours(nIncludeExteriorRings);
                    MeshVertexSelection startVerts = new MeshVertexSelection(mesh);
                    startVerts.SelectTriangleVertices(triangles);
                    startVerts.DeselectEdges(bdryEdges);
                    MeshVertexSelection expandVerts = new MeshVertexSelection(mesh, expandTris);
                    foreach (int vid in expandVerts) {
                        if (startVerts.IsSelected(vid) == false)
                            fixedVerts.Add(vid);
                    }
                } else {
                    expandTris.ExpandToOneRingNeighbours(nIncludeExteriorRings);
                }
                triangles = expandTris;
            }

            RegionOperator region = new RegionOperator(mesh, triangles);
            DSubmesh3 submesh = region.Region;
            DMesh3 smoothMesh = submesh.SubMesh;
            LaplacianMeshSmoother smoother = new LaplacianMeshSmoother(smoothMesh);

            // map fixed verts to submesh
            HashSet<int> subFixedVerts = new HashSet<int>();
            foreach (int base_vid in fixedVerts)
                subFixedVerts.Add(submesh.MapVertexToSubmesh(base_vid));

            // (two soft constraints of a vertex to the same position are one with the weight sqrt(w1^2 + w2^2))
            Func<double, double> with_interior = (weight) => {
                return (interiorWeight > 0) ? Math.Sqrt(weight * weight + interiorWeight * interiorWeight) : weight;
            };

            // constrain borders
            double w = borderWeight;

            HashSet<int> constrained = (submesh.BaseBorderV.Count > 0) ? new HashSet<int>() : null;
            foreach (int base_vid in submesh.BaseBorderV) {
                int sub_vid = submesh.BaseToSubV[base_vid];
                smoother.SetConstraint(sub_vid, smoothMesh.GetVertex(sub_vid), with_interior(w), true);
                if (constrained != null)
                    constrained.Add(sub_vid);
            }

            if (constrained != null && constrained.Count > 0) {
                w = Math.Sqrt(w);
                for (int k = 0; k < nConstrainLoops; ++k) {
                    HashSet<int> next_layer = new HashSet<int>();

                    foreach (int sub_vid in constrained) {
                        foreach (int nbr_vid in smoothMesh.VtxVerticesItr(sub_vid)) {
                            if (constrained.Contains(nbr_vid) == false) {
                                if ( smoother.IsConstrained(nbr_vid) == false )
                                    smoother.SetConstraint(nbr_vid, smoothMesh.GetVertex(nbr_vid), with_interior(w), subFixedVerts.Contains(nbr_vid));
                                next_layer.Add(nbr_vid);
                            }
                        }
                    }

                    constrained.UnionWith(next_layer);
                    w = Math.Sqrt(w);
                }
            }

            if (keepOpenings) {
                foreach (int base_eid in submesh.BaseBoundaryE) {
                    Index2i ev = submesh.MapVerticesToSubmesh(mesh.GetEdgeV(base_eid));
                    smoother.SetConstraint(ev.a, smoothMesh.GetVertex(ev.a), with_interior(borderWeight), true);
                    smoother.SetConstraint(ev.b, smoothMesh.GetVertex(ev.b), with_interior(borderWeight), true);
                }
            }

            // soft constraint on all other vertices, if requested
            if (interiorWeight > 0) {
                foreach (int vid in smoothMesh.VertexIndices()) {
                    if ( smoother.IsConstrained(vid) == false )
                        smoother.SetConstraint(vid, smoothMesh.GetVertex(vid), interiorWeight, subFixedVerts.Contains(vid));
                }
            } else if ( subFixedVerts.Count > 0 ) { 
                foreach (int vid in subFixedVerts) {
                    if (smoother.IsConstrained(vid) == false)
                        smoother.SetConstraint(vid, smoothMesh.GetVertex(vid), 0, true);
                }
            }

            if (smoother.SolveAndUpdateMesh() == false)
                return false;
            region.BackPropropagateVertices(true);
            return true;
        }


    }
}
