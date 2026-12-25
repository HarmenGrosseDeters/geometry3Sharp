using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Deforms a mesh by moving some of its vertices: the others follow so that the (uniform-like) Laplacian vector of each vertex changes as
    /// little as possible. The constraints are soft, as in <see cref="LaplacianMeshSmoother"/>; the solves return false and write nothing
    /// if they do not converge. Initialize() (called by the first solve) captures topology and positions; call it again if the mesh changed.
    /// Constraints of deleted vertices have no effect.
    /// </summary>
    public class LaplacianMeshDeformer
    {
        public DMesh3 Mesh;

        // constraints
        public struct SoftConstraintV
        {
            public Vector3d Position;
            public double Weight;
            public bool PostFix;
        }

        readonly LaplacianConstraintSystem system = new LaplacianConstraintSystem();


        // Appendix C from http://sites.fas.harvard.edu/~cs277/papers/deformation_survey.pdf
        // Counts when Initialize() runs (the first solve calls it): the matrix is built for one of the two forms.
        public bool UseSoftConstraintNormalEquations = true;


        public LaplacianMeshDeformer(DMesh3 mesh)
        {
            Mesh = mesh;
        }


        public void SetConstraint(int vID, Vector3d targetPos, double weight, bool bForceToFixedPos = false)
        {
            system.SetConstraint(vID, targetPos, weight, bForceToFixedPos);
        }

        public bool IsConstrained(int vID) {
            return system.IsConstrained(vID);
        }

        public void ClearConstraints()
        {
            system.ClearConstraints();
        }


        public void Initialize()
        {
            system.Initialize(Mesh, UseSoftConstraintNormalEquations, true);
        }


        // Result must be as large as Mesh.MaxVertexID
        public bool SolveMultipleCG(Vector3d[] Result)
        {
            if (system.IsInitialized == false)
                Initialize();
            return system.SolveMultipleCG(Result, new bool[] { true, true, true });
        }


        // Result must be as large as Mesh.MaxVertexID
        public bool SolveMultipleRHS(Vector3d[] Result)
        {
            if (system.IsInitialized == false)
                Initialize();
            return system.SolveMultipleRHS(Result);
        }


        public bool Solve(Vector3d[] Result)
        {
            // for small problems, faster to use separate CGs?
            if ( Mesh.VertexCount < 10000 )
                return SolveMultipleCG(Result);
            else
                return SolveMultipleRHS(Result);
        }



        public bool SolveAndUpdateMesh()
        {
            int N = Mesh.MaxVertexID;
            Vector3d[] Result = new Vector3d[N];
            if ( Solve(Result) == false )
                return false;
            for (int i = 0; i < N; ++i) {
                if (Mesh.IsVertex(i)) {
                    Mesh.SetVertex(i, Result[i]);
                }
            }
            return true;
        }



    }
}
