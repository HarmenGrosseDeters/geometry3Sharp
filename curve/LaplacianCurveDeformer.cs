using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Variant of LaplacianMeshDeformer that can be applied to 3D curve.
    /// 
    /// Solve in each dimension can be disabled using .SolveX/Y/Z: the curve keeps this coordinate
    /// (except at a constraint with bForceToFixedPos, which sets the whole position)
    /// 
    /// Currently only supports uniform weights (in Initialize)
    /// 
    /// </summary>
    public class LaplacianCurveDeformer
    {
        public DCurve3 Curve;


        public bool SolveX = true;
        public bool SolveY = true;
        public bool SolveZ = true;


        // indicates that solve did not converge in at least one dimension
        public bool ConvergeFailed = false;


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


        public LaplacianCurveDeformer(DCurve3 curve)
        {
            Curve = curve;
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
            system.Initialize(Curve, UseSoftConstraintNormalEquations);
        }


        // Result must be as large as Curve.VertexCount
        public bool SolveMultipleCG(Vector3d[] Result)
        {
            if (system.IsInitialized == false)
                Initialize();
            ConvergeFailed = system.SolveMultipleCG(Result, new bool[] { SolveX, SolveY, SolveZ }) == false;
            return ConvergeFailed == false;
        }


        // Result must be as large as Curve.VertexCount
        public bool SolveMultipleRHS(Vector3d[] Result)
        {
            // (this solver takes all three dimensions at once)
            if ((SolveX && SolveY && SolveZ) == false)
                return SolveMultipleCG(Result);

            if (system.IsInitialized == false)
                Initialize();
            ConvergeFailed = system.SolveMultipleRHS(Result) == false;
            return ConvergeFailed == false;
        }


        public bool Solve(Vector3d[] Result)
        {
            // for small problems, faster to use separate CGs?
            if ( Curve.VertexCount < 10000 )
                return SolveMultipleCG(Result);
            else
                return SolveMultipleRHS(Result);
        }



        public bool SolveAndUpdateCurve()
        {
            int N = Curve.VertexCount;
            Vector3d[] Result = new Vector3d[N];
            if ( Solve(Result) == false )
                return false;
            for (int i = 0; i < N; ++i) {
                Curve[i] = Result[i];
            }
            return true;
        }



    }
}
