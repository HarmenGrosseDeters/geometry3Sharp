using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    public class LaplacianMeshDeformer
    {
        public DMesh3 Mesh;

        // info that is fixed based on mesh
        PackedSparseMatrix PackedM;
        int N;
        int[] ToMeshV, ToIndex;
        double[] Px, Py, Pz;
        // positions are relative to this point: the tolerance of the solver is relative to the size of the coordinates (as LaplacianMeshSmoother)
        // (per row: a vertex that no triangle uses has its own position, so that a far one does not coarsen the tolerance of the others)
        Vector3d[] origin;
        int[] nbr_counts;
        double[] MLx, MLy, MLz;

        // constraints
        public struct SoftConstraintV
        {
            public Vector3d Position;
            public double Weight;
            public bool PostFix;
        }
        Dictionary<int, SoftConstraintV> SoftConstraints = new Dictionary<int, SoftConstraintV>();
        bool HavePostFixedConstraints = false;


        // needs to be updated after constraints
        bool need_solve_update;
        DiagonalMatrix WeightsM;
        double[] Cx, Cy, Cz;
        double[] Bx, By, Bz;
        DiagonalMatrix Preconditioner;


        // Appendix C from http://sites.fas.harvard.edu/~cs277/papers/deformation_survey.pdf
        // Counts when Initialize() runs (the first solve calls it): the matrix is built for one of the two forms.
        public bool UseSoftConstraintNormalEquations = true;
        bool have_normal_equations;


        // result
        double[] Sx, Sy, Sz;


        public LaplacianMeshDeformer(DMesh3 mesh)
        {
            Mesh = mesh;
        }


        public void SetConstraint(int vID, Vector3d targetPos, double weight, bool bForceToFixedPos = false)
        {
            SoftConstraints[vID] = new SoftConstraintV() { Position = targetPos, Weight = weight, PostFix = bForceToFixedPos };
            HavePostFixedConstraints = HavePostFixedConstraints || bForceToFixedPos;
            need_solve_update = true;
        }

        public bool IsConstrained(int vID) {
            return SoftConstraints.ContainsKey(vID);
        }

        public void ClearConstraints()
        {
            SoftConstraints.Clear();
            HavePostFixedConstraints = false;
            need_solve_update = true;
        }


        public void Initialize()
        {
            ToMeshV = new int[Mesh.MaxVertexID];
            ToIndex = new int[Mesh.MaxVertexID];
            for (int k = 0; k < ToIndex.Length; ++k)
                ToIndex[k] = -1;
            N = 0;
            foreach (int vid in Mesh.VertexIndices()) {
                ToMeshV[N] = vid;
                ToIndex[vid] = N;
                N++;
            }

            // (without unused vertices: a far one must not move the origin away from the surface)
            AxisAlignedBox3d used = AxisAlignedBox3d.Empty;
            for (int i = 0; i < N; ++i)
                if (Mesh.GetVtxEdgeCount(ToMeshV[i]) > 0)
                    used.Contain(Mesh.GetVertex(ToMeshV[i]));
            Vector3d center = (used.Max.x >= used.Min.x) ? used.Center : Vector3d.Zero;
            if (center.IsFinite == false)
                center = Vector3d.Zero;
            origin = new Vector3d[N];

            Px = new double[N];
            Py = new double[N];
            Pz = new double[N];
            nbr_counts = new int[N];
            SymmetricSparseMatrix M = new SymmetricSparseMatrix();

            for (int i = 0; i < N; ++i) {
                int vid = ToMeshV[i];
                Vector3d v = Mesh.GetVertex(vid);
                origin[i] = (Mesh.GetVtxEdgeCount(vid) > 0 || v.IsFinite == false) ? center : v;
                v -= origin[i];
                Px[i] = v.x; Py[i] = v.y; Pz[i] = v.z;
                nbr_counts[i] = Mesh.GetVtxEdgeCount(vid);
            }

            // construct laplacian matrix
            for (int i = 0; i < N; ++i) {
                int vid = ToMeshV[i];
                int n = nbr_counts[i];

                double sum_w = 0;
                foreach (int nbrvid in Mesh.VtxVerticesItr(vid)) {
                    int j = ToIndex[nbrvid];
                    int n2 = nbr_counts[j];

                    // weight options
                    //double w = -1;
                    double w = -1.0 / Math.Sqrt(n + n2);
                    //double w = -1.0 / n;

                    M.Set(i, j, w);
                    sum_w += w;
                }
                sum_w = -sum_w;
                M.Set(i, i, sum_w);
            }

            // transpose(L) * L, but matrix is symmetric...
            have_normal_equations = UseSoftConstraintNormalEquations;
            if (have_normal_equations) {
                //M = M.Multiply(M);
                // only works if M is symmetric!!
                PackedM = M.SquarePackedParallel();
            } else {
                PackedM = new PackedSparseMatrix(M);
            }

            // compute laplacian vectors of initial mesh positions
            MLx = new double[N];
            MLy = new double[N];
            MLz = new double[N];
            PackedM.Multiply(Px, MLx);
            PackedM.Multiply(Py, MLy);
            PackedM.Multiply(Pz, MLz);

            // allocate memory for internal buffers
            Preconditioner = new DiagonalMatrix(N);
            WeightsM = new DiagonalMatrix(N);
            Cx = new double[N]; Cy = new double[N]; Cz = new double[N];
            Bx = new double[N]; By = new double[N]; Bz = new double[N];
            Sx = new double[N]; Sy = new double[N]; Sz = new double[N];

            need_solve_update = true;
            UpdateForSolve();
        }




        void UpdateForSolve()
        {
            if (need_solve_update == false)
                return;

            // construct constraints matrix and RHS
            WeightsM.Clear();
            Array.Clear(Cx, 0, N);
            Array.Clear(Cy, 0, N);
            Array.Clear(Cz, 0, N);
            foreach ( var constraint in SoftConstraints ) {
                int vid = constraint.Key;
                int i = ToIndex[vid];
                if (i < 0)
                    continue;
                double w = constraint.Value.Weight;

                if (have_normal_equations)
                    w = w * w;

                WeightsM.Set(i, i, w);
                Vector3d pos = constraint.Value.Position - origin[i];
                Cx[i] = w * pos.x;
                Cy[i] = w * pos.y;
                Cz[i] = w * pos.z;
            }

            // add RHS vectors
            for (int i = 0; i < N; ++i) {
                Bx[i] = MLx[i] + Cx[i];
                By[i] = MLy[i] + Cy[i];
                Bz[i] = MLz[i] + Cz[i];
            }

            // update basic preconditioner
            for ( int i = 0; i < N; i++ ) {
                double diag_value = PackedM[i, i] + WeightsM[i, i];
                Preconditioner.Set(i, i, (diag_value == 0) ? 1 : 1.0 / diag_value);    // (0: an unused vertex without a constraint)
            }

            need_solve_update = false;
        }



        // Result must be as large as Mesh.MaxVertexID
        public bool SolveMultipleCG(Vector3d[] Result)
        {
            if (WeightsM == null)
                Initialize();       // force initialize...

            UpdateForSolve();

            // use initial positions as initial solution. 
            Array.Copy(Px, Sx, N);
            Array.Copy(Py, Sy, N);
            Array.Copy(Pz, Sz, N);


            Action<double[], double[]> CombinedMultiply = (X, B) => {
                //PackedM.Multiply(X, B);
                PackedM.Multiply_Parallel(X, B);

                for (int i = 0; i < N; ++i)
                    B[i] += WeightsM[i, i] * X[i];
            };

            SparseSymmetricCG SolverX = new SparseSymmetricCG() { B = Bx, X = Sx,
                MultiplyF = CombinedMultiply, PreconditionMultiplyF = Preconditioner.Multiply,
                UseXAsInitialGuess = true };
            SparseSymmetricCG SolverY = new SparseSymmetricCG() { B = By, X = Sy,
                MultiplyF = CombinedMultiply, PreconditionMultiplyF = Preconditioner.Multiply,
                UseXAsInitialGuess = true };
            SparseSymmetricCG SolverZ = new SparseSymmetricCG() { B = Bz, X = Sz,
                MultiplyF = CombinedMultiply, PreconditionMultiplyF = Preconditioner.Multiply,
                UseXAsInitialGuess = true };

            SparseSymmetricCG[] solvers = new SparseSymmetricCG[3] { SolverX, SolverY, SolverZ };
            bool[] ok = new bool[3];
            int[] indices = new int[3] { 0, 1, 2 };

            // (not Solve(): with large constraint weights its test accepts wrong positions of the free vertices)
            Action<int> SolveF = (i) => {  ok[i] = solvers[i].SolvePreconditioned(); };
            gParallel.ForEach(indices, SolveF);

            // (a direct solve where the steps were not enough)
            for (int k = 0; k < 3; ++k)
                if (ok[k] == false && solvers[k].Iterations < solvers[k].MaxIterations)
                    return false;
            if (Array.IndexOf(ok, false) >= 0) {
                int[] left = Array.FindAll(indices, (k) => { return ok[k] == false; });
                if (LaplacianDirectSolve.Solve(PackedM, WeightsM.D, Array.ConvertAll(left, (k) => { return solvers[k].B; }),
                                               Array.ConvertAll(left, (k) => { return solvers[k].X; })) == false)
                    return false;
            }

            for ( int i = 0; i < N; ++i ) {
                int vid = ToMeshV[i];
                Result[vid] = new Vector3d(Sx[i], Sy[i], Sz[i]) + origin[i];
            }

            // apply post-fixed constraints
            if (HavePostFixedConstraints) {
                foreach (var constraint in SoftConstraints) {
                    if (constraint.Value.PostFix) {
                        int vid = constraint.Key;
                        if (ToIndex[vid] >= 0)
                            Result[vid] = constraint.Value.Position;
                    }
                }
            }

            return true;
        }




        // Result must be as large as Mesh.MaxVertexID
        public bool SolveMultipleRHS(Vector3d[] Result)
        {
            if (WeightsM == null)
                Initialize();       // force initialize...

            UpdateForSolve();

            // use initial positions as initial solution. 
            double[][] B = BufferUtil.InitNxM(3, N, new double[][] { Bx, By, Bz });
            double[][] X = BufferUtil.InitNxM(3, N, new double[][] { Px, Py, Pz });

            Action<double[][], double[][]> CombinedMultiply = (Xt, Bt) => {
                PackedM.Multiply_Parallel_3(Xt, Bt);
                gParallel.ForEach(Interval1i.Range(3), (j) => {
                    BufferUtil.MultiplyAdd(Bt[j], WeightsM.D, Xt[j]);
                });
            };

            Action<double[][], double[][]> CombinedPreconditionerMultiply = (Xt, Bt) => {
                gParallel.ForEach(Interval1i.Range(3), (j) => {
                    Preconditioner.Multiply(Xt[j], Bt[j]);
                });
            };

            SparseSymmetricCGMultipleRHS Solver = new SparseSymmetricCGMultipleRHS() {
                B = B, X = X,
                MultiplyF = CombinedMultiply, PreconditionMultiplyF = CombinedPreconditionerMultiply,
                UseXAsInitialGuess = true
            };

            bool ok = Solver.SolvePreconditioned();
            // (a direct solve where the steps were not enough)
            if (ok == false && Solver.Iterations >= Solver.MaxIterations)
                ok = LaplacianDirectSolve.Solve(PackedM, WeightsM.D, B, X);

            if (ok == false)
                return false;

            for (int i = 0; i < N; ++i) {
                int vid = ToMeshV[i];
                Result[vid] = new Vector3d(X[0][i], X[1][i], X[2][i]) + origin[i];
            }

            // apply post-fixed constraints
            if (HavePostFixedConstraints) {
                foreach (var constraint in SoftConstraints) {
                    if (constraint.Value.PostFix) {
                        int vid = constraint.Key;
                        if (ToIndex[vid] >= 0)
                            Result[vid] = constraint.Value.Position;
                    }
                }
            }

            return true;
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
