using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// The system behind <see cref="LaplacianMeshSmoother"/>, <see cref="LaplacianMeshDeformer"/> and <see cref="LaplacianCurveDeformer"/>:
    /// positions x that minimize |L (x - p)|^2 (deformers) or |L x|^2 (smoother) plus the sum of (w_i |x_i - c_i|)^2 over the constrained
    /// vertices. L is a symmetric graph Laplacian, p are the positions at Initialize(). These are the normal equations (L^2 + W^2) x = L^2 p + W^2 c;
    /// with normalEquations = false it solves (L + W) x = L p + W c instead. (For the smoother without the term with p.)
    /// The three classes pass their mesh or curve and their options on; L is built here.
    /// </summary>
    internal class LaplacianConstraintSystem
    {
        struct Constraint
        {
            public Vector3d Position;
            public double Weight;
            public bool PostFix;
        }
        readonly Dictionary<int, Constraint> constraints = new Dictionary<int, Constraint>();
        bool have_post_fixed = false;
        bool need_solve_update;

        // fixed by Initialize(). Row i belongs to vertex vertex_of_row[i]; row_of_vertex is -1 where there is no vertex.
        int N;
        int[] vertex_of_row, row_of_vertex;
        PackedSparseMatrix PackedM;
        bool normal_equations;

        // Positions are solved relative to these points (the center of the shape): the tolerance of CG is relative to the right-hand side,
        // which grows with the distance from the coordinate origin (upstream lost centimetres at UTM coordinates, docs/ROBUSTNESS_SWEEP.md R2).
        // Per row: a vertex without edges has its own position here, so that a far one does not coarsen the tolerance of the others.
        Vector3d[] origin;
        double[][] P;           // start positions (x, y, z)
        double[][] ML;          // Laplacian vectors that the result should have

        // follow the constraints
        DiagonalMatrix WeightsM, Preconditioner;
        double[][] B;


        // Several threads may solve on one instance: the first one prepares the system, the others wait for it, and after that a solve only
        // reads (its solution is its own). Setting constraints or Initialize() while another thread solves is not covered.
        readonly object preparing = new object();

        void prepare(Action initializeFirst)
        {
            lock (preparing) {
                if (PackedM == null)
                    initializeFirst();
                update_for_solve();
            }
        }


        /// <summary> pull vertex vid towards position; replaces an existing constraint of the vertex </summary>
        public void SetConstraint(int vid, Vector3d position, double weight, bool postFix)
        {
            constraints[vid] = new Constraint() { Position = position, Weight = weight, PostFix = postFix };
            have_post_fixed = have_post_fixed || postFix;
            need_solve_update = true;
        }

        public bool IsConstrained(int vid)
        {
            return constraints.ContainsKey(vid);
        }

        public void ClearConstraints()
        {
            constraints.Clear();
            have_post_fixed = false;
            need_solve_update = true;
        }


        /// <summary> System of the vertices of a mesh; the weight of an edge is 1 / sqrt(n0 + n1) with the numbers of edges at its ends </summary>
        public void Initialize(DMesh3 mesh, bool normalEquations, bool keepShape)
        {
            int[] rowOfVertex = new int[mesh.MaxVertexID];
            for (int k = 0; k < rowOfVertex.Length; ++k)
                rowOfVertex[k] = -1;
            int[] vertexOfRow = new int[mesh.VertexCount];
            int n = 0;
            foreach (int vid in mesh.VertexIndices()) {
                vertexOfRow[n] = vid;
                rowOfVertex[vid] = n++;
            }

            // (without unused vertices: a far one must not move the center away from the surface)
            AxisAlignedBox3d used = AxisAlignedBox3d.Empty;
            for (int i = 0; i < n; ++i)
                if (mesh.GetVtxEdgeCount(vertexOfRow[i]) > 0)
                    used.Contain(mesh.GetVertex(vertexOfRow[i]));
            Vector3d center = finite_or_zero((used.Max.x >= used.Min.x) ? used.Center : Vector3d.Zero);

            Vector3d[] positions = new Vector3d[n], origins = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                positions[i] = mesh.GetVertex(vertexOfRow[i]);
                origins[i] = (mesh.GetVtxEdgeCount(vertexOfRow[i]) > 0 || positions[i].IsFinite == false) ? center : positions[i];
            }

            SymmetricSparseMatrix L = new SymmetricSparseMatrix();
            for (int i = 0; i < n; ++i) {
                int count = mesh.GetVtxEdgeCount(vertexOfRow[i]);
                double sum = 0;
                foreach (int nbr in mesh.VtxVerticesItr(vertexOfRow[i])) {
                    double w = -1.0 / Math.Sqrt(count + mesh.GetVtxEdgeCount(nbr));
                    L.Set(i, rowOfVertex[nbr], w);
                    sum += w;
                }
                L.Set(i, i, -sum);
            }

            min_rows_for_estimate = MinMeshVertices;
            initialize(L, positions, origins, vertexOfRow, rowOfVertex, normalEquations, keepShape);
        }


        /// <summary> System of the vertices of a curve, all edges with the weight 1 </summary>
        public void Initialize(DCurve3 curve, bool normalEquations)
        {
            int n = curve.VertexCount;
            Vector3d center = finite_or_zero((n > 0) ? curve.GetBoundingBox().Center : Vector3d.Zero);

            int[] rows = new int[n];
            Vector3d[] positions = new Vector3d[n], origins = new Vector3d[n];
            SymmetricSparseMatrix L = new SymmetricSparseMatrix();
            for (int i = 0; i < n; ++i) {
                rows[i] = i;
                positions[i] = curve.GetVertex(i);
                origins[i] = center;

                Index2i nbrs = curve.Neighbours(i);
                double sum = 0;
                for (int k = 0; k < 2; ++k) {
                    if (nbrs[k] == -1 || (k == 1 && nbrs[1] == nbrs[0]))        // (closed curve of two vertices: one neighbour)
                        continue;
                    L.Set(i, nbrs[k], -1);
                    sum += -1;
                }
                L.Set(i, i, -sum);
            }

            min_rows_for_estimate = MinCurveVertices;
            initialize(L, positions, origins, rows, rows, normalEquations, true);
        }


        static Vector3d finite_or_zero(Vector3d v)
        {
            return v.IsFinite ? v : Vector3d.Zero;
        }


        void initialize(SymmetricSparseMatrix L, Vector3d[] positions, Vector3d[] origins, int[] vertexOfRow, int[] rowOfVertex,
                        bool normalEquations, bool keepShape)
        {
            N = positions.Length;
            vertex_of_row = vertexOfRow;
            row_of_vertex = rowOfVertex;
            origin = origins;
            normal_equations = normalEquations;

            P = BufferUtil.AllocNxM(3, N);
            for (int i = 0; i < N; ++i) {
                Vector3d v = positions[i] - origin[i];
                for (int k = 0; k < 3; ++k)
                    P[k][i] = v[k];
            }

            // (transpose(L) * L is the square of L, as L is symmetric)
            PackedM = normal_equations ? L.SquarePackedParallel() : new PackedSparseMatrix(L);

            ML = BufferUtil.AllocNxM(3, N);
            if (keepShape) {
                for (int k = 0; k < 3; ++k)
                    PackedM.Multiply(P[k], ML[k]);
            }

            WeightsM = new DiagonalMatrix(N);
            Preconditioner = new DiagonalMatrix(N);
            B = BufferUtil.AllocNxM(3, N);

            factor = null;
            need_solve_update = true;
            update_for_solve();
        }


        void update_for_solve()
        {
            if (need_solve_update == false)
                return;

            WeightsM.Clear();
            for (int k = 0; k < 3; ++k)
                Array.Copy(ML[k], B[k], N);
            foreach (var constraint in constraints) {
                int i = row_of_vertex[constraint.Key];
                if (i < 0)
                    continue;           // (deleted vertex)
                double w = constraint.Value.Weight;
                if (normal_equations)
                    w = w * w;
                WeightsM.Set(i, i, w);
                Vector3d pos = constraint.Value.Position - origin[i];
                for (int k = 0; k < 3; ++k)
                    B[k][i] += w * pos[k];
            }

            // Jacobi preconditioner
            for (int i = 0; i < N; i++) {
                double diag_value = PackedM[i, i] + WeightsM[i, i];
                Preconditioner.Set(i, i, (diag_value == 0) ? 1 : 1.0 / diag_value);    // (0: a vertex without edges and constraint)
            }

            need_solve_update = false;
        }


        // The direct solve takes over where CG needs more steps than that solve costs: 200 to 300 on meshes from 1,000 to 100,000 vertices, about 100
        // on curves (#4104). The number of steps left is an estimate, so with a margin. On smaller systems it saves nothing (hole fills).
        const int MaxStepsLeft = 400, MinMeshVertices = 1000, MinCurveVertices = 100;
        int min_rows_for_estimate;

        CGStepEstimate step_estimate()
        {
            int max_left = MaxStepsLeftForTests ?? ((N < min_rows_for_estimate) ? 0 : MaxStepsLeft);
            return (max_left > 0) ? new CGStepEstimate(max_left) : null;
        }
        // (tests: another limit; 0: CG to its end)
        [ThreadStatic] internal static int? MaxStepsLeftForTests;

        // the factor for the present matrix and weights, kept for further solves (eg a dragged handle) on up to about 100,000 vertices:
        // with the index arrays it takes about 2.2 times the memory of its values
        internal long MaxKeptFactorValues = 1L << 24;       // (128 MB)
        readonly object factorizing = new object();
        LaplacianDirectSolve factor;

        internal int Factorizations = 0;        // (tests: how many factors were made)

        // calls solve with the factor, if there can be one (see LaplacianDirectSolve.Factorize)
        void solve_directly(Action<LaplacianDirectSolve> solve)
        {
            lock (factorizing) {
                LaplacianDirectSolve direct = (factor != null && factor.HasWeights(WeightsM.D)) ? factor : null;
                factor = null;
                if (direct == null) {
                    direct = LaplacianDirectSolve.Factorize(PackedM, WeightsM.D);
                    if (direct == null)
                        return;
                    ++Factorizations;
                }
                if (direct.FactorValues <= MaxKeptFactorValues)
                    factor = direct;
                solve(direct);
            }
        }


        /// <summary>
        /// One CG solve per coordinate, in parallel; a coordinate that is off in solveAxis keeps its start values. false: not converged,
        /// result (by vertex id) is not written. initializeFirst is called if there was no Initialize() yet.
        /// A coordinate for which CG needs too many steps is solved directly.
        /// </summary>
        public bool SolveMultipleCG(Action initializeFirst, Vector3d[] result, bool[] solveAxis)
        {
            prepare(initializeFirst);
            double[][] X = BufferUtil.InitNxM(3, N, P);

            Action<double[], double[]> multiply = (x, b) => {
                PackedM.Multiply_Parallel(x, b);
                BufferUtil.MultiplyAdd(b, WeightsM.D, x);
            };
            var left = new List<int>();
            for (int k = 0; k < 3; ++k)
                if (solveAxis[k])
                    left.Add(k);

            // (again without the estimate where the direct solve refuses: CG may still get there)
            foreach (bool estimate in new[] { true, false }) {
                SparseSymmetricCG[] solvers = left.ConvertAll((k) => {
                    return new SparseSymmetricCG() { B = B[k], X = X[k], MultiplyF = multiply,
                                                     PreconditionMultiplyF = Preconditioner.Multiply, UseXAsInitialGuess = true,
                                                     StepEstimate = estimate ? step_estimate() : null };
                }).ToArray();

                // (not Solve(): with large constraint weights its test accepts wrong positions of the free vertices)
                bool[] ok = new bool[solvers.Length];
                gParallel.ForEach(Interval1i.Range(solvers.Length), (j) => { ok[j] = solvers[j].SolvePreconditioned(); });

                var open = new List<int>();         // (indices into left)
                for (int j = 0; j < ok.Length; ++j) {
                    if (ok[j])
                        continue;
                    if (solvers[j].Iterations < solvers[j].MaxIterations && solvers[j].StoppedByEstimate == false)
                        return false;       // (not finite)
                    open.Add(j);
                    Array.Copy(P[left[j]], X[left[j]], N);
                }
                // (each coordinate on its own: the direct solve can refuse one and solve another)
                if (estimate && open.Count > 0)
                    solve_directly((direct) => { open.RemoveAll((j) => { return direct.Solve(B[left[j]], X[left[j]]); }); });
                if (open.Count == 0)
                    break;
                if (open.Exists((j) => { return solvers[j].StoppedByEstimate == false; }))
                    return false;
                left = open.ConvertAll((j) => { return left[j]; });
            }

            write_result(X, result);
            return true;
        }


        /// <summary> as <see cref="SolveMultipleCG"/> for all three coordinates, with one CG solver for them (faster for many vertices) </summary>
        public bool SolveMultipleRHS(Action initializeFirst, Vector3d[] result)
        {
            prepare(initializeFirst);
            double[][] X = BufferUtil.InitNxM(3, N, P);

            foreach (bool estimate in new[] { true, false }) {
                var solver = new SparseSymmetricCGMultipleRHS() {
                    B = B, X = X, UseXAsInitialGuess = true,
                    MultiplyF = (xt, bt) => {
                        PackedM.Multiply_Parallel_3(xt, bt);
                        gParallel.ForEach(Interval1i.Range(3), (k) => { BufferUtil.MultiplyAdd(bt[k], WeightsM.D, xt[k]); });
                    },
                    PreconditionMultiplyF = (xt, bt) => {
                        gParallel.ForEach(Interval1i.Range(3), (k) => { Preconditioner.Multiply(xt[k], bt[k]); });
                    }
                };
                if (estimate)
                    solver.StepEstimates = new[] { step_estimate(), step_estimate(), step_estimate() };
                if (solver.SolvePreconditioned())
                    break;
                if (solver.Iterations < solver.MaxIterations && solver.StoppedByEstimate == false)
                    return false;       // (not finite)
                for (int k = 0; k < 3; ++k)
                    Array.Copy(P[k], X[k], N);
                bool solved = false;
                if (estimate)
                    solve_directly((direct) => { solved = direct.Solve(B, X); });
                if (solved)
                    break;
                // (again without the estimate: CG may still get there)
                if (solver.StoppedByEstimate == false)
                    return false;
            }

            write_result(X, result);
            return true;
        }


        void write_result(double[][] X, Vector3d[] result)
        {
            for (int i = 0; i < N; ++i)
                result[vertex_of_row[i]] = new Vector3d(X[0][i], X[1][i], X[2][i]) + origin[i];

            if (have_post_fixed) {
                foreach (var constraint in constraints)
                    if (constraint.Value.PostFix && row_of_vertex[constraint.Key] >= 0)
                        result[constraint.Key] = constraint.Value.Position;
            }
        }
    }
}
