using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR7
{
    // Bug hunt wave R7 (issue #3930): results that the documentation neither promises nor allows. Not for master before a decision.
    public class OpenContractTests
    {
        // path graph 0-1-...-(n-1) with unit edges
        static DijkstraGraphDistance PathGraph(int n, bool sparse)
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < n);
            return new DijkstraGraphDistance(n, sparse, id => true, (a, b) => 1.0f, nbrs);
        }

        static PackedSparseMatrix Matrix(int rows, int cols, bool symmetric, params double[] v)
        {
            var m = new DenseMatrix(rows, cols);
            m.Set(v);
            PackedSparseMatrix p = PackedSparseMatrix.FromDense(m, symmetric);
            p.Sort();
            return p;
        }

        // MaxDistance: "Get the maximum distance encountered during the Compute()". By hand on the path 0..3 with the seeds 0 and 3:
        // the distances are 0,1,1,0, so the maximum of the complete computation is 1.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MaxDistance_AfterACompleteCompute_IsTheLargestDistance(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(1.5f);
            dj.AddSeed(3, 0f);
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(i => dj.GetDistance(i)).ToArray());
            Assert.Equal(1f, dj.MaxDistance);
        }

        // "Compute dot product of this.row[r] and M.col[c], where the column is stored as MTranspose.row[c]".
        // By hand: [3 4] times the 2 x 2 identity is [3 4]; the product is defined (1 x 2 times 2 x 2).
        [Fact]
        public void DotRowColumn_OneByTwoTimesTwoByTwo()
        {
            PackedSparseMatrix a = Matrix(1, 2, false, 3, 4), mt = Matrix(2, 2, false, 1, 0, 0, 1);
            Assert.Equal(3.0, a.DotRowColumn(0, 0, mt));
            Assert.Equal(4.0, a.DotRowColumn(0, 1, mt));
        }

        // Square: "code below computes this*this^T, which is only this*this for symmetric matrices", so the result is this*this.
        // The expected value is the product of the entries that the indexer returns, so a setter that also writes [1,0] passes too.
        [Fact]
        public void Square_AfterOneEntryOfASymmetricMatrixWasSet()
        {
            PackedSparseMatrix m = Matrix(2, 2, true, 1, 2, 2, 1);
            m[0, 1] = 5;
            PackedSparseMatrix sq = m.Square();
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 2; ++j)
                    Assert.Equal(m[i, 0] * m[0, j] + m[i, 1] * m[1, j], sq[i, j]);
        }

        // M * e0 is column 0 of M, whatever a repeated entry is taken to mean: so Multiply, the indexer and the products with a
        // column must agree on M[0,0].
        [Fact]
        public void RepeatedEntry_IndexerMultiplyAndColumnProductAgree()
        {
            var entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry() { r = 0, c = 0, value = 1 });
            entries.Add(new matrix_entry() { r = 0, c = 0, value = 2 });
            var m = new PackedSparseMatrix(entries, 1, 1, false);
            var column = new double[1];
            m.Multiply(new double[] { 1 }, column);
            Assert.Equal(column[0], m[0, 0]);
            Assert.Equal(column[0], m.DotColumnVector(0, new double[] { 1 }));
        }

        // SolveLog: "Returns false (logX undefined) if the factor has a positive off-diagonal entry, ie A is not an M-matrix."
        // By hand: A = [[2,1,0],[1,2,0],[0,0,1]] has the entry 1/sqrt(2) > 0 in its factor in either order of the unknowns 0 and 1.
        [Fact]
        public void SolveLog_NotAnMMatrix_IsRefusedForEveryRightHandSide()
        {
            const double Zero = double.NegativeInfinity;      // (the logarithm of 0)
            var c = new SparseCholesky(3);
            c.Add(0, 0, 2); c.Add(1, 1, 2); c.Add(1, 0, 1); c.Add(2, 2, 1);
            Assert.True(c.Factorize(), c.Error);
            var logX = new double[3];
            Assert.False(c.SolveLog(new double[] { 0, Zero, Zero }, logX));
            Assert.False(c.SolveLog(new double[] { Zero, Zero, 0 }, logX));
        }

        // "A small DPLL solver for CNF with "exactly one" variable groups"; "Returns Satisfiable (model: one entry per variable),
        // Unsatisfiable". Exactly one of 1 and 2, and (not 1 or 3 or 4): a model must satisfy every clause, eg 1 and 3 true.
        // Second: the four clauses over 1 and 2 exclude all four assignments.
        [Fact]
        public void GroupSat_VariablesOutsideTheGroups()
        {
            var clauses = new List<int[]> { new[] { 1, 2 }, new[] { -1, -2 }, new[] { -1, 3, 4 } };
            var sat = new GroupSatSolver(4);
            foreach (int[] c in clauses) sat.AddClause((int[])c.Clone());
            bool[] model;
            Assert.Equal(GroupSatSolver.Satisfiable, sat.Solve(new[] { new[] { 1, 2 } }, out model));
            int broken = clauses.Count(c => !c.Any(l => l > 0 ? model[l - 1] : !model[-l - 1]));

            var unsat = new GroupSatSolver(2);
            unsat.AddClause(1, 2); unsat.AddClause(-1, 2); unsat.AddClause(1, -2); unsat.AddClause(-1, -2);
            Assert.Equal("0 " + GroupSatSolver.Unsatisfiable, broken + " " + unsat.Solve(new int[0][], out model));
        }
    }
}
