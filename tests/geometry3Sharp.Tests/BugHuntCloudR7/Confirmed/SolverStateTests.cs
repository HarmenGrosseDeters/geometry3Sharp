using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR7
{
    // Red tests of bug hunt wave R7 (issue #3930): solvers/SparseCholesky.cs, solvers/GroupSatSolver.cs. Not for master before a fix.
    public class SolverStateTests
    {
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

        // MaxFactorValues (internal): "Factorize() returns false, before allocating the factor, when it would hold more values than
        // this". The full 2 x 2 matrix is one block of 4 values: too many for the limit 3, not for the limit 4.
        [Fact]
        public void MaxFactorValues_ChangedBetweenTwoCalls_HoldsForTheSecondCall()
        {
            var c = new SparseCholesky(2) { MaxFactorValues = 3 };
            c.Add(0, 0, 4); c.Add(1, 1, 4); c.Add(1, 0, 1);
            Assert.False(c.Factorize());
            Assert.True(c.FactorTooLarge);
            c.MaxFactorValues = 4;
            Assert.True(c.Factorize(), c.Error);
            c.MaxFactorValues = 3;
            Assert.False(c.Factorize());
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
