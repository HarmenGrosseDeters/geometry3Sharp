// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using g3;

namespace gs
{
    // MeshMiteredOffset, the exact solid of a refused run used again by a further run of the same Compute (#1806).
    public partial class MeshMiteredOffset
    {
        // Some further runs of Compute (small offset, thin slivers, conflict search) change only the rounding of the booleans, not their exact result, which takes most of the time. A run
        // that a further one may follow keeps its booleans; a boolean with the same operands, compared bit for bit, is rounded again instead of computed again. The comparison decides, not
        // the kind of run: a run that changes the operands after all (eg the rounded self-union of an overlapping input) computes them
        internal readonly struct KeptBoolean
        {
            public readonly ExactMeshBoolean Boolean;
            // what the core of the boolean is made of besides its operands (use_core)
            public readonly DMesh3 WorkMesh;
            public readonly double Distance;
            public readonly bool NeedleRun;

            public KeptBoolean(ExactMeshBoolean boolean, DMesh3 workMesh, double distance, bool needleRun)
            {
                Boolean = boolean;
                WorkMesh = workMesh;
                Distance = distance;
                NeedleRun = needleRun;
            }
        }
        internal readonly List<KeptBoolean> keptBooleans = new List<KeptBoolean>();

        /// <summary> (tests) every run computes its booleans, as before #1806 </summary>
        internal bool NoExactReuseForTests;
        /// <summary> the number of booleans of the last Compute that a further run rounded again instead of computing them </summary>
        internal int ReusedExactSolids;

        // op.Compute(), or the same from the exact result that an earlier run kept
        internal bool run_boolean(ExactMeshBoolean op, DMesh3 workMesh, double dWork)
        {
            // (the snapshot of ArrangementProvenanceHook reads the arrangement, which is not kept)
            if (NoExactReuseForTests || !SafeRounding || ArrangementProvenanceHook != null)
                return op.Compute();
            foreach (KeptBoolean k in keptBooleans) {
                if (k.Distance != dWork || !k.Boolean.SameBeforeRounding(op) || !ExactMeshBoolean.same_bits(k.WorkMesh, workMesh))
                    continue;
                ReusedExactSolids++;
                return op.ComputeFrom(k.Boolean);
            }
            // (no run with the same operands follows the last one, nor those with the tip cuts farther out)
            op.KeepExactResult = !conflictRun && sheetTipFactor == 1;
            bool ok = op.Compute();
            if (op.HasExactResult)
                keptBooleans.Add(new KeptBoolean(op, workMesh, dWork, needleRun));
            return ok;
        }

        // at the start of a further run: of the kept booleans only the operands and the exact results are needed from here on
        void release_kept_arrangements()
        {
            foreach (KeptBoolean k in keptBooleans)
                k.Boolean.ReleaseArrangement();
        }
    }
}
