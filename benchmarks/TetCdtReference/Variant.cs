using System;

namespace TetCdtReference
{
    /// <summary>The acceptance rule of segment recovery for the Steiner-count study (issue 2736, comment "Steiner-count study of segment recovery"). One switch for the whole run;
    /// the default is a constant of the commit, `G3_VARIANT` overrides it (local use). Every `mesh` row carries the variant.
    /// v0: Gabriel or an edge in both insertion orders (shell rule), v1: Gabriel or an edge in the forward order only, v2: Gabriel only, v3: as v0 with the midpoint rule only.</summary>
    static class Variant
    {
        public const string Default = "v1";
        public static string Current = Default;

        public static void Apply(string v)
        {
            Current = v;
            Recovery.SingleOrder = false; Recovery.GabrielOnly = false; Recovery.Mutation = Mutant.None;
            switch (v)
            {
                case "v0": break;
                case "v1": Recovery.SingleOrder = true; break;
                case "v2": Recovery.GabrielOnly = true; break;
                case "v3": Recovery.Mutation = Mutant.NoShell; break;
                default: throw new ArgumentException("unknown variant " + v);
            }
        }
    }
}
