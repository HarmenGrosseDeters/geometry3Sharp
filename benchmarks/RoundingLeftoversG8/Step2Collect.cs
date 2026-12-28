using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;

namespace RoundingLeftoversG8
{
    /// <summary>Step 2 of the real-leftover study (#3913): the booleans of one model, one row each (no geometry in the rows).</summary>
    public static class Step2Collect
    {
        /// <summary>collect --thingi-dir d --id a --with b [--tight]: the self-union, three booleans with a turned copy and three with another model, at the
        /// default bound; --tight runs them again with the bound 1e-8.</summary>
        public static int Run(string[] args)
        {
            string dir = null, id = null, with = null; bool tight = false;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--id") id = args[++i];
                else if (args[i] == "--with") with = args[++i];
                else if (args[i] == "--tight") tight = true;
            }
            foreach (CaseSpec spec in Specs(id, with, tight)) {
                RunOutcome o;
                try { o = Generators.Execute(spec, thingiDir: dir); }
                catch (Exception e) { o = new RunOutcome { Note = "exception " + e.GetType().Name }; }
                Console.WriteLine("ROW " + Row(spec, o));
                Console.Out.Flush();
            }
            return 0;
        }

        public static IEnumerable<CaseSpec> Specs(string id, string with, bool tight)
        {
            foreach (string bound in tight ? new[] { "", ":1e-8" } : new[] { "" }) {
                string tag = bound == "" ? "" : "_tight";
                yield return New("self" + tag, "thingi_self", $"{id}:Union{bound}");
                foreach (string op in new[] { "Union", "Intersection", "Difference" })
                    yield return New("rot" + op[0] + tag, "thingi_rot", $"{id}:{op}{bound}");
                if (with != null)
                    foreach (string op in new[] { "Union", "Intersection", "Difference" })
                        yield return New("pair" + op[0] + tag, "thingi_pair", $"{id},{with}:{op}{bound}");
            }
            CaseSpec New(string kind, string family, string prm) => new CaseSpec { Id = id + "_" + kind, Source = "real", Family = family, Params = prm };
        }

        public static string Row(CaseSpec spec, RunOutcome o)
        {
            MeshRoundingRepair r = o.Repair;
            string state = r == null ? "none" : o.IsClean ? "clean" : o.HasGeometricDefect ? "leftover" : "marked";
            return string.Join("\t", new object[] { spec.Id, spec.Family, spec.Params, state, o.Intersections, o.Degenerate, o.FalseContacts, o.CrossedContacts, o.RemovedResolvable, o.ScaleDisparity,
                o.EvalLimitReached ? 1 : 0, r == null ? 0 : r.Mesh.IsClosed() ? 1 : 0, o.FullTriangles, o.BooleanWithRepairMs.ToString("F0", CultureInfo.InvariantCulture), (o.Note ?? "").Replace('\t', ' ').Replace('\n', ' ') });
        }
    }
}
