using System;

namespace TetCdtReference
{
    static class Program
    {
        static int Main(string[] args)
        {
            if (args.Length > 0 && args[0] == "selftest") { if (args.Length > 1) Recovery.Cap = int.Parse(args[1]); return SelfTest.Run(); }
            if (args.Length > 0 && args[0] == "facets") { Recovery.Cap = args.Length > 1 ? int.Parse(args[1]) : 150; Recovery.Trace = Environment.GetEnvironmentVariable("TRACE") != null; return FacetTests.Run(args.Length > 2 ? args[2] : null) == 0 ? 0 : 1; }
            if (args.Length > 2 && args[0] == "facetstats") { FacetTests.Stats(int.Parse(args[1]), int.Parse(args[2]), args.Length > 3 ? int.Parse(args[3]) : 0); return 0; }
            if (args.Length > 1 && args[0] == "case")
            {
                var rnd = new Random(2026); int want = int.Parse(args[1]);
                System.Collections.Generic.List<Pt> pp = null; System.Collections.Generic.List<(int, int)> ss = null;
                for (int c = 0; c <= want; c++) (pp, ss) = SelfTest.RandomCasePublic(rnd);
                for (int i = 0; i < pp.Count; i++) Console.WriteLine("p" + i + " " + pp[i]);
                Console.WriteLine("segs " + string.Join(" ", ss));
                Recovery.Trace = true; Recovery.Cap = 25;
                try { Recovery.Run(pp, ss); } catch (NotTerminated) { Console.WriteLine("cap"); }
                return 0;
            }
            if (args.Length > 0 && args[0] == "probe")
            {
                var tp = new System.Collections.Generic.List<Pt> { Pt.Int(0, 0, 0), Pt.Int(100, 0, 0), Pt.Int(70, 10, 0), Pt.Int(0, 0, 50), Pt.Int(40, 40, 40) };
                var ts = new System.Collections.Generic.List<(int, int)> { (0, 1), (0, 2) };
                var sw = System.Diagnostics.Stopwatch.StartNew();
                Recovery.Cap = int.Parse(args[1]); Recovery.GabrielOnly = args.Length > 2; if (args.Length > 3) Recovery.Mutation = Mutant.NoShell;
                try { var r = Recovery.Run(tp, ts); Console.WriteLine("steiner " + r.Steiner + " in " + sw.ElapsedMilliseconds + " ms"); }
                catch (NotTerminated) { Console.WriteLine("cap " + Recovery.Cap + " reached in " + sw.ElapsedMilliseconds + " ms"); }
                return 0;
            }
            Console.Error.WriteLine("usage: TetCdtReference selftest | facets [cap] [section]   (milestones 1 and 2: segment and facet recovery on constructed inputs; docs/design/TET_CDT_DESIGN.md section 9)");
            return 2;
        }
    }
}
