using System.Linq;
using System;

namespace TetCdtReference
{
    static class Program
    {
        static int Main(string[] args)
        {
            if (args.Length > 2 && args[0] == "mesh") return MeshRun.Run(args);
            if (args.Length > 0 && args[0] == "fliptests") return FlatFlipTests.Run() == 0 ? 0 : 1;
            if (args.Length > 0 && args[0] == "dttests") return Dt3Tests.Run() == 0 ? 0 : 1;
            if (args.Length > 0 && args[0] == "meshheader") { Console.WriteLine(MeshRun.Header); return 0; }
            if (args.Length > 0 && args[0] == "selftest") { if (args.Length > 1) Recovery.Cap = int.Parse(args[1]); return SelfTest.Run(); }
            if (args.Length > 0 && args[0] == "facets") { if (Environment.GetEnvironmentVariable("REGCOUNT") != null) FacetTests.RegisteredCount = int.Parse(Environment.GetEnvironmentVariable("REGCOUNT")); Recovery.Cap = args.Length > 1 ? int.Parse(args[1]) : 150; Recovery.Trace = Environment.GetEnvironmentVariable("TRACE") != null; return FacetTests.Run(args.Length > 2 ? args[2] : null) == 0 ? 0 : 1; }
            if (args.Length > 2 && args[0] == "facetstats") { FacetTests.Stats(int.Parse(args[1]), int.Parse(args[2]), args.Length > 3 ? int.Parse(args[3]) : 0); return 0; }
            if (args.Length > 2 && args[0] == "plcstats") { FacetTests.PlcStats(int.Parse(args[1]), int.Parse(args[2]), args.Length > 3 ? int.Parse(args[3]) : 0); return 0; }
            if (args.Length > 0 && args[0] == "cavity")
            {
                var cases = new (string, System.Collections.Generic.List<Pt>, System.Collections.Generic.List<(int, int)>, System.Collections.Generic.List<(int, int, int)>)[] {
                    ("corner", FacetTests.PiercedCorner().Item1, FacetTests.PiercedCorner().Item2, FacetTests.PiercedCorner().Item3),
                    ("acute", FacetTests.PiercedAcute().Item1, FacetTests.PiercedAcute().Item2, FacetTests.PiercedAcute().Item3),
                    ("right", FacetTests.PiercedRight().Item1, FacetTests.PiercedRight().Item2, FacetTests.PiercedRight().Item3),
                    ("five", FacetTests.Five().Item1, FacetTests.Five().Item2, FacetTests.Five().Item3) };
                Cavity.Trace = true;
                foreach (var (name, p, s, t) in cases)
                {
                    var seg = Recovery.Run(p, s);
                    var cr = Cavity.Run(seg.Points, t, s);
                    var bad = Cavity.Verify(seg.Points, t, seg.Chains, cr);
                    Console.WriteLine(name + ": segment steiner " + seg.Steiner + " recovered " + cr.Recovered + " present " + cr.Present + " failed " + cr.Failed.Count + " verify " + (bad.Count == 0 ? "ok" : string.Join("; ", bad)));
                }
                return 0;
            }
            if (args.Length > 0 && args[0] == "cavitytests") { Recovery.Cap = 40; return CavityTests.Run() == 0 ? 0 : 1; }
            if (args.Length > 1 && args[0] == "cavitystats")
            {
                int n = int.Parse(args[1]); var rnd = new Random(2026); int ok = 0, present = 0, failedFill = 0, badVerify = 0, capped = 0, recoveredAny = 0;
                var sw = System.Diagnostics.Stopwatch.StartNew();
                for (int c = 0; c < n; c++)
                {
                    var (p, s, t) = FacetTests.RandomPlc(rnd);
                    try
                    {
                        Recovery.Cap = 40;
                        var seg = Recovery.Run(p, s);
                        var cr = Cavity.Run(seg.Points, t, s);
                        var bad = Cavity.Verify(seg.Points, t, seg.Chains, cr);
                        if (cr.Failed.Count > 0) { failedFill++; Console.WriteLine("case " + c + " failed facets " + cr.Failed.Count + " of " + t.Count + ": " + string.Join(" | ", cr.FailReasons)); }
                        else if (bad.Count > 0) { badVerify++; Console.WriteLine("case " + c + " VERIFY " + bad[0]); }
                        else { ok++; if (cr.Recovered > 0) recoveredAny++; else present++; }
                    }
                    catch (NotTerminated) { capped++; Console.WriteLine("case " + c + " segment recovery capped"); }
                }
                Console.WriteLine("n " + n + " ok " + ok + " (facets present already " + present + ", recovered by cavity " + recoveredAny + ") failed " + failedFill + " verify-fail " + badVerify + " segment-capped " + capped + " ms " + sw.ElapsedMilliseconds);
                return 0;
            }
            if (args.Length > 0 && args[0] == "five")
            {
                var f5 = FacetTests.Five();
                Recovery.Trace = true;
                var rr = Facets.Run(f5.Item1, f5.Item2, f5.Item3); Console.WriteLine("steiner " + rr.Steiner + " " + string.Join(" ", rr.Points.Skip(rr.InputCount)) + " actions " + rr.Actions);
                var s0 = Recovery.Run(f5.Item1, f5.Item2); Console.WriteLine("segments only " + s0.Steiner + " verify-fails " + Facets.VerifyFails(f5.Item1, f5.Item2, f5.Item3, s0.Points, s0.Chains, s0.InputCount));
                return 0;
            }
            if (args.Length > 1 && args[0] == "plccase")
            {
                var rnd = new Random(2026); System.Collections.Generic.List<Pt> pp = null; System.Collections.Generic.List<(int, int)> ss = null; System.Collections.Generic.List<(int, int, int)> tt = null;
                for (int c = 0; c <= int.Parse(args[1]); c++) (pp, ss, tt) = FacetTests.RandomPlc(rnd);
                for (int i = 0; i < pp.Count; i++) Console.WriteLine("p" + i + " " + pp[i]);
                Console.WriteLine("segs " + string.Join(" ", ss) + " tris " + string.Join(" ", tt));
                Recovery.Trace = true; Recovery.Cap = args.Length > 2 ? int.Parse(args[2]) : 25;
                try { if (args.Length > 3) { var r0 = Recovery.Run(pp, ss); Console.WriteLine("segments only: steiner " + r0.Steiner); } else { var r = Facets.Run(pp, ss, tt); Console.WriteLine("steiner " + r.Steiner); } } catch (Exception e) { Console.WriteLine(e.GetType().Name + " " + e.Message); }
                return 0;
            }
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
            Console.Error.WriteLine("usage: TetCdtReference selftest | facets [cap] [section]   (milestones 1 and 2: segment and facet recovery on constructed inputs; docs/internal/design/TET_CDT_DESIGN.md section 9)");
            return 2;
        }
    }
}
