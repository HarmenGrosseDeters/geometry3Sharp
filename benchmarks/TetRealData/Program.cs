using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;

namespace TetRealData
{
    /// <summary> judge &lt;library | finished | default&gt; &lt;files&gt; [-sides]: a method on real models, with the judge and with -sides also the second check. facts &lt;file&gt; &lt;out.g3mesh&gt; &lt;id&gt;. judge-faults: the judges on planted faults </summary>
    public static class Program
    {
        public static int Main(string[] args)
        {
            var names = args.Where(a => a[0] != '-').Skip(1).ToList();
            if (args.Length == 1 && args[0] == "judge-faults") return JudgeFaults.Run() == 0 ? 0 : 1;
            if (names.Count == 3 && args[0] == "facts") { InputFacts.Run(names[0], names[1], names[2]); return 0; }
            if (names.Count == 1 && args[0] == "outside-faults") return JudgeFaults.RunOutside(names[0]) == 0 ? 0 : 1;
            if (names.Count >= 2 && args[0] == "faces") { Outside.Write(names[0], names[1]); return 0; }
            if (names.Count == 3 && args[0] == "outside") { Outside.Judged(names[0], names[1], names[2]); return 0; }
            if (names.Count < 2 || args[0] != "judge") { Console.WriteLine("judge <library | finished | default> <files> [-sides] | facts <file> <out.g3mesh> <id> | judge-faults"); return 2; }
            string arm = names[0];
            foreach (string name in names.Skip(1)) {
                string id = Path.GetFileNameWithoutExtension(name); DMesh3 mesh = StandardMeshReader.ReadMergedMesh(name);
                Console.WriteLine($"{id} | {arm} | starts, {(Judge.IsClosed(mesh) ? "closed" : "open")}, {mesh.TriangleCount} triangles");       // (kept if the method is cut off)
                Console.WriteLine($"{id} | {arm} | numbers | {mesh.MaxVertexID - mesh.VertexCount} gaps in the numbers of the vertices");       // (with gaps the default mesher can throw, #4549)
                var sw = Stopwatch.StartNew(); TetMesh3 r = Judge.Run(arm, mesh, out string note); double s = sw.Elapsed.TotalSeconds; int tets = r == null ? 0 : r.Tets.Count; long peak = Peak();
                Console.WriteLine($"{id} | {arm} | {s:F1} s | computed, {tets} tets");       // (kept if the judge is cut off)
                Console.WriteLine($"{id} | {arm} | {s:F1} s | {Judge.Line(r, mesh, out _)} | {note}");
                if (args.Contains("-more")) Console.WriteLine($"{id} | {arm} | more | {More(r, mesh)}, peak {peak} MB");
                if (tets > 0 && args.Contains("-sides")) { sw.Restart(); Console.WriteLine($"{id} | {arm} | sides | {SideCheck.Run(r, SideCheck.Oriented(mesh)).Line()} | {sw.Elapsed.TotalSeconds:F0} s | bits {Judge.Hash(r)}"); }
            }
            return 0;
        }
        // the largest memory of this process so far
        static long Peak() { foreach (string l in File.ReadLines("/proc/self/status")) if (l.StartsWith("VmHWM:")) return long.Parse(l.Substring(6).Replace("kB", "").Trim()) / 1024; return 0; }
        // the plain difference of the volumes, what is outside the input and what of the input is missing, in % of the input's volume, by exact booleans (closed inputs)
        internal static string More(TetMesh3 r, DMesh3 mesh)
        {
            if (r == null || r.Tets.Count == 0 || !Judge.IsClosed(mesh)) return "volumes -";
            var e = new gs.TetMeshFidelity(); var sw = Stopwatch.StartNew(); if (!e.MeasureVolumesExactly(r, mesh, () => sw.Elapsed.TotalSeconds > 120) || double.IsNaN(e.VolumeError)) return "volumes -";
            // (ExcessVolume is relative to what is covered, MissingVolume to the input)
            double missing = e.MissingVolume, extra = e.ExcessVolume * (1 - missing); return System.FormattableString.Invariant($"volumes {100 * (extra - missing):F3} difference, {100 * extra:F3} outside, {100 * missing:F3} missing");
        }
    }
}
