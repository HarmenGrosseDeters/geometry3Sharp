using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary>
    /// facts &lt;file&gt; &lt;out.g3mesh&gt; &lt;id&gt;: what an input of another source (CAD exports, web models) is, before any method sees it, and the one file that every method then reads. Such files are
    /// stored in patches (a copy of the vertices per CAD face or texture seam), so equal edges are joined first: with the smallest of four distances that closes the surface, else at equal positions only.
    /// </summary>
    static class InputFacts
    {
        static readonly double[] Distances = { 0, 1e-9, 1e-7, 1e-5 };       // of the diagonal; the tolerance of the methods is 1e-3 (as benchmarks/BooleanComparison/data/abc_chained.py)
        const double Tolerance = 1e-3, NoVolume = 1e-9;

        public static void Run(string file, string to, string id)
        {
            DMesh3 given = Whole(file); if (given == null || given.TriangleCount == 0) { Console.WriteLine($"{id} | facts | no triangles"); return; }
            double size = given.GetBounds().DiagonalLength; if (!(size > 0) || !double.IsFinite(size)) { Console.WriteLine($"{id} | facts | no size"); return; }
            DMesh3 mesh = null; double used = 0;
            foreach (double d in Distances) { DMesh3 m = Joined(given, d * size); bool closed = m.IsClosed(); if (mesh == null || closed) { mesh = m; used = d; } if (closed) break; }
            if (!mesh.IsClosed()) { Console.WriteLine($"{id} | facts | open | {mesh.TriangleCount} triangles, {mesh.EdgeIndices().Count(e => mesh.IsBoundaryEdge(e))} open edges"); return; }
            var writer = new BinaryG3Writer(); using (var w = new BinaryWriter(File.Create(to))) if (writer.Write(w, new System.Collections.Generic.List<WriteMesh> { new WriteMesh(mesh) }, WriteOptions.Defaults).code != IOCode.Ok) { Console.WriteLine($"{id} | facts | not written"); return; }
            var cc = new MeshConnectedComponents(mesh); cc.FindConnectedT(); bool crosses = MeshRepairMetrics.HasSelfIntersections(mesh);
            var sw = Stopwatch.StartNew(); DMesh3 union = Judge.Union(mesh, () => sw.Elapsed.TotalSeconds > 60); string kind; double volume = double.NaN, thick = double.NaN;
            if (union == null) kind = sw.Elapsed.TotalSeconds > 60 ? "solid not known" : "no volume";
            else {
                Vector2d va = MeshMeasurements.VolumeArea(union, union.TriangleIndices(), union.GetVertex); volume = Math.Abs(va.x) / (size * size * size); thick = 2 * Math.Abs(va.x) / (va.y * size);
                kind = volume < NoVolume ? "no volume" : thick < 2 * Tolerance ? "sheet" : "solid";       // (sheet: on average thinner than twice the tolerance)
            }
            Console.WriteLine($"{id} | facts | closed | {kind} | {mesh.TriangleCount} triangles, joined at {used}, shells {cc.Count}, {(crosses ? "crosses itself" : "no crossing")}, volume {volume:E2}, thickness {thick:E2}");
        }
        // (StandardMeshReader.ReadMesh gives the first part of a file only, and a web model has one per material)
        static DMesh3 Whole(string file)
        {
            var b = new DMesh3Builder(); var reader = new StandardMeshReader { MeshBuilder = b }; if (reader.Read(file, ReadOptions.Defaults).code != IOCode.Ok || b.Meshes.Count == 0) return null;
            var all = new DMesh3(); foreach (DMesh3 m in b.Meshes) MeshEditor.Append(all, m); return all;
        }
        static DMesh3 Joined(DMesh3 given, double distance) { var m = new DMesh3(given, true); new MergeCoincidentEdges(m) { MergeDistance = distance }.Apply(); return new DMesh3(m, true); }
    }
}
