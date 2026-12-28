using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace TetRealData
{
    /// <summary> the tets of another program (fTetWild, a black box): the input as a text file for it, and its result under the same judge and second check </summary>
    public static class Outside
    {
        static string R(double x) { return x.ToString("R", System.Globalization.CultureInfo.InvariantCulture); }
        public static void Write(string file, string to)
        {
            DMesh3 m = StandardMeshReader.ReadMergedMesh(file); new MergeCoincidentEdges(m).Apply(); m = new DMesh3(m, true);
            using (var w = new StreamWriter(to)) {
                w.WriteLine(m.VertexCount + " " + m.TriangleCount); foreach (Vector3d p in m.Vertices()) w.WriteLine(R(p.x) + " " + R(p.y) + " " + R(p.z)); foreach (Index3i t in m.Triangles()) w.WriteLine(t.a + " " + t.b + " " + t.c);
            }
        }
        public static TetMesh3 Read(string file)
        {
            var c = System.Globalization.CultureInfo.InvariantCulture; string[] l = File.ReadAllLines(file); int[] n = l[0].Split(' ').Select(int.Parse).ToArray(); var r = new TetMesh3();
            for (int i = 0; i < n[0]; ++i) { double[] p = l[1 + i].Split(' ').Select(x => double.Parse(x, c)).ToArray(); r.Vertices.Add(new Vector3d(p[0], p[1], p[2])); }
            var tets = new List<Index4i>(); for (int i = 0; i < n[1]; ++i) { int[] t = l[1 + n[0] + i].Split(' ').Select(int.Parse).ToArray(); tets.Add(new Index4i(t[0], t[1], t[2], t[3])); }
            return Finish(r, tets);
        }
        // the library's orientation (the majority decides, a tet that is turned over stays one and is refused by the judge), and the facets without a partner as the border
        internal static TetMesh3 Finish(TetMesh3 r, List<Index4i> tets)
        {
            int turned = tets.Count(q => ExactPredicates.Orient3d(r.Vertices[q.a], r.Vertices[q.b], r.Vertices[q.c], r.Vertices[q.d]) < 0); bool turn = 2 * turned > tets.Count;
            foreach (Index4i q in tets) r.Tets.Add(turn ? new Index4i(q.b, q.a, q.c, q.d) : q);
            var faces = new HashSet<(int, int, int)>(); (int, int, int) first(int a, int b, int c) => a <= b && a <= c ? (a, b, c) : b <= a && b <= c ? (b, c, a) : (c, a, b);
            foreach (Index4i q in r.Tets) for (int i = 0; i < 4; ++i) faces.Add(first(q[Delaunay3.FacetIndices[i, 0]], q[Delaunay3.FacetIndices[i, 1]], q[Delaunay3.FacetIndices[i, 2]]));
            foreach (Index4i q in r.Tets) for (int i = 0; i < 4; ++i) { var f = first(q[Delaunay3.FacetIndices[i, 0]], q[Delaunay3.FacetIndices[i, 1]], q[Delaunay3.FacetIndices[i, 2]]); if (!faces.Contains(first(f.Item1, f.Item3, f.Item2))) r.BoundaryTriangles.Add(new Index3i(f.Item1, f.Item2, f.Item3)); }
            return r;
        }
        // info: "<seconds> <peak memory in MB>"
        public static void Judged(string tets, string input, string info)
        {
            string id = Path.GetFileNameWithoutExtension(input), arm = "ftetwild"; DMesh3 mesh = StandardMeshReader.ReadMergedMesh(input); TetMesh3 r = Read(tets); string s = info.Split(' ')[0];
            Console.WriteLine($"{id} | {arm} | {s} s | {Judge.Line(r, mesh, out _)} | ");
            Console.WriteLine($"{id} | {arm} | more | {Program.More(r, mesh)}, peak {info.Split(' ')[1]} MB");
            Console.WriteLine($"{id} | {arm} | sides | {SideCheck.Run(r, SideCheck.Oriented(mesh)).Line()} | - | bits {Judge.Hash(r)}");
        }
    }
}
