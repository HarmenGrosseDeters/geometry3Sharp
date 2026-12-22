using System.Buffers.Binary;
using System.Globalization;
using g3;
using PrintPrep.Core.Pipeline;

namespace PrintPrep.Core.Checks;

/// <summary>What the reader made of a file, beside a count of the file's own faces that does not use the reader.</summary>
/// <param name="Meshes">Meshes with triangles that the reader returned (an ASCII STL gives one per solid).</param>
/// <param name="FirstMeshTriangles">Triangles of the first of them: all that <c>StandardMeshReader.ReadMesh</c> returns.</param>
/// <param name="FileFaces">Triangles written in the file; -1 if they were not counted (OFF, PLY, a file without a face that this count can read).</param>
/// <param name="FileFacesDistinct">The same without repeated faces (same corners, same orientation) and faces with two equal corners.</param>
/// <param name="FileArea">Area of the distinct faces.</param>
public sealed record ReadCheckRow(
    string ModelId, string Error, int Meshes, int FirstMeshTriangles, int Triangles, double Area,
    int FileSolids, int FileFaces, int FileFacesDistinct, double FileArea);

/// <summary>Did the pipeline get every face of a file? (#3248)</summary>
public static class ReadCheck
{
    public static ReadCheckRow Run(string modelId, string path)
    {
        LoadResult load = RepairPipeline.LoadMesh(path);
        double area = load.Mesh == null ? 0 : load.Mesh.TriangleIndices().Sum(load.Mesh.GetTriArea);
        int solids = 0;
        List<Vector3d>? corners = null;
        try
        {
            (solids, corners) = Path.GetExtension(path).ToLowerInvariant() switch
            {
                ".stl" => StlCorners(path),
                ".obj" => (1, ObjCorners(path)),
                _ => (0, null)
            };
        }
        catch (IOException) { }
        if (corners is { Count: 0 }) corners = null;   // eg a binary STL with bytes after its faces: not counted, not "no faces"
        int distinct = -1;
        double fileArea = 0;
        if (corners != null)
        {
            var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            for (int i = 0; i + 2 < corners.Count; i += 3)
            {
                Vector3d a = corners[i], b = corners[i + 1], c = corners[i + 2];
                if (a == b || b == c || a == c || !seen.Add(SmallestFirst(a, b, c))) continue;
                fileArea += MathUtil.Area(a, b, c);
            }
            distinct = seen.Count;
        }
        return new ReadCheckRow(modelId, load.Error, load.Meshes, load.FirstMeshTriangles, load.InputTriangles, area,
            solids, corners == null ? -1 : corners.Count / 3, distinct, fileArea);
    }

    private static (Vector3d, Vector3d, Vector3d) SmallestFirst(Vector3d a, Vector3d b, Vector3d c)
    {
        if (a.CompareTo(b) < 0 && a.CompareTo(c) < 0) return (a, b, c);
        return b.CompareTo(c) < 0 ? (b, c, a) : (c, a, b);
    }

    // solids with at least one face, and the corners of all faces; binary if the length fits the declared count exactly
    private static (int, List<Vector3d>) StlCorners(string path)
    {
        var corners = new List<Vector3d>();
        using (FileStream f = File.OpenRead(path))
        {
            var head = new byte[84];
            if (f.ReadAtLeast(head, 84, false) == 84 && f.Length == 84 + 50L * BinaryPrimitives.ReadUInt32LittleEndian(head.AsSpan(80)))
            {
                using var buffered = new BufferedStream(f, 1 << 20);
                var t = new byte[50];
                while (buffered.ReadAtLeast(t, 50, false) == 50)
                    for (int k = 12; k < 48; k += 12)
                        corners.Add(new Vector3d(Single(t, k), Single(t, k + 4), Single(t, k + 8)));
                return (corners.Count > 0 ? 1 : 0, corners);
            }
        }
        int solids = 0;
        bool newSolid = true;
        foreach (string line in File.ReadLines(path))
        {
            string[] w = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (w.Length == 0) continue;
            if (w[0].Equals("solid", StringComparison.OrdinalIgnoreCase)) newSolid = true;
            if (w.Length < 4 || !w[0].Equals("vertex", StringComparison.OrdinalIgnoreCase)) continue;
            if (newSolid) { solids++; newSolid = false; }
            corners.Add(Point(w));
        }
        return (solids, corners);
    }

    private static List<Vector3d> ObjCorners(string path)
    {
        var points = new List<Vector3d>();
        var corners = new List<Vector3d>();
        foreach (string line in File.ReadLines(path))
        {
            string[] w = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (w.Length >= 4 && w[0] == "v") points.Add(Point(w));
            if (w.Length < 4 || w[0] != "f") continue;
            Vector3d[] p = w.Skip(1).Select(s => int.TryParse(s.Split('/')[0], out int i) ? (i < 0 ? points.Count + i : i - 1) : -1)
                .Where(i => i >= 0 && i < points.Count).Select(i => points[i]).ToArray();
            for (int k = 2; k < p.Length; k++) { corners.Add(p[0]); corners.Add(p[k - 1]); corners.Add(p[k]); }
        }
        return corners;
    }

    private static float Single(byte[] b, int at) => BinaryPrimitives.ReadSingleLittleEndian(b.AsSpan(at));

    private static Vector3d Point(string[] w)
    {
        static double D(string s) => double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double d) ? d : double.NaN;
        return new Vector3d(D(w[1]), D(w[2]), D(w[3]));
    }
}
