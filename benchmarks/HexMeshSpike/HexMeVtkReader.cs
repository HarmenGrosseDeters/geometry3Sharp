using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using g3;

namespace HexMeshSpike
{
    /// <summary>
    /// Minimal ASCII VTK 2.0 UNSTRUCTURED_GRID reader for HexMe (cgg-bern/hex-me-if-you-can) meshes.
    /// Extracts the closed outward boundary triangle surface from VTK_TETRA (CELL_TYPES == 10) cells.
    /// Falls back to VTK_TRIANGLE (CELL_TYPES == 5) only if no tetrahedra are present.
    /// </summary>
    public static class HexMeVtkReader
    {
        readonly struct TriKey : IEquatable<TriKey>
        {
            public readonly int A, B, C;
            public TriKey(int a, int b, int c)
            {
                if (a > b) (a, b) = (b, a);
                if (b > c) (b, c) = (c, b);
                if (a > b) (a, b) = (b, a);
                A = a; B = b; C = c;
            }
            public bool Equals(TriKey o) => A == o.A && B == o.B && C == o.C;
            public override bool Equals(object o) => o is TriKey t && Equals(t);
            public override int GetHashCode() => HashCode.Combine(A, B, C);
        }

        public static DMesh3 ReadBoundarySurface(string path, out int tetCount, out int triCellCount)
        {
            tetCount = 0;
            triCellCount = 0;

            var verts = new List<Vector3d>();
            var cells = new List<int[]>();
            var cellTypes = new List<int>();

            using var reader = new StreamReader(path);
            string line;
            var tokens = new Queue<string>();

            string NextToken()
            {
                while (tokens.Count == 0)
                {
                    line = reader.ReadLine();
                    if (line == null) return null;
                    var parts = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    for (int i = 0; i < parts.Length; i++) tokens.Enqueue(parts[i]);
                }
                return tokens.Dequeue();
            }

            while (true)
            {
                string tok = NextToken();
                if (tok == null) break;

                if (tok.Equals("POINTS", StringComparison.OrdinalIgnoreCase))
                {
                    int n = int.Parse(NextToken(), CultureInfo.InvariantCulture);
                    _ = NextToken(); // data type (float/double)
                    verts.Capacity = Math.Max(verts.Capacity, n);
                    for (int i = 0; i < n; i++)
                    {
                        double x = double.Parse(NextToken(), CultureInfo.InvariantCulture);
                        double y = double.Parse(NextToken(), CultureInfo.InvariantCulture);
                        double z = double.Parse(NextToken(), CultureInfo.InvariantCulture);
                        verts.Add(new Vector3d(x, y, z));
                    }
                }
                else if (tok.Equals("CELLS", StringComparison.OrdinalIgnoreCase))
                {
                    int nCells = int.Parse(NextToken(), CultureInfo.InvariantCulture);
                    _ = int.Parse(NextToken(), CultureInfo.InvariantCulture); // total size
                    cells.Capacity = Math.Max(cells.Capacity, nCells);
                    for (int i = 0; i < nCells; i++)
                    {
                        int k = int.Parse(NextToken(), CultureInfo.InvariantCulture);
                        var c = new int[k];
                        for (int j = 0; j < k; j++)
                            c[j] = int.Parse(NextToken(), CultureInfo.InvariantCulture);
                        cells.Add(c);
                    }
                }
                else if (tok.Equals("CELL_TYPES", StringComparison.OrdinalIgnoreCase))
                {
                    int nTypes = int.Parse(NextToken(), CultureInfo.InvariantCulture);
                    cellTypes.Capacity = Math.Max(cellTypes.Capacity, nTypes);
                    for (int i = 0; i < nTypes; i++)
                        cellTypes.Add(int.Parse(NextToken(), CultureInfo.InvariantCulture));
                }
            }

            if (cells.Count == 0 || cellTypes.Count != cells.Count)
                throw new InvalidDataException($"Invalid VTK cell/type counts in {Path.GetFileName(path)}: cells={cells.Count}, types={cellTypes.Count}");

            // Prefer extracting boundary faces of VTK_TETRA (type 10)
            var faceMap = new Dictionary<TriKey, (int count, int a, int b, int c)>();
            for (int i = 0; i < cells.Count; i++)
            {
                int t = cellTypes[i];
                if (t == 5 && cells[i].Length == 3) triCellCount++;
                if (t != 10 || cells[i].Length != 4) continue;
                tetCount++;
                var c = cells[i];
                Vector3d p0 = verts[c[0]], p1 = verts[c[1]], p2 = verts[c[2]], p3 = verts[c[3]];
                // Ensure positive tet orientation so opposite faces cancel and boundary faces point outward
                int i0 = c[0], i1 = c[1], i2 = c[2], i3 = c[3];
                double signedVol = (p1 - p0).Dot((p2 - p0).Cross(p3 - p0));
                if (signedVol < 0) (i1, i2) = (i2, i1);

                AddFace(faceMap, i0, i2, i1);
                AddFace(faceMap, i0, i1, i3);
                AddFace(faceMap, i1, i2, i3);
                AddFace(faceMap, i2, i0, i3);
            }

            var mesh = new DMesh3();
            var vmap = new Dictionary<int, int>();
            int GetV(int oldId)
            {
                if (!vmap.TryGetValue(oldId, out int nid))
                {
                    nid = mesh.AppendVertex(verts[oldId]);
                    vmap[oldId] = nid;
                }
                return nid;
            }

            if (tetCount > 0)
            {
                foreach (var kv in faceMap)
                {
                    if (kv.Value.count != 1) continue;
                    mesh.AppendTriangle(GetV(kv.Value.a), GetV(kv.Value.b), GetV(kv.Value.c));
                }
            }
            else if (triCellCount > 0)
            {
                for (int i = 0; i < cells.Count; i++)
                {
                    if (cellTypes[i] != 5 || cells[i].Length != 3) continue;
                    var c = cells[i];
                    mesh.AppendTriangle(GetV(c[0]), GetV(c[1]), GetV(c[2]));
                }
            }

            // Flip globally if signed volume is negative
            if (mesh.TriangleCount > 0 && MeshStatsHelper.ComputeSignedVolume(mesh) < 0)
                mesh.ReverseOrientation();

            return mesh;
        }

        static void AddFace(Dictionary<TriKey, (int count, int a, int b, int c)> map, int a, int b, int c)
        {
            var key = new TriKey(a, b, c);
            if (map.TryGetValue(key, out var cur))
                map[key] = (cur.count + 1, cur.a, cur.b, cur.c);
            else
                map[key] = (1, a, b, c);
        }
    }
}
