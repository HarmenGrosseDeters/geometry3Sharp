// C# driver for Terrain Slopes and Basins real-data benchmark (Group C of #3423, G2).
// ONLY loads raw IEEE-754 binary TINs ("G3TB"), invokes gs.TerrainBasins or
// gs.TerrainSlopeDesign, and exports raw geometry + reported scalar outputs.
// Zero judging or oracle logic lives here; all basin merge-tree, slope-angle,
// catch-line, height-field, and exact 2D overlay volume checks run in the
// independent C++17/Python judge.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using g3;
using gs;

static class Program
{
    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

        if (args.Length < 1) {
            Console.Error.WriteLine("usage: basins <tin.g3tb> <out.json> | slope <tin.g3tb> <spec.json> <out_region.g3tb> <out_composite.g3tb> <out_catch.bin>");
            return 2;
        }
        try {
            switch (args[0]) {
                case "basins":
                    return RunBasins(args);
                case "slope":
                    return RunSlope(args);
                default:
                    Console.Error.WriteLine("unknown command: " + args[0]);
                    return 2;
            }
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("crash", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message)))
            }));
            return 1;
        }
    }

    static int RunBasins(string[] args)
    {
        if (args.Length != 3) {
            Console.Error.WriteLine("usage: basins <tin.g3tb> <out.json>");
            return 2;
        }
        string tinPath = args[1];
        string outJsonPath = args[2];
        DMesh3 tin = ReadG3tb(tinPath);

        var tb = new TerrainBasins {
            Terrain = tin,
            UpAxis = TerrainUpAxis.Z
        };
        var sw = Stopwatch.StartNew();
        bool ok = tb.Compute();
        sw.Stop();

        var closedNodes = new List<string>();
        int closedLeafCount = 0;
        double totalLeafCap = 0.0;
        if (ok) {
            for (int i = 0; i < tb.Nodes.Count; ++i) {
                TerrainBasinNode nd = tb.Nodes[i];
                if (nd.IsOutside || nd.IsOpen || double.IsPositiveInfinity(nd.SpillLevel))
                    continue;
                if (!(nd.Depth > 0.0))
                    continue;
                double cap = tb.Capacity(i);
                double areaSpill = tb.AreaBelow(i, nd.SpillLevel);
                double half = 0.5 * (nd.MinHeight + nd.SpillLevel);
                double volHalf = tb.VolumeBelow(i, half);
                double areaHalf = tb.AreaBelow(i, half);
                if (nd.IsLeaf) {
                    closedLeafCount++;
                    totalLeafCap += cap;
                }
                closedNodes.Add(JsonObj(new (string, string)[] {
                    ("id", nd.Id.ToString(CultureInfo.InvariantCulture)),
                    ("is_leaf", nd.IsLeaf ? "true" : "false"),
                    ("min_height", FmtDouble(nd.MinHeight)),
                    ("level", FmtDouble(nd.Level)),
                    ("spill_level", FmtDouble(nd.SpillLevel)),
                    ("depth", FmtDouble(nd.Depth)),
                    ("capacity", FmtDouble(cap)),
                    ("area_spill", FmtDouble(areaSpill)),
                    ("vol_half", FmtDouble(volHalf)),
                    ("area_half", FmtDouble(areaHalf))
                }));
            }
        }

        string detailJson = JsonObj(new (string, string)[] {
            ("ok", ok ? "true" : "false"),
            ("status", JsonStr(tb.Status.ToString())),
            ("message", JsonStr(Sanitize(tb.Message))),
            ("elapsed_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("in_verts", tin.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("in_tris", tin.TriangleCount.ToString(CultureInfo.InvariantCulture)),
            ("leaf_count", tb.LeafCount.ToString(CultureInfo.InvariantCulture)),
            ("node_count", tb.Nodes.Count.ToString(CultureInfo.InvariantCulture)),
            ("root_count", tb.Roots.Count.ToString(CultureInfo.InvariantCulture)),
            ("closed_node_count", closedNodes.Count.ToString(CultureInfo.InvariantCulture)),
            ("closed_leaf_count", closedLeafCount.ToString(CultureInfo.InvariantCulture)),
            ("total_closed_leaf_capacity", FmtDouble(totalLeafCap)),
            ("closed_nodes", "[" + string.Join(",", closedNodes) + "]")
        });
        File.WriteAllText(outJsonPath, detailJson, new UTF8Encoding(false));

        Console.WriteLine(JsonObj(new (string, string)[] {
            ("ok", ok ? "true" : "false"),
            ("status", JsonStr(tb.Status.ToString())),
            ("message", JsonStr(Sanitize(tb.Message))),
            ("elapsed_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("leaf_count", tb.LeafCount.ToString(CultureInfo.InvariantCulture)),
            ("closed_node_count", closedNodes.Count.ToString(CultureInfo.InvariantCulture)),
            ("closed_leaf_count", closedLeafCount.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static int RunSlope(string[] args)
    {
        if (args.Length != 6) {
            Console.Error.WriteLine("usage: slope <tin.g3tb> <spec.json> <out_region.g3tb> <out_composite.g3tb> <out_catch.bin>");
            return 2;
        }
        string tinPath = args[1];
        string specPath = args[2];
        string outRegionPath = args[3];
        string outCompPath = args[4];
        string outCatchPath = args[5];

        DMesh3 tin = ReadG3tb(tinPath);
        using JsonDocument doc = JsonDocument.Parse(File.ReadAllText(specPath, Encoding.UTF8));
        JsonElement root = doc.RootElement;

        string dirStr = root.GetProperty("direction").GetString();
        bool closed = root.GetProperty("closed").GetBoolean();
        string sideStr = root.GetProperty("side").GetString();
        double slopeRatio = root.GetProperty("slope_ratio").GetDouble();
        double tolerance = root.GetProperty("tolerance").GetDouble();
        bool localFrame = root.GetProperty("local_frame").GetBoolean();

        var pts = new List<Vector3d>();
        foreach (JsonElement pe in root.GetProperty("points").EnumerateArray()) {
            pts.Add(new Vector3d(pe[0].GetDouble(), pe[1].GetDouble(), pe[2].GetDouble()));
        }

        TerrainSlopeDesign.Directions dir = dirStr switch {
            "Cut" => TerrainSlopeDesign.Directions.Cut,
            "Fill" => TerrainSlopeDesign.Directions.Fill,
            "Auto" => TerrainSlopeDesign.Directions.Auto,
            _ => throw new ArgumentException("Unknown direction: " + dirStr)
        };
        SlopeToe.Sides side = sideStr switch {
            "Left" => SlopeToe.Sides.Left,
            "Right" => SlopeToe.Sides.Right,
            "Inside" => SlopeToe.Sides.Inside,
            "Outside" => SlopeToe.Sides.Outside,
            _ => throw new ArgumentException("Unknown side: " + sideStr)
        };

        var toe = SlopeToe.Constant(pts, closed, side, SlopeSpec.Ratio(slopeRatio));
        var design = new TerrainSlopeDesign {
            Terrain = tin,
            Direction = dir,
            Tolerance = tolerance,
            BuildComposite = true,
            CompositeKind = TerrainSlopeDesign.CompositeKinds.Full,
            LocalFrame = localFrame
        };
        design.Toes.Add(toe);

        var sw = Stopwatch.StartNew();
        bool ok = design.Compute();
        sw.Stop();

        if (design.SlopeRegion != null)
            WriteG3tb(outRegionPath, design.SlopeRegion, writeGroups: true);
        if (design.Composite != null)
            WriteG3tb(outCompPath, design.Composite, writeGroups: false);

        int totalCatchPts = 0;
        using (var fs = new FileStream(outCatchPath, FileMode.Create, FileAccess.Write))
        using (var bw = new BinaryWriter(fs)) {
            int nLines = design.CatchLines != null ? design.CatchLines.Count : 0;
            bw.Write(nLines);
            for (int i = 0; i < nLines; ++i) {
                CatchLine cl = design.CatchLines[i];
                int np = cl.Points != null ? cl.Points.Count : 0;
                totalCatchPts += np;
                bw.Write(np);
                bw.Write(cl.Closed ? 1 : 0);
                for (int j = 0; j < np; ++j) {
                    Vector3d p = cl.Points[j];
                    bw.Write(p.x);
                    bw.Write(p.y);
                    bw.Write(p.z);
                }
            }
        }

        var pieceJsons = new List<string>();
        double pieceVolSum = 0.0;
        if (design.Pieces != null) {
            foreach (SlopePiece pc in design.Pieces) {
                pieceVolSum += pc.Volume;
                pieceJsons.Add(JsonObj(new (string, string)[] {
                    ("direction", JsonStr(pc.Direction.ToString())),
                    ("slope_s", FmtDouble(pc.Spec.S)),
                    ("volume", FmtDouble(pc.Volume)),
                    ("plan_area", FmtDouble(pc.PlanArea)),
                    ("slope_area", FmtDouble(pc.SlopeArea))
                }));
            }
        }

        Console.WriteLine(JsonObj(new (string, string)[] {
            ("ok", ok ? "true" : "false"),
            ("status", JsonStr(design.Status.ToString())),
            ("status_kind", JsonStr(design.StatusKind.ToString())),
            ("message", JsonStr(Sanitize(design.Message))),
            ("is_complete", design.IsComplete ? "true" : "false"),
            ("elapsed_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("used_origin_x", FmtDouble(design.UsedOrigin.x)),
            ("used_origin_y", FmtDouble(design.UsedOrigin.y)),
            ("local_frame_fallback", design.LocalFrameFallback ? "true" : "false"),
            ("coordinate_ratio", FmtDouble(design.CoordinateRatio)),
            ("used_tolerance", FmtDouble(design.UsedTolerance)),
            ("used_toe_lowering", FmtDouble(design.UsedToeLowering)),
            ("used_slope_margin", FmtDouble(design.UsedSlopeMargin)),
            ("used_min_feature_size", FmtDouble(design.UsedMinFeatureSize)),
            ("max_slope_ratio", FmtDouble(design.MaxSlopeRatio)),
            ("volume", FmtDouble(design.Volume)),
            ("cut_volume", FmtDouble(design.CutVolume)),
            ("fill_volume", FmtDouble(design.FillVolume)),
            ("plan_area", FmtDouble(design.PlanArea)),
            ("cut_area", FmtDouble(design.CutArea)),
            ("fill_area", FmtDouble(design.FillArea)),
            ("slope_area", FmtDouble(design.SlopeArea)),
            ("piece_count", pieceJsons.Count.ToString(CultureInfo.InvariantCulture)),
            ("piece_vol_sum", FmtDouble(pieceVolSum)),
            ("pieces", "[" + string.Join(",", pieceJsons) + "]"),
            ("has_slope_region", design.SlopeRegion != null ? "true" : "false"),
            ("has_composite", design.Composite != null ? "true" : "false"),
            ("n_catch_lines", (design.CatchLines != null ? design.CatchLines.Count : 0).ToString(CultureInfo.InvariantCulture)),
            ("n_catch_pts", totalCatchPts.ToString(CultureInfo.InvariantCulture)),
            ("attempts", design.Attempts.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static void WriteG3tb(string path, DMesh3 mesh, bool writeGroups)
    {
        var vMap = new Dictionary<int, int>(mesh.VertexCount);
        var verts = new List<Vector3d>(mesh.VertexCount);
        foreach (int vid in mesh.VertexIndices()) {
            vMap[vid] = verts.Count;
            verts.Add(mesh.GetVertex(vid));
        }
        var tris = new List<Index3i>(mesh.TriangleCount);
        var groups = writeGroups ? new List<int>(mesh.TriangleCount) : null;
        bool hasGroups = writeGroups && mesh.HasTriangleGroups;
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            tris.Add(new Index3i(vMap[t.a], vMap[t.b], vMap[t.c]));
            if (writeGroups)
                groups.Add(hasGroups ? mesh.GetTriangleGroup(tid) : -1);
        }

        using (var fs = new FileStream(path, FileMode.Create, FileAccess.Write))
        using (var bw = new BinaryWriter(fs)) {
            bw.Write((byte)'G');
            bw.Write((byte)'3');
            bw.Write((byte)'T');
            bw.Write((byte)'B');
            bw.Write(1);
            bw.Write(verts.Count);
            bw.Write(tris.Count);
            bw.Write(writeGroups ? 1 : 0);
            foreach (var v in verts) {
                bw.Write(v.x);
                bw.Write(v.y);
                bw.Write(v.z);
            }
            foreach (var t in tris) {
                bw.Write(t.a);
                bw.Write(t.b);
                bw.Write(t.c);
            }
            if (writeGroups) {
                foreach (int g in groups)
                    bw.Write(g);
            }
        }
    }

    static DMesh3 ReadG3tb(string path)
    {
        using (var fs = new FileStream(path, FileMode.Open, FileAccess.Read))
        using (var br = new BinaryReader(fs)) {
            byte[] magic = br.ReadBytes(4);
            if (magic.Length != 4 || magic[0] != 'G' || magic[1] != '3' || magic[2] != 'T' || magic[3] != 'B')
                throw new InvalidDataException("Invalid G3TB magic");
            int version = br.ReadInt32();
            if (version != 1)
                throw new InvalidDataException("Unsupported G3TB version: " + version);
            int nv = br.ReadInt32();
            int nt = br.ReadInt32();
            int hasGroups = br.ReadInt32();
            if (nv < 0 || nt < 0 || (hasGroups != 0 && hasGroups != 1))
                throw new InvalidDataException($"Invalid G3TB header: nv={nv}, nt={nt}, hasGroups={hasGroups}");
            var mesh = new DMesh3(bWantNormals: false, bWantColors: false, bWantUVs: false, bWantTriGroups: hasGroups == 1);
            for (int i = 0; i < nv; ++i) {
                double x = br.ReadDouble();
                double y = br.ReadDouble();
                double z = br.ReadDouble();
                mesh.AppendVertex(new Vector3d(x, y, z));
            }
            var rawTris = new Index3i[nt];
            for (int i = 0; i < nt; ++i) {
                int a = br.ReadInt32();
                int b = br.ReadInt32();
                int c = br.ReadInt32();
                rawTris[i] = new Index3i(a, b, c);
            }
            int[] groups = null;
            if (hasGroups == 1) {
                groups = new int[nt];
                for (int i = 0; i < nt; ++i)
                    groups[i] = br.ReadInt32();
            }
            for (int i = 0; i < nt; ++i) {
                int tid = mesh.AppendTriangle(rawTris[i].a, rawTris[i].b, rawTris[i].c, groups != null ? groups[i] : -1);
                if (tid < 0)
                    throw new InvalidDataException($"AppendTriangle failed at {i}: code={tid}");
            }
            return mesh;
        }
    }

    static string FmtDouble(double v)
    {
        if (double.IsNaN(v) || double.IsInfinity(v))
            return "null";
        return v.ToString("R", CultureInfo.InvariantCulture);
    }

    static string Sanitize(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        s = Regex.Replace(s, @"/home/[^\s""']+", "<path>");
        s = Regex.Replace(s, @"[A-Za-z]:\\[^\s""']+", "<path>");
        return s.Replace("\r", " ").Replace("\n", " ");
    }

    static string JsonStr(string s)
    {
        if (s == null) return "null";
        var sb = new StringBuilder(s.Length + 2);
        sb.Append('"');
        foreach (char c in s) {
            switch (c) {
                case '"': sb.Append("\\\""); break;
                case '\\': sb.Append("\\\\"); break;
                case '\b': sb.Append("\\b"); break;
                case '\f': sb.Append("\\f"); break;
                case '\n': sb.Append("\\n"); break;
                case '\r': sb.Append("\\r"); break;
                case '\t': sb.Append("\\t"); break;
                default:
                    if (c < 0x20) sb.AppendFormat(CultureInfo.InvariantCulture, "\\u{0:x4}", (int)c);
                    else sb.Append(c);
                    break;
            }
        }
        sb.Append('"');
        return sb.ToString();
    }

    static string JsonObj((string k, string v)[] fields)
    {
        var sb = new StringBuilder();
        sb.Append('{');
        for (int i = 0; i < fields.Length; ++i) {
            if (i > 0) sb.Append(',');
            sb.Append(JsonStr(fields[i].k));
            sb.Append(':');
            sb.Append(fields[i].v);
        }
        sb.Append('}');
        return sb.ToString();
    }
}
