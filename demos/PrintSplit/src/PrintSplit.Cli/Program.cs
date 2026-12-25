using System.Globalization;
using g3;
using PrintSplit.Core;

namespace PrintSplit.Cli;

public static class Program
{
    public static int Main(string[] args)
    {
        if (args.Length == 0 || args[0] is "-h" or "--help" or "help")
        {
            PrintUsage();
            return 0;
        }

        string cmd = args[0];
        if (cmd.Equals("split", StringComparison.OrdinalIgnoreCase))
            return RunSplitCommand(args[1..]);
        if (cmd.Equals("sample", StringComparison.OrdinalIgnoreCase))
            return RunSampleCommand(args[1..]);

        // Allow passing the input file directly without the "split" subcommand.
        if (!cmd.StartsWith('-'))
            return RunSplitCommand(args);

        Console.Error.WriteLine($"Unknown command or flag: {cmd}");
        PrintUsage();
        return 2;
    }

    private static int RunSplitCommand(string[] args)
    {
        string? inputPath = null;
        string? outDir = null;
        var opts = new SplitOptions();

        try
        {
            for (int i = 0; i < args.Length; i++)
            {
                string a = args[i];
                string NextVal()
                {
                    if (i + 1 >= args.Length)
                        throw new ArgumentException($"Missing value after {a}");
                    return args[++i];
                }

                switch (a)
                {
                    case "--out":
                    case "-o":
                        outDir = NextVal();
                        break;
                    case "--build-volume":
                    case "-b":
                        opts = opts with { BuildVolume = ParseVec3(NextVal()) };
                        break;
                    case "--clearance":
                        opts = opts with { Clearance = ParseDouble(NextVal(), a) };
                        break;
                    case "--pin-radius":
                        opts = opts with { PinRadius = ParseDouble(NextVal(), a) };
                        break;
                    case "--min-pin-radius":
                        opts = opts with { MinPinRadius = ParseDouble(NextVal(), a) };
                        break;
                    case "--pin-length":
                        opts = opts with { PinLength = ParseDouble(NextVal(), a) };
                        break;
                    case "--min-wall":
                        opts = opts with { MinWall = ParseDouble(NextVal(), a) };
                        break;
                    case "--pin-wall-margin":
                        opts = opts with { PinWallMargin = ParseDouble(NextVal(), a) };
                        break;
                    case "--pins-per-interface":
                        opts = opts with { PinsPerInterface = int.Parse(NextVal(), CultureInfo.InvariantCulture) };
                        break;
                    case "--no-pins":
                        opts = opts with { AddPins = false };
                        break;
                    case "--plate-margin":
                        opts = opts with { PlateMargin = ParseDouble(NextVal(), a) };
                        break;
                    case "--scale":
                        opts = opts with { Scale = ParseDouble(NextVal(), a) };
                        break;
                    case "--target-size":
                        opts = opts with { TargetMaxExtentMm = ParseDouble(NextVal(), a) };
                        break;
                    case "--format":
                        string fmt = NextVal().ToLowerInvariant();
                        opts = opts with
                        {
                            Format = fmt switch
                            {
                                "3mf" => OutputFormat.ThreeMF,
                                "stl" => OutputFormat.Stl,
                                _ => throw new ArgumentException($"Unsupported format '{fmt}'; use '3mf' or 'stl'.")
                            }
                        };
                        break;
                    case "--binary-stl":
                        opts = opts with { BinaryStl = true };
                        break;
                    case "--timeout":
                        opts = opts with { TimeoutSeconds = ParseDouble(NextVal(), a) };
                        break;
                    default:
                        if (a.StartsWith('-'))
                        {
                            Console.Error.WriteLine($"Unknown option: {a}");
                            return 2;
                        }
                        if (inputPath != null)
                        {
                            Console.Error.WriteLine($"Unexpected extra argument: {a}");
                            return 2;
                        }
                        inputPath = a;
                        break;
                }
            }
        }
        catch (Exception ex) when (ex is ArgumentException or FormatException or OverflowException)
        {
            Console.Error.WriteLine($"Invalid argument: {ex.Message}");
            return 2;
        }

        if (string.IsNullOrWhiteSpace(inputPath))
        {
            Console.Error.WriteLine("Input mesh path is required.");
            PrintUsage();
            return 2;
        }

        outDir ??= Path.Combine(
            Path.GetDirectoryName(Path.GetFullPath(inputPath)) ?? ".",
            Path.GetFileNameWithoutExtension(inputPath) + "_split");

        if (string.IsNullOrWhiteSpace(outDir))
        {
            Console.Error.WriteLine("--out needs a folder name.");
            return 2;
        }

        if (File.Exists(outDir))
        {
            Console.Error.WriteLine($"--out is a file, not a folder: {Path.GetFileName(outDir)}");
            return 2;
        }

        var pipeline = new PrintSplitPipeline { Options = opts };
        SplitResult result;
        try
        {
            // Before the work: a folder that cannot be made should fail at once.
            Directory.CreateDirectory(outDir);
            result = pipeline.RunFile(inputPath, outDir);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            Console.Error.WriteLine($"Cannot write to --out: {ex.Message}");
            return 2;
        }

        Console.WriteLine($"Status:  {result.Status}");
        Console.WriteLine($"Message: {result.Message}");
        if (!string.IsNullOrEmpty(result.FailingLibraryCall))
            Console.WriteLine($"Failing library call: {result.FailingLibraryCall}");
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Summary: {result.Cuts.Count} cut(s), {result.Pieces.Count} piece(s), {result.Pins.Count} pin(s), {result.Plates.Count} plate(s) in {result.TotalMs:F1} ms"));
        foreach (string w in result.Warnings)
            Console.WriteLine($"Warning: {w}");
        // A refused run writes no report; one that lies there belongs to an earlier run.
        if (result.Status != SplitStatus.InvalidOptions)
            Console.WriteLine($"Report:  {Path.Combine(outDir, "report.md")}");

        return result.Status == SplitStatus.Success ? 0 : 1;
    }

    private static Vector3d ParseVec3(string text)
    {
        string[] parts = text.Split(['x', 'X', ',', ';'], StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
        if (parts.Length != 3)
            throw new ArgumentException($"Expected WxDxH (3 numbers), got '{text}'.");
        return new Vector3d(
            double.Parse(parts[0], CultureInfo.InvariantCulture),
            double.Parse(parts[1], CultureInfo.InvariantCulture),
            double.Parse(parts[2], CultureInfo.InvariantCulture));
    }

    private static double ParseDouble(string text, string flag)
    {
        if (!double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out double v))
            throw new ArgumentException($"Invalid number '{text}' for {flag}.");
        return v;
    }

    private static int RunSampleCommand(string[] args)
    {
        if (args.Length < 2)
        {
            Console.Error.WriteLine("Usage: PrintSplit.Cli sample <l-bracket|hollow-box|slab> <output.stl>");
            return 2;
        }

        string kind = args[0].ToLowerInvariant();
        string outPath = args[1];
        DMesh3? mesh = kind switch
        {
            "l-bracket" => BuildLBracket(260, 220, thicknessZ: 70, legWidth: 60),
            "hollow-box" => BuildHollowBox(280, 120, 90, 14),
            "slab" => BuildBox(320, 260, 60),
            _ => null
        };

        if (mesh == null)
        {
            Console.Error.WriteLine($"Unknown sample '{args[0]}'. Use: l-bracket, hollow-box, or slab.");
            return 2;
        }

        string? dir = Path.GetDirectoryName(Path.GetFullPath(outPath));
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        IOWriteResult res = StandardMeshWriter.WriteMesh(outPath, mesh, WriteOptions.Defaults);
        if (res.code != IOCode.Ok)
        {
            Console.Error.WriteLine($"Failed to write sample mesh: {res.message}");
            return 1;
        }
        AxisAlignedBox3d bb = mesh.GetBounds();
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Wrote procedural sample '{kind}' ({mesh.TriangleCount} tris, {bb.Width:F1} x {bb.Height:F1} x {bb.Depth:F1} mm) to {outPath}"));
        return 0;
    }

    private static DMesh3 BuildBox(double sx, double sy, double sz)
    {
        var gen = new TrivialBox3Generator { Box = new Box3d(new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5), new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5)) };
        return gen.Generate().MakeDMesh();
    }

    private static DMesh3 BuildLBracket(double totalX, double totalY, double thicknessZ, double legWidth)
    {
        DMesh3 a = BuildBox(totalX, legWidth, thicknessZ);
        DMesh3 b = BuildBox(legWidth, totalY, thicknessZ);
        var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
        if (!op.Compute() || op.Result == null)
            throw new InvalidOperationException($"Failed to build procedural L-bracket: {op.Status} {op.Error}");
        return op.Result;
    }

    private static DMesh3 BuildHollowBox(double sx, double sy, double sz, double wall)
    {
        DMesh3 outer = BuildBox(sx, sy, sz);
        DMesh3 inner = BuildBox(sx - 2 * wall, sy - 2 * wall, sz - 2 * wall);
        MeshTransforms.Translate(inner, new Vector3d(wall, wall, wall));
        var op = new ExactMeshBoolean(outer, inner, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
        if (!op.Compute() || op.Result == null)
            throw new InvalidOperationException($"Failed to build procedural hollow box: {op.Status} {op.Error}");
        return op.Result;
    }

    private static void PrintUsage()
    {
        Console.WriteLine("PrintSplit — split oversized 3D models into pinned pieces packed on print plates.");
        Console.WriteLine();
        Console.WriteLine("Usage:");
        Console.WriteLine("  PrintSplit.Cli split <input.stl|obj|3mf|ply|off|glb> [options]");
        Console.WriteLine("  PrintSplit.Cli sample <l-bracket|hollow-box|slab> <output.stl>");
        Console.WriteLine();
        Console.WriteLine("Options:");
        Console.WriteLine("  -o, --out <dir>                Output directory for plates and reports");
        Console.WriteLine("  -b, --build-volume <WxDxH>     Printer build volume in mm (default: 200x200x200)");
        Console.WriteLine("  --clearance <mm>               Pin-to-hole clearance in mm (default: 0.2)");
        Console.WriteLine("  --pin-radius <mm>              Target pin radius in mm (default: 3.0)");
        Console.WriteLine("  --min-pin-radius <mm>          Minimum adapted pin radius in mm (default: 1.0)");
        Console.WriteLine("  --pin-length <mm>              Target protruding pin length in mm (default: 6.0)");
        Console.WriteLine("  --min-wall <mm>                Minimum wall thickness in mm (default: 0.4)");
        Console.WriteLine("  --pin-wall-margin <mm>         Minimum solid wall around pins/holes in mm (default: 1.2)");
        Console.WriteLine("  --pins-per-interface <n>       Max pins per mating island (default: 2)");
        Console.WriteLine("  --no-pins                      Split without adding pins or holes");
        Console.WriteLine("  --plate-margin <mm>            Spacing between pieces and bed border in mm (default: 5.0)");
        Console.WriteLine("  --scale <factor>               Uniform scale factor applied after load");
        Console.WriteLine("  --target-size <mm>             Scale model so largest extent equals this size in mm");
        Console.WriteLine("  --format <3mf|stl>             Output format (default: 3mf)");
        Console.WriteLine("  --binary-stl                   Write binary STL instead of ASCII STL when --format stl");
        Console.WriteLine("  --timeout <sec>                Timeout in seconds (default: 120)");
    }
}
