using System;
using System.Globalization;
using g3;

namespace PcHarness
{
    static class Program
    {
        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            if (args.Length > 0 && args[0] == "--gate")
                return PointCloudEvalRunner.RunGate();
            if (args.Length > 0 && args[0] == "--sightline-check")
                return PointCloudEvalRunner.RunSightLineSanityCheck();
            if (args.Length >= 3 && args[0] == "--eval") {
                var builder = new DMesh3Builder();
                var rr = StandardMeshReader.ReadFile(args[1], ReadOptions.Defaults, builder);
                if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) {
                    Console.Error.WriteLine("failed to read mesh: " + args[1]);
                    return 1;
                }
                DMesh3 m = builder.Meshes[0];
                for (int i = 1; i < builder.Meshes.Count; i++) MeshEditor.Append(m, builder.Meshes[i]);
                PointCloudEvalRunner.EmitEvalMatrix(m, args[2]);
                return 0;
            }
            Console.Error.WriteLine("usage: PointCloudRobustHarness --gate | --sightline-check | --eval <meshPath> <id>");
            return 1;
        }
    }
}
