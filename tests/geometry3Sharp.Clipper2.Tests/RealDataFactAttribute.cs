using System;
using System.IO;
using Xunit;

namespace geometry3Sharp.Clipper2.Tests
{
    /// <summary>
    /// A fact that is a manual measurement on licensed real data that is never committed (a folder given by an environment variable): it is reported as
    /// skipped, with the variable to set, instead of passing silently when the data is not there.
    /// </summary>
    public sealed class RealDataFactAttribute : FactAttribute
    {
        public RealDataFactAttribute(string envVar = "G3_OSM_DIR")
        {
            string dir = Environment.GetEnvironmentVariable(envVar);
            if (string.IsNullOrEmpty(dir) || !Directory.Exists(dir)) Skip = $"manual real-data measurement: set {envVar} to the folder with the OSM files (ODbL data, never committed; see issue 2960)";
        }
    }
}
