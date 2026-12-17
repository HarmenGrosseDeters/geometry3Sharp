using System;
using System.IO;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A fact that is a manual real-data measurement (downloads the NRW terrain or reads licensed data that is never committed): it is reported as
    /// skipped, with the variable to set, instead of passing silently when the data is not there.
    /// </summary>
    public sealed class RealDataFactAttribute : FactAttribute
    {
        public RealDataFactAttribute(string envVar = "G3_REAL_TERRAIN")
        {
            string v = Environment.GetEnvironmentVariable(envVar);
            if (string.IsNullOrEmpty(v) || v == "0") Skip = $"manual real-data measurement: set {envVar}=1 (see issue 2960)";
        }
    }
}
