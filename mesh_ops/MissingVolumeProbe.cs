using System.Collections.Generic;
namespace gs
{
    /// <summary> (probe, #3494; not for merging) how often a repair reaches the check for missing volume in a wrap, its values and its time </summary>
    public static class MissingVolumeProbe
    {
        public static int Wraps;
        public static double Ms;
        public static List<double> Shares = new List<double>();
    }
}
