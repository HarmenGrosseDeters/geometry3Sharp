#nullable enable
using System.IO;

namespace g3
{
    /// <summary>
    /// Pluggable decoder hook invoked by <see cref="LasReader"/> when encountering LAZ-compressed point data
    /// (point data record format high bit <c>0x80</c> or a <c>laszip encoded</c> VLR/EVLR with record ID 22204).
    /// Implementations must leave <c>lazStream</c> open on return and honor
    /// <see cref="LasReadOptions.MaxPoints"/> and <see cref="LasReadOptions.Cancel"/>.
    /// </summary>
    public interface ILazDecompressor
    {
        /// <summary>
        /// Decompresses a LAZ-encoded LAS stream positioned at byte 0 of the LAS public header block.
        /// </summary>
        /// <param name="lazStream">Readable, seekable stream positioned at the start of the LAZ input. Must remain open.</param>
        /// <param name="options">Read options including <see cref="LasReadOptions.MaxPoints"/>, <see cref="LasReadOptions.Classes"/>, and <see cref="LasReadOptions.Cancel"/>.</param>
        /// <returns>Structured <see cref="LasReadResult"/>; never return <see cref="LasStatus.Ok"/> with a null cloud.</returns>
        LasReadResult Decompress(Stream lazStream, LasReadOptions options);
    }
}
