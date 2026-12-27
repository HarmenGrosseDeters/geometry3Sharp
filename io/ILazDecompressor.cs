#nullable enable
using System.IO;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Pluggable decoder hook invoked by <see cref="LasReader"/> when encountering LAZ-compressed point data
    /// (point data record format high bit <c>0x80</c> or a <c>laszip encoded</c> VLR/EVLR with record ID 22204).
    /// Implementations must leave <c>lazStream</c> open on return and honor
    /// <see cref="LasReadOptions.MaxPoints"/> and <see cref="LasReadOptions.Cancel"/>.
    /// </summary>
    [Experimental("G3EXP002")]
    public interface ILazDecompressor
    {
        /// <summary>
        /// Decompresses a LAZ-encoded LAS stream positioned at the start of the LAS public header block
        /// (<c>initialPos</c>, which may be greater than <c>0</c> in a shared stream).
        /// Implementations must record <c>lazStream.Position</c> rather than seeking to <c>0</c>, and must leave
        /// <paramref name="lazStream"/> open on return.
        /// </summary>
        /// <param name="lazStream">Readable, seekable stream positioned at the start of the LAZ header. Must remain open.</param>
        /// <param name="options">Read options including <see cref="LasReadOptions.MaxPoints"/>, <see cref="LasReadOptions.Classes"/>, and <see cref="LasReadOptions.Cancel"/>.</param>
        /// <returns>
        /// Structured <see cref="LasReadResult"/> using a defined <see cref="LasStatus"/> value.
        /// Never return <see cref="LasStatus.Ok"/> with a null cloud or more than <see cref="LasReadOptions.MaxPoints"/> points.
        /// Implementations should report data/format errors via <see cref="LasStatus"/> instead of throwing;
        /// <see cref="LasReader"/> maps standard I/O exceptions (<see cref="IOException"/>, <see cref="InvalidDataException"/>,
        /// <see cref="System.UnauthorizedAccessException"/>, <see cref="System.NotSupportedException"/>,
        /// <see cref="System.ObjectDisposedException"/>) to <see cref="LasStatus.IoError"/>, while other exceptions
        /// (such as <see cref="System.OperationCanceledException"/>) propagate to the caller.
        /// </returns>
        LasReadResult Decompress(Stream lazStream, LasReadOptions options);
    }
}
