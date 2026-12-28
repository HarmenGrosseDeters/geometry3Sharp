using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;

namespace g3
{
    /// <summary>
    /// The CRC-32 checksums of a zip package. <see cref="ZipArchive"/> does not compare them with the data it unpacks on .NET Framework
    /// and .NET 10 (.NET 11 does), and on netstandard2.0 it does not tell them: a file with a changed byte would be read without an error.
    /// The list of the entries is read here once more (PKWARE APPNOTE.TXT 4.3.12 to 4.3.16, zip64 included).
    /// </summary>
    internal sealed class ZipChecksums
    {
        readonly Dictionary<ZipArchiveEntry, uint> crcs = new Dictionary<ZipArchiveEntry, uint>();

        /// <summary> False if the list of the entries was not understood: then <see cref="Open"/> compares nothing. </summary>
        public bool Known { get; private set; }

        /// <summary> stream: the seekable stream that zip reads; its position is kept. </summary>
        public ZipChecksums(Stream stream, ZipArchive zip)
        {
            int count = zip.Entries.Count;      // (first: it reads the same list, and throws where it is broken)
            long position = stream.Position;
            try {
                List<uint> list = read_list(stream, count);
                Known = list != null;
                for (int i = 0; Known && i < count; ++i)
                    crcs[zip.Entries[i]] = list[i];
            } catch (EndOfStreamException) {
                Known = false;
            } finally {
                stream.Position = position;
            }
        }

        /// <summary> The unpacked data of the entry. At its end the stream throws <see cref="InvalidDataException"/> if the checksum is another one. </summary>
        public Stream Open(ZipArchiveEntry entry)
        {
            uint crc;
            return crcs.TryGetValue(entry, out crc) ? new CheckedStream(entry.Open(), crc, entry.FullName) : entry.Open();
        }


        // the checksums in the order of the list, which is that of ZipArchive.Entries, or null
        static List<uint> read_list(Stream stream, int count)
        {
            // the end record: 22 bytes and a comment of at most 65535, searched from the end as ZipArchive does (and 20 bytes of zip64 before it)
            long length = stream.Length;
            byte[] tail = read_at(stream, Math.Max(0, length - 42 - 65535), (int)Math.Min(length, 42 + 65535));
            int end = tail.Length - 22;
            while (end >= 0 && get32(tail, end) != 0x06054b50)
                --end;
            if (end < 0)
                return null;
            long offset = get32(tail, end + 16);
            // zip64: the locator lies before the end record and holds the place of the zip64 end record. As in ZipArchive, any value
            // that does not fit (all bits set: the number of the disk, the count or the place of the list) asks for it.
            bool masked = offset == 0xffffffff || get16(tail, end + 4) == 0xffff || get16(tail, end + 10) == 0xffff;
            if (masked && end >= 20 && get32(tail, end - 20) == 0x07064b50) {
                byte[] end64 = read_at(stream, get64(tail, end - 20 + 8), 56);
                if (get32(end64, 0) != 0x06064b50)
                    return null;
                offset = get64(end64, 48);
            }

            List<uint> result = new List<uint>();
            for (int i = 0; i < count; ++i) {
                byte[] header = read_at(stream, offset, 46);
                if (get32(header, 0) != 0x02014b50)
                    return null;
                result.Add(get32(header, 16));
                offset += 46 + get16(header, 28) + get16(header, 30) + get16(header, 32);   // name, extra field, comment
            }
            return result;
        }

        static byte[] read_at(Stream stream, long offset, int count)
        {
            if (offset < 0 || offset > stream.Length - count)
                throw new EndOfStreamException();
            stream.Position = offset;
            byte[] buffer = new byte[count];
            for (int n = 0; n < count; ) {
                int k = stream.Read(buffer, n, count - n);
                if (k <= 0)
                    throw new EndOfStreamException();
                n += k;
            }
            return buffer;
        }

        static int get16(byte[] b, int i) { return b[i] | b[i + 1] << 8; }
        static uint get32(byte[] b, int i) { return (uint)get16(b, i) | (uint)get16(b, i + 2) << 16; }
        static long get64(byte[] b, int i) { return get32(b, i) | (long)get32(b, i + 4) << 32; }


        // CRC-32 of zip, reflected polynomial 0xEDB88320, one table per byte of a step of eight ("slicing by 8")
        static readonly uint[][] Tables = make_tables();

        static uint[][] make_tables()
        {
            uint[][] t = new uint[8][];
            for (int k = 0; k < 8; ++k)
                t[k] = new uint[256];
            for (uint i = 0; i < 256; ++i) {
                uint c = i;
                for (int bit = 0; bit < 8; ++bit)
                    c = (c & 1) != 0 ? 0xEDB88320 ^ (c >> 1) : c >> 1;
                t[0][i] = c;
            }
            for (int k = 1; k < 8; ++k)
                for (int i = 0; i < 256; ++i)
                    t[k][i] = (t[k - 1][i] >> 8) ^ t[0][t[k - 1][i] & 0xff];
            return t;
        }

        /// <summary> The checksum of the data so far (crc: 0 at the start) and count further bytes. </summary>
        internal static uint Update(uint crc, byte[] data, int offset, int count)
        {
            uint[] t0 = Tables[0], t1 = Tables[1], t2 = Tables[2], t3 = Tables[3], t4 = Tables[4], t5 = Tables[5], t6 = Tables[6], t7 = Tables[7];
            uint c = ~crc;
            int i = offset, end = offset + count;
            for (; i + 8 <= end; i += 8) {
                c ^= get32(data, i);
                uint d = get32(data, i + 4);
                c = t7[c & 0xff] ^ t6[(c >> 8) & 0xff] ^ t5[(c >> 16) & 0xff] ^ t4[c >> 24]
                  ^ t3[d & 0xff] ^ t2[(d >> 8) & 0xff] ^ t1[(d >> 16) & 0xff] ^ t0[d >> 24];
            }
            for (; i < end; ++i)
                c = t0[(c ^ data[i]) & 0xff] ^ (c >> 8);
            return ~c;
        }


        sealed class CheckedStream : Stream
        {
            readonly Stream inner;
            readonly uint expected;
            readonly string name;
            uint crc;

            public CheckedStream(Stream inner, uint expected, string name)
            {
                this.inner = inner;
                this.expected = expected;
                this.name = name;
            }

            public override int Read(byte[] buffer, int offset, int count)
            {
                int n;
                try {
                    n = inner.Read(buffer, offset, count);
                } catch (InvalidDataException e) {     // (.NET 11 compares the checksum itself, and no runtime says which part is broken)
                    throw new InvalidDataException("the part " + name + " is damaged: " + e.Message, e);
                }
                if (n > 0)
                    crc = Update(crc, buffer, offset, n);
                else if (count > 0 && crc != expected)
                    throw new InvalidDataException("the part " + name + " is damaged, its data does not match its checksum");
                return n;
            }

            protected override void Dispose(bool disposing)
            {
                if (disposing)
                    inner.Dispose();
                base.Dispose(disposing);
            }

            public override bool CanRead { get { return true; } }
            public override bool CanSeek { get { return false; } }
            public override bool CanWrite { get { return false; } }
            public override long Length { get { throw new NotSupportedException(); } }
            public override long Position { get { throw new NotSupportedException(); } set { throw new NotSupportedException(); } }
            public override void Flush() { }
            public override long Seek(long offset, SeekOrigin origin) { throw new NotSupportedException(); }
            public override void SetLength(long value) { throw new NotSupportedException(); }
            public override void Write(byte[] buffer, int offset, int count) { throw new NotSupportedException(); }
        }
    }
}
