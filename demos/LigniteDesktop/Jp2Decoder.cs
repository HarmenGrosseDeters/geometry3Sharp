using CoreJ2K;
using CoreJ2K.j2k.util;

namespace LigniteDesktop
{
    /// <summary> JPEG 2000 decoding of the NRW orthophoto tiles (CoreJ2K, BSD-style licence), reduced resolution only: the full 10 cm tile (10000 px) is never decoded </summary>
    static class Jp2Decoder
    {
        public static bool Decode(byte[] data, out int width, out int height, out byte[] rgb)
        {
            width = height = 0; rgb = null;
            try {
                int levels = OrthophotoStore.Jp2DecompositionLevels(data);
                if (levels < OrthophotoStore.Jp2Halvings) return false;
                var pl = new ParameterList(J2kImage.GetDefaultDecoderParameterList(null));
                // "res" counts up from the smallest image; the original resolution is res = levels
                pl["res"] = (levels - OrthophotoStore.Jp2Halvings).ToString(System.Globalization.CultureInfo.InvariantCulture);
                var img = J2kImage.FromBytes(data, pl);
                if (img.NumberOfComponents < 3) return false;
                width = img.Width; height = img.Height;
                if (width < OrthophotoStore.Jp2MinEdge || width > OrthophotoStore.Jp2MaxEdge || height < OrthophotoStore.Jp2MinEdge || height > OrthophotoStore.Jp2MaxEdge) return false;
                int[] r = img.GetComponent(0), g = img.GetComponent(1), b = img.GetComponent(2);
                rgb = new byte[width * height * 3];
                for (int i = 0; i < width * height; ++i) {
                    rgb[3 * i] = (byte)Math.Clamp(r[i], 0, 255);
                    rgb[3 * i + 1] = (byte)Math.Clamp(g[i], 0, 255);
                    rgb[3 * i + 2] = (byte)Math.Clamp(b[i], 0, 255);
                }
                return true;
            } catch (Exception) { return false; }
        }
    }
}
