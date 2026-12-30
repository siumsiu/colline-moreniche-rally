using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Text;

public static class TexTool {
    public static Dictionary<string, byte[]> Extract(string kn5) {
        var res = new Dictionary<string, byte[]>();
        var r = new BinaryReader(File.OpenRead(kn5));
        r.ReadBytes(6); int ver = r.ReadInt32(); if (ver > 5) r.ReadInt32();
        int tc = r.ReadInt32();
        for (int i = 0; i < tc; i++) { r.ReadInt32(); int n = r.ReadInt32(); string name = Encoding.UTF8.GetString(r.ReadBytes(n)); int sz = r.ReadInt32(); res[name] = r.ReadBytes(sz); }
        r.Close();
        return res;
    }
    static Color C565(int c) { int r = (c >> 11) & 31, g = (c >> 5) & 63, b = c & 31; return Color.FromArgb((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)); }
    public static Bitmap DecodeDxt1(byte[] dds) {
        int h = BitConverter.ToInt32(dds, 12), w = BitConverter.ToInt32(dds, 16);
        string fourcc = Encoding.ASCII.GetString(dds, 84, 4);
        var bmp = new Bitmap(w, h);
        int bs = fourcc == "DXT1" ? 8 : 16; int off = 128;
        for (int by = 0; by < h / 4; by++) for (int bx = 0; bx < w / 4; bx++) {
            int o = off + (by * (w / 4) + bx) * bs; if (bs == 16) o += 8;
            int c0 = BitConverter.ToUInt16(dds, o), c1 = BitConverter.ToUInt16(dds, o + 2);
            Color a = C565(c0), b = C565(c1); var pal = new Color[4]; pal[0] = a; pal[1] = b;
            if (c0 > c1 || bs == 16) { pal[2] = Color.FromArgb((2 * a.R + b.R) / 3, (2 * a.G + b.G) / 3, (2 * a.B + b.B) / 3); pal[3] = Color.FromArgb((a.R + 2 * b.R) / 3, (a.G + 2 * b.G) / 3, (a.B + 2 * b.B) / 3); }
            else { pal[2] = Color.FromArgb((a.R + b.R) / 2, (a.G + b.G) / 2, (a.B + b.B) / 2); pal[3] = Color.Black; }
            uint bits = BitConverter.ToUInt32(dds, o + 4);
            for (int py = 0; py < 4; py++) for (int px = 0; px < 4; px++) { bmp.SetPixel(bx * 4 + px, by * 4 + py, pal[(bits >> (2 * (py * 4 + px))) & 3]); }
        }
        return bmp;
    }
    // ---- DXT1 encoder (simple bbox endpoints) ----
    static int P565(int r, int g, int b) { return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3); }
    static byte[] EncodeBlock(int[] rgb) { // 16 pixels * 3
        int minr = 255, ming = 255, minb = 255, maxr = 0, maxg = 0, maxb = 0;
        for (int i = 0; i < 16; i++) { int r = rgb[i * 3], g = rgb[i * 3 + 1], b = rgb[i * 3 + 2]; minr = Math.Min(minr, r); maxr = Math.Max(maxr, r); ming = Math.Min(ming, g); maxg = Math.Max(maxg, g); minb = Math.Min(minb, b); maxb = Math.Max(maxb, b); }
        int ir = (maxr - minr) / 16, ig = (maxg - ming) / 16, ib = (maxb - minb) / 16;
        maxr -= ir; maxg -= ig; maxb -= ib; minr += ir; ming += ig; minb += ib;
        int c0 = P565(Math.Max(0, maxr), Math.Max(0, maxg), Math.Max(0, maxb)), c1 = P565(Math.Max(0, minr), Math.Max(0, ming), Math.Max(0, minb));
        if (c0 < c1) { int t = c0; c0 = c1; c1 = t; }
        var res = new byte[8]; res[0] = (byte)c0; res[1] = (byte)(c0 >> 8); res[2] = (byte)c1; res[3] = (byte)(c1 >> 8);
        if (c0 == c1) return res; // all index 0
        Color a = C565(c0), b2 = C565(c1);
        int[][] pal = new int[4][]; pal[0] = new int[] { a.R, a.G, a.B }; pal[1] = new int[] { b2.R, b2.G, b2.B };
        pal[2] = new int[] { (2 * a.R + b2.R) / 3, (2 * a.G + b2.G) / 3, (2 * a.B + b2.B) / 3 }; pal[3] = new int[] { (a.R + 2 * b2.R) / 3, (a.G + 2 * b2.G) / 3, (a.B + 2 * b2.B) / 3 };
        uint bits = 0;
        for (int i = 0; i < 16; i++) { int best = 0, bd = int.MaxValue; for (int j = 0; j < 4; j++) { int d = (rgb[i * 3] - pal[j][0]) * (rgb[i * 3] - pal[j][0]) + (rgb[i * 3 + 1] - pal[j][1]) * (rgb[i * 3 + 1] - pal[j][1]) + (rgb[i * 3 + 2] - pal[j][2]) * (rgb[i * 3 + 2] - pal[j][2]); if (d < bd) { bd = d; best = j; } } bits |= (uint)best << (2 * i); }
        res[4] = (byte)bits; res[5] = (byte)(bits >> 8); res[6] = (byte)(bits >> 16); res[7] = (byte)(bits >> 24);
        return res;
    }
    // build a new DXT1 DDS (same header) from float RGB image w*h*3
    static byte[] EncodeDds(byte[] header, float[] img, int w, int h, int mips) {
        var ms = new MemoryStream(); ms.Write(header, 0, 128);
        float[] cur = img; int cw = w, ch = h;
        for (int m = 0; m < mips; m++) {
            int bw = Math.Max(1, cw / 4), bh = Math.Max(1, ch / 4);
            for (int by = 0; by < bh; by++) for (int bx = 0; bx < bw; bx++) {
                var px = new int[48];
                for (int py = 0; py < 4; py++) for (int pxx = 0; pxx < 4; pxx++) {
                    int x = Math.Min(cw - 1, bx * 4 + pxx), y = Math.Min(ch - 1, by * 4 + py);
                    for (int c = 0; c < 3; c++) px[(py * 4 + pxx) * 3 + c] = (int)Math.Max(0, Math.Min(255, Math.Round(cur[(y * cw + x) * 3 + c])));
                }
                var blk = EncodeBlock(px); ms.Write(blk, 0, 8);
            }
            int nw = Math.Max(1, cw / 2), nh = Math.Max(1, ch / 2); var nx = new float[nw * nh * 3];
            for (int y = 0; y < nh; y++) for (int x = 0; x < nw; x++) for (int c = 0; c < 3; c++) {
                float s = 0; int cnt = 0; for (int dy = 0; dy < 2; dy++) for (int dx = 0; dx < 2; dx++) { int xx = Math.Min(cw - 1, x * 2 + dx), yy = Math.Min(ch - 1, y * 2 + dy); s += cur[(yy * cw + xx) * 3 + c]; cnt++; }
                nx[(y * nw + x) * 3 + c] = s / cnt;
            }
            cur = nx; cw = nw; ch = nh;
        }
        return ms.ToArray();
    }
    // plain asphalt: take the central part of the texture (no side lines), stretch to full width, optional brightness
    public static byte[] PlainAsphalt(byte[] dds, double x0, double x1, double gain) {
        int h = BitConverter.ToInt32(dds, 12), w = BitConverter.ToInt32(dds, 16), mips = BitConverter.ToInt32(dds, 28);
        var header = new byte[128]; Array.Copy(dds, header, 128);
        var img = new float[w * h * 3];
        using (var bm = DecodeDxt1(dds)) {
            for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
                double sx = x0 + (x + 0.5) * (x1 - x0) / w - 0.5; int ix = (int)Math.Floor(sx); double fx = sx - ix; int ix2 = Math.Min(w - 1, ix + 1);
                var a = bm.GetPixel(ix, y); var b = bm.GetPixel(ix2, y);
                img[(y * w + x) * 3] = (float)(((a.R * (1 - fx) + b.R * fx)) * gain); img[(y * w + x) * 3 + 1] = (float)(((a.G * (1 - fx) + b.G * fx)) * gain); img[(y * w + x) * 3 + 2] = (float)(((a.B * (1 - fx) + b.B * fx)) * gain);
            }
        }
        return EncodeDds(header, img, w, h, mips);
    }
    public static string Sheet(string kn5, string[] names, string outPng) {
        var tex = Extract(kn5); var sb = new StringBuilder();
        int S = 256; var sheet = new Bitmap(S * names.Length, S + 20);
        using (var g = Graphics.FromImage(sheet)) {
            g.Clear(Color.White);
            for (int i = 0; i < names.Length; i++) {
                var d = tex[names[i]]; string fc = Encoding.ASCII.GetString(d, 84, 4); int w = BitConverter.ToInt32(d, 16), h = BitConverter.ToInt32(d, 12);
                sb.Append(names[i] + " " + fc + " " + w + "x" + h + " mips=" + BitConverter.ToInt32(d, 28) + "; ");
                using (var bm = DecodeDxt1(d)) {
                    long r = 0, gg = 0, b = 0; for (int y = 0; y < h; y += 8) for (int x = 0; x < w; x += 8) { var c = bm.GetPixel(x, y); r += c.R; gg += c.G; b += c.B; }
                    long n = (long)(w / 8) * (h / 8); sb.Append("avgRGB=(" + r / n + "," + gg / n + "," + b / n + ")\n");
                    g.DrawImage(bm, i * S, 20, S, S);
                }
                g.DrawString(names[i], SystemFonts.DefaultFont, Brushes.Black, i * S, 2);
            }
        }
        sheet.Save(outPng, System.Drawing.Imaging.ImageFormat.Png);
        return sb.ToString();
    }
}
