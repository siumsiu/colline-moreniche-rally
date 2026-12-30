using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;
using System.Runtime.InteropServices;

public static class PbrTexKit {
    public static Bitmap LoadResized(string path, int w, int h) {
        using (var src = new Bitmap(path)) {
            var dst = new Bitmap(w, h, PixelFormat.Format32bppArgb);
            using (var g = Graphics.FromImage(dst)) {
                g.InterpolationMode = InterpolationMode.HighQualityBicubic;
                g.PixelOffsetMode = PixelOffsetMode.HighQuality;
                g.DrawImage(src, 0, 0, w, h);
            }
            return dst;
        }
    }

    // Color-grade a real photoscanned texture cleanly (brightness, contrast, R/G/B tint)
    public static Bitmap LoadGraded(string path, int w, int h, double rMult, double gMult, double bMult, double bias) {
        var bmp = LoadResized(path, w, h);
        var bd = bmp.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[w * h * 4];
        Marshal.Copy(bd.Scan0, px, 0, px.Length);
        for (int i = 0; i < w * h; i++) {
            double b = px[i * 4 + 0] * bMult + bias;
            double g = px[i * 4 + 1] * gMult + bias;
            double r = px[i * 4 + 2] * rMult + bias;
            px[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
            px[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
            px[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
            px[i * 4 + 3] = 255;
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    // Real Poly Haven photoscanned Italian rural asphalt (2x2 tiled crisp asphalt_06 mineral grain 65% + road_damaged_2 macro wear 35% -> RGB ~86,87,84!)
    public static Bitmap BuildItalianRuralAsphalt(string aspFinePath, string dmgPath, string aspFineNor, string dmgNor, int size, out Bitmap outNor) {
        var b1 = LoadResized(aspFinePath, size, size);
        var b2 = LoadResized(dmgPath, size, size);
        var n1 = LoadResized(aspFineNor, size, size);
        var n2 = LoadResized(dmgNor, size, size);
        var dst = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        outNor  = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        int n = size * size;
        byte[] p1 = new byte[n * 4], p2 = new byte[n * 4], pd = new byte[n * 4];
        byte[] pn1 = new byte[n * 4], pn2 = new byte[n * 4], pnd = new byte[n * 4];
        var r1 = b1.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(r1.Scan0, p1, 0, p1.Length); b1.UnlockBits(r1);
        var r2 = b2.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(r2.Scan0, p2, 0, p2.Length); b2.UnlockBits(r2);
        var rn1 = n1.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn1.Scan0, pn1, 0, pn1.Length); n1.UnlockBits(rn1);
        var rn2 = n2.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn2.Scan0, pn2, 0, pn2.Length); n2.UnlockBits(rn2);
        b1.Dispose(); b2.Dispose(); n1.Dispose(); n2.Dispose();

        // Measure blended mean to normalize reliably to realistic sunlit weathered Italian provincial tarmac RGB ~(86, 87, 84)
        double sr = 0, sg = 0, sb = 0; int cnt4 = 0;
        for (int y = 0; y < size; y += 2) {
            int y2 = (y * 2) % size;
            for (int x = 0; x < size; x += 2) {
                int x2 = (x * 2) % size;
                int i1 = y2 * size + x2, i2 = y * size + x;
                sb += p1[i1 * 4 + 0] * 0.65 + p2[i2 * 4 + 0] * 0.35;
                sg += p1[i1 * 4 + 1] * 0.65 + p2[i2 * 4 + 1] * 0.35;
                sr += p1[i1 * 4 + 2] * 0.65 + p2[i2 * 4 + 2] * 0.35;
                cnt4++;
            }
        }
        double kr = 86.0 / Math.Max(1, sr / cnt4), kg = 87.0 / Math.Max(1, sg / cnt4), kb = 84.0 / Math.Max(1, sb / cnt4);
        for (int y = 0; y < size; y++) {
            int y2 = (y * 2) % size;
            for (int x = 0; x < size; x++) {
                int x2 = (x * 2) % size;
                int i1 = y2 * size + x2, i2 = y * size + x, i = i2;
                double u = (double)x / size;
                // Subtle darker smoothed twin wheel ruts + faint pale dusty shoulder transitions at edges
                double w1 = Math.Exp(-Math.Pow((u - 0.27) / 0.11, 2)), w2 = Math.Exp(-Math.Pow((u - 0.73) / 0.11, 2));
                double edgeDust = Math.Pow(Math.Max(0, Math.Abs(u - 0.5) - 0.39) / 0.11, 1.5) * 11.0;
                double wear = 1.0 - 0.11 * (w1 + w2);
                double br0 = (p1[i1 * 4 + 2] * 0.65 + p2[i2 * 4 + 2] * 0.35) * kr;
                double bg0 = (p1[i1 * 4 + 1] * 0.65 + p2[i2 * 4 + 1] * 0.35) * kg;
                double bb0 = (p1[i1 * 4 + 0] * 0.65 + p2[i2 * 4 + 0] * 0.35) * kb;
                // Crisp mineral aggregate grain contrast boost (1.32x around mean!)
                double br = (86.0 + (br0 - 86.0) * 1.32) * wear + edgeDust * 1.04;
                double bg = (87.0 + (bg0 - 87.0) * 1.32) * wear + edgeDust * 1.00;
                double bb = (84.0 + (bb0 - 84.0) * 1.30) * wear + edgeDust * 0.90;
                pd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(br)));
                pd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(bg)));
                pd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(bb)));
                pd[i * 4 + 3] = 255;

                // Blend DirectX tangent-space normal maps with crisp 1.35x aggregate relief!
                double nx = (((pn1[i1 * 4 + 2] - 128.0) * 0.65 + (pn2[i2 * 4 + 2] - 128.0) * 0.35) / 127.5) * 1.35;
                double ny = (((pn1[i1 * 4 + 1] - 128.0) * 0.65 + (pn2[i2 * 4 + 1] - 128.0) * 0.35) / 127.5) * 1.35;
                double nz = Math.Sqrt(Math.Max(0.05, 1.0 - Math.Min(0.95, nx * nx + ny * ny)));
                double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                pnd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round((nx / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round((ny / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round((nz / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 3] = 255;
            }
        }
        var rd = dst.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pd, 0, rd.Scan0, pd.Length); dst.UnlockBits(rd);
        var rnd = outNor.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pnd, 0, rnd.Scan0, pnd.Length); outNor.UnlockBits(rnd);
        return dst;
    }

    // Photorealistic macro-equalized Italian summer countryside grass & meadow (ZERO checkerboard tiling blobs, razor-sharp 2K detail + DirectX normal map!)
    public static Bitmap BuildCountrysideGrass(string grassPath, string sparsePath, string grassNor, string sparseNor, int size, out Bitmap outNor) {
        var b1 = LoadResized(grassPath, size, size);
        var b2 = LoadResized(sparsePath, size, size);
        var n1 = LoadResized(grassNor, size, size);
        var n2 = LoadResized(sparseNor, size, size);
        var dst = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        outNor  = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        int n = size * size;
        byte[] p1 = new byte[n * 4], p2 = new byte[n * 4], pd = new byte[n * 4];
        byte[] pn1 = new byte[n * 4], pn2 = new byte[n * 4], pnd = new byte[n * 4];
        var r1 = b1.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(r1.Scan0, p1, 0, p1.Length); b1.UnlockBits(r1);
        var r2 = b2.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(r2.Scan0, p2, 0, p2.Length); b2.UnlockBits(r2);
        var rn1 = n1.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn1.Scan0, pn1, 0, pn1.Length); n1.UnlockBits(rn1);
        var rn2 = n2.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn2.Scan0, pn2, 0, pn2.Length); n2.UnlockBits(rn2);
        b1.Dispose(); b2.Dispose(); n1.Dispose(); n2.Dispose();

        // Compute low-frequency 16x16 macro brightness grid to suppress dark/light tiling blobs while keeping 100% fine grass detail!
        int G = 16; double[,] gLum = new double[G, G]; double totalLum = 0;
        int cell = size / G;
        for (int gy = 0; gy < G; gy++) for (int gx = 0; gx < G; gx++) {
            double s = 0; int cnt = 0;
            for (int y = gy * cell; y < (gy + 1) * cell; y += 4) for (int x = gx * cell; x < (gx + 1) * cell; x += 4) {
                int i = y * size + x;
                double r = p1[i * 4 + 2] * 0.65 + p2[i * 4 + 2] * 0.35;
                double g = p1[i * 4 + 1] * 0.65 + p2[i * 4 + 1] * 0.35;
                double b = p1[i * 4 + 0] * 0.65 + p2[i * 4 + 0] * 0.35;
                s += 0.299 * r + 0.587 * g + 0.114 * b; cnt++;
            }
            gLum[gx, gy] = s / Math.Max(1, cnt);
            totalLum += gLum[gx, gy];
        }
        double meanLum = totalLum / (G * G);

        // Compute blended mean RGB to color-grade cleanly to grounded, photographic Kunos Italian countryside meadow RGB ~(64, 78, 40)
        // (Preserves organic dark earth/straw/clump micro-contrast while preventing neon-lime AC HDR blowout!)
        double sr = 0, sg = 0, sb = 0;
        for (int i = 0; i < n; i += 4) {
            sb += p1[i * 4 + 0] * 0.50 + p2[i * 4 + 0] * 0.50;
            sg += p1[i * 4 + 1] * 0.50 + p2[i * 4 + 1] * 0.50;
            sr += p1[i * 4 + 2] * 0.50 + p2[i * 4 + 2] * 0.50;
        }
        double cnt4 = n / 4.0;
        double kr = 64.0 / Math.Max(1, sr / cnt4), kg = 77.0 / Math.Max(1, sg / cnt4), kb = 40.0 / Math.Max(1, sb / cnt4);

        for (int y = 0; y < size; y++) {
            double fy = (double)y * G / size; int y0 = (int)fy % G, y1 = (y0 + 1) % G; double ty = fy - Math.Floor(fy);
            for (int x = 0; x < size; x++) {
                double fx = (double)x * G / size; int x0 = (int)fx % G, x1 = (x0 + 1) % G; double tx = fx - Math.Floor(fx);
                double locLum = (gLum[x0, y0] * (1 - tx) + gLum[x1, y0] * tx) * (1 - ty) + (gLum[x0, y1] * (1 - tx) + gLum[x1, y1] * tx) * ty;
                // Gentle 45% equalization (eliminates giant tile seams while KEEPING rich organic soil & wild-clump contrast!)
                double eq = 1.0 + 0.45 * (meanLum / Math.Max(10.0, locLum) - 1.0);
                int i = y * size + x;
                int x2 = (x + size / 2) % size, y2 = (y + size / 3) % size, i2 = y2 * size + x2;
                double r0 = (p1[i * 4 + 2] * 0.50 + p2[i2 * 4 + 2] * 0.50) * kr * eq;
                double g0 = (p1[i * 4 + 1] * 0.50 + p2[i2 * 4 + 1] * 0.50) * kg * eq;
                double b0 = (p1[i * 4 + 0] * 0.50 + p2[i2 * 4 + 0] * 0.50) * kb * eq;
                // Subtle natural micro-contrast boost around mean so grass blades & soil grains pop crisply!
                double r = 64.0 + (r0 - 64.0) * 1.28;
                double g = 77.0 + (g0 - 77.0) * 1.28;
                double b = 40.0 + (b0 - 40.0) * 1.24;
                pd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
                pd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
                pd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
                pd[i * 4 + 3] = 255;

                double nx = ((pn1[i * 4 + 2] - 128.0) * 0.50 + (pn2[i2 * 4 + 2] - 128.0) * 0.50) / 127.5;
                double ny = ((pn1[i * 4 + 1] - 128.0) * 0.50 + (pn2[i2 * 4 + 1] - 128.0) * 0.50) / 127.5;
                double nz = Math.Sqrt(Math.Max(0.05, 1.0 - Math.Min(0.95, nx * nx + ny * ny)));
                pnd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(nx * 127.5 + 128.0)));
                pnd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(ny * 127.5 + 128.0)));
                pnd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(nz * 127.5 + 128.0)));
                pnd[i * 4 + 3] = 255;
            }
        }
        var rd = dst.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pd, 0, rd.Scan0, pd.Length); dst.UnlockBits(rd);
        var rnd = outNor.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pnd, 0, rnd.Scan0, pnd.Length); outNor.UnlockBits(rnd);
        return dst;
    }

    // Photorealistic Italian roadside verge/shoulder: cool dusty limestone gravel + dry olive-tawny summer verge grass (blends seamlessly between grey asphalt and green fields!)
    public static Bitmap BuildRoadsideShoulder(string witheredPath, string gravelPath, string witheredNor, string gravelNor, int size, out Bitmap outNor) {
        var b1 = LoadResized(witheredPath, size, size);
        var b2 = LoadResized(gravelPath, size, size);
        var n1 = LoadResized(witheredNor, size, size);
        var n2 = LoadResized(gravelNor, size, size);
        var dst = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        outNor  = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        int n = size * size;
        byte[] p1 = new byte[n * 4], p2 = new byte[n * 4], pd = new byte[n * 4];
        byte[] pn1 = new byte[n * 4], pn2 = new byte[n * 4], pnd = new byte[n * 4];
        var r1 = b1.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(r1.Scan0, p1, 0, p1.Length); b1.UnlockBits(r1);
        var r2 = b2.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(r2.Scan0, p2, 0, p2.Length); b2.UnlockBits(r2);
        var rn1 = n1.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn1.Scan0, pn1, 0, pn1.Length); n1.UnlockBits(rn1);
        var rn2 = n2.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn2.Scan0, pn2, 0, pn2.Length); n2.UnlockBits(rn2);
        b1.Dispose(); b2.Dispose(); n1.Dispose(); n2.Dispose();

        // SEAMLESS CROSS-FADE SHOULDER across u=0 (inner asphalt edge) -> u=0.45 (dusty gravel/earth verge) -> u=1.0 (matching deep meadow grass)!
        // Completely eliminates the artificial pale beige ribbon along both sides of the road!
        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                int i = y * size + x;
                double u = (double)x / size;
                // Organic ragged wavy boundary along V so asphalt->earth->grass never looks like a ruler-straight tape!
                double wave = Math.Sin(y * 0.045) * 0.05 + Math.Cos(y * 0.13) * 0.03;
                double uEff = Math.Max(0.0, Math.Min(1.0, u + wave));
                double wR = p1[i * 4 + 2], wG = p1[i * 4 + 1], wB = p1[i * 4 + 0];
                double gLum = 0.299 * p2[i * 4 + 2] + 0.587 * p2[i * 4 + 1] + 0.114 * p2[i * 4 + 0];
                double grain = (gLum - 128.0) * 0.28 + (wG - 128.0) * 0.20;

                // Zone A (u=0): weathered dark dusty asphalt edge RGB(72,73,68)
                double aR = 72 + grain * 0.7, aG = 73 + grain * 0.7, aB = 68 + grain * 0.7;
                // Zone B (u=0.45): natural dusty gravel + dry olive earth verge RGB(78,76,55)
                double mR = 78 + grain, mG = 76 + grain * 0.95, mB = 54 + grain * 0.75;
                // Zone C (u=1.0): matching deep meadow grass RGB(64,77,40)
                double eR = 64 + grain * 0.9, eG = 77 + grain * 1.05, eB = 40 + grain * 0.65;

                double r, g, b;
                if (uEff < 0.42) {
                    double t = uEff / 0.42; t = t * t * (3 - 2 * t);
                    r = aR * (1 - t) + mR * t; g = aG * (1 - t) + mG * t; b = aB * (1 - t) + mB * t;
                } else {
                    double t = (uEff - 0.42) / 0.58; t = t * t * (3 - 2 * t);
                    r = mR * (1 - t) + eR * t; g = mG * (1 - t) + eG * t; b = mB * (1 - t) + eB * t;
                }
                pd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
                pd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
                pd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
                pd[i * 4 + 3] = 255;

                double nx = ((pn1[i * 4 + 2] - 128.0) * 0.55 + (pn2[i * 4 + 2] - 128.0) * 0.45) / 127.5;
                double ny = ((pn1[i * 4 + 1] - 128.0) * 0.55 + (pn2[i * 4 + 1] - 128.0) * 0.45) / 127.5;
                double nz = Math.Sqrt(Math.Max(0.05, 1.0 - Math.Min(0.95, nx * nx + ny * ny)));
                pnd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(nx * 127.5 + 128.0)));
                pnd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(ny * 127.5 + 128.0)));
                pnd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(nz * 127.5 + 128.0)));
                pnd[i * 4 + 3] = 255;
            }
        }
        var rd = dst.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pd, 0, rd.Scan0, pd.Length); dst.UnlockBits(rd);
        var rnd = outNor.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pnd, 0, rnd.Scan0, pnd.Length); outNor.UnlockBits(rnd);
        return dst;
    }

    // Authentic pale Italian "Strada Bianca" crushed limestone gravel (desaturated cool beige-grey RGB ~(178, 174, 162), never orange-mud!)
    public static Bitmap BuildLimestoneGravel(string gravelPath, int size) {
        var bmp = LoadResized(gravelPath, size, size);
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4]; Marshal.Copy(bd.Scan0, px, 0, px.Length);
        double sl = 0; int n = size * size;
        for (int i = 0; i < n; i++) sl += 0.299 * px[i * 4 + 2] + 0.587 * px[i * 4 + 1] + 0.114 * px[i * 4 + 0];
        double k = 128.0 / Math.Max(1.0, sl / n);
        for (int i = 0; i < n; i++) {
            double r0 = px[i * 4 + 2], g0 = px[i * 4 + 1], b0 = px[i * 4 + 0];
            double lum = 0.299 * r0 + 0.587 * g0 + 0.114 * b0;
            // Grounded natural crushed limestone grey-beige (never glowing white ribbon on hillsides!)
            double r = (lum * 0.65 + r0 * 0.35) * k * 1.02;
            double g = (lum * 0.65 + g0 * 0.35) * k * 1.00;
            double b = (lum * 0.65 + b0 * 0.35) * k * 0.93;
            px[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
            px[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
            px[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
            px[i * 4 + 3] = 255;
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length); bmp.UnlockBits(bd);
        return bmp;
    }

    // Crisp high-visibility 3D Italian rally traffic cone texture (y=0 top hollow rim -> orange + 2 reflective white bands -> bottom weighted black rubber base!)
    public static Bitmap BuildRallyConeTex(int size) {
        var bmp = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 236, 74, 18)); // high-visibility fluorescent rally orange-red
            // Top hollow rim (y = 0 .. 0.06*size)
            using (var br = new SolidBrush(Color.FromArgb(255, 24, 18, 16)))
                g.FillRectangle(br, 0, 0, size, (int)(size * 0.06));
            // Two crisp bright white retro-reflective bands!
            using (var br = new SolidBrush(Color.FromArgb(255, 245, 247, 249))) {
                g.FillRectangle(br, 0, (int)(size * 0.20), size, (int)(size * 0.14));
                g.FillRectangle(br, 0, (int)(size * 0.48), size, (int)(size * 0.14));
            }
            // Subtle crisp seam borders framing reflective sleeves
            using (var p = new Pen(Color.FromArgb(95, 145, 34, 8), 2)) {
                g.DrawLine(p, 0, (int)(size * 0.20), size, (int)(size * 0.20));
                g.DrawLine(p, 0, (int)(size * 0.34), size, (int)(size * 0.34));
                g.DrawLine(p, 0, (int)(size * 0.48), size, (int)(size * 0.48));
                g.DrawLine(p, 0, (int)(size * 0.62), size, (int)(size * 0.62));
            }
            // Weighted matte black rubber base (y = 0.84*size .. size)
            using (var br = new SolidBrush(Color.FromArgb(255, 28, 30, 32)))
                g.FillRectangle(br, 0, (int)(size * 0.84), size, size - (int)(size * 0.84));
        }
        return bmp;
    }

    // Real Poly Haven photoscanned asphalt graded to realistic weathered Italian rural tarmac (avg RGB ~78,79,77) + subtle tire tracks!
    public static Bitmap BuildRealPhotoAsphalt(string diffPath, int size) {
        var bmp = LoadResized(diffPath, size, size);
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4];
        Marshal.Copy(bd.Scan0, px, 0, px.Length);
        // Measure current average to normalize reliably to ~78,79,77
        double sr = 0, sg = 0, sb = 0; int n = size * size;
        for (int i = 0; i < n; i++) { sb += px[i * 4]; sg += px[i * 4 + 1]; sr += px[i * 4 + 2]; }
        double ar = sr / n, ag = sg / n, ab = sb / n;
        double kr = 79.0 / Math.Max(1, ar), kg = 80.0 / Math.Max(1, ag), kb = 78.0 / Math.Max(1, ab);
        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                int i = y * size + x;
                double u = (double)x / size;
                // Subtle realistic wheel-track darkening & slight dusty edge
                double w1 = Math.Exp(-Math.Pow((u - 0.28) / 0.11, 2)), w2 = Math.Exp(-Math.Pow((u - 0.72) / 0.11, 2));
                double edgeDust = Math.Pow(Math.Max(0, Math.Abs(u - 0.5) - 0.37) / 0.13, 1.6) * 11.0;
                double wear = 1.0 - 0.08 * (w1 + w2);
                double r = px[i * 4 + 2] * kr * wear + edgeDust;
                double g = px[i * 4 + 1] * kg * wear + edgeDust * 0.96;
                double b = px[i * 4 + 0] * kb * wear + edgeDust * 0.88;
                px[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
                px[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
                px[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
                px[i * 4 + 3] = 255;
            }
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    // Ultra-clean Magenta (#FF00FF) Chroma-Key + Despill + 6-pass RGB Edge Dilation for crisp mipmapped foliage!
    public static Bitmap ChromaKeyMagenta(string path, int w, int h, bool tileHorizontal, bool darkBaseAo) {
        var bmp = LoadResized(path, w, h);
        var bd = bmp.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[w * h * 4];
        Marshal.Copy(bd.Scan0, px, 0, px.Length);

        byte[] alpha = new byte[w * h];
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int i = y * w + x;
                int b = px[i * 4 + 0], g = px[i * 4 + 1], r = px[i * 4 + 2];
                // Magenta excess: how much red+blue exceed green (for pure #FF00FF: mag = 255; for green leaves: mag <= 0!)
                double mag = 0.5 * (r + b) - g;
                double rbDiff = Math.Abs(r - b);
                // Distance from pure magenta chroma key
                double isKey = mag - 0.30 * rbDiff;
                int a;
                if (isKey > 52) a = 0;
                else if (isKey > 16) a = (int)Math.Round(255.0 * (52.0 - isKey) / 36.0);
                else a = 255;
                alpha[i] = (byte)Math.Max(0, Math.Min(255, a));

                // Strong magenta spill suppression on all kept pixels (zero pink fringe on tassels/twigs/stakes!)
                if (a > 0 && (mag > 0 || (b > g + 8 && r > g + 8))) {
                    int nr = Math.Min(r, g + 14);
                    int nb = Math.Min(b, Math.Max(0, g - 6));
                    if (r > b + 20) nr = Math.Min(r, g + 34); // preserve warm golden-brown corn tassels & wood stakes!
                    px[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, nr));
                    px[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, nb));
                }
                // Optional subtle ground contact AO gradient on bottom 22% (great for corn/hedges!)
                if (darkBaseAo && y > h * 0.78) {
                    double t = (y - h * 0.78) / (h * 0.22);
                    double ao = 1.0 - 0.32 * t * t;
                    px[i * 4 + 0] = (byte)(px[i * 4 + 0] * ao);
                    px[i * 4 + 1] = (byte)(px[i * 4 + 1] * ao);
                    px[i * 4 + 2] = (byte)(px[i * 4 + 2] * ao);
                }
            }
        }

        // Optional seamless horizontal cross-blend on outer 8% edge for tileable corn/vineyard/hedge walls
        if (tileHorizontal) {
            int band = Math.Max(8, w / 14);
            byte[] pxCopy = (byte[])px.Clone();
            byte[] aCopy = (byte[])alpha.Clone();
            for (int y = 0; y < h; y++) {
                for (int dx = 0; dx < band; dx++) {
                    double t = (double)dx / band; // 0 at edge -> 1 inside
                    int xL = dx, xR = w - 1 - dx;
                    int iL = y * w + xL, iR = y * w + xR;
                    double wEdge = 0.5 * (1.0 - t);
                    for (int c = 0; c < 3; c++) {
                        px[iL * 4 + c] = (byte)Math.Round(pxCopy[iL * 4 + c] * (1 - wEdge) + pxCopy[iR * 4 + c] * wEdge);
                        px[iR * 4 + c] = (byte)Math.Round(pxCopy[iR * 4 + c] * (1 - wEdge) + pxCopy[iL * 4 + c] * wEdge);
                    }
                    alpha[iL] = (byte)Math.Round(aCopy[iL] * (1 - wEdge) + aCopy[iR] * wEdge);
                    alpha[iR] = (byte)Math.Round(aCopy[iR] * (1 - wEdge) + aCopy[iL] * wEdge);
                }
            }
        }

        // 8-pass RGB edge dilation into transparent pixels (eliminates ALL pink/black mipmap halos!)
        byte[] valid = new byte[w * h];
        for (int i = 0; i < w * h; i++) valid[i] = (byte)(alpha[i] >= 128 ? 1 : 0);
        for (int pass = 0; pass < 8; pass++) {
            byte[] nextValid = (byte[])valid.Clone();
            byte[] nextPx = (byte[])px.Clone();
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    int i = y * w + x;
                    if (valid[i] != 0) continue;
                    int sr = 0, sg = 0, sb = 0, cnt = 0;
                    for (int dy = -1; dy <= 1; dy++) {
                        int yy = y + dy; if (yy < 0 || yy >= h) continue;
                        for (int dx = -1; dx <= 1; dx++) {
                            int xx = x + dx; if (xx < 0 || xx >= w) continue;
                            int j = yy * w + xx;
                            if (valid[j] != 0) { sb += px[j * 4]; sg += px[j * 4 + 1]; sr += px[j * 4 + 2]; cnt++; }
                        }
                    }
                    if (cnt > 0) {
                        nextPx[i * 4 + 0] = (byte)(sb / cnt);
                        nextPx[i * 4 + 1] = (byte)(sg / cnt);
                        nextPx[i * 4 + 2] = (byte)(sr / cnt);
                        nextValid[i] = 1;
                    }
                }
            }
            px = nextPx; valid = nextValid;
        }
        // Remaining far-transparent pixels get clean average dark-green tone so deep mips stay natural
        for (int i = 0; i < w * h; i++) {
            if (valid[i] == 0) { px[i * 4 + 0] = 28; px[i * 4 + 1] = 68; px[i * 4 + 2] = 44; }
            px[i * 4 + 3] = alpha[i];
        }

        Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    // Deepen & enrich botanical sprite colors so foliage looks photographic under bright AC midday HDR sun (ZERO washed-out white-yellow!)
    public static void GradeFoliageRich(Bitmap bmp, double rMult, double gMult, double bMult, double gamma) {
        int w = bmp.Width, h = bmp.Height;
        var bd = bmp.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[w * h * 4]; Marshal.Copy(bd.Scan0, px, 0, px.Length);
        for (int i = 0; i < w * h; i++) {
            double r = Math.Pow(px[i * 4 + 2] / 255.0, gamma) * 255.0 * rMult;
            double g = Math.Pow(px[i * 4 + 1] / 255.0, gamma) * 255.0 * gMult;
            double b = Math.Pow(px[i * 4 + 0] / 255.0, gamma) * 255.0 * bMult;
            px[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
            px[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
            px[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length); bmp.UnlockBits(bd);
    }

    // Photorealistic agricultural hillside field textures (plowed Lombardy earth & harvested golden summer wheat stubble with soft feathered alpha borders!)
    public static Bitmap BuildFeatheredFieldPatch(string srcPath, int size, double rMult, double gMult, double bMult, bool addFurrows) {
        var bmp = LoadGraded(srcPath, size, size, rMult, gMult, bMult, 0);
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4]; Marshal.Copy(bd.Scan0, px, 0, px.Length);
        for (int y = 0; y < size; y++) {
            double ny = Math.Abs((double)y / (size - 1) - 0.5) * 2.0;
            for (int x = 0; x < size; x++) {
                double nx = Math.Abs((double)x / (size - 1) - 0.5) * 2.0;
                int i = (y * size + x) * 4;
                if (addFurrows) {
                    double fur = 1.0 + 0.14 * Math.Sin(x * 0.45);
                    px[i + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(px[i + 2] * fur)));
                    px[i + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(px[i + 1] * fur)));
                    px[i + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(px[i + 0] * fur)));
                }
                // Soft rounded-rect organic feathered edge so field blends naturally into grass without hard polygon seams!
                double edge = Math.Max(nx, ny);
                double wNoise = 0.04 * Math.Sin(x * 0.08 + y * 0.06);
                double a = edge < 0.72 + wNoise ? 1.0 : Math.Max(0.0, (0.98 + wNoise - edge) / 0.26);
                a = a * a * (3.0 - 2.0 * a);
                px[i + 3] = (byte)Math.Max(0, Math.Min(255, Math.Round(a * 235.0)));
            }
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length); bmp.UnlockBits(bd);
        return bmp;
    }

    // Crop bottom 80% of gen_hedge.jpg into a 100% OPAQUE seamless photorealistic leaf-wall texture (ZERO transparent sky gap, grounded Mediterranean laurel-privet green!)
    public static Bitmap BuildOpaqueHedgeDiffuse(string hedgeJpgPath, int size) {
        using (var src = new Bitmap(hedgeJpgPath)) {
            int yStart = (int)(src.Height * 0.22);
            int cropH  = src.Height - yStart;
            var dst = new Bitmap(size, size, PixelFormat.Format32bppArgb);
            using (var g = Graphics.FromImage(dst)) {
                g.InterpolationMode = InterpolationMode.HighQualityBicubic;
                g.DrawImage(src, new Rectangle(0, 0, size, size), new Rectangle(0, yStart, src.Width, cropH), GraphicsUnit.Pixel);
            }
            var bd = dst.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
            byte[] px = new byte[size * size * 4]; Marshal.Copy(bd.Scan0, px, 0, px.Length);
            byte[] cp = (byte[])px.Clone();
            int band = size / 14;
            for (int y = 0; y < size; y++) {
                double ao = y > size * 0.80 ? 1.0 - 0.18 * Math.Pow((y - size * 0.80) / (size * 0.20), 2) : 1.0;
                for (int x = 0; x < size; x++) {
                    int i = (y * size + x) * 4;
                    double r = cp[i + 2], g = cp[i + 1], b = cp[i + 0];
                    if (x < band || x >= size - band) {
                        int dx = x < band ? x : (size - 1 - x);
                        double wE = 0.5 * (1.0 - (double)dx / band);
                        int opp = (y * size + (size - 1 - x)) * 4;
                        r = r * (1 - wE) + cp[opp + 2] * wE;
                        g = g * (1 - wE) + cp[opp + 1] * wE;
                        b = b * (1 - wE) + cp[opp + 0] * wE;
                    }
                    // Natural, grounded Mediterranean laurel-privet green avg RGB ~(52, 72, 36) (fixes bright pastel green hedges!)
                    px[i + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round((r * 0.92 + 8.0) * ao)));
                    px[i + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round((g * 0.98 + 10.0) * ao)));
                    px[i + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round((b * 0.86 + 6.0) * ao)));
                    px[i + 3] = 255;
                }
            }
            Marshal.Copy(px, 0, bd.Scan0, px.Length); dst.UnlockBits(bd);
            return dst;
        }
    }

    // Photorealistic northern-Italian plowed clay-loam brown field with directional tractor furrows + matching tilted normal map!
    public static Bitmap BuildPlowedEarthField(string dirtPath, string dirtNorPath, int size, out Bitmap outNor) {
        var b = LoadResized(dirtPath, size, size);
        var nSrc = LoadResized(dirtNorPath, size, size);
        outNor = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        int cnt = size * size;
        byte[] p = new byte[cnt * 4], pn = new byte[cnt * 4];
        var r1 = b.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb); Marshal.Copy(r1.Scan0, p, 0, p.Length);
        var rn = nSrc.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn.Scan0, pn, 0, pn.Length); nSrc.UnlockBits(rn); nSrc.Dispose();

        double sr = 0, sg = 0, sb = 0;
        for (int i = 0; i < cnt; i += 4) { sb += p[i * 4]; sg += p[i * 4 + 1]; sr += p[i * 4 + 2]; }
        double c4 = cnt / 4.0;
        double kr = 86.0 / Math.Max(1, sr / c4), kg = 68.0 / Math.Max(1, sg / c4), kb = 48.0 / Math.Max(1, sb / c4);
        byte[] pnd = new byte[cnt * 4];
        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                int i = y * size + x;
                double phase = (x / (double)size) * Math.PI * 2.0 * 14.0 + Math.Sin((y / (double)size) * Math.PI * 2.0 * 3.0) * 0.25;
                double fur = 1.0 + 0.14 * Math.Sin(phase);
                double furSlope = 0.28 * Math.Cos(phase);
                p[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 2] * kr * fur)));
                p[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 1] * kg * fur)));
                p[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 0] * kb * fur)));
                p[i * 4 + 3] = 255;

                double nx = (pn[i * 4 + 2] - 128.0) / 127.5 - furSlope;
                double ny = (pn[i * 4 + 1] - 128.0) / 127.5;
                double nz = Math.Sqrt(Math.Max(0.08, 1.0 - Math.Min(0.92, nx * nx + ny * ny)));
                double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                pnd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round((nx / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round((ny / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round((nz / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 3] = 255;
            }
        }
        Marshal.Copy(p, 0, r1.Scan0, p.Length); b.UnlockBits(r1);
        var rnd = outNor.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pnd, 0, rnd.Scan0, pnd.Length); outNor.UnlockBits(rnd);
        return b;
    }

    // Photorealistic golden-ochre harvested grain / summer yellow crop field (calibrated for Kunos AC sun!)
    public static Bitmap BuildGoldenCropField(string witheredPath, string witheredNorPath, int size, out Bitmap outNor) {
        var b = LoadResized(witheredPath, size, size);
        var nSrc = LoadResized(witheredNorPath, size, size);
        outNor = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        int cnt = size * size;
        byte[] p = new byte[cnt * 4], pn = new byte[cnt * 4];
        var r1 = b.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb); Marshal.Copy(r1.Scan0, p, 0, p.Length);
        var rn = nSrc.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb); Marshal.Copy(rn.Scan0, pn, 0, pn.Length); nSrc.UnlockBits(rn); nSrc.Dispose();

        double sr = 0, sg = 0, sb = 0;
        for (int i = 0; i < cnt; i += 4) { sb += p[i * 4]; sg += p[i * 4 + 1]; sr += p[i * 4 + 2]; }
        double c4 = cnt / 4.0;
        double kr = 118.0 / Math.Max(1, sr / c4), kg = 102.0 / Math.Max(1, sg / c4), kb = 54.0 / Math.Max(1, sb / c4);
        byte[] pnd = new byte[cnt * 4];
        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                int i = y * size + x;
                double phase = (y / (double)size) * Math.PI * 2.0 * 18.0 + Math.Sin((x / (double)size) * Math.PI * 2.0 * 2.0) * 0.2;
                double swath = 1.0 + 0.11 * Math.Sin(phase);
                double swSlope = 0.20 * Math.Cos(phase);
                p[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 2] * kr * swath)));
                p[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 1] * kg * swath)));
                p[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 0] * kb * swath)));
                p[i * 4 + 3] = 255;

                double nx = (pn[i * 4 + 2] - 128.0) / 127.5;
                double ny = (pn[i * 4 + 1] - 128.0) / 127.5 - swSlope;
                double nz = Math.Sqrt(Math.Max(0.08, 1.0 - Math.Min(0.92, nx * nx + ny * ny)));
                double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                pnd[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round((nx / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round((ny / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round((nz / nl) * 127.5 + 128.0)));
                pnd[i * 4 + 3] = 255;
            }
        }
        Marshal.Copy(p, 0, r1.Scan0, p.Length); b.UnlockBits(r1);
        var rnd = outNor.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb); Marshal.Copy(pnd, 0, rnd.Scan0, pnd.Length); outNor.UnlockBits(rnd);
        return b;
    }

    // Deep cool shaded woodland / vineyard inter-row earth floor (RGB ~(54, 62, 36))
    public static Bitmap BuildWoodlandFloor(string forestPath, string forestNorPath, int size, out Bitmap outNor) {
        var b = LoadResized(forestPath, size, size);
        outNor = LoadResized(forestNorPath, size, size);
        int cnt = size * size;
        var r1 = b.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] p = new byte[cnt * 4]; Marshal.Copy(r1.Scan0, p, 0, p.Length);
        double sr = 0, sg = 0, sb = 0;
        for (int i = 0; i < cnt; i += 4) { sb += p[i * 4]; sg += p[i * 4 + 1]; sr += p[i * 4 + 2]; }
        double c4 = cnt / 4.0;
        double kr = 54.0 / Math.Max(1, sr / c4), kg = 62.0 / Math.Max(1, sg / c4), kb = 36.0 / Math.Max(1, sb / c4);
        for (int i = 0; i < cnt; i++) {
            p[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 2] * kr)));
            p[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 1] * kg)));
            p[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(p[i * 4 + 0] * kb)));
            p[i * 4 + 3] = 255;
        }
        Marshal.Copy(p, 0, r1.Scan0, p.Length); b.UnlockBits(r1);
        return b;
    }

    // Authentic weathered Italian "casolare di campagna" wall texture: rising damp/moss base, under-eave shadow, gentle rain streaks!
    public static Bitmap BuildCasolareWall(string diffPath, int size, double rM, double gM, double bM, double bias, bool addRisingDamp) {
        var bmp = LoadGraded(diffPath, size, size, rM, gM, bM, bias);
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4]; Marshal.Copy(bd.Scan0, px, 0, px.Length);
        for (int y = 0; y < size; y++) {
            double yn = (double)y / (size - 1);
            // Subtle under-eave overhang AO at top (0..0.09)
            double topAo = yn < 0.09 ? (0.82 + 0.18 * (yn / 0.09)) : 1.0;
            // Subtle rising damp & moss darkening at bottom (0.76..1.0)
            double dampT = (addRisingDamp && yn > 0.76) ? Math.Pow((yn - 0.76) / 0.24, 1.5) : 0.0;
            for (int x = 0; x < size; x++) {
                int i = (y * size + x) * 4;
                double xn = (double)x / size;
                // Subtle irregular multi-harmonic weathering patina (no regular corduroy stripes)
                double streak = 0.97 + 0.022 * Math.Sin(xn * Math.PI * 6.0 + Math.Sin(yn * Math.PI * 3.0) * 1.1)
                              + 0.012 * Math.Cos(xn * Math.PI * 17.0 + yn * Math.PI * 5.0);
                double mult = topAo * streak;
                double r = px[i + 2] * mult;
                double g = px[i + 1] * mult;
                double b = px[i + 0] * mult;
                if (dampT > 0.0) {
                    double dWave = 0.65 + 0.35 * Math.Sin(xn * Math.PI * 14.0);
                    double dt = dampT * dWave * 0.38;
                    r = r * (1.0 - dt) + 52.0 * dt;
                    g = g * (1.0 - dt) + 56.0 * dt;
                    b = b * (1.0 - dt) + 40.0 * dt;
                }
                px[i + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
                px[i + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
                px[i + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
                px[i + 3] = 255;
            }
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length); bmp.UnlockBits(bd);
        return bmp;
    }

    // Generate a crisp DirectX tangent-space normal map from any diffuse bitmap's luminance (gives 3D relief to glossy hedge leaves & greenhouses!)
    public static Bitmap BuildNormalFromDiffuse(Bitmap diff, double strength) {
        int w = diff.Width, h = diff.Height;
        var bd = diff.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb);
        byte[] src = new byte[w * h * 4]; Marshal.Copy(bd.Scan0, src, 0, src.Length); diff.UnlockBits(bd);
        double[] lum = new double[w * h];
        for (int i = 0; i < w * h; i++) lum[i] = (0.299 * src[i * 4 + 2] + 0.587 * src[i * 4 + 1] + 0.114 * src[i * 4 + 0]) / 255.0;
        var nm = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        var nd = nm.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        byte[] dst = new byte[w * h * 4];
        for (int y = 0; y < h; y++) {
            int ym = (y - 1 + h) % h, yp = (y + 1) % h;
            for (int x = 0; x < w; x++) {
                int xm = (x - 1 + w) % w, xp = (x + 1) % w;
                double dx = (lum[y * w + xp] - lum[y * w + xm]) * strength;
                double dy = (lum[yp * w + x] - lum[ym * w + x]) * strength;
                double nx = -dx, ny = -dy, nz = 1.0;
                double l = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                int i = (y * w + x) * 4;
                dst[i + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round((nx / l * 0.5 + 0.5) * 255)));
                dst[i + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round((ny / l * 0.5 + 0.5) * 255)));
                dst[i + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round((nz / l * 0.5 + 0.5) * 255)));
                dst[i + 3] = 255;
            }
        }
        Marshal.Copy(dst, 0, nd.Scan0, dst.Length); nm.UnlockBits(nd);
        return nm;
    }

    // Photorealistic translucent ribbed white greenhouse poly-tunnel texture (Vivaio K Floricoltura!)
    public static Bitmap BuildGreenhousePolyTex(int size) {
        var bmp = new Bitmap(size, size, PixelFormat.Format32bppArgb); var rnd = new Random(774);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 224, 228, 226));
            // Subtle condensation & translucent greenhouse film sheen
            for (int i = 0; i < 120; i++) {
                int v = rnd.Next(-14, 14);
                using (var br = new SolidBrush(Color.FromArgb(22, Math.Max(180, Math.Min(250, 222 + v)), Math.Max(185, Math.Min(252, 228 + v)), Math.Max(185, Math.Min(252, 226 + v)))))
                    g.FillEllipse(br, rnd.Next(size) - 30, rnd.Next(size) - 30, rnd.Next(40, 120), rnd.Next(20, 70));
            }
            // Galvanized steel hoop ribs showing subtly beneath poly sheet
            for (int x = 0; x < size; x += 64) {
                using (var p = new Pen(Color.FromArgb(145, 132, 140, 144), 6)) g.DrawLine(p, x, 0, x, size);
                using (var p = new Pen(Color.FromArgb(80, 245, 248, 250), 2)) g.DrawLine(p, x + 4, 0, x + 4, size);
            }
            // Horizontal tension purlins
            for (int y = 64; y < size; y += 96)
                using (var p = new Pen(Color.FromArgb(110, 146, 152, 156), 3)) g.DrawLine(p, 0, y, size, y);
            // Subtle muddy/green base splash along bottom skirt
            using (var lg = new LinearGradientBrush(new Point(0, size - 70), new Point(0, size), Color.FromArgb(0, 92, 98, 72), Color.FromArgb(140, 92, 98, 72)))
                g.FillRectangle(lg, 0, size - 70, size, 70);
        }
        return bmp;
    }

    // Enhanced late-summer Italian corn texture (deep stalk shadows below, lush chartreuse mid leaves, warm golden tassels, non-repetitive horizontal variation!)
    public static Bitmap BuildEnhancedCornTex(string cornPath, int size) {
        var bmp = ChromaKeyMagenta(cornPath, size, size, true, true);
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4];
        Marshal.Copy(bd.Scan0, px, 0, px.Length);
        for (int y = 0; y < size; y++) {
            double yn = (double)y / (size - 1);
            // Deeper interior stalk occlusion near lower 28% (0.72..1.0)
            double baseAo = yn > 0.72 ? (1.0 - 0.34 * Math.Pow((yn - 0.72) / 0.28, 1.35)) : 1.0;
            // Subtle sunlit warmth toward top leaves
            double sunTop = yn < 0.55 ? (1.0 + 0.14 * (1.0 - yn / 0.55)) : 1.0;
            for (int x = 0; x < size; x++) {
                int i = (y * size + x) * 4;
                if (px[i + 3] < 10) continue;
                double xn = (double)x / size;
                // Periodic multi-harmonic horizontal variation (±9% brightness + warm/cool tint) so long rows never tile monotonously!
                double hVar = 1.0 + 0.06 * Math.Sin(xn * 2.0 * Math.PI * 2.0) + 0.03 * Math.Cos(xn * 2.0 * Math.PI * 5.0 + yn * 2.5);
                double warm = 1.0 + 0.06 * Math.Sin(xn * 2.0 * Math.PI * 3.0 + 0.7);
                double r = px[i + 2] * 0.80 * baseAo * sunTop * hVar * warm;
                double g = px[i + 1] * 0.86 * baseAo * sunTop * hVar;
                double b = px[i + 0] * 0.54 * baseAo * hVar;
                // Warm golden-amber boost on upper corn tassels (y < 0.38 where R already exceeds B)
                if (yn < 0.38 && px[i + 2] > px[i + 0] + 12) {
                    r *= 1.18; g *= 1.08; b *= 0.82;
                }
                // Slight natural contrast punch around mid-green
                r = 68.0 + (r - 68.0) * 1.18;
                g = 86.0 + (g - 86.0) * 1.18;
                b = 34.0 + (b - 34.0) * 1.14;
                px[i + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(r)));
                px[i + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(g)));
                px[i + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(b)));
            }
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    // Mathematically seamless 360° panoramic horizon backdrop: Prealpi / Monte Baldo -> Colline Moreniche -> wooded hills -> shaded foothills!
    public static Bitmap BuildHorizonBackdrop(string forestTexPath, int w, int h) {
        var micro = LoadResized(forestTexPath, 512, 512);
        var mbd = micro.LockBits(new Rectangle(0, 0, 512, 512), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb);
        byte[] mpx = new byte[512 * 512 * 4];
        Marshal.Copy(mbd.Scan0, mpx, 0, mpx.Length);
        micro.UnlockBits(mbd); micro.Dispose();

        var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        var bd = bmp.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        byte[] px = new byte[w * h * 4];

        for (int x = 0; x < w; x++) {
            double ang = 2.0 * Math.PI * x / w;
            // 1) Far distant Prealpi / Monte Baldo range (integer harmonics -> EXACT 360° wrap!)
            double r1 = 0.44 + 0.11 * Math.Sin(ang * 2.0 + 0.4) + 0.06 * Math.Cos(ang * 5.0 - 1.1)
                      + 0.035 * Math.Sin(ang * 11.0 + 0.8) + 0.018 * Math.Cos(ang * 23.0 - 0.5)
                      + 0.009 * Math.Sin(ang * 47.0 + 1.9);
            // 2) Mid-far Colline Moreniche blue-sage ridge
            double r2 = 0.34 + 0.075 * Math.Cos(ang * 3.0 - 0.6) + 0.042 * Math.Sin(ang * 7.0 + 1.4)
                      + 0.022 * Math.Cos(ang * 17.0 + 0.3) + 0.010 * Math.Sin(ang * 39.0 - 0.9);
            // 3) Mid-near wooded morainic hills (subtle organic treeline bumps + occasional cypress spires!)
            double treeBump = 0.009 * Math.Sin(ang * 130.0) + 0.006 * Math.Cos(ang * 271.0 + 0.6);
            double cypPeak = Math.Pow(Math.Max(0.0, Math.Sin(ang * 43.0 + 1.2) * Math.Cos(ang * 19.0 - 0.4)), 24.0) * 0.042;
            double r3 = 0.24 + 0.052 * Math.Sin(ang * 4.0 + 1.2) + 0.028 * Math.Cos(ang * 9.0 - 0.8)
                      + 0.015 * Math.Sin(ang * 21.0 + 0.5) + treeBump + cypPeak;
            // 4) Near shaded woodland foothill skirt
            double r4 = 0.145 + 0.034 * Math.Cos(ang * 6.0 + 0.9) + 0.018 * Math.Sin(ang * 14.0 - 0.3)
                      + 0.010 * Math.Cos(ang * 95.0) + 0.005 * Math.Sin(ang * 197.0);

            for (int y = 0; y < h; y++) {
                double elev = 1.0 - (double)y / (h - 1); // 0 = bottom, 1 = top
                int i = (y * w + x) * 4;
                if (elev > r1) {
                    px[i + 0] = 138; px[i + 1] = 156; px[i + 2] = 172; px[i + 3] = 0;
                    continue;
                }
                int mx = (x * 2) & 511, my = (y * 2) & 511, mi = (my * 512 + mx) * 4;
                double mLum = (0.299 * mpx[mi + 2] + 0.587 * mpx[mi + 1] + 0.114 * mpx[mi + 0]) / 255.0 - 0.42;

                double cr, cg, cb;
                if (elev > r2) {
                    // Far Prealpi / Monte Baldo atmospheric blue-grey with soft misty crest
                    double t = (elev - r2) / Math.Max(0.01, r1 - r2);
                    cr = 114 + 26 * t + mLum * 16;
                    cg = 134 + 24 * t + mLum * 16;
                    cb = 152 + 22 * t + mLum * 14;
                } else if (elev > r3) {
                    // Mid-far misty blue-sage ridge
                    double t = (elev - r3) / Math.Max(0.01, r2 - r3);
                    cr = 88 + 18 * t + mLum * 20;
                    cg = 110 + 18 * t + mLum * 22;
                    cb = 88 + 20 * t + mLum * 16;
                } else if (elev > r4) {
                    // Mid-near olive-green wooded morainic hills
                    double t = (elev - r4) / Math.Max(0.01, r3 - r4);
                    cr = 62 + 14 * t + mLum * 24;
                    cg = 82 + 16 * t + mLum * 28;
                    cb = 48 + 14 * t + mLum * 18;
                } else {
                    // Near shaded woodland foothill skirt (grounds hills softly into horizon AO!)
                    double t = elev / Math.Max(0.01, r4);
                    cr = 44 + 12 * t + mLum * 18;
                    cg = 60 + 14 * t + mLum * 22;
                    cb = 34 + 10 * t + mLum * 14;
                }
                // Crisp alpha with 1-pixel anti-alias right at r1 crest
                double alpha = elev > r1 - 0.004 ? ((r1 - elev) / 0.004) : 1.0;
                px[i + 2] = (byte)Math.Max(0, Math.Min(255, Math.Round(cr)));
                px[i + 1] = (byte)Math.Max(0, Math.Min(255, Math.Round(cg)));
                px[i + 0] = (byte)Math.Max(0, Math.Min(255, Math.Round(cb)));
                px[i + 3] = (byte)Math.Max(0, Math.Min(255, Math.Round(alpha * 255.0)));
            }
        }
        Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    // Apply spherical/hemispherical volumetric vertex normals to a range of vertices in a MeshAcc (makes trees look soft & 3D, never harsh crossed cards!)
    public static void ApplySphericalNormals(MeshAcc m, int startVert, double cx, double cy, double cz, double upBias) {
        int endVert = m.VCount;
        for (int v = startVert; v < endVert; v++) {
            double nx = m.V[v * 11 + 0] - cx;
            double ny = m.V[v * 11 + 1] - cy + upBias;
            double nz = m.V[v * 11 + 2] - cz;
            double l = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (l < 1e-6) { nx = 0; ny = 1; nz = 0; } else { nx /= l; ny /= l; nz /= l; }
            m.V[v * 11 + 3] = (float)nx;
            m.V[v * 11 + 4] = (float)ny;
            m.V[v * 11 + 5] = (float)nz;
        }
    }
}
