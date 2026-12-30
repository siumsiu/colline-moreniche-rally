using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Drawing.Text;
using System.IO;
using System.Linq;
using System.Text;

public static class BuildSceneryS1 {
    // Exact barycentric terrain height sampler
    class TerrainSampler {
        struct Tri { public float ax, ay, az, bx, by, bz, cx, cy, cz, x0, x1, z0, z1; }
        List<Tri> tris = new List<Tri>();
        Dictionary<long, List<int>> grid = new Dictionary<long, List<int>>();
        const double CELL = 16.0;
        static long K(int gx, int gz) { return ((long)gx + 100000) * 1000003L + ((long)gz + 100000); }

        public void AddMesh(Kn5Node n) {
            for (int t = 0; t < n.Idx.Length / 3; t++) {
                int a = n.Idx[t * 3], b = n.Idx[t * 3 + 1], c = n.Idx[t * 3 + 2];
                var tr = new Tri {
                    ax = n.V[a * 11], ay = n.V[a * 11 + 1], az = n.V[a * 11 + 2],
                    bx = n.V[b * 11], by = n.V[b * 11 + 1], bz = n.V[b * 11 + 2],
                    cx = n.V[c * 11], cy = n.V[c * 11 + 1], cz = n.V[c * 11 + 2]
                };
                tr.x0 = Math.Min(tr.ax, Math.Min(tr.bx, tr.cx)); tr.x1 = Math.Max(tr.ax, Math.Max(tr.bx, tr.cx));
                tr.z0 = Math.Min(tr.az, Math.Min(tr.bz, tr.cz)); tr.z1 = Math.Max(tr.az, Math.Max(tr.bz, tr.cz));
                int id = tris.Count; tris.Add(tr);
                int gx0 = (int)Math.Floor(tr.x0 / CELL), gx1 = (int)Math.Floor(tr.x1 / CELL);
                int gz0 = (int)Math.Floor(tr.z0 / CELL), gz1 = (int)Math.Floor(tr.z1 / CELL);
                for (int gx = gx0; gx <= gx1; gx++) for (int gz = gz0; gz <= gz1; gz++) {
                    long k = K(gx, gz); List<int> l; if (!grid.TryGetValue(k, out l)) { l = new List<int>(); grid[k] = l; } l.Add(id);
                }
            }
        }

        public double SampleY(double x, double z, double fallback) {
            int gx = (int)Math.Floor(x / CELL), gz = (int)Math.Floor(z / CELL);
            double bestY = -1e9; bool found = false;
            List<int> l;
            if (grid.TryGetValue(K(gx, gz), out l)) {
                foreach (int id in l) {
                    var t = tris[id];
                    if (x < t.x0 - 0.05 || x > t.x1 + 0.05 || z < t.z0 - 0.05 || z > t.z1 + 0.05) continue;
                    double d = (t.bz - t.cz) * (t.ax - t.cx) + (t.cx - t.bx) * (t.az - t.cz);
                    if (Math.Abs(d) < 1e-8) continue;
                    double w1 = ((t.bz - t.cz) * (x - t.cx) + (t.cx - t.bx) * (z - t.cz)) / d;
                    double w2 = ((t.cz - t.az) * (x - t.cx) + (t.ax - t.cx) * (z - t.cz)) / d;
                    double w3 = 1.0 - w1 - w2;
                    if (w1 >= -0.02 && w2 >= -0.02 && w3 >= -0.02) {
                        double y = w1 * t.ay + w2 * t.by + w3 * t.cy;
                        if (!found || y > bestY) { bestY = y; found = true; }
                    }
                }
            }
            return found ? bestY : fallback;
        }
    }

    static List<double[]> ccw = new List<double[]>(); // x, z, y, dist (starting at idx=0 going CCW along Str. San Pietro)

    static void BuildCCW(Kn5 k) {
        RoadTool.BuildCenterline(k, new string[] { "1ROAD_sp74", "2ROAD_rural" });
        var ch = RoadTool.Chains[0].P; int N = ch.Count;
        ccw.Clear(); double acc = 0;
        for (int step = 0; step < N; step++) {
            int idx = (N - step) % N;
            var p = ch[idx];
            if (step > 0) {
                var pr = ccw[step - 1];
                acc += Math.Sqrt((p[0] - pr[0]) * (p[0] - pr[0]) + (p[1] - pr[1]) * (p[1] - pr[1]));
            }
            ccw.Add(new double[] { p[0], p[1], p[2], acc });
        }
    }

    static double NearestCCWDist(double x, double z, out double signedRight, out double roadY) {
        int best = 0; double bd = 1e18;
        for (int i = 0; i < ccw.Count; i++) {
            double dd = (ccw[i][0] - x) * (ccw[i][0] - x) + (ccw[i][1] - z) * (ccw[i][1] - z);
            if (dd < bd) { bd = dd; best = i; }
        }
        int N = ccw.Count, pa = (best - 3 + N) % N, pb = (best + 3) % N;
        double fx = ccw[pb][0] - ccw[pa][0], fz = ccw[pb][1] - ccw[pa][1];
        double l = Math.Sqrt(fx * fx + fz * fz); fx /= l; fz /= l;
        double rx = -fz, rz = fx;
        signedRight = (x - ccw[best][0]) * rx + (z - ccw[best][1]) * rz;
        roadY = ccw[best][2];
        return ccw[best][3];
    }

    static void RoadPose(double dist, out double x, out double z, out double y, out double fx, out double fz, out double rx, out double rz) {
        int N = ccw.Count; double totalL = ccw[N - 1][3];
        if (dist < 0) dist = totalL + dist;
        int i = 0; while (i + 1 < N && ccw[i + 1][3] < dist) i++;
        int i1 = (i + 1) % N;
        double d0 = ccw[i][3], d1 = (i1 == 0) ? totalL + 2.0 : ccw[i1][3];
        double t = (d1 > d0 + 1e-6) ? Math.Max(0, Math.Min(1, (dist - d0) / (d1 - d0))) : 0;
        x = ccw[i][0] + (ccw[i1][0] - ccw[i][0]) * t;
        z = ccw[i][1] + (ccw[i1][1] - ccw[i][1]) * t;
        y = ccw[i][2] + (ccw[i1][2] - ccw[i][2]) * t;
        int pa = (i - 3 + N) % N, pb = (i + 3) % N;
        fx = ccw[pb][0] - ccw[pa][0]; fz = ccw[pb][1] - ccw[pa][1];
        double l = Math.Sqrt(fx * fx + fz * fz); fx /= l; fz /= l;
        rx = -fz; rz = fx;
    }

    // ==================== PROCEDURAL TEXTURES ====================
    static Bitmap MakeNoisy(int w, int h, Color baseC, int grain, int seed) {
        var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        var rnd = new Random(seed);
        var bd = bmp.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        byte[] px = new byte[w * h * 4];
        for (int i = 0; i < w * h; i++) {
            int n = rnd.Next(-grain, grain + 1);
            px[i * 4 + 0] = (byte)Math.Max(0, Math.Min(255, baseC.B + n));
            px[i * 4 + 1] = (byte)Math.Max(0, Math.Min(255, baseC.G + n));
            px[i * 4 + 2] = (byte)Math.Max(0, Math.Min(255, baseC.R + n));
            px[i * 4 + 3] = 255;
        }
        System.Runtime.InteropServices.Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    static Bitmap TexRealAsphalt(int size) {
        var bmp = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        var rnd = new Random(707);
        int gN = 16; double[,] lf = new double[gN, gN];
        for (int gy = 0; gy < gN; gy++) for (int gx = 0; gx < gN; gx++) lf[gx, gy] = (rnd.NextDouble() - 0.5) * 18.0;
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4];
        for (int y = 0; y < size; y++) {
            double vy = (double)y * gN / size; int iy0 = (int)vy % gN, iy1 = (iy0 + 1) % gN; double fy = vy - Math.Floor(vy);
            for (int x = 0; x < size; x++) {
                double vx = (double)x * gN / size; int ix0 = (int)vx % gN, ix1 = (ix0 + 1) % gN; double fx = vx - Math.Floor(vx);
                double macro = (lf[ix0, iy0] * (1 - fx) + lf[ix1, iy0] * fx) * (1 - fy) + (lf[ix0, iy1] * (1 - fx) + lf[ix1, iy1] * fx) * fy;
                double u = (double)x / size;
                double w1 = Math.Exp(-Math.Pow((u - 0.28) / 0.11, 2)), w2 = Math.Exp(-Math.Pow((u - 0.72) / 0.11, 2));
                double edgeDust = Math.Pow(Math.Max(0, Math.Abs(u - 0.5) - 0.36) / 0.14, 1.5) * 14.0;
                double wear = -(w1 + w2) * 8.0 + edgeDust;
                double sp = (rnd.NextDouble() - 0.5) * 20.0;
                if (rnd.NextDouble() < 0.05) sp += 16.0; else if (rnd.NextDouble() < 0.04) sp -= 18.0;
                int r = (int)Math.Max(0, Math.Min(255, Math.Round(79 + macro * 0.65 + wear * 0.75 + sp * 0.75)));
                int g = (int)Math.Max(0, Math.Min(255, Math.Round(79 + macro * 0.65 + wear * 0.75 + sp * 0.75)));
                int b = (int)Math.Max(0, Math.Min(255, Math.Round(77 + macro * 0.65 + wear * 0.75 + sp * 0.75)));
                int idx = (y * size + x) * 4;
                px[idx + 0] = (byte)b; px[idx + 1] = (byte)g; px[idx + 2] = (byte)r; px[idx + 3] = 255;
            }
        }
        System.Runtime.InteropServices.Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        using (var g = Graphics.FromImage(bmp)) {
            g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var p = new Pen(Color.FromArgb(30, 72, 68, 62), 2)) g.DrawLine(p, (int)(size * 0.49), 0, (int)(size * 0.50), size);
        }
        return bmp;
    }

    static Bitmap TexRealAsphaltNormal(int size) {
        var bmp = new Bitmap(size, size, PixelFormat.Format32bppArgb);
        var rnd = new Random(708);
        var bd = bmp.LockBits(new Rectangle(0, 0, size, size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        byte[] px = new byte[size * size * 4];
        for (int i = 0; i < size * size; i++) {
            px[i * 4 + 0] = 252; px[i * 4 + 1] = (byte)(128 + rnd.Next(-14, 15)); px[i * 4 + 2] = (byte)(128 + rnd.Next(-14, 15)); px[i * 4 + 3] = 255;
        }
        System.Runtime.InteropServices.Marshal.Copy(px, 0, bd.Scan0, px.Length);
        bmp.UnlockBits(bd);
        return bmp;
    }

    static Bitmap TexWhiteGravel() {
        int s = 512; var bmp = MakeNoisy(s, s, Color.FromArgb(192, 182, 158), 18, 711);
        var rnd = new Random(712);
        using (var g = Graphics.FromImage(bmp)) {
            for (int i = 0; i < 650; i++) {
                int x = rnd.Next(s), y = rnd.Next(s), r = rnd.Next(2, 6), v = rnd.Next(-28, 30);
                using (var br = new SolidBrush(Color.FromArgb(180, Math.Max(80, Math.Min(245, 190 + v)), Math.Max(80, Math.Min(240, 180 + v)), Math.Max(70, Math.Min(220, 156 + v)))))
                    g.FillEllipse(br, x, y, r, r);
            }
        }
        return bmp;
    }

    static Bitmap TexSoftShoulder() {
        int s = 256; var bmp = MakeNoisy(s, s, Color.FromArgb(138, 126, 94), 16, 718);
        var rnd = new Random(719);
        using (var g = Graphics.FromImage(bmp)) {
            for (int i = 0; i < 250; i++) {
                int x = rnd.Next(s), y = rnd.Next(s), r = rnd.Next(4, 14);
                using (var br = new SolidBrush(Color.FromArgb(55, 108, 118, 62))) g.FillEllipse(br, x, y, r, r);
            }
        }
        return bmp;
    }

    // Soft contact ambient occlusion gradient strip (u=0 dark near wall/kerb -> u=1 transparent away from wall)
    static Bitmap TexAoStrip() {
        int w = 128, h = 64; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        for (int x = 0; x < w; x++) {
            double t = (double)x / (w - 1);
            int a = (int)Math.Round(155.0 * Math.Pow(1.0 - t, 2.1));
            for (int y = 0; y < h; y++) bmp.SetPixel(x, y, Color.FromArgb(a, 14, 14, 12));
        }
        return bmp;
    }

    static Bitmap TexPavers() {
        int s = 256; var bmp = MakeNoisy(s, s, Color.FromArgb(156, 154, 148), 8, 715);
        using (var g = Graphics.FromImage(bmp)) using (var p = new Pen(Color.FromArgb(110, 92, 90, 86), 2)) {
            for (int y = 0; y < s; y += 16) { g.DrawLine(p, 0, y, s, y); int off = ((y / 16) % 2) * 16; for (int x = off; x < s; x += 32) g.DrawLine(p, x, y, x, y + 16); }
        }
        return bmp;
    }

    static Bitmap TexIslandGrass() {
        int s = 256; var bmp = MakeNoisy(s, s, Color.FromArgb(116, 122, 66), 14, 720);
        var rnd = new Random(721);
        using (var g = Graphics.FromImage(bmp))
            for (int i = 0; i < 80; i++) using (var br = new SolidBrush(Color.FromArgb(45, 154, 140, 86))) g.FillEllipse(br, rnd.Next(s) - 20, rnd.Next(s) - 20, rnd.Next(18, 52), rnd.Next(18, 52));
        return bmp;
    }

    static Bitmap TexRoadLine() { return MakeNoisy(128, 128, Color.FromArgb(218, 216, 208), 14, 730); }

    static Bitmap TexStartFinishChecker() {
        int w = 512, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb); var rnd = new Random(735);
        int cols = 14, rows = 2, cw = w / cols, ch = h / rows;
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 218, 216, 208));
            for (int r = 0; r < rows; r++) for (int c = 0; c < cols; c++) {
                int x0 = (int)Math.Round(c * (double)w / cols), x1 = (int)Math.Round((c + 1) * (double)w / cols);
                bool dark = ((r + c) % 2) == 0;
                Color col = dark ? Color.FromArgb(255, 34, 35, 34) : Color.FromArgb(255, 218, 216, 208);
                using (var br = new SolidBrush(col)) g.FillRectangle(br, x0, r * ch, x1 - x0, ch);
            }
            // Subtle worn tarmac grain across the painted squares
            for (int i = 0; i < 2400; i++) {
                int px = rnd.Next(w), py = rnd.Next(h);
                int v = rnd.Next(-14, 15);
                var old = bmp.GetPixel(px, py);
                bmp.SetPixel(px, py, Color.FromArgb(255, Math.Max(0, Math.Min(255, old.R + v)), Math.Max(0, Math.Min(255, old.G + v)), Math.Max(0, Math.Min(255, old.B + v))));
            }
        }
        return bmp;
    }

    static Bitmap SignStartFinish() {
        int w = 256, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 244, 242, 236)); g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.AntiAlias;
            // Checkered strips top & bottom
            int sq = 16;
            for (int c = 0; c < w / sq; c++) {
                using (var br = new SolidBrush(c % 2 == 0 ? Color.FromArgb(255, 26, 28, 30) : Color.White)) g.FillRectangle(br, c * sq, 0, sq, 18);
                using (var br = new SolidBrush(c % 2 == 1 ? Color.FromArgb(255, 26, 28, 30) : Color.White)) g.FillRectangle(br, c * sq, h - 18, sq, 18);
            }
            using (var br = new SolidBrush(Color.FromArgb(255, 196, 28, 28))) g.FillRectangle(br, 6, 20, w - 12, h - 40);
            using (var p = new Pen(Color.White, 3)) g.DrawRectangle(p, 8, 22, w - 16, h - 44);
            using (var f = new Font("Arial", 26, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                g.DrawString("START / ARRIVO", f, Brushes.White, new RectangleF(4, 22, w - 8, h - 44), sf);
        }
        return bmp;
    }

    static Bitmap TexPitBarrier() {
        int w = 256, h = 64; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 240, 238, 232));
            g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var br = new SolidBrush(Color.FromArgb(255, 206, 28, 28))) {
                for (int x = -h; x < w + h; x += 64) {
                    Point[] poly = {
                        new Point(x, h), new Point(x + 32, h),
                        new Point(x + 32 + h / 2, 0), new Point(x + h / 2, 0)
                    };
                    g.FillPolygon(br, poly);
                }
            }
            using (var p = new Pen(Color.FromArgb(255, 60, 62, 64), 3)) g.DrawRectangle(p, 1, 1, w - 3, h - 3);
        }
        return bmp;
    }

    static Bitmap SignPitLane() {
        int w = 256, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 20, 74, 158));
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.AntiAlias;
            using (var p = new Pen(Color.White, 5)) g.DrawRectangle(p, 6, 6, w - 12, h - 12);
            using (var f1 = new Font("Arial", 28, FontStyle.Bold))
            using (var f2 = new Font("Arial", 19, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center }) {
                g.DrawString("BOX", f1, Brushes.White, new RectangleF(58, 12, w - 70, 54), sf);
                g.DrawString("PIT LANE", f2, Brushes.White, new RectangleF(58, 62, w - 70, 46), sf);
            }
            // Bold white down-left arrow on left side
            using (var br = new SolidBrush(Color.White)) {
                PointF[] arr = {
                    new PointF(56, 36), new PointF(68, 48), new PointF(40, 76),
                    new PointF(52, 88), new PointF(18, 98), new PointF(28, 64), new PointF(40, 76 - 12)
                };
                g.FillPolygon(br, arr);
            }
        }
        return bmp;
    }

    // Build smooth Catmull-Rom gravel pit lane centerline along LEFT of Strada San Pietro (d=46..304m) + SW agricultural spur
    static void BuildPitLanePoly(out List<double[]> pitPoly, out List<double[]> pitSwSpur) {
        double[][] wp = new double[][] {
            new double[] {  46, -3.4, 3.5 },
            new double[] {  52, -6.5, 3.0 },
            new double[] {  62,-12.5, 2.7 },
            new double[] {  78,-17.2, 2.6 },
            new double[] {  98,-18.5, 2.6 },
            new double[] { 120,-18.5, 2.6 },
            new double[] { 145,-18.5, 2.6 },
            new double[] { 170,-18.5, 2.6 },
            new double[] { 195,-18.2, 2.6 },
            new double[] { 218,-17.0, 2.6 },
            new double[] { 238,-14.5, 2.6 },
            new double[] { 254, -9.6, 2.7 },
            new double[] { 272, -6.4, 2.7 },
            new double[] { 288, -5.2, 2.9 },
            new double[] { 304, -3.4, 3.4 }
        };
        int W = wp.Length;
        var ctrl = new double[W][]; // x, z, hw, dApprox
        for (int i = 0; i < W; i++) {
            double x, z, y, fx, fz, rx, rz;
            RoadPose(wp[i][0], out x, out z, out y, out fx, out fz, out rx, out rz);
            ctrl[i] = new double[] { x + rx * wp[i][1], z + rz * wp[i][1], wp[i][2], wp[i][0] };
        }
        Func<double, double, double, double, double, double> CR = (p0, p1, p2, p3, t) => {
            double t2 = t * t, t3 = t2 * t;
            return 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3);
        };
        var dense = new List<double[]>();
        for (int i = 0; i < W - 1; i++) {
            var p0 = ctrl[Math.Max(0, i - 1)]; var p1 = ctrl[i];
            var p2 = ctrl[i + 1];              var p3 = ctrl[Math.Min(W - 1, i + 2)];
            double segLen = Math.Sqrt((p2[0] - p1[0]) * (p2[0] - p1[0]) + (p2[1] - p1[1]) * (p2[1] - p1[1]));
            int steps = Math.Max(4, (int)Math.Ceiling(segLen / 1.5));
            for (int s = 0; s < steps; s++) {
                double t = (double)s / steps;
                dense.Add(new double[] {
                    CR(p0[0], p1[0], p2[0], p3[0], t),
                    CR(p0[1], p1[1], p2[1], p3[1], t),
                    p1[2] + (p2[2] - p1[2]) * t,
                    p1[3] + (p2[3] - p1[3]) * t
                });
            }
        }
        dense.Add(new double[] { ctrl[W - 1][0], ctrl[W - 1][1], ctrl[W - 1][2], ctrl[W - 1][3] });

        // Resample uniformly at ~3.0m spacing
        pitPoly = new List<double[]>();
        pitPoly.Add(dense[0]);
        double acc = 0;
        for (int i = 1; i < dense.Count; i++) {
            double ds = Math.Sqrt((dense[i][0] - dense[i - 1][0]) * (dense[i][0] - dense[i - 1][0]) + (dense[i][1] - dense[i - 1][1]) * (dense[i][1] - dense[i - 1][1]));
            acc += ds;
            if (acc >= 3.0 || i == dense.Count - 1) {
                pitPoly.Add(dense[i]);
                acc = 0;
            }
        }

        // Short 45m SW agricultural dirt spur branching from (d=238, lat=-14.5) matching Image 1's existing track!
        double sx, sz, sy, sfx, sfz, srx, srz;
        RoadPose(238.0, out sx, out sz, out sy, out sfx, out sfz, out srx, out srz);
        double bx = sx - srx * 14.5, bz = sz - srz * 14.5;
        // SW direction: ~ -0.78*right - 0.62*forward (angles nicely left-backward into the farm fields!)
        double dx = (-0.78 * srx - 0.62 * sfx), dz = (-0.78 * srz - 0.62 * sfz);
        double dl = Math.Sqrt(dx * dx + dz * dz); dx /= dl; dz /= dl;
        pitSwSpur = new List<double[]>();
        for (int s = 0; s <= 15; s++) {
            double dist = s * 3.0;
            double curve = Math.Sin(s / 15.0 * Math.PI * 0.65) * 3.5;
            pitSwSpur.Add(new double[] { bx + dx * dist - dz * curve * 0.15, bz + dz * dist + dx * curve * 0.15, s == 0 ? 2.5 : (s <= 2 ? 2.2 : 1.8) });
        }
    }

    // Build physical collidable gravel pit lane mesh 1PITLANE_gravel (MatIdx=1 MAT_GRAVEL_FIRM) directly into anello_demo.kn5!
    static void BuildPhysicalPitLane(Kn5 k, List<double[]> pitPoly, TerrainSampler terRoadOnly, out List<double[]> pitPts3D, StringBuilder log) {
        var terSculpt = new TerrainSampler();
        foreach (var n in k.Root.Children)
            if (n.Cls == 2 && (n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("7FIELD_") || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_") || n.Name.StartsWith("3SHOULDER_")))
                terSculpt.AddMesh(n);

        int N = pitPoly.Count;
        double[] ys = new double[N];
        double[] ryArr = new double[N];
        for (int i = 0; i < N; i++) {
            double x = pitPoly[i][0], z = pitPoly[i][1], d = pitPoly[i][3];
            double rx, rz, fx, fz, rr, ry;
            RoadPose(d, out rr, out rr, out ry, out fx, out fz, out rx, out rz);
            ryArr[i] = ry;
            ys[i] = terSculpt.SampleY(x, z, ry);
        }
        // Lock ends flush onto Strada San Pietro carriageway
        for (int i = 0; i < Math.Min(2, N); i++) ys[i] = terRoadOnly.SampleY(pitPoly[i][0], pitPoly[i][1], ryArr[i]) + 0.03;
        for (int i = Math.Max(0, N - 2); i < N; i++) ys[i] = terRoadOnly.SampleY(pitPoly[i][0], pitPoly[i][1], ryArr[i]) + 0.03;

        // 5 passes of interior Laplacian/Gaussian height smoothing (preserves natural hillside rise, eliminates bumps!)
        for (int pass = 0; pass < 5; pass++) {
            double[] tmp = (double[])ys.Clone();
            for (int i = 1; i < N - 1; i++) tmp[i] = 0.25 * ys[i - 1] + 0.50 * ys[i] + 0.25 * ys[i + 1];
            ys = tmp;
        }
        // Add +0.09m interior roadbed lift tapering smoothly to +0.025m at the 2 ends
        for (int i = 0; i < N; i++) {
            double endT = Math.Min(1.0, Math.Min(i, N - 1 - i) / 4.0);
            ys[i] += 0.025 + 0.065 * endT;
        }

        // Compute pitPts3D: [x, y, z, hw, cumDist, dApprox] + max grade & elevation delta vs main road
        pitPts3D = new List<double[]>(N);
        double cum = 0, maxGrade = 0, minDy = 1e9, maxDy = -1e9;
        for (int i = 0; i < N; i++) {
            if (i > 0) {
                double ddx = pitPoly[i][0] - pitPoly[i - 1][0], ddz = pitPoly[i][1] - pitPoly[i - 1][1];
                double dh = Math.Sqrt(ddx * ddx + ddz * ddz);
                cum += dh;
                if (dh > 0.2) {
                    double gr = Math.Abs(ys[i] - ys[i - 1]) / dh * 100.0;
                    if (gr > maxGrade) maxGrade = gr;
                }
            }
            if (i >= 6 && i <= N - 7) {
                double dyMain = ys[i] - ryArr[i];
                if (dyMain < minDy) minDy = dyMain;
                if (dyMain > maxDy) maxDy = dyMain;
            }
            pitPts3D.Add(new double[] { pitPoly[i][0], ys[i], pitPoly[i][1], pitPoly[i][2], cum, pitPoly[i][3] });
        }

        // Build 4-strip crowned top deck + left/right -0.45m x 1.4m beveled side skirts
        var ma = new MeshAcc { Name = "1PITLANE_gravel", MatIdx = 1, CastShadows = false };
        double[] rxA = new double[N], rzA = new double[N];
        for (int i = 0; i < N; i++) {
            int i0 = Math.Max(0, i - 1), i1 = Math.Min(N - 1, i + 1);
            double fx = pitPts3D[i1][0] - pitPts3D[i0][0], fz = pitPts3D[i1][2] - pitPts3D[i0][2];
            double fl = Math.Max(1e-6, Math.Sqrt(fx * fx + fz * fz)); fx /= fl; fz /= fl;
            // Right = F x Up = (-fz, fx)
            rxA[i] = -fz; rzA[i] = fx;
        }
        int strips = 4;
        for (int i = 0; i < N - 1; i++) {
            var a = pitPts3D[i]; var b = pitPts3D[i + 1];
            double v0 = a[4] / 4.5, v1 = b[4] / 4.5;
            // Top crowned deck (left -> right across [-hw, +hw])
            for (int s = 0; s < strips; s++) {
                double f0 = -1.0 + 2.0 * s / strips, f1 = -1.0 + 2.0 * (s + 1) / strips;
                double c0 = 0.03 * (1.0 - f0 * f0), c1 = 0.03 * (1.0 - f1 * f1);
                double lA0 = f0 * a[3], lA1 = f1 * a[3], lB0 = f0 * b[3], lB1 = f1 * b[3];
                double[] p0 = { a[0] + rxA[i] * lA0,     a[1] + c0, a[2] + rzA[i] * lA0 };
                double[] p1 = { a[0] + rxA[i] * lA1,     a[1] + c1, a[2] + rzA[i] * lA1 };
                double[] p2 = { b[0] + rxA[i + 1] * lB1, b[1] + c1, b[2] + rzA[i + 1] * lB1 };
                double[] p3 = { b[0] + rxA[i + 1] * lB0, b[1] + c0, b[2] + rzA[i + 1] * lB0 };
                // Ensure upward normal (p1-p0)x(p3-p0) has ny > 0
                double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
                double vx = p3[0] - p0[0], vy = p3[1] - p0[1], vz = p3[2] - p0[2];
                double ny = uz * vx - ux * vz;
                if (ny >= 0) ma.AddQuad(p0, p1, p2, p3, lA0 / 4.5, v0, lA1 / 4.5, v1, false);
                else         ma.AddQuad(p1, p0, p3, p2, lA1 / 4.5, v0, lA0 / 4.5, v1, false);
            }
            // Left skirt (lat: -hw - 1.4 -> -hw, drop -0.45m)
            {
                double[] p0 = { a[0] - rxA[i] * (a[3] + 1.4),     a[1] - 0.45, a[2] - rzA[i] * (a[3] + 1.4) };
                double[] p1 = { a[0] - rxA[i] * a[3],             a[1],        a[2] - rzA[i] * a[3] };
                double[] p2 = { b[0] - rxA[i + 1] * b[3],         b[1],        b[2] - rzA[i + 1] * b[3] };
                double[] p3 = { b[0] - rxA[i + 1] * (b[3] + 1.4), b[1] - 0.45, b[2] - rzA[i + 1] * (b[3] + 1.4) };
                double ux = p1[0] - p0[0], uz = p1[2] - p0[2], vx = p3[0] - p0[0], vz = p3[2] - p0[2];
                if (uz * vx - ux * vz >= 0) ma.AddQuad(p0, p1, p2, p3, -0.9, v0, -0.6, v1, false);
                else                        ma.AddQuad(p1, p0, p3, p2, -0.6, v0, -0.9, v1, false);
            }
            // Right skirt (lat: +hw -> +hw + 1.4, drop -0.45m)
            {
                double[] p0 = { a[0] + rxA[i] * a[3],             a[1],        a[2] + rzA[i] * a[3] };
                double[] p1 = { a[0] + rxA[i] * (a[3] + 1.4),     a[1] - 0.45, a[2] + rzA[i] * (a[3] + 1.4) };
                double[] p2 = { b[0] + rxA[i + 1] * (b[3] + 1.4), b[1] - 0.45, b[2] + rzA[i + 1] * (b[3] + 1.4) };
                double[] p3 = { b[0] + rxA[i + 1] * b[3],         b[1],        b[2] + rzA[i + 1] * b[3] };
                double ux = p1[0] - p0[0], uz = p1[2] - p0[2], vx = p3[0] - p0[0], vz = p3[2] - p0[2];
                if (uz * vx - ux * vz >= 0) ma.AddQuad(p0, p1, p2, p3, 0.6, v0, 0.9, v1, false);
                else                        ma.AddQuad(p1, p0, p3, p2, 0.9, v0, 0.6, v1, false);
            }
        }
        var pitNode = ma.ToNode(false);
        Geo.NormalsTangents(pitNode, true);
        Geo.Bounds(pitNode);
        k.Root.Children.Add(pitNode);

        // Pit-lane terrain poke-through clamp: guarantee ZERO 7GRASS_*/7FIELD_* vertices/triangles poke above 1PITLANE_gravel deck OR skirts!
        int clampedPit = 0;
        foreach (var n in k.Root.Children) {
            if (n.Cls != 2 || n.V == null) continue;
            if (!(n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("7FIELD_"))) continue;
            bool touched = false;
            for (int v = 0; v < n.VCount; v++) {
                double vx = n.V[v * 11], vy = n.V[v * 11 + 1], vz = n.V[v * 11 + 2];
                // Quick bbox guard around pit lane zone
                if (vx < 1175 || vx > 1325 || vz < 8 || vz > 285) continue;
                for (int i = 0; i < N - 1; i++) {
                    if (pitPts3D[i][4] < 4.0 || pitPts3D[i + 1][4] > cum - 4.0) continue;
                    double ax = pitPts3D[i][0], az = pitPts3D[i][2], bx = pitPts3D[i + 1][0], bz = pitPts3D[i + 1][2];
                    double dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz;
                    if (l2 < 1e-8) continue;
                    double t = Math.Max(0, Math.Min(1, ((vx - ax) * dx + (vz - az) * dz) / l2));
                    double qx = ax + t * dx, qz = az + t * dz;
                    double dist = Math.Sqrt((vx - qx) * (vx - qx) + (vz - qz) * (vz - qz));
                    double hw = pitPts3D[i][3] + (pitPts3D[i + 1][3] - pitPts3D[i][3]) * t;
                    if (dist < hw + 1.85) {
                        double py = pitPts3D[i][1] + (pitPts3D[i + 1][1] - pitPts3D[i][1]) * t;
                        double limit = dist <= hw + 0.2 ? (py - 0.18) : (py - 0.42);
                        if (vy > limit) { n.V[v * 11 + 1] = (float)limit; vy = limit; clampedPit++; touched = true; }
                    }
                }
            }
            // Extra triangle centroid safety pass for wide hillside triangles crossing the pit lane skirts!
            if (n.Idx != null) {
                for (int ti = 0; ti < n.Idx.Length / 3; ti++) {
                    int ia = n.Idx[ti * 3], ib = n.Idx[ti * 3 + 1], ic = n.Idx[ti * 3 + 2];
                    double mx = (n.V[ia*11] + n.V[ib*11] + n.V[ic*11]) / 3.0;
                    double my = (n.V[ia*11+1] + n.V[ib*11+1] + n.V[ic*11+1]) / 3.0;
                    double mz = (n.V[ia*11+2] + n.V[ib*11+2] + n.V[ic*11+2]) / 3.0;
                    if (mx < 1175 || mx > 1325 || mz < 8 || mz > 285) continue;
                    bool poke = false; double targetY = 1e9;
                    for (int i = 0; i < N - 1; i++) {
                        if (pitPts3D[i][4] < 4.0 || pitPts3D[i + 1][4] > cum - 4.0) continue;
                        double ax = pitPts3D[i][0], az = pitPts3D[i][2], bx = pitPts3D[i + 1][0], bz = pitPts3D[i + 1][2];
                        double dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz;
                        if (l2 < 1e-8) continue;
                        double t = Math.Max(0, Math.Min(1, ((mx - ax) * dx + (mz - az) * dz) / l2));
                        double qx = ax + t * dx, qz = az + t * dz;
                        double dist = Math.Sqrt((mx - qx) * (mx - qx) + (mz - qz) * (mz - qz));
                        double hw = pitPts3D[i][3] + (pitPts3D[i + 1][3] - pitPts3D[i][3]) * t;
                        if (dist < hw + 1.45) {
                            double py = pitPts3D[i][1] + (pitPts3D[i + 1][1] - pitPts3D[i][1]) * t;
                            if (my > py - 0.10) { poke = true; targetY = Math.Min(targetY, py - 0.42); }
                        }
                    }
                    if (poke) {
                        foreach (int vi in new int[] { ia, ib, ic }) {
                            if (n.V[vi*11+1] > targetY) { n.V[vi*11+1] = (float)targetY; clampedPit++; touched = true; }
                        }
                    }
                }
            }
            if (touched) { Geo.NormalsTangents(n, true); Geo.Bounds(n); }
        }
        log.AppendLine(string.Format("Built 1PITLANE_gravel: N={0}, len={1:F1}m, tris={2}, maxGrade={3:F1}%, dyVsMain=[{4:+0.00;-0.00},{5:+0.00;-0.00}]m, clampedTerVerts={6}",
            N, cum, pitNode.Idx.Length / 3, maxGrade, minDy, maxDy, clampedPit));
    }

    static double[] SamplePitAtArc(List<double[]> pitPts3D, double s, out double fx, out double fy, out double fz, out double rx, out double rz) {
        int N = pitPts3D.Count; double total = pitPts3D[N - 1][4];
        s = Math.Max(0.0, Math.Min(total, s));
        int i = 0; while (i + 1 < N && pitPts3D[i + 1][4] < s) i++;
        int i1 = Math.Min(N - 1, i + 1);
        double s0 = pitPts3D[i][4], s1 = pitPts3D[i1][4];
        double t = (s1 > s0 + 1e-6) ? (s - s0) / (s1 - s0) : 0.0;
        double x = pitPts3D[i][0] + (pitPts3D[i1][0] - pitPts3D[i][0]) * t;
        double y = pitPts3D[i][1] + (pitPts3D[i1][1] - pitPts3D[i][1]) * t;
        double z = pitPts3D[i][2] + (pitPts3D[i1][2] - pitPts3D[i][2]) * t;
        int pa = Math.Max(0, i - 2), pb = Math.Min(N - 1, i + 2);
        fx = pitPts3D[pb][0] - pitPts3D[pa][0]; fy = pitPts3D[pb][1] - pitPts3D[pa][1]; fz = pitPts3D[pb][2] - pitPts3D[pa][2];
        double fl = Math.Max(1e-6, Math.Sqrt(fx * fx + fy * fy + fz * fz)); fx /= fl; fy /= fl; fz /= fl;
        double rl = Math.Max(1e-6, Math.Sqrt(fx * fx + fz * fz));
        rx = -fz / rl; rz = fx / rl;
        return new double[] { x, y, z };
    }

    static void WriteAiSplineV7(string aiPath, double[] px, double[] py, double[] pz, float[] sideL, float[] sideR, float[] speedCap, int lapTimeMs) {
        int N = px.Length;
        double[] cum = new double[N];
        for (int i = 1; i < N; i++)
            cum[i] = cum[i - 1] + Math.Sqrt((px[i] - px[i - 1]) * (px[i] - px[i - 1]) + (py[i] - py[i - 1]) * (py[i] - py[i - 1]) + (pz[i] - pz[i - 1]) * (pz[i] - pz[i - 1]));
        using (var fs = File.Create(aiPath))
        using (var w = new BinaryWriter(fs)) {
            w.Write(7); w.Write(N); w.Write(lapTimeMs); w.Write(0);
            for (int i = 0; i < N; i++) {
                w.Write((float)px[i]); w.Write((float)py[i]); w.Write((float)pz[i]);
                w.Write((float)cum[i]); w.Write(i);
            }
            w.Write(N);
            for (int i = 0; i < N; i++) {
                int iPrev = (i - 3 + N) % N, iNext = (i + 3) % N;
                double v1x = px[i] - px[iPrev], v1z = pz[i] - pz[iPrev];
                double v2x = px[iNext] - px[i], v2z = pz[iNext] - pz[i];
                double l1 = Math.Sqrt(v1x * v1x + v1z * v1z), l2 = Math.Sqrt(v2x * v2x + v2z * v2z);
                double dot = (l1 > 1e-4 && l2 > 1e-4) ? Math.Max(-1.0, Math.Min(1.0, (v1x * v2x + v1z * v2z) / (l1 * l2))) : 1.0;
                double dAng = Math.Acos(dot);
                double arc = Math.Max(0.5, (l1 + l2) * 0.5);
                double kappa = dAng / arc;
                double radius = kappa > 1e-4 ? (1.0 / kappa) : 10000.0;
                double spd = Math.Max(14.0, Math.Min(40.0, Math.Sqrt(9.5 / Math.Max(kappa, 1e-4))));
                if (speedCap != null && spd > speedCap[i]) spd = speedCap[i];
                double fdx = px[iNext] - px[iPrev], fdy = py[iNext] - py[iPrev], fdz = pz[iNext] - pz[iPrev];
                double fdl = Math.Sqrt(fdx * fdx + fdy * fdy + fdz * fdz);
                if (fdl < 1e-6) { fdx = 0; fdy = 0; fdz = 1; } else { fdx /= fdl; fdy /= fdl; fdz /= fdl; }
                float gas = spd > 24.0 ? 0.9f : 0.45f;
                float brake = spd < 19.0 ? 0.35f : 0.0f;

                w.Write((float)spd); w.Write(gas); w.Write(brake); w.Write(0f); w.Write((float)radius);
                w.Write(sideL[i]); w.Write(sideR[i]); w.Write(0f); w.Write(0f);
                w.Write(0f); w.Write(1f); w.Write(0f);
                w.Write((float)cum[i]);
                w.Write((float)fdx); w.Write((float)fdy); w.Write((float)fdz);
                w.Write(0f); w.Write((float)fdy);
            }
        }
    }

    // Strict Assetto Corsa right-handed row-major 4x4 dummy matrix: Y = Up, Z = Forward, det = +1.000!
    static byte[] MakeAcDummyMatrix(double tx, double ty, double tz, double fx, double fy, double fz) {
        double fl = Math.Sqrt(fx * fx + fy * fy + fz * fz);
        if (fl < 1e-8) { fx = 0; fy = 0; fz = 1; } else { fx /= fl; fy /= fl; fz /= fl; }
        // Right = normalize(WorldUp x Forward) = normalize(fz, 0, -fx)
        double rx = fz, ry = 0.0, rz = -fx;
        double rl = Math.Sqrt(rx * rx + rz * rz);
        if (rl < 1e-8) { rx = 1; rz = 0; } else { rx /= rl; rz /= rl; }
        // True Up = normalize(Forward x Right) -> guarantees U.y > 0 (strictly upright!)
        double ux = fy * rz - fz * ry;
        double uy = fz * rx - fx * rz;
        double uz = fx * ry - fy * rx;
        double ul = Math.Sqrt(ux * ux + uy * uy + uz * uz);
        if (ul < 1e-8) { ux = 0; uy = 1; uz = 0; } else { ux /= ul; uy /= ul; uz /= ul; }
        if (uy < 0) { ux = -ux; uy = -uy; uz = -uz; rx = -rx; rz = -rz; }

        float[] m = new float[16] {
            (float)rx, (float)ry, (float)rz, 0f,
            (float)ux, (float)uy, (float)uz, 0f,
            (float)fx, (float)fy, (float)fz, 0f,
            (float)tx, (float)ty, (float)tz, 1f
        };
        byte[] buf = new byte[64];
        Buffer.BlockCopy(m, 0, buf, 0, 64);
        return buf;
    }

    static void RebuildAcDummiesAndAi(Kn5 k, TerrainSampler terRoad, TerrainSampler terPit, List<double[]> pitPts3D, string layoutDir, StringBuilder log) {
        // Remove all existing AC_* dummy nodes
        k.Root.Children.RemoveAll(n => n.Cls == 1 && n.Name.StartsWith("AC_"));

        Action<string, double, double, double> AddDummy = (name, d, latRight, yOff) => {
            double x, z, y, fx, fz, rx, rz;
            RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double tx = x + rx * latRight, tz = z + rz * latRight;
            double ty = terRoad.SampleY(tx, tz, y) + yOff;
            // Smooth 3D forward vector following road pitch (d+3 - d-3)
            double xp, zp, yp, xp2, zp2, yp2, dfx, dfz, drx, drz;
            RoadPose(d - 3.0, out xp, out zp, out yp, out dfx, out dfz, out drx, out drz);
            RoadPose(d + 3.0, out xp2, out zp2, out yp2, out dfx, out dfz, out drx, out drz);
            double y1 = terRoad.SampleY(xp + drx * latRight, zp + drz * latRight, yp);
            double y2 = terRoad.SampleY(xp2 + drx * latRight, zp2 + drz * latRight, yp2);
            double vfx = xp2 - xp, vfy = y2 - y1, vfz = zp2 - zp;
            k.Root.Children.Add(new Kn5Node {
                Cls = 1, Name = name, Active = true,
                Matrix = MakeAcDummyMatrix(tx, ty, tz, vfx, vfy, vfz)
            });
        };

        // 1) Timing Gates in EXACT forward driving order (d = 234 -> 2172 -> 4150 -> 234)
        //    AC_TIME_0_L spans LEFT to -22.5m so cars exiting 1PITLANE_gravel ALWAYS trigger Start/Finish!
        AddDummy("AC_TIME_0_L", 234.0, -22.5, 1.0); AddDummy("AC_TIME_0_R", 234.0, +6.5, 1.0);
        AddDummy("AC_TIME_1_L", 2172.0, -6.5, 1.0);  AddDummy("AC_TIME_1_R", 2172.0, +6.5, 1.0);
        AddDummy("AC_TIME_2_L", 4150.0, -6.5, 1.0);  AddDummy("AC_TIME_2_R", 4150.0, +6.5, 1.0);

        // 2) 12 Staggered Race Grid Slots (AC_START_0..11) behind Start/Finish (d=234m), strictly ON the 7.0m flat asphalt!
        for (int i = 0; i < 12; i++) {
            double sd = 227.5 - i * 6.0;
            double lat = (i % 2 == 0) ? -1.55 : +1.55;
            AddDummy("AC_START_" + i, sd, lat, 0.12);
        }
        // 3) 12 Real Pit Lane Slots (AC_PIT_0..11) along the straight parallel section of 1PITLANE_gravel (d ≈ 204m down to ~116m, 8.0m spacing)!
        double pitSF_s = 0, pitMax_s = 0, bestSFDiff = 1e9;
        double pitEndS = pitPts3D[pitPts3D.Count - 1][4];
        foreach (var pp in pitPts3D) {
            double df = Math.Abs(pp[5] - 234.0);
            if (df < bestSFDiff) { bestSFDiff = df; pitSF_s = pp[4]; }
            double df2 = Math.Abs(pp[5] - 204.0);
            if (df2 < 2.5) pitMax_s = pp[4];
        }
        if (pitMax_s < 100) pitMax_s = pitSF_s - 30.0;
        for (int i = 0; i < 12; i++) {
            double ps = pitMax_s - i * 8.0;
            double fx, fy, fz, rx, rz;
            var pt = SamplePitAtArc(pitPts3D, ps, out fx, out fy, out fz, out rx, out rz);
            double tx = pt[0] - rx * 0.25, tz = pt[2] - rz * 0.25;
            double ty = terPit.SampleY(tx, tz, pt[1]) + 0.12;
            k.Root.Children.Add(new Kn5Node {
                Cls = 1, Name = "AC_PIT_" + i, Active = true,
                Matrix = MakeAcDummyMatrix(tx, ty, tz, fx, fy, fz)
            });
        }
        // 4) Flying hotlap start before start/finish
        AddDummy("AC_HOTLAP_START_0", 135.0, 0.0, 0.12);

        // 5) Generate valid AC binary Version 7 fast_lane.ai starting at Start/Finish (d = 234.0 m)
        double totalL = ccw[ccw.Count - 1][3];
        int N = (int)Math.Round(totalL / 3.0);
        double stepL = totalL / N;
        double[] px = new double[N], py = new double[N], pz = new double[N];
        float[] sL = new float[N], sR = new float[N];
        for (int i = 0; i < N; i++) {
            double d = (234.0 + i * stepL) % totalL;
            double x, z, y, fx, fz, rx, rz;
            RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            px[i] = x; pz[i] = z; py[i] = terRoad.SampleY(x, z, y) + 0.04;
            float side = (float)(BuildPolish.MainRoadHalfWidthAt(d) - 0.15);
            sL[i] = side; sR[i] = side;
        }
        string aiDir = Path.Combine(layoutDir, "ai");
        Directory.CreateDirectory(aiDir);
        string fastPath = Path.Combine(aiDir, "fast_lane.ai");
        WriteAiSplineV7(fastPath, px, py, pz, sL, sR, null, 225000);

        // 6) Generate valid AC binary Version 7 pit_lane.ai (closed loop starting on 1PITLANE_gravel at d ≈ 234m -> exit d=304 -> main loop -> entry d=46 -> d ≈ 234m)
        var rawPit = new List<double[]>(); // x, y, z, isPit (1 or 0), side
        // a) Pit exit: pitSF_s -> pitEndS
        for (double s = pitSF_s; s <= pitEndS; s += 3.0) {
            double fx, fy, fz, rx, rz; var pt = SamplePitAtArc(pitPts3D, s, out fx, out fy, out fz, out rx, out rz);
            rawPit.Add(new double[] { pt[0] - rx * 0.25, terPit.SampleY(pt[0] - rx * 0.25, pt[2] - rz * 0.25, pt[1]) + 0.04, pt[2] - rz * 0.25, 1.0, 2.30 });
        }
        // b) Main track: d = 307m -> totalL -> 0 -> 43m
        double mainSpan = (totalL - 307.0) + 43.0;
        int mainSteps = (int)Math.Round(mainSpan / 3.0);
        for (int i = 0; i <= mainSteps; i++) {
            double d = (307.0 + i * (mainSpan / mainSteps)) % totalL;
            double x, z, y, fx, fz, rx, rz;
            RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            rawPit.Add(new double[] { x, terRoad.SampleY(x, z, y) + 0.04, z, 0.0, BuildPolish.MainRoadHalfWidthAt(d) - 0.15 });
        }
        // c) Pit entry: 0 -> pitSF_s - 3.0
        for (double s = 0; s < pitSF_s - 1.5; s += 3.0) {
            double fx, fy, fz, rx, rz; var pt = SamplePitAtArc(pitPts3D, s, out fx, out fy, out fz, out rx, out rz);
            rawPit.Add(new double[] { pt[0] - rx * 0.25, terPit.SampleY(pt[0] - rx * 0.25, pt[2] - rz * 0.25, pt[1]) + 0.04, pt[2] - rz * 0.25, 1.0, 2.30 });
        }
        int NP = rawPit.Count;
        double[] ppx = new double[NP], ppy = new double[NP], ppz = new double[NP];
        float[] psL = new float[NP], psR = new float[NP], pCap = new float[NP];
        for (int i = 0; i < NP; i++) {
            ppx[i] = rawPit[i][0]; ppy[i] = rawPit[i][1]; ppz[i] = rawPit[i][2];
            psL[i] = (float)rawPit[i][4]; psR[i] = (float)rawPit[i][4];
            pCap[i] = rawPit[i][3] > 0.5 ? 22.0f : 40.0f;
        }
        string pitAiPath = Path.Combine(aiDir, "pit_lane.ai");
        WriteAiSplineV7(pitAiPath, ppx, ppy, ppz, psL, psR, pCap, 232000);
        log.AppendLine(string.Format("Rebuilt 31 upright AC dummies (AC_TIME_0_L=-22.5m, 12 AC_START, 12 AC_PIT on 1PITLANE_gravel, HOTLAP) + fast_lane.ai v7 (N={0}) + pit_lane.ai v7 (N={1})", N, NP));
    }

    static Bitmap TexPotholePatch() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb); var rnd = new Random(740);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 78, 74, 68)); g.SmoothingMode = SmoothingMode.AntiAlias;
            PointF[] poly = new PointF[16];
            for (int i = 0; i < 16; i++) { double a = 2 * Math.PI * i / 16, rad = 82 + rnd.Next(-16, 18); poly[i] = new PointF((float)(128 + Math.Cos(a) * rad), (float)(128 + Math.Sin(a) * rad * 0.72)); }
            using (var br = new SolidBrush(Color.FromArgb(255, 86, 82, 76))) g.FillClosedCurve(br, poly);
            PointF[] hole = new PointF[12];
            for (int i = 0; i < 12; i++) { double a = 2 * Math.PI * i / 12, rad = 38 + rnd.Next(-10, 12); hole[i] = new PointF((float)(128 + Math.Cos(a) * rad), (float)(128 + Math.Sin(a) * rad * 0.62)); }
            using (var br = new SolidBrush(Color.FromArgb(255, 48, 44, 40))) g.FillClosedCurve(br, hole);
            using (var p = new Pen(Color.FromArgb(255, 38, 35, 32), 3)) {
                g.DrawLines(p, new PointF[] { new PointF(90, 125), new PointF(65, 118), new PointF(44, 132) });
                g.DrawLines(p, new PointF[] { new PointF(165, 126), new PointF(192, 134), new PointF(214, 122) });
                g.DrawLines(p, new PointF[] { new PointF(125, 95), new PointF(132, 72) });
            }
            for (int i = 0; i < 45; i++) using (var br = new SolidBrush(Color.FromArgb(255, 135, 128, 112))) g.FillRectangle(br, 100 + rnd.Next(56), 108 + rnd.Next(40), 3, 3);
        }
        return bmp;
    }

    static Bitmap TexTarPatch() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb); var rnd = new Random(745);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 96, 92, 86));
            using (var br = new SolidBrush(Color.FromArgb(255, 98, 94, 88))) g.FillRectangle(br, 18, 22, s - 36, s - 44);
            using (var p = new Pen(Color.FromArgb(255, 56, 53, 50), 5)) g.DrawRectangle(p, 20, 24, s - 40, s - 48);
            for (int i = 0; i < 900; i++) { int v = rnd.Next(-16, 16); using (var br = new SolidBrush(Color.FromArgb(255, 98 + v, 94 + v, 88 + v))) g.FillRectangle(br, 22 + rnd.Next(s - 44), 26 + rnd.Next(s - 52), 3, 3); }
        }
        return bmp;
    }

    static Bitmap TexChurchWall() {
        int w = 512, h = 512; var bmp = MakeNoisy(w, h, Color.FromArgb(212, 204, 188), 10, 101); var rnd = new Random(102);
        using (var g = Graphics.FromImage(bmp)) {
            g.SmoothingMode = SmoothingMode.AntiAlias;
            for (int i = 0; i < 60; i++) { int sh = rnd.Next(-16, 12); using (var br = new SolidBrush(Color.FromArgb(22, Math.Max(0, 200 + sh), Math.Max(0, 190 + sh), Math.Max(0, 172 + sh)))) g.FillEllipse(br, rnd.Next(w) - 40, rnd.Next(h) - 30, rnd.Next(30, 120), rnd.Next(20, 80)); }
            for (int i = 0; i < 120; i++) using (var p = new Pen(Color.FromArgb(28, 130, 120, 105), 1)) g.DrawRectangle(p, rnd.Next(w), rnd.Next(h), rnd.Next(14, 34), rnd.Next(8, 18));
            // Baked AO under eaves (top) and ground contact (bottom)!
            using (var lgT = new LinearGradientBrush(new Point(0, 0), new Point(0, 80), Color.FromArgb(95, 55, 50, 44), Color.FromArgb(0, 55, 50, 44))) g.FillRectangle(lgT, 0, 0, w, 80);
            using (var lgB = new LinearGradientBrush(new Point(0, h - 120), new Point(0, h), Color.FromArgb(0, 68, 62, 52), Color.FromArgb(110, 68, 62, 52))) g.FillRectangle(lgB, 0, h - 120, w, 120);
        }
        return bmp;
    }

    static Bitmap TexChurchRoof() {
        int w = 512, h = 512; var bmp = MakeNoisy(w, h, Color.FromArgb(168, 96, 68), 12, 201); var rnd = new Random(202);
        using (var g = Graphics.FromImage(bmp)) {
            int cols = 16, rows = 12, cw = w / cols, ch = h / rows;
            for (int r = 0; r < rows; r++) for (int c = 0; c < cols; c++) {
                int x = c * cw, y = r * ch, v = rnd.Next(-22, 24);
                Color col = Color.FromArgb(255, Math.Max(80, Math.Min(220, 174 + v)), Math.Max(50, Math.Min(160, 98 + v / 2)), Math.Max(40, Math.Min(130, 72 + v / 3)));
                using (var br = new LinearGradientBrush(new Rectangle(x, y, cw, ch), ShiftC(col, 15), ShiftC(col, -25), 0f)) g.FillRectangle(br, x + 1, y + 1, cw - 2, ch - 2);
                using (var p = new Pen(Color.FromArgb(95, 70, 38, 25), 2)) { g.DrawLine(p, x, y, x, y + ch); g.DrawLine(p, x, y + ch - 1, x + cw, y + ch - 1); }
            }
        }
        return bmp;
    }
    static Color ShiftC(Color c, int d) { return Color.FromArgb(255, Math.Max(0, Math.Min(255, c.R + d)), Math.Max(0, Math.Min(255, c.G + d)), Math.Max(0, Math.Min(255, c.B + d))); }

    static Bitmap TexDryStone() {
        int w = 512, h = 512; var bmp = MakeNoisy(w, h, Color.FromArgb(92, 88, 78), 10, 301); var rnd = new Random(302);
        using (var g = Graphics.FromImage(bmp)) {
            int y = 0;
            while (y < h) {
                int rh = rnd.Next(24, 42), x = -rnd.Next(0, 30);
                while (x < w) {
                    int sw = rnd.Next(36, 86), v = rnd.Next(-28, 30);
                    Color st = Color.FromArgb(255, Math.Max(70, Math.Min(210, 150 + v)), Math.Max(68, Math.Min(205, 144 + v)), Math.Max(60, Math.Min(195, 130 + v)));
                    var rect = new Rectangle(x + 2, y + 2, sw - 4, rh - 4);
                    using (var br = new SolidBrush(st)) g.FillRectangle(br, rect);
                    using (var p = new Pen(Color.FromArgb(145, 52, 48, 42), 2)) g.DrawRectangle(p, rect);
                    x += sw;
                }
                y += rh;
            }
            // Ground AO darkening at bottom of dry-stone wall
            using (var lgB = new LinearGradientBrush(new Point(0, h - 100), new Point(0, h), Color.FromArgb(0, 35, 32, 28), Color.FromArgb(100, 35, 32, 28))) g.FillRectangle(lgB, 0, h - 100, w, 100);
        }
        return bmp;
    }

    static Bitmap TexCotto() {
        int w = 512, h = 512; var bmp = MakeNoisy(w, h, Color.FromArgb(204, 156, 138), 7, 401); var rnd = new Random(402);
        using (var g = Graphics.FromImage(bmp)) {
            int tile = 32;
            for (int y = 0; y < h; y += tile) for (int x = 0; x < w; x += tile) {
                int v = rnd.Next(-10, 11);
                using (var br = new SolidBrush(Color.FromArgb(255, 204 + v, 154 + v, 136 + v))) g.FillRectangle(br, x + 1, y + 1, tile - 2, tile - 2);
                using (var p = new Pen(Color.FromArgb(70, 140, 105, 92), 1)) g.DrawRectangle(p, x, y, tile, tile);
            }
        }
        return bmp;
    }

    static Bitmap TexWood() {
        int w = 256, h = 256; var bmp = MakeNoisy(w, h, Color.FromArgb(108, 76, 48), 8, 501); var rnd = new Random(502);
        using (var g = Graphics.FromImage(bmp)) {
            for (int x = 0; x < w; x += 24) using (var p = new Pen(Color.FromArgb(110, 55, 36, 20), 2)) g.DrawLine(p, x, 0, x, h);
            for (int i = 0; i < 60; i++) { int x = rnd.Next(w); using (var p = new Pen(Color.FromArgb(40, 65, 42, 22), 1)) g.DrawLine(p, x, 0, x + rnd.Next(-4, 5), h); }
        }
        return bmp;
    }

    static Bitmap TexSolid(int w, int h, Color c, int grain) { return MakeNoisy(w, h, c, grain, c.ToArgb()); }

    static Bitmap TexMirrorFace() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 210, 40, 30)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var br = new SolidBrush(Color.FromArgb(255, 240, 240, 240))) g.FillEllipse(br, 6, 6, s - 12, s - 12);
            using (var p = new Pen(Color.FromArgb(255, 210, 32, 28), 18)) for (int a = 0; a < 360; a += 45) g.DrawArc(p, 16, 16, s - 32, s - 32, a, 22);
            using (var gp = new GraphicsPath()) {
                gp.AddEllipse(26, 26, s - 52, s - 52);
                using (var lg = new LinearGradientBrush(new Point(0, 26), new Point(0, s - 26), Color.FromArgb(255, 165, 205, 240), Color.FromArgb(255, 115, 128, 108))) g.FillPath(lg, gp);
                using (var hl = new SolidBrush(Color.FromArgb(110, 255, 255, 255))) g.FillEllipse(hl, 55, 45, 75, 45);
                using (var rim = new Pen(Color.FromArgb(255, 60, 60, 60), 3)) g.DrawEllipse(rim, 26, 26, s - 52, s - 52);
            }
        }
        return bmp;
    }

    // ---- ROAD SIGNS ----
    static Bitmap SignDivietoAccesso() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 205, 26, 26)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var br = new SolidBrush(Color.FromArgb(255, 245, 245, 245))) g.FillEllipse(br, 6, 6, s - 12, s - 12);
            using (var br = new SolidBrush(Color.FromArgb(255, 205, 26, 26))) g.FillEllipse(br, 14, 14, s - 28, s - 28);
            using (var br = new SolidBrush(Color.FromArgb(255, 248, 248, 248))) g.FillRectangle(br, 44, s / 2 - 22, s - 88, 44);
        }
        return bmp;
    }

    static Bitmap SignLimit50() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 208, 26, 26)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
            using (var br = new SolidBrush(Color.FromArgb(255, 245, 245, 245))) g.FillEllipse(br, 6, 6, s - 12, s - 12);
            using (var br = new SolidBrush(Color.FromArgb(255, 208, 26, 26))) g.FillEllipse(br, 12, 12, s - 24, s - 24);
            using (var br = new SolidBrush(Color.FromArgb(255, 248, 248, 248))) g.FillEllipse(br, 40, 40, s - 80, s - 80);
            using (var f = new Font("Arial", 82, FontStyle.Bold, GraphicsUnit.Pixel))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                g.DrawString("50", f, Brushes.Black, new RectangleF(0, 6, s, s), sf);
        }
        return bmp;
    }

    static Bitmap SignTriangleBase(Action<Graphics, int> drawSymbol) {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 208, 24, 24)); g.SmoothingMode = SmoothingMode.AntiAlias;
            PointF[] outer = { new PointF(s / 2f, 12), new PointF(s - 12, s - 16), new PointF(12, s - 16) };
            PointF[] red   = { new PointF(s / 2f, 20), new PointF(s - 19, s - 22), new PointF(19, s - 22) };
            PointF[] inner = { new PointF(s / 2f, 54), new PointF(s - 48, s - 42), new PointF(48, s - 42) };
            using (var p = new Pen(Color.FromArgb(255, 246, 246, 246), 14) { LineJoin = LineJoin.Round }) g.DrawPolygon(p, outer);
            using (var br = new SolidBrush(Color.FromArgb(255, 246, 246, 246))) g.FillPolygon(br, outer);
            using (var p = new Pen(Color.FromArgb(255, 208, 24, 24), 16) { LineJoin = LineJoin.Round }) g.DrawPolygon(p, red);
            using (var br = new SolidBrush(Color.FromArgb(255, 208, 24, 24))) g.FillPolygon(br, red);
            using (var br = new SolidBrush(Color.FromArgb(255, 248, 248, 248))) g.FillPolygon(br, inner);
            drawSymbol(g, s);
        }
        return bmp;
    }

    static Bitmap SignDoppiaCurvaSx() {
        return SignTriangleBase((g, s) => {
            using (var p = new Pen(Color.Black, 16) { LineJoin = LineJoin.Round })
                g.DrawLines(p, new PointF[] { new PointF(142, 202), new PointF(142, 168), new PointF(110, 146), new PointF(110, 108) });
            g.FillPolygon(Brushes.Black, new PointF[] { new PointF(110, 86), new PointF(92, 118), new PointF(128, 118) });
        });
    }

    static Bitmap SignCurvaSx() {
        return SignTriangleBase((g, s) => {
            using (var p = new Pen(Color.Black, 16) { LineJoin = LineJoin.Round })
                g.DrawLines(p, new PointF[] { new PointF(144, 202), new PointF(144, 152), new PointF(108, 118) });
            g.FillPolygon(Brushes.Black, new PointF[] { new PointF(92, 102), new PointF(102, 136), new PointF(126, 112) });
        });
    }

    static Bitmap SignSenzaUscita() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 242, 242, 242)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var br = new SolidBrush(Color.FromArgb(255, 18, 82, 178))) g.FillRectangle(br, 10, 10, s - 20, s - 20);
            using (var br = new SolidBrush(Color.FromArgb(255, 248, 248, 248))) g.FillRectangle(br, s / 2 - 20, 74, 40, 146);
            using (var br = new SolidBrush(Color.FromArgb(255, 215, 28, 26))) g.FillRectangle(br, s / 2 - 58, 42, 116, 36);
            using (var p = new Pen(Color.White, 4)) g.DrawRectangle(p, s / 2 - 58, 42, 116, 36);
        }
        return bmp;
    }

    static Bitmap SignBivioMarrone() {
        int w = 512, h = 256; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 68, 52, 34)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
            using (var br = new SolidBrush(Color.FromArgb(255, 170, 174, 178))) g.FillRectangle(br, 8, 8, w - 16, 52);
            using (var p = new Pen(Color.FromArgb(255, 215, 210, 196), 5)) g.DrawRectangle(p, 6, 6, w - 12, h - 12);
            using (var f0 = new Font("Arial", 26, FontStyle.Bold, GraphicsUnit.Pixel))
            using (var f1 = new Font("Arial", 30, FontStyle.Bold, GraphicsUnit.Pixel))
            using (var f2 = new Font("Arial", 24, FontStyle.Regular, GraphicsUnit.Pixel))
            using (var brY = new SolidBrush(Color.FromArgb(255, 236, 224, 185))) {
                g.DrawString("MONZAMBANO", f0, Brushes.Black, 28, 18);
                g.DrawString("<- Str. San Pietro", f1, brY, 28, 86);
                g.DrawString("<- Oratorio S. Pietro", f2, brY, 28, 146);
                g.DrawString("<- Turrini - Baroni", f2, brY, 28, 192);
            }
        }
        return bmp;
    }

    static Bitmap SignBluFreccia(string label, bool arrowRight) {
        int w = 512, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 22, 86, 176)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
            using (var p = new Pen(Color.White, 6)) g.DrawRectangle(p, 5, 5, w - 10, h - 10);
            using (var f = new Font("Arial", 34, FontStyle.Bold, GraphicsUnit.Pixel))
            using (var sf = new StringFormat { Alignment = StringAlignment.Near, LineAlignment = StringAlignment.Center }) {
                if (arrowRight) {
                    g.FillPolygon(Brushes.White, new PointF[] { new PointF(472, 64), new PointF(424, 30), new PointF(424, 48), new PointF(382, 48), new PointF(382, 80), new PointF(424, 80), new PointF(424, 98) });
                    g.DrawString(label, f, Brushes.White, new RectangleF(24, 0, 350, h), sf);
                } else {
                    g.FillPolygon(Brushes.White, new PointF[] { new PointF(40, 64), new PointF(88, 30), new PointF(88, 48), new PointF(130, 48), new PointF(130, 80), new PointF(88, 80), new PointF(88, 98) });
                    g.DrawString(label, f, Brushes.White, new RectangleF(146, 0, 345, h), sf);
                }
            }
        }
        return bmp;
    }

    static Bitmap SignMarroneLocalita(string label, bool arrowRight) {
        int w = 512, h = 192; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 122, 72, 44)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
            using (var p = new Pen(Color.FromArgb(255, 240, 236, 226), 6)) g.DrawRectangle(p, 8, 8, w - 16, h - 16);
            using (var f = new Font("Arial", 32, FontStyle.Bold, GraphicsUnit.Pixel))
            using (var sf = new StringFormat { Alignment = StringAlignment.Near, LineAlignment = StringAlignment.Center }) {
                if (arrowRight) {
                    g.FillPolygon(Brushes.White, new PointF[] { new PointF(476, 96), new PointF(424, 58), new PointF(424, 80), new PointF(386, 80), new PointF(386, 112), new PointF(424, 112), new PointF(424, 134) });
                    g.DrawString(label, f, Brushes.White, new RectangleF(28, 0, 350, h), sf);
                } else {
                    g.FillPolygon(Brushes.White, new PointF[] { new PointF(34, 96), new PointF(84, 58), new PointF(84, 80), new PointF(122, 80), new PointF(122, 112), new PointF(84, 112), new PointF(84, 134) });
                    g.DrawString(label, f, Brushes.White, new RectangleF(138, 0, 355, h), sf);
                }
            }
        }
        return bmp;
    }

    static Bitmap SignFrecciaBianca() {
        int w = 256, h = 96; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 242, 242, 238)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var p = new Pen(Color.FromArgb(255, 65, 65, 65), 4)) g.DrawRectangle(p, 4, 4, w - 8, h - 8);
            g.FillPolygon(Brushes.Black, new PointF[] { new PointF(26, 48), new PointF(64, 24), new PointF(64, 38), new PointF(98, 38), new PointF(98, 58), new PointF(64, 58), new PointF(64, 72) });
            using (var br = new SolidBrush(Color.FromArgb(255, 55, 55, 55))) { g.FillRectangle(br, 114, 34, 110, 10); g.FillRectangle(br, 114, 52, 84, 9); }
        }
        return bmp;
    }

    static Bitmap SignVialetto024() {
        int w = 256, h = 384; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 238, 238, 234)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var p = new Pen(Color.FromArgb(255, 85, 85, 85), 6)) g.DrawRectangle(p, 6, 6, w - 12, h - 12);
            using (var br = new SolidBrush(Color.FromArgb(255, 160, 164, 166))) { g.FillEllipse(br, 88, 36, 80, 68); g.FillRectangle(br, 54, 116, 148, 14); }
            using (var br = new SolidBrush(Color.FromArgb(255, 104, 114, 122))) g.FillRectangle(br, 14, 164, w - 28, 60);
            using (var br = new SolidBrush(Color.FromArgb(255, 225, 228, 230))) g.FillRectangle(br, 36, 188, w - 72, 12);
            using (var br = new SolidBrush(Color.FromArgb(255, 198, 56, 52))) g.FillRectangle(br, 26, 250, 56, 44);
        }
        return bmp;
    }

    static Bitmap SignPannelloIntegrativo() {
        int w = 128, h = 256; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 244, 244, 240)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var p = new Pen(Color.FromArgb(255, 45, 45, 45), 6)) g.DrawRectangle(p, 5, 5, w - 10, h - 10);
            g.FillPolygon(Brushes.Black, new PointF[] { new PointF(64, 40), new PointF(34, 95), new PointF(94, 95) });
            g.FillRectangle(Brushes.Black, 54, 92, 20, 68);
            using (var p = new Pen(Color.FromArgb(255, 70, 70, 70), 6)) { g.DrawLine(p, 28, 195, 100, 195); g.DrawLine(p, 28, 218, 100, 218); }
        }
        return bmp;
    }

    static Bitmap SignObbligoBlu(bool leftArrow) {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 22, 86, 175)); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var br = new SolidBrush(Color.FromArgb(255, 242, 242, 242))) g.FillEllipse(br, 6, 6, s - 12, s - 12);
            using (var br = new SolidBrush(Color.FromArgb(255, 24, 90, 178))) g.FillEllipse(br, 14, 14, s - 28, s - 28);
            if (leftArrow) {
                using (var p = new Pen(Color.White, 22)) g.DrawLine(p, 180, 175, 92, 88);
                g.FillPolygon(Brushes.White, new PointF[] { new PointF(70, 66), new PointF(80, 124), new PointF(128, 76) });
            } else {
                using (var p = new Pen(Color.White, 22)) g.DrawLine(p, 76, 76, 164, 164);
                g.FillPolygon(Brushes.White, new PointF[] { new PointF(186, 186), new PointF(176, 128), new PointF(128, 176) });
            }
        }
        return bmp;
    }

    // ==================== ROAD RIBBON + SOFT SHOULDER + TERRAIN CARVING + SCARPATE ====================
    static void AddRoadWithShoulders(TerrainSampler ter, MeshAcc roadMesh, MeshAcc shMesh, List<double[]> pts, double yLift, double shW, double uvLenScale) {
        double vAcc = 0;
        double[] prevL = null, prevR = null, prevSL = null, prevSR = null;
        for (int i = 0; i < pts.Count; i++) {
            double x = pts[i][0], z = pts[i][1], hw = pts[i][2];
            int i0 = Math.Max(0, i - 1), i1 = Math.Min(pts.Count - 1, i + 1);
            double fx = pts[i1][0] - pts[i0][0], fz = pts[i1][1] - pts[i0][1];
            double fl = Math.Sqrt(fx * fx + fz * fz); if (fl < 1e-6) continue;
            fx /= fl; fz /= fl; double rx = -fz, rz = fx;
            double stepD = (i > 0) ? Math.Sqrt(Math.Pow(x - pts[i - 1][0], 2) + Math.Pow(z - pts[i - 1][1], 2)) : 0;
            vAcc += stepD;
            double lx = x - rx * hw, lz = z - rz * hw, rxx = x + rx * hw, rzz = z + rz * hw;
            double yc = ter.SampleY(x, z, 24.0);
            // Smooth cross-slope: blend center and edge Y so side road never dips under terrain triangles!
            double yl = Math.Max(ter.SampleY(lx, lz, yc), yc - 0.12) + yLift;
            double yr = Math.Max(ter.SampleY(rxx, rzz, yc), yc - 0.12) + yLift;
            double[] curL = new double[] { lx, yl, lz }, curR = new double[] { rxx, yr, rzz };
            double[] curSL = null, curSR = null;
            if (shMesh != null && shW > 0) {
                double slx = x - rx * (hw + shW), slz = z - rz * (hw + shW);
                double srx = x + rx * (hw + shW), srz = z + rz * (hw + shW);
                curSL = new double[] { slx, ter.SampleY(slx, slz, yl) - 0.04, slz };
                curSR = new double[] { srx, ter.SampleY(srx, srz, yr) - 0.04, srz };
            }
            if (prevL != null) {
                double v0 = (vAcc - stepD) / uvLenScale, v1 = vAcc / uvLenScale;
                roadMesh.AddQuad(prevL, prevR, curR, curL, 0, v0, 1, v1, false);
                if (shMesh != null && prevSL != null) {
                    shMesh.AddQuad(prevSL, prevL, curL, curSL, 0, v0, 1, v1, false);
                    shMesh.AddQuad(prevR, prevSR, curSR, curR, 0, v0, 1, v1, false);
                }
            }
            prevL = curL; prevR = curR; prevSL = curSL; prevSR = curSR;
        }
    }

    static void AddRoadLineAlong(TerrainSampler ter, MeshAcc lineMesh, List<double[]> poly, double latOff, double lineW, double yLift) {
        var lp = new List<double[]>();
        for (int i = 0; i < poly.Count; i++) {
            int i0 = Math.Max(0, i - 1), i1 = Math.Min(poly.Count - 1, i + 1);
            double fx = poly[i1][0] - poly[i0][0], fz = poly[i1][1] - poly[i0][1];
            double fl = Math.Sqrt(fx * fx + fz * fz); if (fl < 1e-6) continue;
            fx /= fl; fz /= fl; double rx = -fz, rz = fx;
            lp.Add(new double[] { poly[i][0] + rx * latOff, poly[i][1] + rz * latOff, lineW * 0.5 });
        }
        AddRoadWithShoulders(ter, lineMesh, null, lp, yLift, 0, 4.0);
    }

    // Soft AO shadow strip along an edge (p0 -> p1), extending outward by `width` along (outX, outZ)
    static void AddAoEdge(TerrainSampler ter, MeshAcc aoMesh, double x0, double z0, double x1, double z1, double outX, double outZ, double width, double yLift) {
        double ol = Math.Sqrt(outX * outX + outZ * outZ); outX /= ol; outZ /= ol;
        double y0 = ter.SampleY(x0, z0, 24) + yLift, y1 = ter.SampleY(x1, z1, 24) + yLift;
        double ox0 = x0 + outX * width, oz0 = z0 + outZ * width;
        double ox1 = x1 + outX * width, oz1 = z1 + outZ * width;
        double oy0 = ter.SampleY(ox0, oz0, y0) + yLift, oy1 = ter.SampleY(ox1, oz1, y1) + yLift;
        // Check winding for +Y normal: (ox0-x0) x (x1-x0) -> if ny < 0 swap
        double ny = (oz0 - z0) * (x1 - x0) - (ox0 - x0) * (z1 - z0);
        double[] a = { x0, y0, z0 }, b = { ox0, oy0, oz0 }, c = { ox1, oy1, oz1 }, d = { x1, y1, z1 };
        if (ny >= 0) aoMesh.AddQuad(a, b, c, d, 0, 0, 1, 1, false);
        else aoMesh.AddQuad(d, c, b, a, 0, 0, 1, 1, false);
    }

    static void AddTriangleIsland(TerrainSampler ter, MeshAcc grassMesh, MeshAcc kerbMesh, MeshAcc aoMesh, double[][] c3, double height, double kerbW) {
        double ny = (c3[1][1] - c3[0][1]) * (c3[2][0] - c3[0][0]) - (c3[1][0] - c3[0][0]) * (c3[2][1] - c3[0][1]);
        if (ny < 0) { var tmp = c3[1]; c3[1] = c3[2]; c3[2] = tmp; }
        double[] ys = new double[3];
        double cx = (c3[0][0] + c3[1][0] + c3[2][0]) / 3.0, cz = (c3[0][1] + c3[1][1] + c3[2][1]) / 3.0;
        for (int i = 0; i < 3; i++) ys[i] = ter.SampleY(c3[i][0], c3[i][1], 24.0);
        double[][] m = new double[3][];
        for (int i = 0; i < 3; i++) {
            int j = (i + 1) % 3;
            double mx = (c3[i][0] + c3[j][0]) / 2, mz = (c3[i][1] + c3[j][1]) / 2;
            m[i] = new double[] { mx, ter.SampleY(mx, mz, (ys[i] + ys[j]) / 2) + height, mz };
        }
        double[][] v = new double[3][];
        for (int i = 0; i < 3; i++) v[i] = new double[] { c3[i][0], ys[i] + height, c3[i][1] };
        Action<double[], double[], double[]> addTopTri = (a, b, c) => {
            int ia = grassMesh.AddVert(a[0], a[1], a[2], 0, 1, 0, a[0] / 4.0, a[2] / 4.0);
            int ib = grassMesh.AddVert(b[0], b[1], b[2], 0, 1, 0, b[0] / 4.0, b[2] / 4.0);
            int ic = grassMesh.AddVert(c[0], c[1], c[2], 0, 1, 0, c[0] / 4.0, c[2] / 4.0);
            grassMesh.AddTri(ia, ib, ic);
        };
        addTopTri(v[0], m[0], m[2]); addTopTri(m[0], v[1], m[1]); addTopTri(m[2], m[1], v[2]); addTopTri(m[0], m[1], m[2]);

        if (kerbW > 0 && kerbMesh != null) {
            for (int i = 0; i < 3; i++) {
                int j = (i + 1) % 3;
                double ex = c3[j][0] - c3[i][0], ez = c3[j][1] - c3[i][1];
                double el = Math.Sqrt(ex * ex + ez * ez);
                double mx = (c3[i][0] + c3[j][0]) / 2, mz = (c3[i][1] + c3[j][1]) / 2;
                double my = Math.Min(ys[i], ys[j]) - 0.15;
                double yaw = Math.Atan2(-ez, ex);
                kerbMesh.AddBoxClean(mx, my, mz, el + kerbW * 0.5, height + 0.19, kerbW, yaw, 1.5, true, false);
                if (aoMesh != null) {
                    // Outward normal away from triangle centroid (cx, cz)
                    double ox = mx - cx, oz = mz - cz;
                    AddAoEdge(ter, aoMesh, c3[i][0], c3[i][1], c3[j][0], c3[j][1], ox, oz, 0.55, 0.052);
                }
            }
        }
    }

    static void AddGroundPatch(TerrainSampler ter, MeshAcc mesh, double cx, double cz, double len, double wid, double yawRad, double yLift) {
        double cs = Math.Cos(yawRad), sn = Math.Sin(yawRad), hx = len / 2, hz = wid / 2;
        Func<double, double, double[]> P = (lx, lz) => {
            double wx = cx + lx * cs + lz * sn, wz = cz - lx * sn + lz * cs;
            return new double[] { wx, ter.SampleY(wx, wz, 24.0) + yLift, wz };
        };
        mesh.AddQuad(P(-hx, -hz), P(-hx, hz), P(hx, hz), P(hx, -hz), 0, 0, 1, 1, false);
    }

    // ==================== CARVE TERRAIN UNDER SIDE ROADS + FIX SCARPATE IN anello_demo.kn5 ====================
    static double DistToSeg(double px, double pz, double ax, double az, double bx, double bz) {
        double dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz;
        if (l2 < 1e-8) return Math.Sqrt((px - ax) * (px - ax) + (pz - az) * (pz - az));
        double t = Math.Max(0, Math.Min(1, ((px - ax) * dx + (pz - az) * dz) / l2));
        double qx = ax + t * dx, qz = az + t * dz;
        return Math.Sqrt((px - qx) * (px - qx) + (pz - qz) * (pz - qz));
    }

    static void CarveAndSculptTrack(Kn5 k, List<List<double[]>> sidePolys, List<double[]> extraCarvePts, StringBuilder log) {
        // 1) Precompute bounding boxes of all side road polylines for fast carving
        var segs = new List<double[]>(); // ax,az,bx,bz,hw
        foreach (var poly in sidePolys)
            for (int i = 0; i + 1 < poly.Count; i++)
                segs.Add(new double[] { poly[i][0], poly[i][1], poly[i + 1][0], poly[i + 1][1], Math.Max(poly[i][2], poly[i + 1][2]) });

        // 0) Smoothly narrow Strada Zerbi (d = 2815..4275 m): 7.0m -> 4.9m (and 4.7m through Cisari & Albera!) up to REAL SP74 junction (-59.7, 41.5)!
        Func<double, double> ZerbiTargetHW = (d) => BuildPolish.MainRoadHalfWidthAt(d);
        int narrowedVerts = 0;
        foreach (var n in k.Root.Children) {
            if (n.Cls != 2) continue;
            bool isRoad = n.Name == "2ROAD_rural";
            bool isSh   = n.Name.StartsWith("3SHOULDER_red");
            bool isVg   = n.Name.StartsWith("7GRASS_verge_red");
            if (!isRoad && !isSh && !isVg) continue;
            bool touchedN = false;
            for (int v = 0; v < n.VCount; v++) {
                double x = n.V[v * 11], z = n.V[v * 11 + 2];
                // Bounding box covering Strada Zerbi all the way to SP74 junction (-59.7, 41.5)
                if (x < -1020 || x > -40 || z < -860 || z > 65) continue;
                double sr, ry; double dCCW = NearestCCWDist(x, z, out sr, out ry);
                if (dCCW <= 2815 || dCCW >= 4275) continue;
                double thw = ZerbiTargetHW(dCCW);
                double delta = 3.50 - thw;
                if (delta < 0.005) continue;
                double ad = Math.Abs(sr);
                double shiftIn = 0;
                if (isRoad && ad <= 3.65) shiftIn = ad * (delta / 3.50);
                else if (isSh && ad >= 3.35 && ad <= 4.35) shiftIn = delta;
                else if (isVg && ad >= 4.00 && ad <= 8.85) {
                    double frac = Math.Max(0, Math.Min(1, (8.75 - ad) / (8.75 - 4.15)));
                    shiftIn = delta * frac;
                }
                if (shiftIn > 0.002) {
                    double cx0, cz0, cy0, fx0, fz0, rx0, rz0;
                    RoadPose(dCCW, out cx0, out cz0, out cy0, out fx0, out fz0, out rx0, out rz0);
                    double sign = sr >= 0 ? 1.0 : -1.0;
                    n.V[v * 11 + 0] = (float)(x - sign * rx0 * shiftIn);
                    n.V[v * 11 + 2] = (float)(z - sign * rz0 * shiftIn);
                    narrowedVerts++; touchedN = true;
                }
            }
            if (touchedN) { Geo.NormalsTangents(n, true); Geo.Bounds(n); }
        }
        log.AppendLine("Narrowed Strada Zerbi (7.0m -> 4.9m/4.7m, locked shoulders & verges): verts=" + narrowedVerts);

        int carvedVerts = 0, bankFixed = 0, clampedTris = 0;
        foreach (var n in k.Root.Children) {
            if (n.Cls != 2) continue;
            bool isSh = n.Name.StartsWith("3SHOULDER_red");
            bool isVerge = n.Name.StartsWith("7GRASS_verge_red");
            bool isTer = n.Name.StartsWith("7GRASS_terrain") || n.Name.StartsWith("7GRASS_mid_");
            if (!isSh && !isVerge && !isTer) continue;

            // Precompute vertices belonging to any terrain triangle crossing near/under the main road!
            // Those vertices MUST NEVER be lifted into an embankment (prevents hillock poke-through onto asphalt!)
            bool[] crossesRoad = null;
            if (isTer && n.Idx != null) {
                crossesRoad = new bool[n.VCount];
                int nt = n.Idx.Length / 3;
                for (int t = 0; t < nt; t++) {
                    int ia = n.Idx[t * 3], ib = n.Idx[t * 3 + 1], ic = n.Idx[t * 3 + 2];
                    double ax = n.V[ia * 11], az = n.V[ia * 11 + 2];
                    double bx = n.V[ib * 11], bz = n.V[ib * 11 + 2];
                    double cx = n.V[ic * 11], cz = n.V[ic * 11 + 2];
                    double[] pxs = { ax, bx, cx, (ax + bx + cx) / 3.0, (ax + bx) * 0.5, (bx + cx) * 0.5, (cx + ax) * 0.5 };
                    double[] pzs = { az, bz, cz, (az + bz + cz) / 3.0, (az + bz) * 0.5, (bz + cz) * 0.5, (cz + az) * 0.5 };
                    bool hitR = false;
                    for (int s = 0; s < 7; s++) {
                        double ssr, sry;
                        double sd = NearestCCWDist(pxs[s], pzs[s], out ssr, out sry);
                        if (Math.Abs(ssr) < BuildPolish.MainRoadHalfWidthAt(sd) + 1.8) { hitR = true; break; }
                    }
                    if (hitR) { crossesRoad[ia] = true; crossesRoad[ib] = true; crossesRoad[ic] = true; }
                }
            }

            bool touched = false;
            for (int v = 0; v < n.VCount; v++) {
                double x = n.V[v * 11], y = n.V[v * 11 + 1], z = n.V[v * 11 + 2];

                // A) Boosted (+25-30%) real sunken road embankments ("scarpate") from Street View & giro.mp4, cleared automatically around ALL side roads!
                if (isVerge || isTer) {
                    double sr, ry;
                    double dCCW = NearestCCWDist(x, z, out sr, out ry);
                    double ad = Math.Abs(sr);
                    double mainHW = BuildPolish.MainRoadHalfWidthAt(dCCW);
                    double minBankAd = isVerge ? (mainHW + 1.05) : (mainHW + 2.20);
                    if (isTer && crossesRoad != null && crossesRoad[v]) {
                        // Never lift triangles touching the road; keep vertices directly inside road corridor cleanly beneath asphalt!
                        if (ad < mainHW + 1.50 && y > ry - 0.22) { y = ry - 0.22; touched = true; }
                    } else if (dCCW > 18 && dCCW < 5920 && ad >= minBankAd && ad <= 30.0) {
                        double bankH = 0;
                        // S1 embankments (boosted ~1.25-1.30x; d=180..345 matches user's Street View comparison photo!)
                        if (sr > 0 && dCCW >= 180 && dCCW <= 345)          { double a = Math.Sin(Math.PI * (dCCW - 180) / 165.0); bankH = 2.00 * Math.Pow(a, 0.7); }
                        else if (sr < 0 && dCCW >= 180 && dCCW <= 345)     { double a = Math.Sin(Math.PI * (dCCW - 180) / 165.0); bankH = 1.55 * Math.Pow(a, 0.7); }
                        else if (dCCW >= 355 && dCCW <= 452)               { double a = Math.Sin(Math.PI * (dCCW - 355) / 97.0);  bankH = 1.85 * Math.Pow(a, 0.75); }
                        else if (sr < 0 && dCCW >= 950 && dCCW <= 1130)    { double a = Math.Sin(Math.PI * (dCCW - 950) / 180.0); bankH = 1.70 * Math.Pow(a, 0.8); }
                        else if (sr < 0 && dCCW >= 1155 && dCCW <= 1485)   { double a = Math.Sin(Math.PI * (dCCW - 1155) / 330.0);bankH = 1.65 * Math.Pow(a, 0.75); }
                        else if (sr > 0 && dCCW >= 1695 && dCCW <= 1820)   { double a = Math.Sin(Math.PI * (dCCW - 1695) / 125.0);bankH = 1.90 * Math.Pow(a, 0.8); }
                        else if (sr < 0 && dCCW >= 1835 && dCCW <= 1922)   { double a = Math.Sin(Math.PI * (dCCW - 1835) / 87.0); bankH = 1.55 * a; }
                        // S2 embankments (ZERO hill blocking Str. San Pietro West at Bivio Zerbi 2790..2855!)
                        else if (sr > 0 && dCCW >= 2365 && dCCW <= 2485)   { double a = Math.Sin(Math.PI * (dCCW - 2365) / 120.0);bankH = 2.75 * Math.Pow(a, 0.8); }
                        else if (sr < 0 && dCCW >= 2665 && dCCW <= 2785)   { double a = Math.Sin(Math.PI * (dCCW - 2665) / 120.0);bankH = 1.85 * Math.Pow(a, 0.8); }
                        else if (dCCW >= 2860 && dCCW <= 2955)             { double a = Math.Sin(Math.PI * (dCCW - 2860) / 95.0); bankH = 1.80 * Math.Pow(a, 0.8); }
                        else if (sr > 0 && dCCW >= 3180 && dCCW <= 3285)   { double a = Math.Sin(Math.PI * (dCCW - 3180) / 105.0);bankH = 3.15 * Math.Pow(a, 0.8); }
                        else if (sr > 0 && dCCW >= 3535 && dCCW <= 3665)   { double a = Math.Sin(Math.PI * (dCCW - 3535) / 130.0);bankH = 2.50 * Math.Pow(a, 0.8); }
                        else if (dCCW >= 3690 && dCCW <= 3920)             { double a = Math.Sin(Math.PI * (dCCW - 3690) / 230.0);bankH = 1.85 * Math.Pow(a, 0.75); }
                        else if (sr < 0 && dCCW >= 3985 && dCCW <= 4060)   { double a = Math.Sin(Math.PI * (dCCW - 3985) / 75.0); bankH = 1.95 * a; }
                        // S3 embankments on SP74
                        else if (dCCW >= 4370 && dCCW <= 4445)             { double a = Math.Sin(Math.PI * (dCCW - 4370) / 75.0); bankH = 1.60 * Math.Pow(a, 0.8); }
                        else if (sr < 0 && dCCW >= 4680 && dCCW <= 4800)   { double a = Math.Sin(Math.PI * (dCCW - 4680) / 120.0);bankH = 2.15 * Math.Pow(a, 0.8); }
                        else if (sr > 0 && dCCW >= 4810 && dCCW <= 5205)   { double a = Math.Sin(Math.PI * (dCCW - 4810) / 395.0);bankH = 2.50 * Math.Pow(a, 0.7); }
                        else if (sr < 0 && dCCW >= 5430 && dCCW <= 5650)   { double a = Math.Sin(Math.PI * (dCCW - 5430) / 220.0);bankH = 2.60 * Math.Pow(a, 0.75); }
                        if (bankH > 0.01) {
                            double sideClr = BuildPolish.SideRoadClearanceFactor(x, z, 11.0);
                            if (sideClr > 0.01) {
                                double riseW = isVerge ? 4.2 : 4.8;
                                double peakAd = minBankAd + riseW;
                                double prof = (ad <= peakAd) ? 0.5 * (1 - Math.Cos(Math.PI * (ad - minBankAd) / riseW))
                                                             : 0.5 * (1 + Math.Cos(Math.PI * (ad - peakAd) / (30.0 - peakAd)));
                                y += bankH * prof * sideClr; bankFixed++; touched = true;
                            }
                        }
                    }
                }

                // B) Carve terrain & verge gently (-0.08m strictly under roadbed!) so ZERO grass pokes through AND zero dark trenches appear!
                double carve = 0;
                for (int i = 0; i < segs.Count; i++) {
                    var sg = segs[i];
                    if (x < Math.Min(sg[0], sg[2]) - sg[4] - 1.2 || x > Math.Max(sg[0], sg[2]) + sg[4] + 1.2) continue;
                    if (z < Math.Min(sg[1], sg[3]) - sg[4] - 1.2 || z > Math.Max(sg[1], sg[3]) + sg[4] + 1.2) continue;
                    double ds = DistToSeg(x, z, sg[0], sg[1], sg[2], sg[3]);
                    if (ds < sg[4] + 0.5) {
                        double f = ds <= sg[4] - 0.1 ? 1.0 : (sg[4] + 0.5 - ds) / 0.6;
                        if (f > carve) carve = f;
                    }
                }
                foreach (var ep in extraCarvePts) {
                    double ds = Math.Sqrt((x - ep[0]) * (x - ep[0]) + (z - ep[1]) * (z - ep[1]));
                    if (ds < ep[2]) {
                        double f = ds <= ep[2] * 0.65 ? 1.0 : (ep[2] - ds) / (ep[2] * 0.35);
                        if (f > carve) carve = f;
                    }
                }
                if (carve > 0.01) {
                    y -= 0.08 * carve;
                    carvedVerts++; touched = true;
                }
                // C) Fix Bivio Est (Strada Moscatello - Strada San Pietro) slope benching so intersection is level & smooth!
                if ((isVerge || isTer) && x > 1322.0 && x < 1372.0 && z > 322.0 && z < 362.0) {
                    double srB, ryB; NearestCCWDist(x, z, out srB, out ryB);
                    if (Math.Abs(srB) > 4.2 && Math.Abs(srB) < 35.0) {
                        double tFlat = Math.Max(0.0, Math.Min(1.0, (35.0 - Math.Abs(srB)) / 22.0));
                        y = y * (1.0 - 0.72 * tFlat) + (ryB - 0.18) * (0.72 * tFlat);
                        touched = true;
                    }
                }
                n.V[v * 11 + 1] = (float)y;
            }

            // 2-pass post-sculpt triangle safety clamp: guarantees ZERO terrain triangles poke above main road!
            if ((isVerge || isTer) && n.Idx != null) {
                int nt = n.Idx.Length / 3;
                for (int pass = 0; pass < 2; pass++) {
                    for (int t = 0; t < nt; t++) {
                        int ia = n.Idx[t * 3], ib = n.Idx[t * 3 + 1], ic = n.Idx[t * 3 + 2];
                        double ax = n.V[ia * 11], ay = n.V[ia * 11 + 1], az = n.V[ia * 11 + 2];
                        double bx = n.V[ib * 11], by = n.V[ib * 11 + 1], bz = n.V[ib * 11 + 2];
                        double cx = n.V[ic * 11], cy = n.V[ic * 11 + 1], cz = n.V[ic * 11 + 2];
                        double[] pxs = { ax, bx, cx, (ax + bx + cx) / 3.0, (ax + bx) * 0.5, (bx + cx) * 0.5, (cx + ax) * 0.5 };
                        double[] pys = { ay, by, cy, (ay + by + cy) / 3.0, (ay + by) * 0.5, (by + cy) * 0.5, (cy + ax) * 0.5 };
                        // fix cy+ay below cleanly
                        pys[6] = (cy + ay) * 0.5;
                        double[] pzs = { az, bz, cz, (az + bz + cz) / 3.0, (az + bz) * 0.5, (bz + cz) * 0.5, (cz + az) * 0.5 };
                        bool poke = false;
                        for (int s = 0; s < 7; s++) {
                            double ssr, sry;
                            double sd = NearestCCWDist(pxs[s], pzs[s], out ssr, out sry);
                            if (Math.Abs(ssr) < BuildPolish.MainRoadHalfWidthAt(sd) + 0.50 && pys[s] > sry - 0.04) { poke = true; break; }
                        }
                        if (!poke) continue;
                        int[] vs = { ia, ib, ic };
                        int clampedAny = 0;
                        foreach (int vi in vs) {
                            double vsr, vry;
                            double vd = NearestCCWDist(n.V[vi * 11], n.V[vi * 11 + 2], out vsr, out vry);
                            if (Math.Abs(vsr) < BuildPolish.MainRoadHalfWidthAt(vd) + 6.0) {
                                if (n.V[vi * 11 + 1] > vry - 0.25) { n.V[vi * 11 + 1] = (float)(vry - 0.25); touched = true; }
                                clampedAny++;
                            }
                        }
                        if (clampedAny == 0) {
                            foreach (int vi in vs) {
                                double vsr, vry;
                                NearestCCWDist(n.V[vi * 11], n.V[vi * 11 + 2], out vsr, out vry);
                                if (n.V[vi * 11 + 1] > vry - 0.25) { n.V[vi * 11 + 1] = (float)(vry - 0.25); touched = true; }
                            }
                        }
                        clampedTris++;
                    }
                }
            }

            if (touched) { Geo.NormalsTangents(n, true); Geo.Bounds(n); }
        }
        // D) FIX 4.4-KM TERRAIN UV STRETCH BUG! Crisp world-space planar UVs: 10m on roadside/near terrain (205 px/m!), 28m on mid/far hills!
        // Keep 3SHOULDER_red_* U strictly in [0..1] so seamless asphalt->verge->grass cross-fade aligns 100% on BOTH left & right road edges!
        int uvFixedMeshes = 0;
        foreach (var n in k.Root.Children) {
            if (n.Cls != 2 || n.V == null) continue;
            if (n.Name.StartsWith("7GRASS_verge_") || n.Name.StartsWith("7GRASS_terrain_")) {
                for (int v = 0; v < n.VCount; v++) {
                    n.V[v * 11 + 6] = (float)(n.V[v * 11 + 0] / 10.0);
                    n.V[v * 11 + 7] = (float)(n.V[v * 11 + 2] / 10.0);
                }
                Geo.NormalsTangents(n, true); uvFixedMeshes++;
            } else if (n.Name.StartsWith("7GRASS_mid_") || n.Name == "7GRASS_far") {
                for (int v = 0; v < n.VCount; v++) {
                    n.V[v * 11 + 6] = (float)(n.V[v * 11 + 0] / 28.0);
                    n.V[v * 11 + 7] = (float)(n.V[v * 11 + 2] / 28.0);
                }
                Geo.NormalsTangents(n, true); uvFixedMeshes++;
            }
        }
        log.AppendLine(string.Format("Track sculpt (clean shoulders, Bivio Est leveled, crisp terrain UVs, zero road poke-through): bankVerts={0} clampedRoadTris={1} carvedUnderSideRoads={2} uvFixedMeshes={3}", bankFixed, clampedTris, carvedVerts, uvFixedMeshes));
    }

    // ==================== SIGN PLACEMENT HELPERS ====================
    static void AddSignPlate(MeshAcc frontMesh, MeshAcc backMesh, double x, double y, double z, double w, double h, double faceX, double faceZ, double tiltFwdRad) {
        double fl = Math.Sqrt(faceX * faceX + faceZ * faceZ); faceX /= fl; faceZ /= fl;
        double rx = faceZ, rz = -faceX;
        double hw = w / 2, hh = h / 2, ct = Math.Cos(tiltFwdRad), st = Math.Sin(tiltFwdRad), off = 0.04;
        Func<double, double, double, double[]> P = (lr, ud, nOff) => new double[] {
            x + rx * lr + faceX * (nOff * ct + ud * st), y + ud * ct - nOff * st, z + rz * lr + faceZ * (nOff * ct + ud * st)
        };
        frontMesh.AddQuad(P(-hw, -hh, off), P(hw, -hh, off), P(hw, hh, off), P(-hw, hh, off), 0, 0, 1, 1, false);
        double boff = off - 0.015;
        backMesh.AddQuad(P(hw, -hh, boff), P(-hw, -hh, boff), P(-hw, hh, boff), P(hw, hh, boff), 0, 0, 1, 1, false);
    }

    static void AddPole(MeshAcc poleMesh, double x, double yGround, double z, double height, double radius, double tiltX, double tiltZ) {
        int sides = 8; double y0 = yGround - 0.35, y1 = yGround + height, dx = tiltX * height, dz = tiltZ * height;
        for (int i = 0; i < sides; i++) {
            double a0 = 2 * Math.PI * i / sides, a1 = 2 * Math.PI * (i + 1) / sides;
            double c0 = Math.Cos(a0), s0 = Math.Sin(a0), c1 = Math.Cos(a1), s1 = Math.Sin(a1);
            poleMesh.AddQuad(
                new double[] { x + radius * c1, y0, z + radius * s1 }, new double[] { x + radius * c0, y0, z + radius * s0 },
                new double[] { x + dx + radius * c0, y1, z + dz + radius * s0 }, new double[] { x + dx + radius * c1, y1, z + dz + radius * s1 },
                (double)i / sides, 0, (double)(i + 1) / sides, height * 2, false);
        }
    }

    // ==================== CHIESETTA DI SAN PIETRO + AO CONTACT SHADOWS ====================
    static void BuildChurch(TerrainSampler ter, MeshAcc mWall, MeshAcc mRoof, MeshAcc mStone, MeshAcc mCotto, MeshAcc mWood, MeshAcc mMetal, MeshAcc mAo, StringBuilder log) {
        double cx = -139.94, cz = -750.30;
        double yaw = Math.Atan2(0.692, -0.722);
        double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, ly, cz - lx * sn + lz * cs };
        double yGround = ter.SampleY(cx, cz, 85.4);
        double yFloor = yGround + 0.85;
        double len = 8.4, wid = 5.9, hWall = 3.6, hRidge = 5.1, hx = len / 2, hz = wid / 2;

        mStone.AddBoxClean(cx, yFloor - 3.2, cz, len + 0.5, 3.25, wid + 0.5, yaw, 2.2, true, false);
        mWall.AddBoxClean(cx, yFloor, cz, len, hWall, wid, yaw, 3.5, false, false);

        Action<MeshAcc, double[], double[], double[]> addTriF = (ma, p0, p1, p2) => {
            int a = ma.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
            int b = ma.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 1, 0);
            int c = ma.AddVert(p2[0], p2[1], p2[2], 0, 1, 0, 0.5, 0.4);
            ma.AddTri(a, b, c);
        };
        addTriF(mWall, L(hx, yFloor + hWall, hz), L(hx, yFloor + hWall, -hz), L(hx, yFloor + hRidge, 0));
        addTriF(mWall, L(-hx, yFloor + hWall, -hz), L(-hx, yFloor + hWall, hz), L(-hx, yFloor + hRidge, 0));

        double ohX = 0.38, ohZ = 0.40, rTh = 0.14;
        double slopeDrop = ohZ * (hRidge - hWall) / hz, eY = yFloor + hWall - slopeDrop, rY = yFloor + hRidge;
        mRoof.AddQuad(L(-hx - ohX, eY + rTh, hz + ohZ), L(hx + ohX, eY + rTh, hz + ohZ), L(hx + ohX, rY + rTh, 0), L(-hx - ohX, rY + rTh, 0), 0, 0, 3.2, 1.8, false);
        mWood.AddQuad(L(hx + ohX, eY, hz + ohZ), L(-hx - ohX, eY, hz + ohZ), L(-hx - ohX, rY, 0), L(hx + ohX, rY, 0), 0, 0, 3.0, 1.5, false);
        mRoof.AddQuad(L(hx + ohX, eY + rTh, -hz - ohZ), L(-hx - ohX, eY + rTh, -hz - ohZ), L(-hx - ohX, rY + rTh, 0), L(hx + ohX, rY + rTh, 0), 0, 0, 3.2, 1.8, false);
        mWood.AddQuad(L(-hx - ohX, eY, -hz - ohZ), L(hx + ohX, eY, -hz - ohZ), L(hx + ohX, rY, 0), L(-hx - ohX, rY, 0), 0, 0, 3.0, 1.5, false);
        mRoof.AddQuad(L(-hx - ohX, eY, hz + ohZ), L(hx + ohX, eY, hz + ohZ), L(hx + ohX, eY + rTh, hz + ohZ), L(-hx - ohX, eY + rTh, hz + ohZ), 0, 0, 3, 0.2, false);
        mRoof.AddQuad(L(hx + ohX, eY, -hz - ohZ), L(-hx - ohX, eY, -hz - ohZ), L(-hx - ohX, eY + rTh, -hz - ohZ), L(hx + ohX, eY + rTh, -hz - ohZ), 0, 0, 3, 0.2, false);
        var ridgeC = L(0, rY + rTh - 0.04, 0); mRoof.AddBoxClean(ridgeC[0], ridgeC[1], ridgeC[2], len + 2 * ohX, 0.16, 0.24, yaw, 1.5, true, false);

        double bx = -hx + 0.26, bz = 1.15, bBaseY = yFloor + hWall + 0.72, bW = 1.65, bT = 0.52, bPillarW = 0.38, bOpenH = 1.15, bTopH = 0.42;
        var lp = L(bx, bBaseY, bz - (bW / 2 - bPillarW / 2)); var rp = L(bx, bBaseY, bz + (bW / 2 - bPillarW / 2));
        mWall.AddBoxClean(lp[0], lp[1] - 0.55, lp[2], bT, bOpenH + 0.55, bPillarW, yaw, 2.0, true, false);
        mWall.AddBoxClean(rp[0], rp[1] - 0.55, rp[2], bT, bOpenH + 0.55, bPillarW, yaw, 2.0, true, false);
        var topP = L(bx, bBaseY + bOpenH, bz); mWall.AddBoxClean(topP[0], topP[1], topP[2], bT, bTopH, bW, yaw, 2.0, true, true);
        double brY0 = bBaseY + bOpenH + bTopH, brY1 = brY0 + 0.38, boX = bT / 2 + 0.14, boZ = bW / 2 + 0.18;
        mRoof.AddQuad(L(bx - boX, brY0, bz + boZ), L(bx + boX, brY0, bz + boZ), L(bx + boX, brY1, bz), L(bx - boX, brY1, bz), 0, 0, 0.6, 0.6, true);
        mRoof.AddQuad(L(bx + boX, brY0, bz - boZ), L(bx - boX, brY0, bz - boZ), L(bx - boX, brY1, bz), L(bx + boX, brY1, bz), 0, 0, 0.6, 0.6, true);
        var bellP = L(bx, bBaseY + bOpenH - 0.55, bz); mMetal.AddCylinder(bellP[0], bellP[1], bellP[1] + 0.40, bellP[2], 0.18, 8);
        var crP = L(bx, brY1, bz);
        mMetal.AddBoxClean(crP[0], crP[1], crP[2], 0.05, 0.55, 0.05, yaw, 1, true, false);
        mMetal.AddBoxClean(crP[0], crP[1] + 0.34, crP[2], 0.05, 0.05, 0.34, yaw, 1, true, false);

        var slitP = L(-hx - 0.02, yFloor + 0.25, 0); mWood.AddBoxClean(slitP[0], slitP[1], slitP[2], 0.10, 1.05, 0.42, yaw, 1.0, true, false);
        var doorFrame = L(hx + 0.02, yFloor, 0); mStone.AddBoxClean(doorFrame[0], doorFrame[1], doorFrame[2], 0.14, 2.35, 1.55, yaw, 1.5, true, false);
        var doorP = L(hx + 0.05, yFloor + 0.05, 0); mWood.AddBoxClean(doorP[0], doorP[1], doorP[2], 0.12, 2.15, 1.20, yaw, 1.2, true, false);
        var stepP = L(hx + 0.45, yFloor - 0.22, 0); mStone.AddBoxClean(stepP[0], stepP[1], stepP[2], 0.90, 0.25, 2.00, yaw, 1.5, true, false);
        var winTop = L(hx + 0.03, yFloor + 3.05, 0); mWood.AddBoxClean(winTop[0], winTop[1], winTop[2], 0.12, 0.65, 0.65, yaw, 1.0, true, false);
        foreach (double wx in new double[] { -1.6, 1.6 }) {
            var w1 = L(wx, yFloor + 2.15, hz + 0.02); mWood.AddBoxClean(w1[0], w1[1], w1[2], 0.65, 0.85, 0.10, yaw, 1.0, true, false);
            var w2 = L(wx, yFloor + 2.15, -hz - 0.02); mWood.AddBoxClean(w2[0], w2[1], w2[2], 0.65, 0.85, 0.10, yaw, 1.0, true, false);
        }

        // Soft AO contact strips around church base
        var p00 = L(-hx - 0.25, 0, -hz - 0.25); var p10 = L(hx + 0.25, 0, -hz - 0.25);
        var p11 = L(hx + 0.25, 0, hz + 0.25);   var p01 = L(-hx - 0.25, 0, hz + 0.25);
        AddAoEdge(ter, mAo, p00[0], p00[2], p10[0], p10[2], -sn, -cs, 1.1, 0.04);
        AddAoEdge(ter, mAo, p01[0], p01[2], p11[0], p11[2], sn, cs, 1.1, 0.04);
        AddAoEdge(ter, mAo, p10[0], p10[2], p11[0], p11[2], cs, -sn, 1.1, 0.04);
        AddAoEdge(ter, mAo, p00[0], p00[2], p01[0], p01[2], -cs, sn, 1.1, 0.04);

        // Terracotta courtyard before church (SE side)
        double cLen = 8.0, cWid = 7.6;
        var cPos = L(-(hx + cLen / 2 + 0.8), 0, -1.1);
        double yCourt = ter.SampleY(cPos[0], cPos[2], yGround) + 0.18;
        mStone.AddBoxClean(cPos[0], yCourt - 1.60, cPos[2], cLen + 0.42, 1.46, cWid + 0.42, yaw, 2.5, true, false);
        mCotto.AddBoxClean(cPos[0], yCourt - 0.14, cPos[2], cLen, 0.16, cWid, yaw, 1.8, true, false);

        // Dry-stone retaining wall + wooden railing + roadside AO contact shadow (d=1918..1939 m, stopping cleanly before back gravel lane!)
        double wStart = 1918, wEnd = 1939; int segs = 11; double ds = (wEnd - wStart) / segs;
        for (int i = 0; i < segs; i++) {
            double d0 = wStart + i * ds, d1 = d0 + ds;
            double x0, z0, y0, fx0, fz0, rx0, rz0; RoadPose(d0, out x0, out z0, out y0, out fx0, out fz0, out rx0, out rz0);
            double x1, z1, y1, fx1, fz1, rx1, rz1; RoadPose(d1, out x1, out z1, out y1, out fx1, out fz1, out rx1, out rz1);
            double wx0 = x0 - rx0 * 4.5, wz0 = z0 - rz0 * 4.5, wx1 = x1 - rx1 * 4.5, wz1 = z1 - rz1 * 4.5;
            double mx = (wx0 + wx1) / 2, mz = (wz0 + wz1) / 2, wy = ter.SampleY(mx, mz, (y0 + y1) / 2);
            double segL = Math.Sqrt((wx1 - wx0) * (wx1 - wx0) + (wz1 - wz0) * (wz1 - wz0)) + 0.12;
            double segYaw = Math.Atan2(-(wz1 - wz0), wx1 - wx0);
            mStone.AddBoxClean(mx, wy - 0.6, mz, segL, 1.65, 0.52, segYaw, 1.8, true, false);
            mWood.AddBoxClean(mx, wy + 1.50, mz, segL, 0.08, 0.08, segYaw, 1.0, true, false);
            if (i % 2 == 0) mWood.AddBoxClean(wx0, wy + 0.95, wz0, 0.11, 0.72, 0.11, segYaw, 1.0, true, false);
            // Contact AO strip on road side of stone wall
            AddAoEdge(ter, mAo, wx0 + rx0 * 0.28, wz0 + rz0 * 0.28, wx1 + rx1 * 0.28, wz1 + rz1 * 0.28, rx0, rz0, 0.75, 0.045);
        }
        log.AppendLine("Built Chiesetta + cortile + muretto + AO shadows");
    }

    // ==================== MAIN ENTRY ====================
    public static string Run(string projectDir, string zoomPng) {
        var log = new StringBuilder();
        string trackDir = Path.Combine(projectDir, @"tracks\colline_moreniche_rally");
        string baseKn5  = Path.Combine(projectDir, @"_backup_originale\anello_base_v01b.kn5");
        string trackKn5 = Path.Combine(trackDir, "anello_demo.kn5");
        string outKn5   = Path.Combine(trackDir, "scenery_streetview.kn5");
        string osmPath  = Path.Combine(projectDir, @"_tools\osm_roads.geojson");

        OsmLoader.Load(osmPath);

        // Start clean from base v0.1b (already has 7m road, 1.8x elevation, physical terrain, church box removed)
        var k = Kn5.Load(baseKn5);
        BuildCCW(k);
        BuildPolish.InitCenterline(k);
        BuildPolish.RecordedMouths.Clear();

        // 1) Collect ALL real OSM side roads for First Third (ZERO duplicates of existing 4GRAVEL_FIRM_spspur & 4GRAVEL_FIRM_sanpietro!)
        // - Bivio Est: Strada Moscatello continuation (1278 reversed + 1036 reversed + 282) + Via San Pietro triangle connector (102)
        var osmMoscatello = OsmLoader.Resample(OsmLoader.ConcatWays(Tuple.Create(1278, true), Tuple.Create(1036, true), Tuple.Create(282, false)), 4.0, 145.0, 8.0, 6.8, 16.0);
        var osmBivioConn  = OsmLoader.Resample(OsmLoader.GetWay(102, false), 3.0, 30.0, 6.2, 5.8, 8.0);
        // - Incrocio 2 Str. S. Pietro (1206, 36): asphalt north (942) + gravel east (943)
        var osm2SP_asp    = OsmLoader.Resample(OsmLoader.GetWay(942, false), 4.0, 125.0, 6.2, 4.8, 14.0);
        var osm2SP_grv    = OsmLoader.Resample(OsmLoader.GetWay(943, false), 4.0, 80.0, 5.0, 3.6, 12.0);
        // - Stradina bianca 031s (1080, -86): track east (631)
        var osm031_grv    = OsmLoader.Resample(OsmLoader.GetWay(631, false), 4.0, 85.0, 5.0, 3.4, 12.0);
        // - Track north at (654.6, -442.3) (946)
        var osm654_grv    = OsmLoader.Resample(OsmLoader.GetWay(946, false), 4.0, 70.0, 4.6, 3.2, 10.0);
        // - Real unused gravel track OSM[949] on Strada San Pietro (d=1612m, right/north)!
        List<double[]> osm949_grv;
        {
            double x949, z949, y949, fx949, fz949, rx949, rz949;
            BuildPolish.RoadPoseAt(1612.0, out x949, out z949, out y949, out fx949, out fz949, out rx949, out rz949);
            var ext949 = new List<double[]> { new double[] { x949, z949 } };
            ext949.AddRange(OsmLoader.GetWay(949, false));
            osm949_grv = OsmLoader.Resample(ext949, 4.0, 85.0, 4.4, 3.2, 12.0);
        }
        // - INCROCIO TURRINI-BARONI (569.1, -451.6, 056s!): real asphalt road north-west (399) + left service access (947)
        var osmTurrini    = OsmLoader.Resample(OsmLoader.GetWay(399, false), 4.0, 240.0, 7.2, 5.0, 18.0);
        var osmTurrini_L  = OsmLoader.Resample(OsmLoader.GetWay(947, false), 4.0, 70.0, 5.4, 4.0, 12.0);
        // - Side tracks between Turrini-Baroni & Chiesetta: 497 (d=1478m), 948 (north), 1606 (south-west), 1799 (north-east)
        var osm497_grv    = OsmLoader.Resample(OsmLoader.GetWay(497, false), 4.0, 80.0, 4.6, 3.2, 10.0);
        var osm116_grv    = OsmLoader.Resample(OsmLoader.GetWay(948, false), 4.0, 65.0, 4.6, 3.2, 10.0);
        var osm139_grv    = OsmLoader.Resample(OsmLoader.GetWay(1606, false), 4.0, 70.0, 4.6, 3.2, 10.0);
        var osmM69_grv    = OsmLoader.Resample(OsmLoader.GetWay(1799, false), 4.0, 75.0, 4.6, 3.2, 10.0);
        // - Chiesetta di San Pietro: real back track (103) + paved driveway to tower farmhouse (-172.4, -824.3)
        var osmChiesaBack = OsmLoader.Resample(OsmLoader.GetWay(103, false), 3.0, 42.0, 5.4, 4.0, 10.0);
        var chiesaDrvRaw  = new List<double[]> { new double[] { -149.0, -767.5 }, new double[] { -156.5, -781.0 }, new double[] { -166.5, -804.0 }, new double[] { -173.0, -822.0 } };
        var chiesaPavers  = OsmLoader.Resample(chiesaDrvRaw, 3.0, 17.0, 5.6, 4.2, 10.0);
        var chiesaGrvDrv  = OsmLoader.Resample(chiesaDrvRaw, 4.0, 62.0, 4.4, 3.6, 10.0).Skip(4).ToList();

        List<double[]> pitPoly, pitSwSpur;
        BuildPitLanePoly(out pitPoly, out pitSwSpur);

        var allSidePolys = new List<List<double[]>> {
            osmMoscatello, osmBivioConn, osm2SP_asp, osm2SP_grv, osm031_grv, osm654_grv, osm949_grv,
            osmTurrini, osmTurrini_L, osm497_grv, osm116_grv, osm139_grv, osmM69_grv, osmChiesaBack, chiesaPavers, chiesaGrvDrv,
            pitPoly, pitSwSpur
        };
        // Include ALL Second Third & Third Third OSM side roads in terrain carving so zero grass pokes through!
        List<List<double[]>> s2AspTmp, s2GrvTmp, s3AspTmp, s3GrvTmp;
        allSidePolys.AddRange(BuildSec2.GetSideRoadPolys(out s2AspTmp, out s2GrvTmp));
        allSidePolys.AddRange(BuildSec3.GetSideRoadPolys(out s3AspTmp, out s3GrvTmp));
        // Extra carve circles: existing gravel junctions + Bivio Est + Turrini-Baroni + S2 + S3 junctions (incl REAL Zerbi-SP74 at -59.7, 41.5!)
        var extraCarve = new List<double[]> {
            new double[] { 858.4, -303.9, 6.0 },
            new double[] { 767.9, -418.7, 6.5 },
            new double[] { 1331.0, 339.0, 12.0 },
            new double[] { 569.1, -451.6, 9.0 },
            new double[] { -509.9, -903.0, 9.0 },
            new double[] { -970.0, -816.0, 10.0 },
            new double[] {  -59.7,   41.5, 11.5 }, // REAL S3 Str. Zerbi / SP74 oblique junction!
            new double[] {  736.0,  434.2,  8.5 }  // S3 Strada Sabbioni junction
        };

        // 2) Load real OSM landuse polygons + register ALL side roads (incl. OSM[951] & existing 4GRAVEL_FIRM_*) for global exclusion!
        OsmLoader.LoadLanduse(Path.Combine(projectDir, @"_tools\osm_landuse.geojson"));
        BuildPolish.RegisterAllSideRoads(k, allSidePolys);
        log.AppendLine(string.Format("Loaded {0} OSM landuse polygons; registered {1} global side-road exclusion segments", OsmLoader.LandusePolys.Count, BuildPolish.SideRoadSegs.Count));

        // 3) Patch ALL track base textures with 2K Poly Haven CC0 PBR + REPURPOSE 3 unused material slots for REAL agricultural fields!
        //    M[2] MAT_GRAVEL_LOOSE (1024x1024) -> Plowed brown earth
        //    M[3] MAT_GRAVEL_REG   (1024x1024) -> Golden-yellow summer crop / wheat stubble
        //    M[11] MAT_WALL_INDUSTRIAL (512x512) -> Dark shaded woodland / vineyard earth
        string phTex = Path.Combine(projectDir, @"_assets_cc0\tex");
        Bitmap aspNm, shNm, terNm, plowNm, goldNm, woodNm;
        using (var aspDiff  = PbrTexKit.BuildItalianRuralAsphalt(Path.Combine(phTex, "asphalt_06_diff.jpg"), Path.Combine(phTex, "road_damaged_2_diff.jpg"), Path.Combine(phTex, "asphalt_06_nor.jpg"), Path.Combine(phTex, "road_damaged_2_nor.jpg"), 1024, out aspNm))
        using (var grvDiff  = PbrTexKit.BuildLimestoneGravel(Path.Combine(phTex, "gravel_road_diff.jpg"), 1024))
        using (var grvNm    = PbrTexKit.LoadResized(Path.Combine(phTex, "gravel_road_nor.jpg"), 1024, 1024))
        using (var shDiff   = PbrTexKit.BuildRoadsideShoulder(Path.Combine(phTex, "withered_grass_diff.jpg"), Path.Combine(phTex, "gravel_road_diff.jpg"), Path.Combine(phTex, "withered_grass_nor.jpg"), Path.Combine(phTex, "gravel_road_nor.jpg"), 1024, out shNm))
        using (var terDiff  = PbrTexKit.BuildCountrysideGrass(Path.Combine(phTex, "forest_ground_04_diff.jpg"), Path.Combine(phTex, "sparse_grass_diff.jpg"), Path.Combine(phTex, "forest_ground_04_nor.jpg"), Path.Combine(phTex, "sparse_grass_nor.jpg"), 2048, out terNm))
        using (var plowDiff = PbrTexKit.BuildPlowedEarthField(Path.Combine(phTex, "park_dirt_diff.jpg"), Path.Combine(phTex, "park_dirt_nor.jpg"), 1024, out plowNm))
        using (var goldDiff = PbrTexKit.BuildGoldenCropField(Path.Combine(phTex, "withered_grass_diff.jpg"), Path.Combine(phTex, "withered_grass_nor.jpg"), 1024, out goldNm))
        using (var woodDiff = PbrTexKit.BuildWoodlandFloor(Path.Combine(phTex, "forest_ground_04_diff.jpg"), Path.Combine(phTex, "forest_ground_04_nor.jpg"), 512, out woodNm))
        using (var wallD    = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "yellow_plaster_diff.jpg"), 512, 1.18, 1.10, 0.92, 8, true))
        using (var wallN    = PbrTexKit.LoadResized(Path.Combine(phTex, "yellow_plaster_nor.jpg"), 512, 512))
        using (var roofD    = PbrTexKit.LoadGraded(Path.Combine(phTex, "clay_roof_tiles_02_diff.jpg"), 512, 512, 1.05, 0.96, 0.90, 0))
        using (var roofN    = PbrTexKit.LoadResized(Path.Combine(phTex, "clay_roof_tiles_02_nor.jpg"), 512, 512)) {
            byte[] aspDiffDds = DdsEnc.Encode(aspDiff, false);
            byte[] aspNmDds   = DdsEnc.Encode(aspNm, false);
            byte[] grvDiffDds = DdsEnc.Encode(grvDiff, false);
            byte[] grvNmDds   = DdsEnc.Encode(grvNm, false);
            k.PatchTexture("road_sp74_diff.dds", aspDiffDds);
            k.PatchTexture("road_sp74_nm.dds", aspNmDds);
            k.PatchTexture("road_old_diff.dds", aspDiffDds);
            k.PatchTexture("road_old_nm.dds", aspNmDds);
            k.PatchTexture("concrete_yard_diff.dds", aspDiffDds);
            k.PatchTexture("concrete_yard_nm.dds", aspNmDds);
            k.PatchTexture("gravel_firm_diff.dds", grvDiffDds);
            k.PatchTexture("gravel_firm_nm.dds", grvNmDds);
            k.PatchTexture("gravel_loose_diff.dds", DdsEnc.Encode(plowDiff, false));
            k.PatchTexture("gravel_loose_nm.dds", DdsEnc.Encode(plowNm, false));
            k.PatchTexture("gravel_reg_diff.dds", DdsEnc.Encode(goldDiff, false));
            k.PatchTexture("gravel_reg_nm.dds", DdsEnc.Encode(goldNm, false));
            k.PatchTexture("wall_industrial_diff.dds", DdsEnc.Encode(woodDiff, false));
            k.PatchTexture("wall_industrial_nm.dds", DdsEnc.Encode(woodNm, false));
            k.PatchTexture("shoulder_dirt_diff.dds", DdsEnc.Encode(shDiff, false));
            k.PatchTexture("shoulder_dirt_nm.dds", DdsEnc.Encode(shNm, false));
            k.PatchTexture("terrain_morenico_diff.dds", DdsEnc.Encode(terDiff, false));
            k.PatchTexture("terrain_morenico_nm.dds", DdsEnc.Encode(terNm, false));
            k.PatchTexture("wall_cascina_diff.dds", DdsEnc.Encode(wallD, false));
            k.PatchTexture("wall_cascina_nm.dds", DdsEnc.Encode(wallN, false));
            k.PatchTexture("roof_terracotta_diff.dds", DdsEnc.Encode(roofD, false));
            k.PatchTexture("roof_terracotta_nm.dds", DdsEnc.Encode(roofN, false));
            plowNm.Dispose(); goldNm.Dispose(); woodNm.Dispose();

            // CALIBRATE ALL ANELLO_DEMO.KN5 MATERIAL LIGHTING TO AUTHENTIC KUNOS AC LINEAR-HDR VALUES
            k.PatchMaterialProp("MAT_TERRAIN_MORENICO", "ksAmbient", 0.19f); k.PatchMaterialProp("MAT_TERRAIN_MORENICO", "ksDiffuse", 0.24f); k.PatchMaterialProp("MAT_TERRAIN_MORENICO", "ksSpecular", 0.01f);
            k.PatchMaterialProp("MAT_SHOULDER_DIRT",    "ksAmbient", 0.19f); k.PatchMaterialProp("MAT_SHOULDER_DIRT",    "ksDiffuse", 0.23f); k.PatchMaterialProp("MAT_SHOULDER_DIRT",    "ksSpecular", 0.02f);
            k.PatchMaterialProp("MAT_ROAD_SP74",        "ksAmbient", 0.22f); k.PatchMaterialProp("MAT_ROAD_SP74",        "ksDiffuse", 0.29f); k.PatchMaterialProp("MAT_ROAD_SP74",        "ksSpecular", 0.09f); k.PatchMaterialProp("MAT_ROAD_SP74", "ksSpecularEXP", 22f);
            k.PatchMaterialProp("MAT_ROAD_OLD",         "ksAmbient", 0.22f); k.PatchMaterialProp("MAT_ROAD_OLD",         "ksDiffuse", 0.29f); k.PatchMaterialProp("MAT_ROAD_OLD",         "ksSpecular", 0.08f); k.PatchMaterialProp("MAT_ROAD_OLD",  "ksSpecularEXP", 20f);
            k.PatchMaterialProp("MAT_GRAVEL_FIRM",      "ksAmbient", 0.21f); k.PatchMaterialProp("MAT_GRAVEL_FIRM",      "ksDiffuse", 0.25f); k.PatchMaterialProp("MAT_GRAVEL_FIRM",      "ksSpecular", 0.02f);
            k.PatchMaterialProp("MAT_GRAVEL_LOOSE",     "ksAmbient", 0.18f); k.PatchMaterialProp("MAT_GRAVEL_LOOSE",     "ksDiffuse", 0.23f); k.PatchMaterialProp("MAT_GRAVEL_LOOSE",     "ksSpecular", 0.01f);
            k.PatchMaterialProp("MAT_GRAVEL_REG",       "ksAmbient", 0.20f); k.PatchMaterialProp("MAT_GRAVEL_REG",       "ksDiffuse", 0.25f); k.PatchMaterialProp("MAT_GRAVEL_REG",       "ksSpecular", 0.01f);
            k.PatchMaterialProp("MAT_WALL_INDUSTRIAL",  "ksAmbient", 0.17f); k.PatchMaterialProp("MAT_WALL_INDUSTRIAL",  "ksDiffuse", 0.21f); k.PatchMaterialProp("MAT_WALL_INDUSTRIAL",  "ksSpecular", 0.01f);
            k.PatchMaterialProp("MAT_CONCRETE_YARD",    "ksAmbient", 0.22f); k.PatchMaterialProp("MAT_CONCRETE_YARD",    "ksDiffuse", 0.28f);

            // Sample pre-carve terrain heights BEFORE carving so side roads & cones ride smoothly at natural ground elevation while carved grass stays cleanly below them!
            var terBeforeCarve = new TerrainSampler();
            var terBeforeCarvePol = new BuildPolish.TerrainSampler();
            foreach (var n in k.Root.Children)
                if (n.Cls == 2 && (n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_") || n.Name.StartsWith("3SHOULDER_"))) {
                    terBeforeCarve.AddMesh(n);
                    terBeforeCarvePol.AddMesh(n);
                }

            CarveAndSculptTrack(k, allSidePolys, extraCarve, log);
            // Hero landmark zones already manually built with custom architecture (Chiesetta, Cisari, Albera, Vivaio K greenhouses, SP74 villas):
            double[][] replaceHouses = new double[][] {
                new double[] { -173.0, -824.0, 22.0 }, // S1 Tower Farmhouse opposite Chiesetta
                new double[] { 1046.5,  -79.1, 16.0 }, // S1 Villa at 031s
                new double[] { -295.0, -730.0, 62.0 }, // S1 White farmhouse behind Chiesetta
                new double[] { -778.2, -866.2, 34.0 }, // S2 Str. San Pietro farmhouse #1
                new double[] { -830.7, -845.9, 30.0 }, // S2 Str. San Pietro farmhouse #2
                new double[] { -927.2, -892.5, 36.0 }, // S2 Str. San Pietro farmhouse #3
                new double[] { -840.0, -805.0, 98.0 }, // S2 VIVAIO K FLORICOLTURA 3D arched greenhouses
                new double[] { -958.0, -622.0, 62.0 }, // S2 CISARI village
                new double[] { -825.0, -372.0, 75.0 }, // S2 ALBERA village
                new double[] { -445.0,  -58.0, 48.0 }, // S2 Str. Zerbi right farmhouse
                new double[] { -322.0,  -72.0, 26.0 }, // S2 2 Str. Zerbi house
                new double[] {  130.0,   56.0, 34.0 }, // S3 22 SP74 villas
                new double[] {  725.0,  390.0, 58.0 }, // S3 8 SP74 Corte di Tosina + white house
                new double[] {  985.0,  405.0, 36.0 }  // S3 SP74 east houses
            };
            // Collect ALL remaining anonymous buildings on the entire 6km map & CLEAR 100% of plain boxes in anello_demo.kn5!
            BuildPolish.CollectAndClearAllAnonymousBuildings(k, replaceHouses, log);
            // Partition terrain meshes (NEVER 7GRASS_verge_*) into real OSM + parcel agricultural field mosaic!
            SplitTerrainIntoFields(k, log);
            // Build physical collidable gravel pit lane 1PITLANE_gravel (clamped flush, 0 terrain poke-through!)
            var terRoadOnly = new TerrainSampler();
            foreach (var n in k.Root.Children)
                if (n.Cls == 2 && (n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_"))) terRoadOnly.AddMesh(n);
            List<double[]> pitPts3D;
            BuildPhysicalPitLane(k, pitPoly, terRoadOnly, out pitPts3D, log);
            var terPit = new TerrainSampler();
            foreach (var n in k.Root.Children)
                if (n.Cls == 2 && (n.Name == "1PITLANE_gravel" || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_"))) terPit.AddMesh(n);
            // Rebuild 31 upright AC_* dummies (12-car grid, 12 pit boxes ON 1PITLANE_gravel, AC_TIME_0 spanning both roads) + fast_lane.ai & pit_lane.ai v7!
            RebuildAcDummiesAndAi(k, terRoadOnly, terPit, pitPts3D, Path.Combine(trackDir, "demo_loop_cw"), log);
            k.Save(trackKn5);
            log.AppendLine("Updated anello_demo.kn5 (real field mosaic + point-by-point embankments + Kunos lighting + 0 anonymous boxes + upright AC dummies)");

            // Re-sample sculpted terrain (include both 7GRASS_* and 7FIELD_*!) for church/signs/walls/houses
            var ter = new TerrainSampler();
            var terSculptedPol = new BuildPolish.TerrainSampler();
            foreach (var n in k.Root.Children)
                if (n.Cls == 2 && (n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("7FIELD_") || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_") || n.Name.StartsWith("3SHOULDER_"))) {
                    ter.AddMesh(n);
                    terSculptedPol.AddMesh(n);
                }

            var kb = new Kn5Builder();

            // Photoscanned Poly Haven CC0 Diffuse + Normal maps for scenery_streetview.kn5 (matching anello_demo seamlessly!)
            using (var aspSide  = new Bitmap(aspDiff, 512, 512)) kb.AddTexture("side_asphalt.dds", aspSide, false);
            using (var aspSideN = new Bitmap(aspNm,   512, 512)) kb.AddTexture("side_asphalt_nm.dds", aspSideN, false);
            using (var grvS     = new Bitmap(grvDiff, 512, 512)) kb.AddTexture("side_gravel.dds", grvS, false);
            using (var grvSN    = new Bitmap(grvNm,   512, 512)) kb.AddTexture("side_gravel_nm.dds", grvSN, false);
            using (var shS      = new Bitmap(shDiff,  256, 256)) kb.AddTexture("side_shoulder.dds", shS, false);
            using (var pavD     = PbrTexKit.LoadGraded(Path.Combine(phTex, "interlocking_concrete_pavers_diff.jpg"), 512, 512, 1.30, 1.38, 1.48, 18)) kb.AddTexture("side_pavers.dds", pavD, false);
            using (var pavN     = PbrTexKit.LoadResized(Path.Combine(phTex, "interlocking_concrete_pavers_nor.jpg"), 512, 512)) kb.AddTexture("side_pavers_nm.dds", pavN, false);
            using (var igD      = new Bitmap(terDiff, 512, 512)) kb.AddTexture("island_grass.dds", igD, false);
            aspNm.Dispose(); shNm.Dispose(); terNm.Dispose();
            kb.AddTexture("road_line.dds", TexRoadLine(), false);
            kb.AddTexture("start_finish_checker.dds", TexStartFinishChecker(), false);
            kb.AddTexture("sign_start_finish.dds", SignStartFinish(), false);
            kb.AddTexture("pit_barrier.dds", TexPitBarrier(), false);
            kb.AddTexture("sign_pit_lane.dds", SignPitLane(), false);
            kb.AddTexture("ao_strip.dds", TexAoStrip(), true);
            kb.AddTexture("decal_pothole.dds", TexPotholePatch(), true);
            kb.AddTexture("decal_tarpatch.dds", TexTarPatch(), true);

            using (var cwD = PbrTexKit.LoadGraded(Path.Combine(phTex, "yellow_plaster_diff.jpg"), 512, 512, 1.34, 1.34, 1.38, 26)) kb.AddTexture("chiesa_wall.dds", cwD, false);
            using (var cwN = PbrTexKit.LoadResized(Path.Combine(phTex, "yellow_plaster_nor.jpg"), 512, 512)) kb.AddTexture("chiesa_wall_nm.dds", cwN, false);
            kb.AddTexture("chiesa_roof.dds", roofD, false);
            kb.AddTexture("chiesa_roof_nm.dds", roofN, false);
            using (var stD = PbrTexKit.LoadGraded(Path.Combine(phTex, "rustic_stone_wall_02_diff.jpg"), 512, 512, 1.12, 1.12, 1.08, 6)) kb.AddTexture("chiesa_stone.dds", stD, false);
            using (var stN = PbrTexKit.LoadResized(Path.Combine(phTex, "rustic_stone_wall_02_nor.jpg"), 512, 512)) kb.AddTexture("chiesa_stone_nm.dds", stN, false);
            using (var ctD = PbrTexKit.LoadGraded(Path.Combine(phTex, "terracotta_floor_tiles_diff.jpg"), 512, 512, 1.85, 1.48, 1.28, 22)) kb.AddTexture("chiesa_cotto.dds", ctD, false);
            using (var ctN = PbrTexKit.LoadResized(Path.Combine(phTex, "terracotta_floor_tiles_nor.jpg"), 512, 512)) kb.AddTexture("chiesa_cotto_nm.dds", ctN, false);
            using (var wdD = PbrTexKit.LoadGraded(Path.Combine(phTex, "rough_wood_diff.jpg"), 512, 512, 0.95, 0.88, 0.78, 0)) kb.AddTexture("chiesa_wood.dds", wdD, false);
            using (var wdN = PbrTexKit.LoadResized(Path.Combine(phTex, "rough_wood_nor.jpg"), 512, 512)) kb.AddTexture("chiesa_wood_nm.dds", wdN, false);
            kb.AddTexture("metal_pole.dds", TexSolid(64, 64, Color.FromArgb(148, 152, 156), 6), false);
            kb.AddTexture("yellow_post.dds", TexSolid(64, 64, Color.FromArgb(228, 184, 24), 6), false);
            kb.AddTexture("mirror_back.dds", TexSolid(64, 64, Color.FromArgb(204, 64, 28), 6), false);
            kb.AddTexture("mirror_face.dds", TexMirrorFace(), true);

            // Road signs (including Turrini-Baroni + variante sterrata!)
            kb.AddTexture("sign_divieto.dds", SignDivietoAccesso(), true);
            kb.AddTexture("sign_doppia_curva.dds", SignDoppiaCurvaSx(), true);
            kb.AddTexture("sign_curva_sx.dds", SignCurvaSx(), true);
            kb.AddTexture("sign_50.dds", SignLimit50(), true);
            kb.AddTexture("sign_senza_uscita.dds", SignSenzaUscita(), false);
            kb.AddTexture("sign_bivio_marrone.dds", SignBivioMarrone(), false);
            kb.AddTexture("sign_blu_monz.dds", SignBluFreccia("MONZAMBANO", true), false);
            kb.AddTexture("sign_blu_var.dds", SignBluFreccia("SAN PIETRO", false), false);
            kb.AddTexture("sign_mar_turrini.dds", SignMarroneLocalita("TURRINI - BARONI", true), false);
            kb.AddTexture("sign_mar_var.dds", SignMarroneLocalita("CASCINA MENECCHI", true), false);
            kb.AddTexture("sign_freccia_bianca.dds", SignFrecciaBianca(), false);
            kb.AddTexture("sign_vialetto_024.dds", SignVialetto024(), false);
            kb.AddTexture("sign_pannello_int.dds", SignPannelloIntegrativo(), false);
            kb.AddTexture("sign_obbligo_sx.dds", SignObbligoBlu(true), true);
            kb.AddTexture("sign_obbligo_dx.dds", SignObbligoBlu(false), true);

            // Materials (Kunos-calibrated AC linear-HDR PBR — grounded realistic lighting, zero overexposed whites!)
            int matSideAsp = kb.AddMaterialNM("MAT_SIDE_ASPHALT", "side_asphalt.dds", "side_asphalt_nm.dds", 0.28f, 0.22f, 0.07f, 16f);
            int matSideGrv = kb.AddMaterialNM("MAT_SIDE_GRAVEL",  "side_gravel.dds",  "side_gravel_nm.dds",  0.25f, 0.21f, 0.02f, 7f);
            int matSideSh  = kb.AddMaterial("MAT_SHOULDER_DIRT", "ksPerPixel", "side_shoulder.dds", false, 0.23f, 0.19f, 0.02f, 6f);
            int matPavers  = kb.AddMaterialNM("MAT_SIDE_PAVERS",  "side_pavers.dds",  "side_pavers_nm.dds",  0.28f, 0.22f, 0.05f, 12f);
            int matIsGrass = kb.AddMaterial("MAT_ISLAND_GRASS", "ksPerPixel", "island_grass.dds", false, 0.24f, 0.19f, 0.01f, 6f);
            int matLine    = kb.AddMaterial("MAT_ROAD_LINES", "ksPerPixel", "road_line.dds", false, 0.38f, 0.30f, 0.05f, 10f);
            int matSF      = kb.AddMaterial("MAT_START_FINISH", "ksPerPixel", "start_finish_checker.dds", false, 0.36f, 0.28f, 0.05f, 10f);
            int matSFSign  = kb.AddMaterial("MAT_SIGN_SF", "ksPerPixel", "sign_start_finish.dds", false, 0.40f, 0.30f, 0.14f, 18f);
            int matPitBar  = kb.AddMaterial("MAT_PIT_BARRIER", "ksPerPixel", "pit_barrier.dds", false, 0.40f, 0.30f, 0.14f, 18f);
            int matPitSign = kb.AddMaterial("MAT_SIGN_PIT", "ksPerPixel", "sign_pit_lane.dds", false, 0.40f, 0.30f, 0.14f, 18f);
            int matAo      = kb.AddAlphaBlendMaterial("MAT_AO_SHADOW", "ao_strip.dds");
            int matPothole = kb.AddMaterial("MAT_DECAL_POTHOLE", "ksPerPixelAT", "decal_pothole.dds", true, 0.28f, 0.22f, 0.04f, 10f);
            int matTarP    = kb.AddMaterial("MAT_DECAL_TARPATCH", "ksPerPixelAT", "decal_tarpatch.dds", true, 0.26f, 0.21f, 0.08f, 14f);

            int matWall    = kb.AddMaterialNM("MAT_CHIESA_WALL",  "chiesa_wall.dds",  "chiesa_wall_nm.dds",  0.34f, 0.26f, 0.03f, 8f);
            int matRoof    = kb.AddMaterialNM("MAT_CHIESA_ROOF",  "chiesa_roof.dds",  "chiesa_roof_nm.dds",  0.30f, 0.24f, 0.04f, 10f);
            int matStone   = kb.AddMaterialNM("MAT_CHIESA_STONE", "chiesa_stone.dds", "chiesa_stone_nm.dds", 0.30f, 0.24f, 0.04f, 8f);
            int matCotto   = kb.AddMaterialNM("MAT_CHIESA_COTTO", "chiesa_cotto.dds", "chiesa_cotto_nm.dds", 0.32f, 0.24f, 0.04f, 10f);
            int matWood    = kb.AddMaterialNM("MAT_CHIESA_WOOD",  "chiesa_wood.dds",  "chiesa_wood_nm.dds",  0.28f, 0.22f, 0.04f, 8f);
            int matPole    = kb.AddMaterial("MAT_SIGN_POLE", "ksPerPixel", "metal_pole.dds", false, 0.34f, 0.26f, 0.24f, 24f);
            int matYellow  = kb.AddMaterial("MAT_SIGN_YELLOW", "ksPerPixel", "yellow_post.dds", false, 0.38f, 0.28f, 0.12f, 16f);
            int matMirBack = kb.AddMaterial("MAT_MIRROR_BACK", "ksPerPixel", "mirror_back.dds", false, 0.36f, 0.26f, 0.16f, 20f);
            int matMirFace = kb.AddMaterial("MAT_MIRROR_FACE", "ksPerPixelAT", "mirror_face.dds", true, 0.45f, 0.34f, 0.50f, 40f);

            int matDivieto = kb.AddMaterial("MAT_SIGN_DIVIETO", "ksPerPixelAT", "sign_divieto.dds", true, 0.40f, 0.30f, 0.14f, 20f);
            int matDoppiaC = kb.AddMaterial("MAT_SIGN_DOPPIAC", "ksPerPixelAT", "sign_doppia_curva.dds", true, 0.40f, 0.30f, 0.14f, 20f);
            int matCurvaSx = kb.AddMaterial("MAT_SIGN_CURVASX", "ksPerPixelAT", "sign_curva_sx.dds", true, 0.40f, 0.30f, 0.14f, 20f);
            int mat50      = kb.AddMaterial("MAT_SIGN_50", "ksPerPixelAT", "sign_50.dds", true, 0.40f, 0.30f, 0.14f, 20f);
            int matSenzaU  = kb.AddMaterial("MAT_SIGN_SENZAUSCITA", "ksPerPixel", "sign_senza_uscita.dds", false, 0.40f, 0.30f, 0.14f, 20f);
            int matBivioM  = kb.AddMaterial("MAT_SIGN_BIVIO_MAR", "ksPerPixel", "sign_bivio_marrone.dds", false, 0.38f, 0.28f, 0.12f, 16f);
            int matBluMonz = kb.AddMaterial("MAT_SIGN_BLU_MONZ", "ksPerPixel", "sign_blu_monz.dds", false, 0.38f, 0.28f, 0.14f, 18f);
            int matBluVar  = kb.AddMaterial("MAT_SIGN_BLU_VAR", "ksPerPixel", "sign_blu_var.dds", false, 0.38f, 0.28f, 0.14f, 18f);
            int matMarTur  = kb.AddMaterial("MAT_SIGN_MAR_TUR", "ksPerPixel", "sign_mar_turrini.dds", false, 0.38f, 0.28f, 0.12f, 16f);
            int matMarVar  = kb.AddMaterial("MAT_SIGN_MAR_VAR", "ksPerPixel", "sign_mar_var.dds", false, 0.38f, 0.28f, 0.12f, 16f);
            int matFrBi    = kb.AddMaterial("MAT_SIGN_FR_BI", "ksPerPixel", "sign_freccia_bianca.dds", false, 0.40f, 0.30f, 0.12f, 16f);
            int matVial24  = kb.AddMaterial("MAT_SIGN_VIAL24", "ksPerPixel", "sign_vialetto_024.dds", false, 0.40f, 0.30f, 0.12f, 16f);
            int matPanInt  = kb.AddMaterial("MAT_SIGN_PAN_INT", "ksPerPixel", "sign_pannello_int.dds", false, 0.40f, 0.30f, 0.12f, 16f);
            int matObblSx  = kb.AddMaterial("MAT_SIGN_OBBL_SX", "ksPerPixelAT", "sign_obbligo_sx.dds", true, 0.40f, 0.30f, 0.14f, 20f);
            int matObblDx  = kb.AddMaterial("MAT_SIGN_OBBL_DX", "ksPerPixelAT", "sign_obbligo_dx.dds", true, 0.40f, 0.30f, 0.14f, 20f);

            // Meshes
            var mSideAsp = new MeshAcc { Name = "0SIDE_roads_asphalt", MatIdx = matSideAsp, CastShadows = false };
            var mSideGrv = new MeshAcc { Name = "0SIDE_roads_gravel", MatIdx = matSideGrv, CastShadows = false };
            var mSideSh  = new MeshAcc { Name = "0SIDE_shoulders_dirt", MatIdx = matSideSh, CastShadows = false };
            var mPavers  = new MeshAcc { Name = "0SIDE_driveway_pavers", MatIdx = matPavers, CastShadows = false };
            var mIsGrass = new MeshAcc { Name = "0ISLAND_triangles_grass", MatIdx = matIsGrass, CastShadows = false };
            var mLines   = new MeshAcc { Name = "0ROAD_lines_white", MatIdx = matLine, CastShadows = false };
            var mSF      = new MeshAcc { Name = "0ROAD_start_finish", MatIdx = matSF, CastShadows = false };
            var mSFSign  = new MeshAcc { Name = "0SIGN_start_finish", MatIdx = matSFSign };
            var mPitBar  = new MeshAcc { Name = "0SIGN_pit_barrier", MatIdx = matPitBar };
            var mPitPost = new MeshAcc { Name = "0POL_pit_barrier", MatIdx = matPole };
            var mPitSign = new MeshAcc { Name = "0SIGN_pit_lane", MatIdx = matPitSign };
            var mAo      = new MeshAcc { Name = "0DECAL_ao_contact", MatIdx = matAo, CastShadows = false };
            var mPothole = new MeshAcc { Name = "0DECAL_potholes", MatIdx = matPothole, CastShadows = false };
            var mTarP    = new MeshAcc { Name = "0DECAL_tarpatch", MatIdx = matTarP, CastShadows = false };

            var mWall    = new MeshAcc { Name = "0CHIESA_walls", MatIdx = matWall };
            var mRoof    = new MeshAcc { Name = "0CHIESA_roof", MatIdx = matRoof };
            var mStone   = new MeshAcc { Name = "0CHIESA_stone", MatIdx = matStone };
            var mCotto   = new MeshAcc { Name = "0CHIESA_cortile", MatIdx = matCotto };
            var mWood    = new MeshAcc { Name = "0CHIESA_wood", MatIdx = matWood };
            var mPole    = new MeshAcc { Name = "0SIGN_poles", MatIdx = matPole };
            var mYellow  = new MeshAcc { Name = "0SIGN_yellow_posts", MatIdx = matYellow };
            var mMirBack = new MeshAcc { Name = "0SIGN_mirror_back", MatIdx = matMirBack };
            var mMirFace = new MeshAcc { Name = "0SIGN_mirror_face", MatIdx = matMirFace };

            var mDivieto = new MeshAcc { Name = "0SIGN_divieto", MatIdx = matDivieto };
            var mDoppiaC = new MeshAcc { Name = "0SIGN_doppia_curva", MatIdx = matDoppiaC };
            var mCurvaSx = new MeshAcc { Name = "0SIGN_curva_sx", MatIdx = matCurvaSx };
            var m50      = new MeshAcc { Name = "0SIGN_limit50", MatIdx = mat50 };
            var mSenzaU  = new MeshAcc { Name = "0SIGN_senza_uscita", MatIdx = matSenzaU };
            var mBivioM  = new MeshAcc { Name = "0SIGN_bivio_marrone", MatIdx = matBivioM };
            var mBluMonz = new MeshAcc { Name = "0SIGN_blu_monz", MatIdx = matBluMonz };
            var mBluVar  = new MeshAcc { Name = "0SIGN_blu_var", MatIdx = matBluVar };
            var mMarTur  = new MeshAcc { Name = "0SIGN_mar_turrini", MatIdx = matMarTur };
            var mMarVar  = new MeshAcc { Name = "0SIGN_mar_var", MatIdx = matMarVar };
            var mFrBi    = new MeshAcc { Name = "0SIGN_freccia_bianca", MatIdx = matFrBi };
            var mVial24  = new MeshAcc { Name = "0SIGN_vialetto_024", MatIdx = matVial24 };
            var mPanInt  = new MeshAcc { Name = "0SIGN_pannello_int", MatIdx = matPanInt };
            var mObblSx  = new MeshAcc { Name = "0SIGN_obbligo_sx", MatIdx = matObblSx };
            var mObblDx  = new MeshAcc { Name = "0SIGN_obbligo_dx", MatIdx = matObblDx };

            // 3) BUILD ALL REAL OSM SIDE ROADS CLEANLY (edge-trimmed to outer edge of main road, ZERO interpenetration, level cross-slope, automatic rally cones!)
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideAsp, mSideSh, osmMoscatello, 0.025, 0.70, 5.5, true,  true,  "S1_BivioEst_Moscatello");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideAsp, null,    osmBivioConn,  0.022, 0.0,  5.5, true,  false, "S1_BivioEst_Conn_NoCones");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideAsp, mSideSh, osm2SP_asp,    0.025, 0.65, 5.5, true,  true,  "S1_2SP_Asp");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm2SP_grv,    0.022, 0.45, 5.0, false, true,  "S1_2SP_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm031_grv,    0.022, 0.45, 5.0, false, true,  "S1_031_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm654_grv,    0.022, 0.40, 5.0, false, true,  "S1_654_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm949_grv,    0.022, 0.45, 5.0, false, true,  "S1_OSM949_Grv");
            // TURRINI-BARONI REAL ASPHALT ROAD (idx 399) + left service road (idx 947)!
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideAsp, mSideSh, osmTurrini,    0.025, 0.70, 5.5, true,  true,  "S1_Turrini_Asp");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osmTurrini_L,  0.022, 0.45, 5.0, false, true,  "S1_Turrini_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm497_grv,    0.022, 0.45, 5.0, false, true,  "S1_497_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm116_grv,    0.022, 0.45, 5.0, false, true,  "S1_116_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osm139_grv,    0.022, 0.45, 5.0, false, true,  "S1_139_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osmM69_grv,    0.022, 0.45, 5.0, false, true,  "S1_M69_Grv");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, osmChiesaBack, 0.022, 0.45, 4.5, false, true,  "S1_ChiesaBack");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mPavers,  null,    chiesaPavers,  0.025, 0.0,  3.0, false, true,  "S1_ChiesaDriveway");
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, chiesaGrvDrv,  0.022, 0.45, 5.0, false, false, "S1_ChiesaGrv_NoCones");
            // Short SW agricultural dirt spur off pit lane (3 rally cones blocking invalid deviation!)
            BuildPolish.BuildCleanSideRoad(terBeforeCarvePol, mSideGrv, mSideSh, pitSwSpur,     0.022, 0.40, 4.5, false, true,  "S1_Pit_SW_Spur");

            // 4) EXACT INTERSECTION TRIANGLES + WHITE LINES (only where real!)
            // --- A) BIVIO EST REAL OSM TRIANGLE: exact OSM nodes (1324.8, 349.8), (1323.5, 330.1), (1342.7, 338.5) ---
            {
                // Inset vertices toward centroid (1330.3, 339.5) so raised kerb sits cleanly INSIDE the 3 asphalt edges!
                double[] vS = { 1326.8, 346.6 }; // southern tip near Moscatello arrival
                double[] vN = { 1325.8, 334.2 }; // NW tip along Via San Pietro
                double[] vE = { 1337.2, 338.9 }; // eastern tip toward Moscatello continuation
                AddTriangleIsland(terBeforeCarve, mIsGrass, mStone, mAo, new double[][] { vS, vN, vE }, 0.14, 0.24);
                // White edge lines on Strada Moscatello continuation + SP74 approach
                AddRoadLineAlong(terBeforeCarve, mLines, osmMoscatello.Skip(3).ToList(), +3.1, 0.14, 0.052);
                AddRoadLineAlong(terBeforeCarve, mLines, osmMoscatello.Skip(4).ToList(), -3.1, 0.14, 0.052);
                var sp74App = new List<double[]>();
                for (double d = -120; d <= -42; d += 4) { double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz); sp74App.Add(new double[] { x, z, 3.5 }); }
                AddRoadLineAlong(terBeforeCarve, mLines, sp74App, +3.15, 0.14, 0.052);
                AddRoadLineAlong(terBeforeCarve, mLines, sp74App, -3.15, 0.14, 0.052);
            }

            // --- B) INCROCIO TURRINI-BARONI REAL OSM TRIANGLE at (569.1, -451.6) (056s!) ---
            {
                // Right curve white edge line along Turrini-Baroni entrance (matches crop_056.png!) — NO overlapping asphalt patch inside main road!
                AddRoadLineAlong(terBeforeCarve, mLines, osmTurrini.Skip(2).Take(13).ToList(), +2.45, 0.14, 0.048);
                // Triangle island strictly BETWEEN Str. San Pietro (going W: ~569->540, Z=-452) and Turrini-Baroni (going NW: ~569->545, Z=-452->-475)!
                // Point 0: tip near junction nose; Point 1: along San Pietro right edge; Point 2: along Turrini-Baroni left edge
                double[] t0 = { 560.5, -456.8 };
                double[] t1 = { 543.5, -458.8 };
                double[] t2 = { 549.5, -472.5 };
                AddTriangleIsland(terBeforeCarve, mIsGrass, null, null, new double[][] { t0, t1, t2 }, 0.05, 0);
                // Sandy gravel verge along front face of triangle (matches crop_056.png!)
                var vPts = new List<double[]> { new double[] { t0[0], t0[1], 1.1 }, new double[] { (t0[0] + t1[0]) / 2, (t0[1] + t1[1]) / 2, 1.1 }, new double[] { t1[0], t1[1], 1.1 } };
                AddRoadWithShoulders(terBeforeCarve, mSideGrv, null, vPts, 0.042, 0, 4.0);
            }

            // 5) CHIESETTA DI SAN PIETRO + CORTILE + MURETTO + AO
            BuildChurch(ter, mWall, mRoof, mStone, mCotto, mWood, mPole, mAo, log);

            Func<double, double, double[]> PosAt = (dist, rightOff) => {
                double cx2, cz2, cy2, fx, fz, rx, rz;
                RoadPose(dist, out cx2, out cz2, out cy2, out fx, out fz, out rx, out rz);
                double x = cx2 + rx * rightOff, z = cz2 + rz * rightOff;
                double y = terBeforeCarve.SampleY(x, z, cy2);
                return new double[] { x, y, z, fx, fz, rx, rz };
            };

            // 6) Boxy grey rectangular tar-patch/pothole decals removed (fixes ugly grey rectangle with black border at 042s in giro.mp4!)

            // 7) ALL ROAD SIGNS (Bivio Est OSM + Rettilineo + 2 Str. S. Pietro + Variante sterrata + Turrini-Baroni OSM + Chiesetta!)
            var placed = new List<Tuple<string, double, double, double>>();

            // --- BIVIO EST SIGNS (strictly on the REAL OSM raised triangle 1326.8,346.6 / 1325.8,334.2 / 1337.2,338.9!) ---
            // S1: Divieto di Accesso on yellow low bollard at southern tip of real triangle
            {
                double x = 1327.6, z = 344.2, y = terBeforeCarve.SampleY(x, z, 23.0) + 0.14;
                mYellow.AddCylinder(x, y - 0.3, y + 0.74, z, 0.14, 10);
                AddSignPlate(mDivieto, mPole, x, y + 1.00, z, 0.65, 0.65, -0.25, 0.97, 0); // faces approaching traffic from South
                placed.Add(Tuple.Create("S1 Divieto Accesso (Bivio Est OSM)", x, z, y));
            }
            // S2: Double pole Brown locality board + Blue directional arrow (MONZAMBANO ->) on NW edge of real triangle
            {
                double x = 1327.3, z = 339.2, y = terBeforeCarve.SampleY(x, z, 23.2) + 0.14;
                double fx = -0.20, fz = -0.98, rx = 0.98, rz = -0.20;
                AddPole(mPole, x - rx * 0.45, y, z - rz * 0.45, 2.55, 0.032, 0, 0);
                AddPole(mPole, x + rx * 0.45, y, z + rz * 0.45, 2.55, 0.032, 0, 0);
                AddSignPlate(mBivioM, mPole, x, y + 2.26, z, 1.38, 0.72, -fx, -fz, 0);
                AddSignPlate(mBluMonz, mPole, x, y + 1.68, z, 1.38, 0.34, -fx, -fz, 0);
                placed.Add(Tuple.Create("S2 Bivio Est Marrone + Blu freccia", x, z, y));
            }
            // S3: Low yellow post on NW tip of real triangle (faces oncoming CW from San Pietro)
            {
                double x = 1326.5, z = 335.6, y = terBeforeCarve.SampleY(x, z, 23.3) + 0.14;
                mYellow.AddCylinder(x, y - 0.3, y + 0.65, z, 0.11, 8);
                AddSignPlate(mObblDx, mPole, x, y + 0.92, z, 0.60, 0.60, -0.25, -0.97, 0);
                placed.Add(Tuple.Create("S3 Segnale blu uscita (Bivio Est)", x, z, y));
            }
            // S4: Low yellow post on eastern tip of real triangle (faces Moscatello east)
            {
                double x = 1334.2, z = 339.6, y = terBeforeCarve.SampleY(x, z, 23.2) + 0.14;
                mYellow.AddCylinder(x, y - 0.3, y + 0.65, z, 0.11, 8);
                AddSignPlate(mObblDx, mPole, x, y + 0.92, z, 0.60, 0.60, 0.90, -0.44, 0);
                placed.Add(Tuple.Create("S4 Segnale blu lato Moscatello", x, z, y));
            }

            // --- S5 (006s): Doppia Curva (prima a sx) + Limite 50 + pannello integrativo ---
            {
                var p = PosAt(100, 4.3);
                AddPole(mPole, p[0], p[1], p[2], 2.55, 0.032, 0, 0);
                AddSignPlate(mDoppiaC, mPole, p[0], p[1] + 2.28, p[2], 0.88, 0.80, -p[3], -p[4], 0);
                AddSignPlate(m50, mPole, p[0], p[1] + 1.54, p[2], 0.64, 0.64, -p[3], -p[4], 0);
                AddSignPlate(mPanInt, mPole, p[0], p[1] + 1.00, p[2], 0.24, 0.42, -p[3], -p[4], 0);
                placed.Add(Tuple.Create("S5 Doppia Curva + 50 + integrativo", p[0], p[2], p[1]));
            }

            // --- S6 & S7 (024s): Incrocio 2 Str. S. Pietro (1206.1, 35.7) ---
            {
                double sr0, ry0; double d24 = NearestCCWDist(1206.1, 35.7, out sr0, out ry0);
                var p6 = PosAt(d24 - 7, 4.6);
                AddPole(mWood, p6[0], p6[1], p6[2], 1.50, 0.06, 0, 0);
                double fx6 = -p6[3] * 0.72 - p6[5] * 0.69, fz6 = -p6[4] * 0.72 - p6[6] * 0.69;
                AddSignPlate(mVial24, mWood, p6[0], p6[1] + 1.42, p6[2], 0.54, 0.40, fx6, fz6, 0.12);
                mWood.AddBoxClean(p6[0], p6[1] + 0.86, p6[2], 0.22, 0.42, 0.54, Math.Atan2(-fz6, fx6), 1.0, true, true);
                placed.Add(Tuple.Create("S6 Bacheca legno 2 Str. S. Pietro", p6[0], p6[2], p6[1]));

                var p7 = PosAt(d24 + 8, 4.4);
                AddPole(mPole, p7[0], p7[1], p7[2], 2.55, 0.032, 0, 0);
                AddSignPlate(mVial24, mPole, p7[0], p7[1] + 2.15, p7[2], 0.50, 0.76, -p7[3], -p7[4], 0);
                placed.Add(Tuple.Create("S7 Cartello bianco 2 Str. S. Pietro", p7[0], p7[2], p7[1]));
            }

            // --- S_VAR1 & S_VAR2: CARTELLI DELLA VARIANTE STERRATA ESISTENTE (spspur 858,-304 e sanpietro 768,-419)! ---
            {
                double sr1, ry1; double dSpur = NearestCCWDist(858.4, -303.9, out sr1, out ry1);
                var pv1 = PosAt(dSpur + 7, 4.5);
                AddPole(mPole, pv1[0], pv1[1], pv1[2], 2.55, 0.032, 0, 0);
                AddSignPlate(mMarVar, mPole, pv1[0], pv1[1] + 2.22, pv1[2], 1.15, 0.42, -pv1[3], -pv1[4], 0);
                AddSignPlate(mBluVar, mPole, pv1[0], pv1[1] + 1.72, pv1[2], 1.15, 0.30, -pv1[3], -pv1[4], 0);
                placed.Add(Tuple.Create("S_VAR1 Cartelli imbocco variante (858,-304)", pv1[0], pv1[2], pv1[1]));

                double sr2, ry2; double dSan = NearestCCWDist(767.9, -418.7, out sr2, out ry2);
                var pv2 = PosAt(dSan + 7, 4.5);
                AddPole(mPole, pv2[0], pv2[1], pv2[2], 2.55, 0.032, 0, 0);
                AddSignPlate(mCurvaSx, mPole, pv2[0], pv2[1] + 2.26, pv2[2], 0.84, 0.76, -pv2[3], -pv2[4], 0);
                AddSignPlate(mMarVar, mPole, pv2[0], pv2[1] + 1.56, pv2[2], 1.05, 0.40, -pv2[3], -pv2[4], 0);
                placed.Add(Tuple.Create("S_VAR2 Cartelli rientro variante (768,-419)", pv2[0], pv2[2], pv2[1]));
            }

            // --- S8, S9, S10: INCROCIO TURRINI-BARONI REAL OSM (569.1, -451.6, 056s!) ---
            {
                double srT, ryT; double dTur = NearestCCWDist(569.1, -451.6, out srT, out ryT);
                double cxT, czT, cyT, fxT, fzT, rxT, rzT;
                RoadPose(dTur, out cxT, out czT, out cyT, out fxT, out fzT, out rxT, out rzT);
                // S8: Left pole on Turrini-Baroni triangle (slightly leaning toward Str. San Pietro!)
                {
                    double x = 556.8, z = -456.8, y = terBeforeCarve.SampleY(x, z, cyT);
                    double lx = -rxT * 0.11, lz = -rzT * 0.11;
                    AddPole(mPole, x, y, z, 2.65, 0.032, lx, lz);
                    AddSignPlate(mCurvaSx, mPole, x + lx * 2.25, y + 2.38, z + lz * 2.25, 0.88, 0.80, -fxT, -fzT, 0.10);
                    AddSignPlate(mObblSx, mPole, x + lx * 1.70, y + 1.72, z + lz * 1.70, 0.58, 0.58, -fxT, -fzT, 0.10);
                    AddSignPlate(mPanInt, mPole, x + lx * 1.18, y + 1.20, z + lz * 1.18, 0.22, 0.36, -fxT, -fzT, 0.10);
                    placed.Add(Tuple.Create("S8 Turrini-Baroni: Curva + Blu + Bianco", x, z, y));
                }
                // S9: Center pole on Turrini-Baroni triangle: Brown locality TURRINI - BARONI + white arrow above
                {
                    double x = 555.0, z = -460.5, y = terBeforeCarve.SampleY(x, z, cyT);
                    AddPole(mPole, x, y, z, 2.55, 0.032, 0, 0);
                    AddSignPlate(mMarTur, mPole, x, y + 2.02, z, 1.18, 0.44, -fxT, -fzT, 0);
                    AddSignPlate(mFrBi, mPole, x, y + 2.40, z, 0.62, 0.24, -fxT, -fzT, 0);
                    placed.Add(Tuple.Create("S9 Turrini-Baroni: Marrone localita", x, z, y));
                }
                // S10: Right pole on Turrini-Baroni triangle (at entrance of Turrini-Baroni branch): Blue "Strada senza uscita" + white arrow
                {
                    double x = 553.2, z = -464.5, y = terBeforeCarve.SampleY(x, z, cyT);
                    AddPole(mPole, x, y, z, 2.55, 0.032, 0, 0);
                    AddSignPlate(mSenzaU, mPole, x, y + 2.00, z, 0.64, 0.64, -fxT, -fzT, 0);
                    AddSignPlate(mFrBi, mPole, x, y + 2.46, z, 0.50, 0.22, -fxT, -fzT, 0);
                    placed.Add(Tuple.Create("S10 Turrini-Baroni: Strada senza uscita", x, z, y));
                }
            }

            // --- S11 (083s): Specchio parabolico su doppio palo davanti alla Chiesetta ---
            {
                var p = PosAt(1942, 4.3);
                double fx = p[3], fz = p[4], rx = p[5], rz = p[6];
                AddPole(mPole, p[0] - fx * 0.13, p[1], p[2] - fz * 0.13, 2.30, 0.032, 0, 0);
                AddPole(mPole, p[0] + fx * 0.13, p[1], p[2] + fz * 0.13, 2.30, 0.032, 0, 0);
                double mfx = -rx * 0.78 + fx * 0.62, mfz = -rz * 0.78 + fz * 0.62;
                AddSignPlate(mMirFace, mMirBack, p[0], p[1] + 2.15, p[2], 0.78, 0.78, mfx, mfz, 0.08);
                mMirBack.AddBoxClean(p[0] - mfx * 0.06, p[1] + 1.84, p[2] - mfz * 0.06, 0.12, 0.62, 0.62, Math.Atan2(-mfz, mfx), 1.0, true, true);
                placed.Add(Tuple.Create("S11 Specchio Parabolico Chiesetta (083s)", p[0], p[2], p[1]));
            }

            // --- CHECKERED START/FINISH LINE (d = 234.0m) + 12 STAGGERED GRID BOXES + START/ARRIVO RALLY BOARDS ---
            {
                double sx0, sz0, sy0, sfx0, sfz0, srx0, srz0;
                double sx1, sz1, sy1, sfx1, sfz1, srx1, srz1;
                RoadPose(233.4, out sx0, out sz0, out sy0, out sfx0, out sfz0, out srx0, out srz0);
                RoadPose(234.6, out sx1, out sz1, out sy1, out sfx1, out sfz1, out srx1, out srz1);
                // Subdivided across road width (12 strips) so the checkered ribbon hugs the road crown cleanly with zero clipping!
                int sfSegs = 12; double sfHW = 3.45, sfLift = 0.042;
                for (int si = 0; si < sfSegs; si++) {
                    double u0 = (double)si / sfSegs, u1 = (double)(si + 1) / sfSegs;
                    double l0 = -sfHW + 2.0 * sfHW * u0, l1 = -sfHW + 2.0 * sfHW * u1;
                    double p0x = sx0 + srx0 * l0, p0z = sz0 + srz0 * l0;
                    double p1x = sx0 + srx0 * l1, p1z = sz0 + srz0 * l1;
                    double p2x = sx1 + srx1 * l1, p2z = sz1 + srz1 * l1;
                    double p3x = sx1 + srx1 * l0, p3z = sz1 + srz1 * l0;
                    mSF.AddQuad(
                        new double[] { p0x, ter.SampleY(p0x, p0z, sy0) + sfLift, p0z },
                        new double[] { p1x, ter.SampleY(p1x, p1z, sy0) + sfLift, p1z },
                        new double[] { p2x, ter.SampleY(p2x, p2z, sy1) + sfLift, p2z },
                        new double[] { p3x, ter.SampleY(p3x, p3z, sy1) + sfLift, p3z },
                        u0, 0, u1, 1, false);
                }
                // 12 open-back white U-bracket grid boxes aligned 1:1 with AC_START_0..11!
                for (int i = 0; i < 12; i++) {
                    double sd = 227.5 - i * 6.0;
                    double lat = (i % 2 == 0) ? -1.55 : +1.55;
                    double bxF, bzF, byF, bfxF, bfzF, brxF, brzF;
                    double bxB, bzB, byB, bfxB, bfzB, brxB, brzB;
                    RoadPose(sd + 2.35, out bxF, out bzF, out byF, out bfxF, out bfzF, out brxF, out brzF);
                    RoadPose(sd + 1.15, out bxB, out bzB, out byB, out bfxB, out bfzB, out brxB, out brzB);
                    double hw = 1.10;
                    // Front transverse bar (2.20m wide x 0.11m)
                    AddRoadWithShoulders(ter, mLines, null, new List<double[]> {
                        new double[] { bxF + brxF * (lat - hw), bzF + brzF * (lat - hw), 0.055 },
                        new double[] { bxF + brxF * (lat + hw), bzF + brzF * (lat + hw), 0.055 }
                    }, 0.036, 0, 2.0);
                    // Left & right 1.20m side return bars
                    foreach (double sideS in new double[] { -hw, +hw }) {
                        AddRoadWithShoulders(ter, mLines, null, new List<double[]> {
                            new double[] { bxB + brxB * (lat + sideS), bzB + brzB * (lat + sideS), 0.055 },
                            new double[] { bxF + brxF * (lat + sideS), bzF + brzF * (lat + sideS), 0.055 }
                        }, 0.036, 0, 2.0);
                    }
                }
                // Two roadside START / ARRIVO checkered rally boards at d=234.0m (lat = -4.5, +4.5)
                foreach (double latB in new double[] { -4.5, +4.5 }) {
                    var pb = PosAt(234.0, latB);
                    AddPole(mPole, pb[0], pb[1], pb[2], 2.55, 0.036, 0, 0);
                    AddSignPlate(mSFSign, mPole, pb[0], pb[1] + 2.25, pb[2], 1.18, 0.58, -pb[3], -pb[4], 0);
                }
                placed.Add(Tuple.Create("SF START/ARRIVO + Griglia 12 auto", sx0, sz0, sy0));
            }

            // --- OPEN RURAL BARRIER GATE ("SBARRA APERTA"), "BOX / PIT LANE" SIGN & 12 PIT-BOX MARKERS ---
            {
                // 1) Open red-and-white barrier gate ~10m inside pit entry (d ≈ 54m)
                double bfx, bfy, bfz, brx, brz;
                var bPt = SamplePitAtArc(pitPts3D, 10.5, out bfx, out bfy, out bfz, out brx, out brz);
                double bYaw = Math.Atan2(-brz, brx);
                double pLx = bPt[0] - brx * 3.0, pLz = bPt[2] - brz * 3.0;
                double pRx = bPt[0] + brx * 3.0, pRz = bPt[2] + brz * 3.0;
                double yL = ter.SampleY(pLx, pLz, bPt[1]);
                double yR = ter.SampleY(pRx, pRz, bPt[1]);
                // Left hinge post + counterweight + right catch post
                mPitPost.AddBoxClean(pLx, yL - 0.30, pLz, 0.16, 1.45, 0.16, bYaw, 1.0, true, false);
                mPitPost.AddBoxClean(pLx - brx * 0.28, yL + 0.85, pLz - brz * 0.28, 0.42, 0.34, 0.22, bYaw, 1.0, true, false);
                mPitPost.AddBoxClean(pRx, yR - 0.30, pRz, 0.14, 1.35, 0.14, bYaw, 1.0, true, false);
                // 5.2m red-and-white striped boom arm raised OPEN at ~78 deg upright (unobstructed full clearance!)
                double angOpen = 78.0 * Math.PI / 180.0;
                double boomLen = 5.20, bHalfT = 0.055, bHalfD = 0.04;
                double dxA = Math.Cos(angOpen) * brx, dzA = Math.Cos(angOpen) * brz, dyA = Math.Sin(angOpen);
                double pvX = pLx, pvY = yL + 1.02, pvZ = pLz;
                double tpX = pvX + dxA * boomLen, tpY = pvY + dyA * boomLen, tpZ = pvZ + dzA * boomLen;
                // Up-perpendicular across boom arm (tilted slightly left/inward)
                double nxA = -Math.Sin(angOpen) * brx, nzA = -Math.Sin(angOpen) * brz, nyA = Math.Cos(angOpen);
                double hflX = bfx * bHalfD, hflZ = bfz * bHalfD;
                Func<double, double, double, double[]> BP = (tLen, tH, tD) => new double[] {
                    pvX + dxA * tLen + nxA * tH + bfx * tD,
                    pvY + dyA * tLen + nyA * tH,
                    pvZ + dzA * tLen + nzA * tH + bfz * tD
                };
                mPitBar.AddQuad(BP(0, -bHalfT,  bHalfD), BP(boomLen, -bHalfT,  bHalfD), BP(boomLen,  bHalfT,  bHalfD), BP(0,  bHalfT,  bHalfD), 0, 0, 1, 1, false);
                mPitBar.AddQuad(BP(boomLen, -bHalfT, -bHalfD), BP(0, -bHalfT, -bHalfD), BP(0,  bHalfT, -bHalfD), BP(boomLen,  bHalfT, -bHalfD), 0, 0, 1, 1, false);
                mPitBar.AddQuad(BP(0,  bHalfT,  bHalfD), BP(boomLen,  bHalfT,  bHalfD), BP(boomLen,  bHalfT, -bHalfD), BP(0,  bHalfT, -bHalfD), 0, 0, 1, 0.2, false);
                mPitBar.AddQuad(BP(boomLen, -bHalfT,  bHalfD), BP(0, -bHalfT,  bHalfD), BP(0, -bHalfT, -bHalfD), BP(boomLen, -bHalfT, -bHalfD), 0, 0, 1, 0.2, false);
                mPitBar.AddQuad(BP(boomLen, -bHalfT,  bHalfD), BP(boomLen, -bHalfT, -bHalfD), BP(boomLen,  bHalfT, -bHalfD), BP(boomLen,  bHalfT,  bHalfD), 0.9, 0, 1, 1, false);
                placed.Add(Tuple.Create("PIT Sbarra aperta (d=54m)", bPt[0], bPt[2], bPt[1]));

                // 2) "BOX / PIT LANE" blue directional sign before pit entry (d=38m, left side)
                var pSign = PosAt(38.0, -4.6);
                AddPole(mPole, pSign[0], pSign[1], pSign[2], 2.55, 0.036, 0, 0);
                AddSignPlate(mPitSign, mPole, pSign[0], pSign[1] + 2.25, pSign[2], 1.12, 0.56, -pSign[3], -pSign[4], 0);
                placed.Add(Tuple.Create("PIT Cartello BOX/PIT LANE (d=38m)", pSign[0], pSign[2], pSign[1]));

                // 3) 12 white/cream rally pit-box L/U markers aligned 1:1 with AC_PIT_0..11!
                double pitMaxS = 0;
                foreach (var pp in pitPts3D) if (Math.Abs(pp[5] - 204.0) < 2.5) pitMaxS = pp[4];
                if (pitMaxS < 80) pitMaxS = pitPts3D[pitPts3D.Count - 1][4] * 0.62;
                for (int i = 0; i < 12; i++) {
                    double ps = pitMaxS - i * 8.0;
                    double pfx, pfy, pfz, prx, prz;
                    var pF = SamplePitAtArc(pitPts3D, ps + 2.2, out pfx, out pfy, out pfz, out prx, out prz);
                    var pB = SamplePitAtArc(pitPts3D, ps - 2.2, out pfx, out pfy, out pfz, out prx, out prz);
                    double offL = -0.25, hw = 1.15;
                    // Front bar
                    AddRoadWithShoulders(terPit, mLines, null, new List<double[]> {
                        new double[] { pF[0] + prx * (offL - hw), pF[2] + prz * (offL - hw), 0.055 },
                        new double[] { pF[0] + prx * (offL + hw), pF[2] + prz * (offL + hw), 0.055 }
                    }, 0.042, 0, 2.0);
                    // Side return bars
                    foreach (double ss in new double[] { -hw, +hw }) {
                        AddRoadWithShoulders(terPit, mLines, null, new List<double[]> {
                            new double[] { pB[0] + prx * (offL + ss), pB[2] + prz * (offL + ss), 0.05 },
                            new double[] { pF[0] + prx * (offL + ss), pF[2] + prz * (offL + ss), 0.05 }
                        }, 0.042, 0, 2.0);
                    }
                }
            }

            var allMeshes = new MeshAcc[] {
                mSideAsp, mSideGrv, mSideSh, mPavers, mIsGrass, mLines, mSF, mSFSign, mPitBar, mPitPost, mPitSign, mAo, mPothole, mTarP,
                mWall, mRoof, mStone, mCotto, mWood, mPole, mYellow, mMirBack, mMirFace,
                mDivieto, mDoppiaC, mCurvaSx, m50, mSenzaU, mBivioM, mBluMonz, mBluVar, mMarTur, mMarVar, mFrBi, mVial24, mPanInt, mObblSx, mObblDx
            };
            int totalTris = 0, totalVerts = 0;
            foreach (var ma in allMeshes) {
                if (ma.I.Count == 0) continue;
                bool weld = ma.Name.Contains("poles") || ma.Name.Contains("yellow") || ma.Name.StartsWith("0SIDE_");
                var node = ma.ToNode(weld);
                if (ma.Name == "0DECAL_ao_contact") node.B2 = 1; // isTransparent = true for AlphaBlend AO
                kb.Nodes.Add(node);
                totalTris += node.Idx.Length / 3; totalVerts += node.VCount;
            }

            // 8) APPEND FULL PHOTOREALISTIC ENVIRONMENT FOR ALL 3 THIRDS + FINAL POLISH (100% FARMHOUSES + 3D RALLY CONES!) INTO scenery_streetview.kn5!
            BuildEnvS1.AppendTo(projectDir, k, kb, log);
            BuildSec2.AppendTo(projectDir, k, kb, terBeforeCarvePol, log);
            BuildSec3.AppendTo(projectDir, k, kb, terBeforeCarvePol, log);
            BuildPolish.AppendTo(projectDir, k, kb, terSculptedPol, terBeforeCarvePol, log);

            kb.Save(outKn5);
            log.AppendLine(string.Format("Saved {0} ({1:N0} bytes, {2} meshes, {3} verts, {4} tris)", outKn5, new FileInfo(outKn5).Length, kb.Nodes.Count, totalVerts, totalTris));

            var check = Kn5.Load(outKn5);
            int nans = 0;
            foreach (var n in check.Root.Children) if (n.Cls == 2) foreach (var f in n.V) if (float.IsNaN(f) || float.IsInfinity(f)) nans++;
            log.AppendLine("Roundtrip KN5 load OK: children=" + check.Root.Children.Count + " NaN/Inf=" + nans);
            foreach (var pl in placed) log.AppendLine(string.Format("  {0,-44} X={1,7:F1} Z={2,7:F1} Y={3,5:F1}", pl.Item1, pl.Item2, pl.Item3, pl.Item4));

            if (!string.IsNullOrEmpty(zoomPng)) Render4Panels(k, check, placed, zoomPng);
        }
        return log.ToString();
    }

    // Partition terrain meshes (7GRASS_terrain_*, 7GRASS_mid_*, 7GRASS_far — NEVER 7GRASS_verge_*) into real OSM + parcel field mosaic!
    static Kn5Node MakeCompactSplitNode(Kn5Node src, string name, int matIdx, List<int> triList) {
        var remap = new Dictionary<int, ushort>(triList.Count * 2);
        var newV = new List<float>(triList.Count * 22);
        var newI = new ushort[triList.Count * 3];
        for (int t = 0; t < triList.Count; t++) {
            int tri = triList[t];
            for (int c = 0; c < 3; c++) {
                int oldV = src.Idx[tri * 3 + c];
                ushort nv;
                if (!remap.TryGetValue(oldV, out nv)) {
                    nv = (ushort)(newV.Count / 11);
                    remap[oldV] = nv;
                    for (int f = 0; f < 11; f++) newV.Add(src.V[oldV * 11 + f]);
                }
                newI[t * 3 + c] = nv;
            }
        }
        var nd = new Kn5Node {
            Cls = 2, Name = name, Active = true,
            B0 = src.B0, B1 = src.B1, B2 = src.B2,
            V = newV.ToArray(), Idx = newI,
            Mat = matIdx, Layer = src.Layer, LodIn = src.LodIn, LodOut = src.LodOut,
            Renderable = src.Renderable
        };
        Geo.Bounds(nd);
        return nd;
    }

    static void SplitTerrainIntoFields(Kn5 k, StringBuilder log) {
        var srcNodes = k.Root.Children.Where(n => n.Cls == 2 && (n.Name.StartsWith("7GRASS_terrain_") || n.Name.StartsWith("7GRASS_mid_") || n.Name == "7GRASS_far")).ToList();
        var added = new List<Kn5Node>();
        int t0 = 0, t1 = 0, t2 = 0, t3 = 0;
        int matPlow = 2;  // MAT_GRAVEL_LOOSE -> plowed brown earth
        int matGold = 3;  // MAT_GRAVEL_REG   -> golden-yellow summer crop/stubble
        int matWood = 11; // MAT_WALL_INDUSTRIAL -> dark shaded woodland / vineyard earth
        foreach (var n in srcNodes) {
            var bins = new List<int>[4] { new List<int>(), new List<int>(), new List<int>(), new List<int>() };
            for (int t = 0; t < n.Idx.Length / 3; t++) {
                int a = n.Idx[t * 3], b = n.Idx[t * 3 + 1], c = n.Idx[t * 3 + 2];
                double mx = (n.V[a * 11] + n.V[b * 11] + n.V[c * 11]) / 3.0;
                double mz = (n.V[a * 11 + 2] + n.V[b * 11 + 2] + n.V[c * 11 + 2]) / 3.0;
                int cls = OsmLoader.ClassifyField(mx, mz);
                bins[cls].Add(t);
            }
            t0 += bins[0].Count; t1 += bins[1].Count; t2 += bins[2].Count; t3 += bins[3].Count;
            // Emit sibling nodes for bins 1, 2, 3 BEFORE replacing n.V/n.Idx with compacted bin 0!
            if (bins[1].Count > 0) added.Add(MakeCompactSplitNode(n, "7FIELD_plowed_" + n.Name.Replace("7GRASS_", ""), matPlow, bins[1]));
            if (bins[2].Count > 0) added.Add(MakeCompactSplitNode(n, "7FIELD_golden_" + n.Name.Replace("7GRASS_", ""), matGold, bins[2]));
            if (bins[3].Count > 0) added.Add(MakeCompactSplitNode(n, "7FIELD_wood_"   + n.Name.Replace("7GRASS_", ""), matWood, bins[3]));
            // Keep bin 0 (green meadow) on original node
            if (bins[0].Count > 0) {
                var c0 = MakeCompactSplitNode(n, n.Name, n.Mat, bins[0]);
                n.V = c0.V; n.Idx = c0.Idx; n.Sphere = c0.Sphere;
            } else {
                n.Idx = new ushort[0]; n.Active = false; n.Renderable = 0;
            }
        }
        k.Root.Children.AddRange(added);
        log.AppendLine(string.Format("Field mosaic split OK (+{0} nodes): green={1:N0} tris, plowedBrown={2:N0} tris, goldenCrop={3:N0} tris, woodVine={4:N0} tris", added.Count, t0, t1, t2, t3));
    }

    static void Render4Panels(Kn5 track, Kn5 scenery, List<Tuple<string, double, double, double>> placed, string png) {
        using (var bmp = new Bitmap(1600, 820))
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(236, 240, 232)); g.SmoothingMode = SmoothingMode.AntiAlias;
            DrawPanel(g, track, scenery, placed,   0,   0, 800, 410, 1335,  338, 120, "1) Bivio Est OSM (1325,350) + Str. Moscatello + Triangolo");
            DrawPanel(g, track, scenery, placed, 800,   0, 800, 410,  560, -455, 130, "2) Incrocio TURRINI-BARONI OSM (569,-452) + Triangolo + S8/S9/S10");
            DrawPanel(g, track, scenery, placed,   0, 410, 800, 410,  815, -360, 220, "3) Variante sterrata GIA' ESISTENTE (NO duplicati!) + S_VAR1/S_VAR2");
            DrawPanel(g, track, scenery, placed, 800, 410, 800, 410, -142, -758,  95, "4) Chiesetta + Cortile + Vialetti OSM + Specchio S11");
            bmp.Save(png, ImageFormat.Png);
        }
    }

    static void DrawPanel(Graphics g, Kn5 track, Kn5 scenery, List<Tuple<string, double, double, double>> placed, int ox, int oy, int W, int H, double cx, double cz, double span, string title) {
        g.SetClip(new Rectangle(ox, oy, W, H));
        double sc = span / W;
        Func<double, double, PointF> P = (x, z) => new PointF((float)(ox + W / 2.0 + (x - cx) / sc), (float)(oy + H / 2.0 + (z - cz) / sc));
        Action<Kn5Node, Color> draw = (n, col) => {
            using (var br = new SolidBrush(col)) {
                var pts = new PointF[3];
                for (int t = 0; t < n.Idx.Length / 3; t++) {
                    int a = n.Idx[t * 3], b = n.Idx[t * 3 + 1], c = n.Idx[t * 3 + 2];
                    double mx = (n.V[a * 11] + n.V[b * 11] + n.V[c * 11]) / 3, mz = (n.V[a * 11 + 2] + n.V[b * 11 + 2] + n.V[c * 11 + 2]) / 3;
                    if (Math.Abs(mx - cx) > span * 0.8 || Math.Abs(mz - cz) > span * 0.8) continue;
                    pts[0] = P(n.V[a * 11], n.V[a * 11 + 2]); pts[1] = P(n.V[b * 11], n.V[b * 11 + 2]); pts[2] = P(n.V[c * 11], n.V[c * 11 + 2]);
                    g.FillPolygon(br, pts);
                }
            }
        };
        foreach (var n in track.Root.Children) if (n.Cls == 2 && (n.Name.Contains("ROAD") || n.Name.Contains("GRAVEL"))) draw(n, n.Name.Contains("GRAVEL") ? Color.FromArgb(195, 175, 138) : Color.FromArgb(148, 143, 134));
        foreach (var n in scenery.Root.Children) {
            if (n.Cls != 2) continue;
            if (n.Name == "0SIDE_shoulders_dirt") draw(n, Color.FromArgb(165, 152, 118));
            else if (n.Name == "0SIDE_roads_asphalt") draw(n, Color.FromArgb(132, 128, 120));
            else if (n.Name == "0SIDE_roads_gravel") draw(n, Color.FromArgb(212, 198, 166));
            else if (n.Name == "0SIDE_driveway_pavers") draw(n, Color.FromArgb(165, 168, 176));
            else if (n.Name == "0ISLAND_triangles_grass") draw(n, Color.FromArgb(108, 158, 78));
            else if (n.Name == "0ROAD_lines_white") draw(n, Color.White);
            else if (n.Name == "0DECAL_potholes" || n.Name == "0DECAL_tarpatch") draw(n, Color.FromArgb(55, 50, 45));
            else if (n.Name == "0CHIESA_cortile") draw(n, Color.Salmon);
            else if (n.Name.StartsWith("0CHIESA_")) draw(n, Color.DarkRed);
        }
        using (var f = new Font("Arial", 9, FontStyle.Bold)) {
            foreach (var pl in placed) {
                if (Math.Abs(pl.Item2 - cx) < span * 0.55 && Math.Abs(pl.Item3 - cz) < span * 0.55) {
                    var pt = P(pl.Item2, pl.Item3);
                    g.FillEllipse(Brushes.DodgerBlue, pt.X - 4, pt.Y - 4, 8, 8);
                    g.DrawString(pl.Item1.Split(' ')[0], f, Brushes.Navy, pt.X + 5, pt.Y - 6);
                }
            }
            g.FillRectangle(Brushes.White, ox + 4, oy + 4, W - 8, 22);
            g.DrawString(title, f, Brushes.Black, ox + 8, oy + 7);
            g.DrawRectangle(Pens.Gray, ox, oy, W - 1, H - 1);
        }
        g.ResetClip();
    }
}
