using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Drawing.Text;
using System.IO;
using System.Linq;
using System.Text;

public static class BuildSec2 {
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
            double bestY = -1e9; bool found = false; List<int> l;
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

    class ChunkedMesh {
        string baseName; int matIdx; bool shadows; public bool PreserveNormals;
        public List<MeshAcc> Chunks = new List<MeshAcc>();
        public ChunkedMesh(string name, int mat, bool castShadows, bool preserveNormals) {
            baseName = name; matIdx = mat; shadows = castShadows; PreserveNormals = preserveNormals;
        }
        public MeshAcc Cur(int needVerts) {
            if (Chunks.Count == 0 || Chunks[Chunks.Count - 1].VCount + needVerts > 48000)
                Chunks.Add(new MeshAcc { Name = baseName + "_" + Chunks.Count, MatIdx = matIdx, CastShadows = shadows });
            return Chunks[Chunks.Count - 1];
        }
    }

    static List<double[]> ccw = new List<double[]>();
    static void BuildCCW(Kn5 k) {
        RoadTool.BuildCenterline(k, new string[] { "1ROAD_sp74", "2ROAD_rural" });
        var ch = RoadTool.Chains[0].P; int N = ch.Count; ccw.Clear(); double acc = 0;
        for (int step = 0; step < N; step++) {
            int idx = (N - step) % N; var p = ch[idx];
            if (step > 0) { var pr = ccw[step - 1]; acc += Math.Sqrt((p[0] - pr[0]) * (p[0] - pr[0]) + (p[1] - pr[1]) * (p[1] - pr[1])); }
            ccw.Add(new double[] { p[0], p[1], p[2], acc });
        }
    }
    static void RoadPose(double dist, out double x, out double z, out double y, out double fx, out double fz, out double rx, out double rz) {
        int N = ccw.Count; double totalL = ccw[N - 1][3];
        if (dist < 0) dist = totalL + dist;
        int i = 0; while (i + 1 < N && ccw[i + 1][3] < dist) i++;
        int i1 = (i + 1) % N;
        double d0 = ccw[i][3], d1 = (i1 == 0) ? totalL + 2.0 : ccw[i1][3];
        double t = (d1 > d0 + 1e-6) ? Math.Max(0, Math.Min(1, (dist - d0) / (d1 - d0))) : 0;
        x = ccw[i][0] + (ccw[i1][0] - ccw[i][0]) * t; z = ccw[i][1] + (ccw[i1][1] - ccw[i][1]) * t; y = ccw[i][2] + (ccw[i1][2] - ccw[i][2]) * t;
        int pa = (i - 3 + N) % N, pb = (i + 3) % N;
        fx = ccw[pb][0] - ccw[pa][0]; fz = ccw[pb][1] - ccw[pa][1];
        double l = Math.Sqrt(fx * fx + fz * fz); fx /= l; fz /= l; rx = -fz; rz = fx;
    }

    // ==================== SECOND THIRD ROAD SIGNS & RUSTIC DOOR TEXTURES ====================
    static Bitmap SignStopOctagon() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 196, 26, 28)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAlias;
            PointF[] oct = new PointF[8];
            for (int i = 0; i < 8; i++) { double a = (i + 0.5) * Math.PI / 4.0; oct[i] = new PointF((float)(128 + Math.Cos(a) * 120), (float)(128 + Math.Sin(a) * 120)); }
            using (var br = new SolidBrush(Color.FromArgb(255, 244, 244, 240))) g.FillPolygon(br, oct);
            PointF[] octIn = new PointF[8];
            for (int i = 0; i < 8; i++) { double a = (i + 0.5) * Math.PI / 4.0; octIn[i] = new PointF((float)(128 + Math.Cos(a) * 108), (float)(128 + Math.Sin(a) * 108)); }
            using (var br = new SolidBrush(Color.FromArgb(255, 198, 28, 30))) g.FillPolygon(br, octIn);
            using (var f = new Font("Arial", 54, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                g.DrawString("STOP", f, Brushes.White, new RectangleF(0, 0, s, s), sf);
        }
        return bmp;
    }

    static Bitmap SignGiveWay() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 200, 28, 28)); g.SmoothingMode = SmoothingMode.AntiAlias;
            PointF[] o = { new PointF(14, 24), new PointF(242, 24), new PointF(128, 238) };
            PointF[] inn = { new PointF(56, 52), new PointF(200, 52), new PointF(128, 186) };
            using (var br = new SolidBrush(Color.FromArgb(255, 204, 28, 30))) g.FillPolygon(br, o);
            using (var br = new SolidBrush(Color.FromArgb(255, 244, 244, 240))) g.FillPolygon(br, inn);
        }
        return bmp;
    }

    static Bitmap SignBlueLocArrow(string text) {
        int w = 512, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 22, 82, 168)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAlias;
            using (var p = new Pen(Color.FromArgb(255, 238, 240, 244), 6)) g.DrawRectangle(p, 5, 5, w - 10, h - 10);
            // Left arrow <-
            using (var p = new Pen(Color.White, 10)) { g.DrawLine(p, 30, 64, 92, 64); g.DrawLine(p, 30, 64, 60, 36); g.DrawLine(p, 30, 64, 60, 92); }
            using (var f = new Font("Arial", 42, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                g.DrawString(text, f, Brushes.White, new RectangleF(100, 6, w - 110, h - 12), sf);
        }
        return bmp;
    }

    static Bitmap SignWhiteStreet(string text) {
        int w = 512, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 238, 236, 230)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAlias;
            using (var p = new Pen(Color.FromArgb(255, 36, 36, 36), 6)) g.DrawRectangle(p, 5, 5, w - 10, h - 10);
            using (var f = new Font("Arial", 44, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                g.DrawString(text, f, Brushes.Black, new RectangleF(10, 6, w - 20, h - 12), sf);
        }
        return bmp;
    }

    static Bitmap SignAgriturismo3() {
        int w = 512, h = 256; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 236, 235, 230)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAlias;
            using (var p = new Pen(Color.FromArgb(255, 40, 40, 40), 5)) { g.DrawRectangle(p, 4, 4, w - 8, h - 8); g.DrawLine(p, 6, 86, w - 6, 86); g.DrawLine(p, 6, 170, w - 6, 170); }
            string[] lines = { "Relais La Piana  →", "B&B Il Melograno  →", "AGRITURISMO  →" };
            using (var f = new Font("Arial", 32, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                for (int i = 0; i < 3; i++) g.DrawString(lines[i], f, Brushes.Black, new RectangleF(10, i * 84 + 4, w - 20, 78), sf);
        }
        return bmp;
    }

    // Iconic Cisari 17 Str. Zerbi weathered rusty-red iron double barn door (hd_61.png!)
    static Bitmap TexRustyRedBarnDoor() {
        int s = 512; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb); var rnd = new Random(955);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 168, 66, 54));
            // Weathered rust & peeling paint patches
            for (int i = 0; i < 360; i++) {
                int x = rnd.Next(s), y = rnd.Next(s), w = rnd.Next(12, 68), h = rnd.Next(10, 52);
                Color c = rnd.NextDouble() < 0.45 ? Color.FromArgb(55, 118, 62, 34) : (rnd.NextDouble() < 0.5 ? Color.FromArgb(40, 198, 92, 74) : Color.FromArgb(50, 78, 42, 28));
                using (var br = new SolidBrush(c)) g.FillRectangle(br, x - w / 2, y - h / 2, w, h);
            }
            // Steel panel framing & center double-door split + inset pass-door
            using (var p = new Pen(Color.FromArgb(220, 72, 36, 26), 8)) {
                g.DrawRectangle(p, 6, 6, s - 12, s - 12);
                g.DrawLine(p, s / 2, 0, s / 2, s);
                g.DrawLine(p, 0, s / 2, s, s / 2);
                g.DrawRectangle(p, s / 2 + 12, s / 3, s / 2 - 58, s * 2 / 3 - 10);
            }
            using (var lg = new LinearGradientBrush(new Point(0, s - 80), new Point(0, s), Color.FromArgb(0, 30, 20, 15), Color.FromArgb(120, 30, 20, 15))) g.FillRectangle(lg, 0, s - 80, s, 80);
        }
        return bmp;
    }

    // Iconic Albera 14 Str. Zerbi weathered dark-green wooden double garage door (hd_88.png!)
    static Bitmap TexGreenGarageDoor() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb); var rnd = new Random(966);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 42, 92, 68));
            for (int y = 0; y < s; y += 20) using (var p = new Pen(Color.FromArgb(120, 24, 54, 38), 2)) g.DrawLine(p, 0, y, s, y);
            for (int i = 0; i < 80; i++) using (var br = new SolidBrush(Color.FromArgb(30, 68, 124, 92))) g.FillRectangle(br, rnd.Next(s), rnd.Next(s), rnd.Next(8, 28), rnd.Next(6, 20));
            using (var p = new Pen(Color.FromArgb(220, 22, 46, 32), 6)) { g.DrawRectangle(p, 4, 4, s - 8, s - 8); g.DrawLine(p, s / 2, 0, s / 2, s); }
        }
        return bmp;
    }

    static Bitmap TexSolid(Color c) { var b = new Bitmap(64, 64, PixelFormat.Format32bppArgb); using (var g = Graphics.FromImage(b)) g.Clear(c); return b; }

    // ==================== HELPER GEOMETRY ====================
    static void AddSignPlate(MeshAcc frontM, MeshAcc backM, double x, double y, double z, double w, double h, double faceX, double faceZ, double tiltFwdRad) {
        double fl = Math.Sqrt(faceX * faceX + faceZ * faceZ); faceX /= fl; faceZ /= fl;
        double rx = faceZ, rz = -faceX;
        double hw = w / 2, hh = h / 2, ct = Math.Cos(tiltFwdRad), st = Math.Sin(tiltFwdRad), off = 0.04;
        Func<double, double, double, double[]> P = (lr, ud, nOff) => new double[] {
            x + rx * lr + faceX * (nOff * ct + ud * st), y + ud * ct - nOff * st, z + rz * lr + faceZ * (nOff * ct + ud * st)
        };
        frontM.AddQuad(P(-hw, -hh, off), P(hw, -hh, off), P(hw, hh, off), P(-hw, hh, off), 0, 0, 1, 1, false);
        double boff = off - 0.016;
        backM.AddQuad(P(hw, -hh, boff), P(-hw, -hh, boff), P(-hw, hh, boff), P(hw, hh, boff), 0, 0, 1, 1, false);
    }

    static void AddRoadStrip(TerrainSampler ter, MeshAcc roadM, List<double[]> poly, double yLift, double uvLen) {
        if (poly == null || poly.Count < 2) return;
        double vAcc = 0; double[] pL = null, pR = null;
        for (int i = 0; i < poly.Count; i++) {
            double x = poly[i][0], z = poly[i][1], hw = poly[i][2];
            double tx, tz;
            if (i == 0) { tx = poly[1][0] - x; tz = poly[1][1] - z; }
            else if (i == poly.Count - 1) { tx = x - poly[i - 1][0]; tz = z - poly[i - 1][1]; }
            else { tx = poly[i + 1][0] - poly[i - 1][0]; tz = poly[i + 1][1] - poly[i - 1][1]; }
            double tl = Math.Sqrt(tx * tx + tz * tz); if (tl < 1e-6) continue;
            tx /= tl; tz /= tl; double rx = -tz, rz = tx;
            double lx = x - rx * hw, lz = z - rz * hw, rrx = x + rx * hw, rrz = z + rz * hw;
            double yc = ter.SampleY(x, z, 50.0);
            double yl = ter.SampleY(lx, lz, yc) + yLift, yr = ter.SampleY(rrx, rrz, yc) + yLift;
            double[] cL = { lx, yl, lz }, cR = { rrx, yr, rrz };
            if (pL != null) {
                double segL = Math.Sqrt((x - poly[i - 1][0]) * (x - poly[i - 1][0]) + (z - poly[i - 1][1]) * (z - poly[i - 1][1]));
                roadM.AddQuad(pL, pR, cR, cL, 0, vAcc / uvLen, 1, (vAcc + segL) / uvLen, false);
                vAcc += segL;
            }
            pL = cL; pR = cR;
        }
    }

    static void AddTiltedTrunk(MeshAcc m, double x0, double y0, double z0, double x1, double y1, double z1, double rBot, double rTop, int segs) {
        int baseV = m.VCount;
        for (int s = 0; s <= segs; s++) {
            double a = 2.0 * Math.PI * s / segs, cs = Math.Cos(a), sn = Math.Sin(a);
            double u = (double)s / segs;
            m.AddVert(x0 + cs * rBot, y0, z0 + sn * rBot, cs, 0, sn, u, 0);
            m.AddVert(x1 + cs * rTop, y1, z1 + sn * rTop, cs, 0, sn, u, 2.2);
        }
        for (int s = 0; s < segs; s++) {
            int b0 = baseV + s * 2, t0 = b0 + 1, b1 = baseV + (s + 1) * 2, t1 = b1 + 1;
            m.AddTri(b0, b1, t1); m.AddTri(b0, t1, t0);
        }
    }

    static void AddTree3D(TerrainSampler ter, ChunkedMesh canopyM, ChunkedMesh trunkM, double x, double z, double height, double radius, double rotRad, bool tallTrunk, double leanX = 0, double leanZ = 0) {
        if (BuildPolish.IsNearSideRoad(x, z, 3.8)) return;
        double y0 = ter.SampleY(x, z, 40.0) - 0.28;
        double trR = Math.Max(0.14, radius * 0.062);
        double trTopF = tallTrunk ? 0.36 : 0.28;
        AddTiltedTrunk(trunkM.Cur(60), x, y0, z, x + leanX * trTopF, y0 + height * trTopF, z + leanZ * trTopF, trR * 1.18, trR * 0.72, 7);
        var cm = canopyM.Cur(48); int sv = cm.VCount;
        for (int k = 0; k < 3; k++) {
            double a = rotRad + k * Math.PI / 3.0;
            double dx = Math.Cos(a) * radius, dz = Math.Sin(a) * radius;
            cm.AddQuad(
                new double[] { x - dx, y0, z - dz },
                new double[] { x + dx, y0, z + dz },
                new double[] { x + dx + leanX, y0 + height, z + dz + leanZ },
                new double[] { x - dx + leanX, y0 + height, z - dz + leanZ },
                0, 0, 1, 1, true);
        }
        PbrTexKit.ApplySphericalNormals(cm, sv, x + leanX * 0.45, y0 + height * 0.45, z + leanZ * 0.45, height * 0.42);
    }

    static void AddCypress3D(TerrainSampler ter, ChunkedMesh cypM, double x, double z, double height, double radius, double rotRad) {
        if (BuildPolish.IsNearSideRoad(x, z, 3.4)) return;
        double y0 = ter.SampleY(x, z, 40.0) - 0.22;
        var cm = cypM.Cur(32); int sv = cm.VCount;
        for (int k = 0; k < 3; k++) {
            double a = rotRad + k * Math.PI / 3.0;
            double dx = Math.Cos(a) * radius, dz = Math.Sin(a) * radius;
            cm.AddQuad(new double[] { x - dx, y0, z - dz }, new double[] { x + dx, y0, z + dz }, new double[] { x + dx, y0 + height, z + dz }, new double[] { x - dx, y0 + height, z - dz }, 0, 0, 1, 1, true);
        }
        PbrTexKit.ApplySphericalNormals(cm, sv, x, y0 + height * 0.40, z, height * 0.35);
    }

    static void CloseHedgeCap(ChunkedMesh solidM, double[][] sec, bool flip) {
        var sm = solidM.Cur(12);
        int i0 = sm.AddVert(sec[0][0], sec[0][1], sec[0][2], 0, 0.5, 0, 0.0, 0.0);
        int i1 = sm.AddVert(sec[1][0], sec[1][1], sec[1][2], 0, 0.5, 0, 0.08, 0.8);
        int i2 = sm.AddVert(sec[2][0], sec[2][1], sec[2][2], 0, 0.9, 0, 0.5, 1.0);
        int i3 = sm.AddVert(sec[3][0], sec[3][1], sec[3][2], 0, 0.5, 0, 0.92, 0.8);
        int i4 = sm.AddVert(sec[4][0], sec[4][1], sec[4][2], 0, 0.5, 0, 1.0, 0.0);
        if (flip) { sm.AddTri(i0, i2, i1); sm.AddTri(i0, i3, i2); sm.AddTri(i0, i4, i3); }
        else { sm.AddTri(i0, i1, i2); sm.AddTri(i0, i2, i3); sm.AddTri(i0, i3, i4); }
    }

    static void AddTrimmedHedge(TerrainSampler ter, ChunkedMesh solidM, ChunkedMesh crestM, double d0, double d1, double latRight, double height, double thickness, double stepM, double yOffset) {
        double[][] prev = null; double vAcc = 0; double ht = thickness * 0.5;
        for (double d = d0; d <= d1 + 0.1; d += stepM) {
            double dc = Math.Min(d, d1);
            double x, z, y, fx, fz, rx, rz; RoadPose(dc, out x, out z, out y, out fx, out fz, out rx, out rz);
            double hx = x + rx * latRight, hz = z + rz * latRight;
            if (BuildPolish.IsNearSideRoad(hx, hz, 3.0)) {
                if (prev != null) { CloseHedgeCap(solidM, prev, true); prev = null; }
                continue;
            }
            double yg = ter.SampleY(hx, hz, y) - 0.16 + yOffset;
            double[][] cur = new double[][] {
                new double[] { hx - rx * ht,        yg,                 hz - rz * ht },
                new double[] { hx - rx * ht * 0.92, yg + height * 0.80, hz - rz * ht * 0.92 },
                new double[] { hx,                  yg + height,        hz },
                new double[] { hx + rx * ht * 0.92, yg + height * 0.80, hz + rz * ht * 0.92 },
                new double[] { hx + rx * ht,        yg,                 hz + rz * ht }
            };
            if (prev == null) {
                CloseHedgeCap(solidM, cur, false);
            } else {
                var sm = solidM.Cur(40);
                double u0 = vAcc / 3.0, u1 = (vAcc + stepM) / 3.0;
                sm.AddQuad(prev[0], cur[0], cur[1], prev[1], u0, 0.0, u1, 0.85, false);
                sm.AddQuad(prev[1], cur[1], cur[2], prev[2], u0, 0.15, u1, 0.65, false);
                sm.AddQuad(prev[2], cur[2], cur[3], prev[3], u0, 0.15, u1, 0.65, false);
                sm.AddQuad(prev[3], cur[3], cur[4], prev[4], u0, 0.0, u1, 0.85, false);
                var cm = crestM.Cur(16); int sv = cm.VCount;
                double[] c0 = { prev[2][0], prev[2][1] - height * 0.42, prev[2][2] };
                double[] c1 = { cur[2][0],  cur[2][1]  - height * 0.42, cur[2][2] };
                double[] t1 = { cur[2][0],  cur[2][1]  + height * 0.20, cur[2][2] };
                double[] t0 = { prev[2][0], prev[2][1] + height * 0.20, prev[2][2] };
                cm.AddQuad(c0, c1, t1, t0, u0, 0.0, u1, 0.42, true);
                PbrTexKit.ApplySphericalNormals(cm, sv, hx, yg + height * 0.5, hz, 2.5);
                vAcc += stepM;
            }
            prev = cur;
        }
        if (prev != null) CloseHedgeCap(solidM, prev, true);
    }

    static void AddWildBushBelt(TerrainSampler ter, ChunkedMesh bushM, ChunkedMesh altShrubM, Random rnd, double d0, double d1, double latRight, double minH, double maxH, double spacing) {
        double sign = latRight >= 0 ? 1.0 : -1.0;
        for (double d = d0; d <= d1; d += spacing * (0.68 + rnd.NextDouble() * 0.52)) {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double h = minH + rnd.NextDouble() * (maxH - minH);
            if (h > 2.35) h = 1.65 + rnd.NextDouble() * 0.65;
            double r = 1.30 + rnd.NextDouble() * 1.10;
            double minLat = BuildPolish.MainRoadHalfWidthAt(d) + 1.05 + r * 0.55;
            double absLat = Math.Max(minLat, Math.Abs(latRight) + (rnd.NextDouble() - 0.35) * 1.0);
            double bx = x + rx * sign * absLat, bz = z + rz * sign * absLat;
            if (BuildPolish.IsNearSideRoad(bx, bz, 3.0)) continue;
            double y0 = ter.SampleY(bx, bz, y) - 0.22;
            var bm = (rnd.NextDouble() < 0.80 ? bushM : altShrubM).Cur(48); int sv = bm.VCount;
            double rot0 = rnd.NextDouble() * Math.PI;
            double topH = rnd.NextDouble() < 0.80 ? h : h * 1.15;
            for (int k = 0; k < 3; k++) {
                double a = rot0 + k * Math.PI / 3.0;
                double dx = Math.Cos(a) * r, dz = Math.Sin(a) * r;
                bm.AddQuad(new double[] { bx - dx, y0, bz - dz }, new double[] { bx + dx, y0, bz + dz }, new double[] { bx + dx, y0 + topH, bz + dz }, new double[] { bx - dx, y0 + topH, bz - dz }, 0, 0, 1, 1, true);
            }
            PbrTexKit.ApplySphericalNormals(bm, sv, bx, y0 + topH * 0.55, bz, topH * 0.45);
        }
    }

    // REAL 3D ARCHED WHITE TRANSLUCENT POLY-TUNNEL GREENHOUSE (Serra Vivaio K Floricoltura!) with 9-point road safety check!
    static void AddGreenhouse3D(TerrainSampler ter, ChunkedMesh polyM, ChunkedMesh steelM, ChunkedMesh darkM, double cx, double cz, double len, double wid, double hArch, double yaw) {
        double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, ly, cz - lx * sn + lz * cs };
        double hx = len * 0.5, hz = wid * 0.5;
        // 9-point footprint check: center + 4 corners + 4 edge midpoints MUST stay clear of ALL roads!
        double[][] chk = {
            new double[] { 0, 0 },
            new double[] { -hx, -hz }, new double[] { hx, -hz }, new double[] { hx, hz }, new double[] { -hx, hz },
            new double[] { 0, -hz }, new double[] { 0, hz }, new double[] { -hx, 0 }, new double[] { hx, 0 }
        };
        foreach (var cp in chk) {
            var wp = L(cp[0], 0, cp[1]);
            double ad, ry, rx, rz;
            double d = BuildPolish.NearestCCW(wp[0], wp[2], out ad, out ry, out rx, out rz);
            if (ad < BuildPolish.MainRoadHalfWidthAt(d) + 2.4 || BuildPolish.IsNearSideRoad(wp[0], wp[2], 2.2)) return;
        }
        double yg = ter.SampleY(cx, cz, 78.0) - 0.25;
        L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, yg + ly, cz - lx * sn + lz * cs };
        int arcSegs = 8;
        // Curved cylindrical poly-tunnel vault (8 smooth arch segments along local Z!)
        var pm = polyM.Cur(arcSegs * 8 + 32);
        for (int s = 0; s < arcSegs; s++) {
            double a0 = Math.PI * s / arcSegs, a1 = Math.PI * (s + 1) / arcSegs;
            double z0 = -Math.Cos(a0) * hz, y0 = Math.Sin(a0) * hArch;
            double z1 = -Math.Cos(a1) * hz, y1 = Math.Sin(a1) * hArch;
            pm.AddQuad(L(-hx, y0, z0), L(+hx, y0, z0), L(+hx, y1, z1), L(-hx, y1, z1), 0, (double)s / arcSegs, len / 4.5, (double)(s + 1) / arcSegs, true);
        }
        // Dark interior recessed end panels (shows realistic shaded greenhouse interior!)
        var dm = darkM.Cur(arcSegs * 8);
        for (int s = 0; s < arcSegs; s++) {
            double a0 = Math.PI * s / arcSegs, a1 = Math.PI * (s + 1) / arcSegs;
            double z0 = -Math.Cos(a0) * hz * 0.94, y0 = Math.Sin(a0) * hArch * 0.94;
            double z1 = -Math.Cos(a1) * hz * 0.94, y1 = Math.Sin(a1) * hArch * 0.94;
            foreach (double endX in new double[] { -hx + 0.35, +hx - 0.35 }) {
                var pC = L(endX, 0.1, 0); var p0 = L(endX, y0, z0); var p1 = L(endX, y1, z1);
                int iC = dm.AddVert(pC[0], pC[1], pC[2], 0, 1, 0, 0.5, 0.5);
                int i0 = dm.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
                int i1 = dm.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 1, 0);
                dm.AddTri(iC, i0, i1); dm.AddTri(iC, i1, i0);
            }
        }
        // Galvanized front & back steel door framing posts
        foreach (double endX in new double[] { -hx, +hx }) {
            var pL = L(endX, 0, -hz * 0.35); var pR = L(endX, 0, +hz * 0.35);
            steelM.Cur(48).AddBoxClean(pL[0], pL[1], pL[2], 0.10, hArch * 0.92, 0.10, yaw, 1, true, false);
            steelM.Cur(48).AddBoxClean(pR[0], pR[1], pR[2], 0.10, hArch * 0.92, 0.10, yaw, 1, true, false);
        }
    }

    // Wooden rural roadside fence (posts + 2 rails — observed at 017s & 027s-031s!)
    static void AddWoodenFence(TerrainSampler ter, ChunkedMesh woodM, double d0, double d1, double latRight, double stepM) {
        double[] prevTop = null, prevMid = null;
        for (double d = d0; d <= d1 + 0.1; d += stepM) {
            double dc = Math.Min(d, d1);
            double x, z, y, fx, fz, rx, rz; RoadPose(dc, out x, out z, out y, out fx, out fz, out rx, out rz);
            double px = x + rx * latRight, pz = z + rz * latRight;
            if (BuildPolish.IsNearSideRoad(px, pz, 3.0)) { prevTop = null; prevMid = null; continue; }
            double yg = ter.SampleY(px, pz, y);
            woodM.Cur(24).AddBoxClean(px, yg - 0.25, pz, 0.10, 1.35, 0.10, 0, 1, true, false);
            double[] curTop = { px, yg + 0.95, pz }, curMid = { px, yg + 0.55, pz };
            if (prevTop != null) {
                double mx = (prevTop[0] + curTop[0]) * 0.5, mz = (prevTop[2] + curTop[2]) * 0.5;
                double segL = Math.Sqrt((curTop[0] - prevTop[0]) * (curTop[0] - prevTop[0]) + (curTop[2] - prevTop[2]) * (curTop[2] - prevTop[2]));
                double yaw = Math.Atan2(-(curTop[2] - prevTop[2]), curTop[0] - prevTop[0]);
                woodM.Cur(48).AddBoxClean(mx, (prevTop[1] + curTop[1]) * 0.5, mz, segL, 0.06, 0.05, yaw, 1, true, true);
                woodM.Cur(48).AddBoxClean(mx, (prevMid[1] + curMid[1]) * 0.5, mz, segL, 0.06, 0.05, yaw, 1, true, true);
            }
            prevTop = curTop; prevMid = curMid;
        }
    }

    // Standalone detailed 3D rural farmhouse (replaces rough OSM boxes along Str. San Pietro & Str. Zerbi!)
    static void AddStandaloneFarmhouse(TerrainSampler ter, ChunkedMesh wallM, ChunkedMesh roofM, ChunkedMesh stoneM, ChunkedMesh shutM, ChunkedMesh glassM, ChunkedMesh woodM, double cx, double cz, double len, double wid, double hWall, double hRidge, double yaw) {
        double yg = ter.SampleY(cx, cz, 78.0);
        double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, yg + ly, cz - lx * sn + lz * cs };
        double hx = len / 2, hz = wid / 2;
        stoneM.Cur(32).AddBoxClean(cx, yg - 2.2, cz, len + 0.28, 2.85, wid + 0.28, yaw, 2.5, true, false);
        wallM.Cur(32).AddBoxClean(cx, yg + 0.55, cz, len, hWall - 0.55, wid, yaw, 4.2, false, false);
        Action<double[], double[], double[]> tri = (p0, p1, p2) => {
            var wm = wallM.Cur(4);
            int a = wm.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
            int b = wm.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 2, 0);
            int c = wm.AddVert(p2[0], p2[1], p2[2], 0, 1, 0, 1, 0.7);
            wm.AddTri(a, b, c);
        };
        tri(L(hx, hWall, hz), L(hx, hWall, -hz), L(hx, hRidge, 0));
        tri(L(-hx, hWall, -hz), L(-hx, hWall, hz), L(-hx, hRidge, 0));
        int winCols = Math.Max(3, (int)Math.Round(len / 3.5));
        for (int fl = 0; fl < 2; fl++) {
            double wy = 1.4 + fl * 2.5; if (wy + 1.25 > hWall) continue;
            for (int c = 0; c < winCols; c++) {
                double lx = -hx + len * (c + 0.5) / winCols;
                foreach (int side in new int[] { -1, +1 }) {
                    var gp = L(lx, wy, side * (hz + 0.05)); glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 0.96, 1.25, 0.08, yaw, 1.0, false, false);
                    var sp = L(lx, wy - 0.09, side * (hz + 0.09)); stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 1.18, 0.12, 0.22, yaw, 1.2, true, true);
                    var shL = L(lx - 0.68, wy, side * (hz + 0.07)); var shR = L(lx + 0.68, wy, side * (hz + 0.07));
                    shutM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.40, 1.26, 0.08, yaw, 1.4, true, false);
                    shutM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.40, 1.26, 0.08, yaw, 1.4, true, false);
                }
            }
        }
        double oh = 0.58, rTh = 0.18, eY = hWall - oh * (hRidge - hWall) / hz;
        var rm = roofM.Cur(48);
        rm.AddQuad(L(-hx - oh, eY + rTh, hz + oh), L(hx + oh, eY + rTh, hz + oh), L(hx + oh, hRidge + rTh, 0), L(-hx - oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        rm.AddQuad(L(hx + oh, eY + rTh, -hz - oh), L(-hx - oh, eY + rTh, -hz - oh), L(-hx - oh, hRidge + rTh, 0), L(hx + oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        // Entrance door + stone surround + corner downspouts + wooden under-roof soffits + brick chimney!
        {
            var df = L(0, 0.0, hz + 0.06);
            stoneM.Cur(24).AddBoxClean(df[0], df[1], df[2], 1.48, 2.40, 0.14, yaw, 1.5, true, false);
            woodM.Cur(24).AddBoxClean(df[0], df[1] + 0.06, df[2], 1.15, 2.25, 0.18, yaw, 1.6, true, false);
            foreach (double cxOff in new double[] { -hx + 0.08, hx - 0.08 }) {
                var dsp = L(cxOff, 0.0, hz + 0.08);
                glassM.Cur(24).AddBoxClean(dsp[0], dsp[1], dsp[2], 0.08, hWall, 0.08, yaw, 1.0, false, false);
            }
        }
        woodM.Cur(16).AddQuad(L(hx + oh, eY, hz + oh), L(-hx - oh, eY, hz + oh), L(-hx - oh, hRidge, 0), L(hx + oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        woodM.Cur(16).AddQuad(L(-hx - oh, eY, -hz - oh), L(hx + oh, eY, -hz - oh), L(hx + oh, hRidge, 0), L(-hx - oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        var rc = L(0, hRidge + rTh - 0.04, 0); roofM.Cur(24).AddBoxClean(rc[0], rc[1], rc[2], len + 2 * oh, 0.18, 0.26, yaw, 1.5, true, false);
        var chP = L(hx * 0.4, hRidge - 0.3, hz * 0.2); wallM.Cur(24).AddBoxClean(chP[0], chP[1], chP[2], 0.65, 1.5, 0.65, yaw, 2, true, false);
    }

    static void AddRoadWall(TerrainSampler ter, ChunkedMesh wallM, double d0, double d1, double latRight, double height, double thickness, double stepM, ChunkedMesh capM = null) {
        for (double d = d0; d < d1 - 0.5; d += stepM) {
            double dc1 = Math.Min(d + stepM, d1);
            double x0, z0, y0, fx0, fz0, rx0, rz0; RoadPose(d, out x0, out z0, out y0, out fx0, out fz0, out rx0, out rz0);
            double x1, z1, y1, fx1, fz1, rx1, rz1; RoadPose(dc1, out x1, out z1, out y1, out fx1, out fz1, out rx1, out rz1);
            double wx0 = x0 + rx0 * latRight, wz0 = z0 + rz0 * latRight, wx1 = x1 + rx1 * latRight, wz1 = z1 + rz1 * latRight;
            double mx = (wx0 + wx1) / 2, mz = (wz0 + wz1) / 2;
            if (BuildPolish.IsNearSideRoad(mx, mz, 2.8)) continue;
            double wy = ter.SampleY(mx, mz, (y0 + y1) / 2);
            double segL = Math.Sqrt((wx1 - wx0) * (wx1 - wx0) + (wz1 - wz0) * (wz1 - wz0)) + 0.12;
            double yaw = Math.Atan2(-(wz1 - wz0), wx1 - wx0);
            wallM.Cur(24).AddBoxClean(mx, wy - 0.45, mz, segL, height + 0.45, thickness, yaw, 2.2, true, false);
            if (capM != null)
                capM.Cur(24).AddBoxClean(mx, wy + height - 0.02, mz, segL + 0.04, 0.10, thickness + 0.12, yaw, 2.2, true, true);
        }
    }

    static void AddCornField(TerrainSampler ter, ChunkedMesh cornM, double d0, double d1, int sideSign, double startLat, double height) {
        double[] rowOffs = { 0.0, 1.45, 3.2, 5.4, 8.4 };
        double step = 4.2;
        for (int ri = 0; ri < rowOffs.Length; ri++) {
            double ro = rowOffs[ri];
            double[] prevB = null, prevT = null; double uAcc = ri * 1.19;
            for (double d = d0; d <= d1 + 0.1; d += step) {
                double dc = Math.Min(d, d1);
                double x, z, y, fx, fz, rx, rz; RoadPose(dc, out x, out z, out y, out fx, out fz, out rx, out rz);
                double wob = Math.Sin(dc * 0.29 + ri * 2.1) * 0.32;
                double lat = sideSign * (startLat + ro + wob);
                double px = x + rx * lat, pz = z + rz * lat;
                if (BuildPolish.IsNearSideRoad(px, pz, 3.4)) { prevB = null; prevT = null; continue; }
                double yg = ter.SampleY(px, pz, y) - 0.14;
                double hVar = height + Math.Sin(dc * 0.21 + ri * 1.7) * 0.28;
                double topLean = Math.Cos(dc * 0.23 + ri * 1.3) * 0.18;
                double[] curB = { px, yg, pz }, curT = { px + rx * topLean, yg + hVar, pz + rz * topLean };
                if (prevB != null) {
                    var cm = cornM.Cur(16); int sv = cm.VCount;
                    cm.AddQuad(prevB, curB, curT, prevT, uAcc / 3.4, 0, (uAcc + step) / 3.4, 1, true);
                    for (int v = sv; v < cm.VCount; v++) { cm.V[v * 11 + 3] = 0f; cm.V[v * 11 + 4] = 0.92f; cm.V[v * 11 + 5] = 0.38f; }
                    uAcc += step;
                }
                prevB = curB; prevT = curT;
            }
        }
    }

    static void AddVineyard(TerrainSampler ter, ChunkedMesh vineM, ChunkedMesh postM, double d0, double d1, int sideSign, double startLat, int rowCount, double rowSpacing) {
        double rowLen = rowCount * rowSpacing;
        for (double d = d0; d <= d1; d += 3.2) {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double[] prevB = null, prevT = null; double uAcc = 0; int segs = 5; double segL = rowLen / segs;
            for (int s = 0; s <= segs; s++) {
                double lat = sideSign * (startLat + s * segL);
                double px = x + rx * lat, pz = z + rz * lat;
                if (BuildPolish.IsNearSideRoad(px, pz, 3.4)) { prevB = null; prevT = null; continue; }
                double yg = ter.SampleY(px, pz, y) - 0.10;
                double[] curB = { px, yg, pz }, curT = { px, yg + 2.05, pz };
                if (prevB != null) {
                    var vm = vineM.Cur(8); int sv = vm.VCount;
                    vm.AddQuad(prevB, curB, curT, prevT, uAcc / 3.8, 0, (uAcc + segL) / 3.8, 1, true);
                    for (int v = sv; v < vm.VCount; v++) { vm.V[v * 11 + 3] = 0.15f; vm.V[v * 11 + 4] = 0.94f; vm.V[v * 11 + 5] = 0.30f; }
                    uAcc += segL;
                    if (s == segs) postM.Cur(24).AddBoxClean(px, yg - 0.2, pz, 0.10, 2.15, 0.10, 0, 1, true, false);
                } else {
                    if (s == 0) postM.Cur(24).AddBoxClean(px, yg - 0.2, pz, 0.10, 2.15, 0.10, 0, 1, true, false);
                }
                prevB = curB; prevT = curT;
            }
        }
    }

    static void AddRealGltfPowerLine(TerrainSampler ter, GltfMeshData gltfPole, GltfMeshData gltfIns, ChunkedMesh poleM, ChunkedMesh insM, ChunkedMesh wireM, List<double[]> polePts, double poleH, int wireCount) {
        var tops = new List<double[]>();
        for (int i = 0; i < polePts.Count; i++) {
            double x = polePts[i][0], z = polePts[i][1], yg = ter.SampleY(x, z, 40.0);
            double yaw = 0;
            if (i + 1 < polePts.Count) yaw = Math.Atan2(-(polePts[i + 1][1] - z), polePts[i + 1][0] - x);
            else if (i > 0) yaw = Math.Atan2(-(z - polePts[i - 1][1]), x - polePts[i - 1][0]);
            GltfLoader.AddInstance(poleM.Cur(gltfPole.VCount + 16), gltfPole, x, yg - 0.35, z, poleH + 0.35, yaw);
            GltfLoader.AddInstance(insM.Cur(gltfIns.VCount + 16), gltfIns, x, yg + poleH - 0.45, z, 0.42, yaw + Math.PI / 2);
            tops.Add(new double[] { x, yg + poleH - 0.24, z });
        }
        for (int i = 0; i + 1 < tops.Count; i++) {
            var a = tops[i]; var b = tops[i + 1];
            double dx = b[0] - a[0], dz = b[2] - a[2], dist = Math.Sqrt(dx * dx + dz * dz);
            double sag = Math.Min(1.4, dist * 0.022); int segs = 6;
            for (int w = 0; w < wireCount; w++) {
                double wOff = (w - (wireCount - 1) * 0.5) * 0.36;
                double nx = -dz / Math.Max(1, dist) * wOff, nz = dx / Math.Max(1, dist) * wOff;
                for (int s = 0; s < segs; s++) {
                    double t0 = (double)s / segs, t1 = (double)(s + 1) / segs;
                    double y0 = a[1] * (1 - t0) + b[1] * t0 - sag * 4 * t0 * (1 - t0);
                    double y1 = a[1] * (1 - t1) + b[1] * t1 - sag * 4 * t1 * (1 - t1);
                    double x0 = a[0] + dx * t0 + nx, z0 = a[2] + dz * t0 + nz;
                    double x1 = a[0] + dx * t1 + nx, z1 = a[2] + dz * t1 + nz;
                    wireM.Cur(8).AddQuad(new double[] { x0, y0 - 0.03, z0 }, new double[] { x1, y1 - 0.03, z1 }, new double[] { x1, y1 + 0.03, z1 }, new double[] { x0, y0 + 0.03, z0 }, 0, 0, 1, 1, true);
                }
            }
        }
    }

    static void AddHighVoltagePylon(TerrainSampler ter, ChunkedMesh steelM, ChunkedMesh wireM, double cx, double cz, double yawRad, double height, double wireSpanX, double wireSpanZ) {
        double yg = ter.SampleY(cx, cz, 40.0) - 0.5;
        double cs = Math.Cos(yawRad), sn = Math.Sin(yawRad);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, yg + ly, cz - lx * sn + lz * cs };
        Action<double[], double[], double> Strut = (p0, p1, th) => {
            double dx = p1[0] - p0[0], dy = p1[1] - p0[1], dz = p1[2] - p0[2];
            if (dx * dx + dy * dy + dz * dz < 0.002) return;
            double px = -dz, pz = dx; double pl = Math.Sqrt(px * px + pz * pz);
            if (pl < 1e-4) { px = 1; pz = 0; } else { px /= pl; pz /= pl; }
            double h = th * 0.5;
            steelM.Cur(16).AddQuad(new double[] { p0[0] - px * h, p0[1], p0[2] - pz * h }, new double[] { p0[0] + px * h, p0[1], p0[2] + pz * h }, new double[] { p1[0] + px * h, p1[1], p1[2] + pz * h }, new double[] { p1[0] - px * h, p1[1], p1[2] - pz * h }, 0, 0, 1, 1, true);
            steelM.Cur(16).AddQuad(new double[] { p0[0], p0[1] - h, p0[2] }, new double[] { p0[0], p0[1] + h, p0[2] }, new double[] { p1[0], p1[1] + h, p1[2] }, new double[] { p1[0], p1[1] - h, p1[2] }, 0, 0, 1, 1, true);
        };
        double[] hs = { 0, height * 0.25, height * 0.50, height * 0.72, height * 0.90, height };
        double[] ws = { 2.6, 1.85, 1.25, 0.85, 0.55, 0.15 };
        for (int t = 0; t < hs.Length - 1; t++) {
            double[][] b = { L(-ws[t], hs[t], -ws[t]), L(ws[t], hs[t], -ws[t]), L(ws[t], hs[t], ws[t]), L(-ws[t], hs[t], ws[t]) };
            double[][] u = { L(-ws[t + 1], hs[t + 1], -ws[t + 1]), L(ws[t + 1], hs[t + 1], -ws[t + 1]), L(ws[t + 1], hs[t + 1], ws[t + 1]), L(-ws[t + 1], hs[t + 1], ws[t + 1]) };
            for (int c = 0; c < 4; c++) { int c2 = (c + 1) % 4; Strut(b[c], u[c], 0.22); Strut(u[c], u[c2], 0.15); Strut(b[c], u[c2], 0.13); Strut(b[c2], u[c], 0.13); }
        }
        double[] armH = { height * 0.68, height * 0.86 }; double[] armW = { 4.8, 3.8 };
        for (int ai = 0; ai < 2; ai++) {
            double ah = armH[ai], aw = armW[ai];
            var tipL = L(-aw, ah, 0); var tipR = L(aw, ah, 0);
            Strut(L(-0.8, ah - 0.8, 0), tipL, 0.16); Strut(L(-0.6, ah + 0.9, 0), tipL, 0.14);
            Strut(L(0.8, ah - 0.8, 0), tipR, 0.16);  Strut(L(0.6, ah + 0.9, 0), tipR, 0.14);
            foreach (var tip in new double[][] { tipL, tipR }) foreach (double dir in new double[] { -1.0, 1.0 }) {
                double ex = tip[0] + wireSpanX * dir, ez = tip[2] + wireSpanZ * dir;
                for (int s = 0; s < 6; s++) {
                    double t0 = s / 6.0, t1 = (s + 1) / 6.0;
                    double x0 = tip[0] + (ex - tip[0]) * t0, z0 = tip[2] + (ez - tip[2]) * t0, x1 = tip[0] + (ex - tip[0]) * t1, z1 = tip[2] + (ez - tip[2]) * t1;
                    double y0 = tip[1] - 3.2 * 4 * t0 * (1 - t0), y1 = tip[1] - 3.2 * 4 * t1 * (1 - t1);
                    wireM.Cur(8).AddQuad(new double[] { x0, y0 - 0.055, z0 }, new double[] { x1, y1 - 0.055, z1 }, new double[] { x1, y1 + 0.055, z1 }, new double[] { x0, y0 + 0.055, z0 }, 0, 0, 1, 1, true);
                }
            }
        }
    }

    // ==================== AUTHENTIC OLD LOMBARDY / GARDA CASCINA BUILDER (WITH OPEN 3D GARAGES, RUSTY BARN DOORS, HAYLOFTS!) ====================
    // Placed along road at distance dCenter, sideSign (-1 = left, +1 = right), frontWallLat (strictly >= 3.6m so car ALWAYS passes cleanly!)
    static void AddRoadsideCascina(
        TerrainSampler ter, ChunkedMesh wallM, ChunkedMesh roofM, ChunkedMesh stoneM, ChunkedMesh shutM, ChunkedMesh glassM,
        ChunkedMesh doorM, ChunkedMesh darkIntM, ChunkedMesh woodM,
        double dCenter, int sideSign, double frontWallLat, double len, double depth, double hWall, double hRidge,
        int style /* 0=classic shuttered farmhouse, 1=Cisari red barn door, 2=Cisari OPEN 3D GARAGE barn, 3=Albera sgaruppata green garage + open timber hay shed, 4=Albera weathered grey farmhouse */)
    {
        double rx0, rz0, ry0, fx, fz, rx, rz;
        RoadPose(dCenter, out rx0, out rz0, out ry0, out fx, out fz, out rx, out rz);
        double centerLat = sideSign * (frontWallLat + depth * 0.5);
        double cx = rx0 + rx * centerLat, cz = rz0 + rz * centerLat;
        double yg = Math.Min(ry0, ter.SampleY(cx, cz, ry0));
        // Local X runs along road (fx, fz); local Z points toward road center = -sideSign * (rx, rz)
        double yaw = Math.Atan2(-fz, fx);
        double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, yg + ly, cz - lx * sn + lz * cs };
        double hx = len / 2, hz = depth / 2;
        double roadFaceZ = -sideSign * hz; // face facing the road!
        double faceOut = -sideSign;        // +1 if road is on +Z local, -1 if road is on -Z local

        if (style == 2) {
            // ICONIC CISARI OPEN 3D GARAGE / BARN BAY (hd_61.png!): hollow front opening you can literally see inside!
            double bayW = len * 0.56, bayH = 3.25;
            double sideW = (len - bayW) * 0.5;
            // Left & right front masonry piers + upper lintel wall + back & side walls + interior dark floor/walls!
            var pL = L(-hx + sideW * 0.5, -1.5, roadFaceZ - faceOut * 0.25);
            var pR = L(+hx - sideW * 0.5, -1.5, roadFaceZ - faceOut * 0.25);
            wallM.Cur(32).AddBoxClean(pL[0], pL[1], pL[2], sideW, hWall + 1.5, 0.50, yaw, 3.5, true, false);
            wallM.Cur(32).AddBoxClean(pR[0], pR[1], pR[2], sideW, hWall + 1.5, 0.50, yaw, 3.5, true, false);
            var lint = L(0, bayH, roadFaceZ - faceOut * 0.25);
            wallM.Cur(32).AddBoxClean(lint[0], lint[1], lint[2], bayW + 0.2, hWall - bayH, 0.50, yaw, 3.5, true, true);
            // Back & side walls forming real deep 3D interior room
            var bw = L(0, -1.5, -roadFaceZ + faceOut * 0.25);
            wallM.Cur(32).AddBoxClean(bw[0], bw[1], bw[2], len, hWall + 1.5, 0.50, yaw, 3.5, true, false);
            var swL = L(-hx + 0.25, -1.5, 0); var swR = L(+hx - 0.25, -1.5, 0);
            wallM.Cur(32).AddBoxClean(swL[0], swL[1], swL[2], 0.50, hWall + 1.5, depth, yaw, 3.5, true, false);
            wallM.Cur(32).AddBoxClean(swR[0], swR[1], swR[2], 0.50, hWall + 1.5, depth, yaw, 3.5, true, false);
            // Dark recessed interior ceiling + back shadow wall + open hayloft dark recess above!
            var inBack = L(0, 0, -roadFaceZ + faceOut * 0.65);
            darkIntM.Cur(24).AddBoxClean(inBack[0], inBack[1], inBack[2], len - 1.2, bayH + 0.2, 0.15, yaw, 2.0, false, false);
            var inCeil = L(0, bayH - 0.05, 0);
            darkIntM.Cur(24).AddBoxClean(inCeil[0], inCeil[1], inCeil[2], len - 0.8, 0.18, depth - 0.8, yaw, 2.0, true, true);
            var hayLoft = L(-0.8, bayH + 0.35, roadFaceZ + faceOut * 0.04);
            darkIntM.Cur(24).AddBoxClean(hayLoft[0], hayLoft[1], hayLoft[2], 2.2, 1.9, 0.12, yaw, 1.0, false, false);
            // Swung-open weathered iron/wood barn gate on left side of open bay (hd_61.png!)
            var gate = L(-bayW * 0.5 - 0.85, 0.0, roadFaceZ + faceOut * 0.18);
            woodM.Cur(24).AddBoxClean(gate[0], gate[1], gate[2], 2.0, 2.95, 0.10, yaw, 1.5, true, false);
            // Small shuttered brick window on pier
            var win = L(-hx + sideW * 0.5, 1.85, roadFaceZ + faceOut * 0.05);
            glassM.Cur(24).AddBoxClean(win[0], win[1], win[2], 0.95, 0.95, 0.10, yaw, 1.0, false, false);
        } else {
            // Solid masonry body + stone plinth
            stoneM.Cur(32).AddBoxClean(cx, yg - 2.2, cz, len + 0.22, 2.75, depth + 0.22, yaw, 2.5, true, false);
            wallM.Cur(32).AddBoxClean(cx, yg + 0.45, cz, len, hWall - 0.45, depth, yaw, 4.0, false, false);

            if (style == 1) {
                // CISARI 17 STR. ZERBI: HUGE weathered rusty-red iron double barn door right at road level + dark wooden hayloft door above!
                var rd = L(0, 0.0, roadFaceZ + faceOut * 0.06);
                doorM.Cur(24).AddBoxClean(rd[0], rd[1], rd[2], Math.Min(len - 2.2, 6.2), 3.35, 0.12, yaw, 6.2, true, false);
                var hl = L(0.4, 4.0, roadFaceZ + faceOut * 0.06);
                woodM.Cur(24).AddBoxClean(hl[0], hl[1], hl[2], 2.0, 1.85, 0.10, yaw, 2.0, true, false);
            } else if (style == 3) {
                // ALBERA 14 STR. ZERBI (hd_88.png!): Green double wooden garage door + barred window + upper green hayloft door + OPEN TIMBER HAY SHED on side!
                var gd = L(len * 0.12, 0.0, roadFaceZ + faceOut * 0.06);
                doorM.Cur(24).AddBoxClean(gd[0], gd[1], gd[2], 2.5, 2.55, 0.12, yaw, 2.5, true, false);
                var uw = L(len * 0.12, 3.25, roadFaceZ + faceOut * 0.06);
                shutM.Cur(24).AddBoxClean(uw[0], uw[1], uw[2], 1.15, 1.75, 0.10, yaw, 1.5, true, false);
                var bw1 = L(-len * 0.24, 1.0, roadFaceZ + faceOut * 0.05);
                glassM.Cur(24).AddBoxClean(bw1[0], bw1[1], bw1[2], 1.35, 1.25, 0.10, yaw, 1.0, false, false);
                var bw2 = L(-len * 0.24, 3.55, roadFaceZ + faceOut * 0.05);
                glassM.Cur(24).AddBoxClean(bw2[0], bw2[1], bw2[2], 1.20, 1.25, 0.10, yaw, 1.0, false, false);
                // Attached OPEN TIMBER-FRAME HAYLOFT SHED extending along +X!
                double shLen = 7.5;
                var shBase = L(hx + shLen * 0.5, -1.5, 0);
                wallM.Cur(24).AddBoxClean(shBase[0], shBase[1], shBase[2], shLen, 3.8, depth * 0.85, yaw, 4.0, true, false);
                // Timber corner posts & open dark upper hay bay!
                var shDark = L(hx + shLen * 0.5, 2.3, 0);
                darkIntM.Cur(24).AddBoxClean(shDark[0], shDark[1], shDark[2], shLen - 0.6, 2.2, depth * 0.72, yaw, 2.0, false, false);
                foreach (double px in new double[] { hx + 0.3, hx + shLen * 0.5, hx + shLen - 0.3 }) {
                    var post = L(px, 2.1, roadFaceZ * 0.85);
                    woodM.Cur(24).AddBoxClean(post[0], post[1], post[2], 0.24, 2.55, 0.24, yaw, 1.5, true, false);
                }
                // Shed roof
                var srP = L(hx + shLen * 0.5, 4.65, 0);
                roofM.Cur(24).AddBoxClean(srP[0], srP[1], srP[2], shLen + 0.8, 0.22, depth * 0.98, yaw, 2.5, true, true);
            } else {
                // Classic Cisari 18 / Albera 9 weathered 2-story farmhouse with 3D shuttered windows & attic vents!
                int winCols = Math.Max(3, (int)Math.Round(len / 3.6));
                for (int fl = 0; fl < 2; fl++) {
                    double wy = 1.35 + fl * 2.55;
                    if (wy + 1.25 > hWall) continue;
                    for (int c = 0; c < winCols; c++) {
                        double lx = -hx + len * (c + 0.5) / winCols;
                        var gp = L(lx, wy, roadFaceZ + faceOut * 0.05);
                        glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 0.96, 1.25, 0.08, yaw, 1.0, false, false);
                        var sp = L(lx, wy - 0.09, roadFaceZ + faceOut * 0.09);
                        stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 1.18, 0.12, 0.20, yaw, 1.2, true, true);
                        var shL = L(lx - 0.68, wy, roadFaceZ + faceOut * 0.07);
                        var shR = L(lx + 0.68, wy, roadFaceZ + faceOut * 0.07);
                        shutM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.40, 1.26, 0.08, yaw, 1.4, true, false);
                        shutM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.40, 1.26, 0.08, yaw, 1.4, true, false);
                    }
                }
            }
        }

        // Gables + Overhanging Terracotta Coppi Roof
        Action<double[], double[], double[]> tri = (p0, p1, p2) => {
            var wm = wallM.Cur(4);
            int a = wm.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
            int b = wm.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 2, 0);
            int c = wm.AddVert(p2[0], p2[1], p2[2], 0, 1, 0, 1, 0.7);
            wm.AddTri(a, b, c);
        };
        tri(L(hx, hWall, hz), L(hx, hWall, -hz), L(hx, hRidge, 0));
        tri(L(-hx, hWall, -hz), L(-hx, hWall, hz), L(-hx, hRidge, 0));
        double oh = 0.52, rTh = 0.18, eY = hWall - oh * (hRidge - hWall) / hz;
        var rm = roofM.Cur(48);
        rm.AddQuad(L(-hx - oh, eY + rTh, hz + oh), L(hx + oh, eY + rTh, hz + oh), L(hx + oh, hRidge + rTh, 0), L(-hx - oh, hRidge + rTh, 0), 0, 0, len / 2.6, depth / 2.2, true);
        rm.AddQuad(L(hx + oh, eY + rTh, -hz - oh), L(-hx - oh, eY + rTh, -hz - oh), L(-hx - oh, hRidge + rTh, 0), L(hx + oh, hRidge + rTh, 0), 0, 0, len / 2.6, depth / 2.2, true);
        var rc = L(0, hRidge + rTh - 0.04, 0);
        roofM.Cur(24).AddBoxClean(rc[0], rc[1], rc[2], len + 2 * oh, 0.18, 0.26, yaw, 1.5, true, false);
    }

    // ==================== COLLECT S2 OSM SIDE ROADS (ALSO USED BY CARVER!) ====================
    public static List<List<double[]>> GetSideRoadPolys(out List<List<double[]>> aspPolys, out List<List<double[]>> grvPolys) {
        aspPolys = new List<List<double[]>>();
        grvPolys = new List<List<double[]>>();
        // 1) Incrocio Str. San Pietro Nord (017s, d=2326m): OSM[627] + OSM[660] + OSM[621]
        aspPolys.Add(OsmLoader.Resample(OsmLoader.GetWay(627, false), 4.0, 140.0, 6.4, 5.2, 16.0));
        aspPolys.Add(OsmLoader.Resample(OsmLoader.GetWay(660, false), 4.0, 120.0, 6.0, 5.0, 14.0));
        aspPolys.Add(OsmLoader.Resample(OsmLoader.GetWay(621, false), 3.5, 45.0,  5.6, 4.6, 10.0));
        // 2) Bivio Str. San Pietro / Str. Zerbi (038s-042s, d=2820m): REAL OSM[259] sliced WESTWARDS from (-955,-838) -> (-985,-828) -> (-1200,-832) + triangle connectors OSM[345] & OSM[339]!
        var w259 = OsmLoader.GetWay(259, false);
        var spWest = new List<double[]>();
        for (int i = Math.Min(56, w259.Count - 1); i >= Math.Max(0, 44); i--) spWest.Add(w259[i]);
        if (spWest.Count >= 2) aspPolys.Add(OsmLoader.Resample(spWest, 4.0, 210.0, 7.2, 6.2, 16.0));
        // Western triangle connector leg (-985.0,-827.8 -> -975.1,-812.6) + eastern leg (-968.1,-828.5 -> -975.1,-812.6)
        aspPolys.Add(OsmLoader.Resample(new List<double[]> { new double[] { -985.0, -827.8 }, new double[] { -975.1, -812.6 }, new double[] { -968.0, -796.0 } }, 3.0, 45.0, 6.0, 5.2, 10.0));
        aspPolys.Add(OsmLoader.Resample(OsmLoader.GetWay(339, false), 3.0, 28.0, 6.2, 5.6, 8.0));
        // 3) Side gravel tracks along Second Third (ZERO duplicates of existing 4GRAVEL_FIRM_albera!)
        // Missing gravel road OSM[951] on right right before San Pietro Nord (d=2320m, 078s!)
        {
            var w951 = OsmLoader.GetWay(951, false);
            if (w951.Count >= 2) {
                var ext951 = new List<double[]>();
                ext951.Add(new double[] { -506.0, -906.0 });
                ext951.AddRange(w951);
                var pA = ext951[ext951.Count - 2]; var pB = ext951[ext951.Count - 1];
                double dx = pB[0] - pA[0], dz = pB[1] - pA[1];
                double dl = Math.Sqrt(dx * dx + dz * dz);
                if (dl > 0.5) ext951.Add(new double[] { pB[0] + dx / dl * 65.0, pB[1] + dz / dl * 65.0 });
                grvPolys.Add(OsmLoader.Resample(ext951, 3.5, 115.0, 4.4, 3.2, 12.0));
            }
        }
        // Real unused OSM[1371] on Strada Zerbi (d=3889m) + 4 authentic rural farm gravel lanes along San Pietro & Zerbi!
        {
            var w1371 = OsmLoader.GetWay(1371, false);
            if (w1371.Count >= 2) {
                double rx0, rz0, ry0, rfx, rfz, rrx, rrz;
                BuildPolish.RoadPoseAt(3889.0, out rx0, out rz0, out ry0, out rfx, out rfz, out rrx, out rrz);
                var ext1371 = new List<double[]> { new double[] { rx0, rz0 } };
                ext1371.AddRange(w1371);
                grvPolys.Add(OsmLoader.Resample(ext1371, 3.5, 75.0, 4.4, 3.2, 12.0));
            }
            double[][] farmLanes = {
                new double[] { 2150.0, +1.0, 55.0 }, // San Pietro right farm track
                new double[] { 2640.0, -1.0, 50.0 }, // San Pietro left farm lane
                new double[] { 3140.0, -1.0, 55.0 }, // Strada Zerbi left farm track
                new double[] { 3510.0, +1.0, 50.0 }  // Strada Zerbi right farm lane
            };
            foreach (var fl in farmLanes) {
                double fx0, fz0, fy0, ffx, ffz, frx, frz;
                BuildPolish.RoadPoseAt(fl[0], out fx0, out fz0, out fy0, out ffx, out ffz, out frx, out frz);
                var raw = new List<double[]> {
                    new double[] { fx0, fz0 },
                    new double[] { fx0 + frx * fl[1] * 22.0, fz0 + frz * fl[1] * 22.0 },
                    new double[] { fx0 + frx * fl[1] * fl[2] + ffx * 4.0, fz0 + frz * fl[1] * fl[2] + ffz * 4.0 }
                };
                grvPolys.Add(OsmLoader.Resample(raw, 3.5, fl[2] + 8.0, 4.4, 3.0, 10.0));
            }
        }
        foreach (int id in new int[] { 367, 624, 340, 614, 341, 518, 519, 1796, 1370, 961 }) {
            var w = OsmLoader.GetWay(id, false);
            if (w.Count >= 2) grvPolys.Add(OsmLoader.Resample(w, 4.0, 75.0, 4.4, 3.2, 12.0));
        }
        var all = new List<List<double[]>>();
        all.AddRange(aspPolys); all.AddRange(grvPolys);
        return all;
    }

    // ==================== MAIN APPEND INTO scenery_streetview.kn5 ====================
    public static void AppendTo(string projectDir, Kn5 k, Kn5Builder kb, BuildPolish.TerrainSampler terBeforeCarve, StringBuilder log) {
        string phTex = Path.Combine(projectDir, @"_assets_cc0\tex");
        string phMod = Path.Combine(projectDir, @"_assets_cc0\models");

        BuildCCW(k);
        var ter = new TerrainSampler();
        foreach (var n in k.Root.Children)
            if (n.Cls == 2 && (n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("7FIELD_") || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_") || n.Name.StartsWith("3SHOULDER_")))
                ter.AddMesh(n);

        // Reuse already-added material indices from S1/EnvS1 by name!
        Func<string, int> MatByName = (nm) => {
            for (int i = 0; i < kb.Materials.Count; i++) if (kb.Materials[i].Name == nm) return i;
            throw new Exception("Material not found: " + nm);
        };
        int matSideAsp = MatByName("MAT_SIDE_ASPHALT");
        int matSideGrv = MatByName("MAT_SIDE_GRAVEL");
        int matOak     = MatByName("MAT_ENV_TREE_OAK");
        int matPop     = MatByName("MAT_ENV_TREE_BRIGHT");
        int matPine    = MatByName("MAT_ENV_TREE_PINE");
        int matCyp     = MatByName("MAT_ENV_CYPRESS");
        int matRob     = MatByName("MAT_ENV_TREE_ROBINIA");
        int matCarp    = MatByName("MAT_ENV_TREE_CARPINO");
        int matOlivo   = MatByName("MAT_ENV_TREE_OLIVO");
        int matBush    = MatByName("MAT_ENV_BUSH_BANK");
        int matHedge   = MatByName("MAT_ENV_HEDGE");
        int matHSolid  = MatByName("MAT_ENV_HEDGE_SOLID");
        int matIsGrass = MatByName("MAT_ISLAND_GRASS");
        int matLine    = MatByName("MAT_ROAD_LINES");
        int matCorn    = MatByName("MAT_ENV_CORN");
        int matVine    = MatByName("MAT_ENV_VINE");
        int matBark    = MatByName("MAT_ENV_BARK");
        int matStoneB  = MatByName("MAT_ENV_STONE_BASE");
        int matRoof    = MatByName("MAT_ENV_HOUSE_ROOF");
        int matShut    = MatByName("MAT_ENV_SHUTTERS");
        int matGlass   = MatByName("MAT_ENV_GLASS");
        int matGPole   = MatByName("MAT_ENV_GLTF_POLE");
        int matGIns    = MatByName("MAT_ENV_GLTF_INS");
        int matGShrb   = MatByName("MAT_ENV_GLTF_SHRUB");
        int matSteel   = MatByName("MAT_ENV_STEEL");
        int matWire    = MatByName("MAT_ENV_WIRE");
        int matPole    = MatByName("MAT_SIGN_POLE");
        int matWood    = MatByName("MAT_CHIESA_WOOD");
        int matDoppiaC = MatByName("MAT_SIGN_DOPPIAC");
        int mat50      = MatByName("MAT_SIGN_50");

        // Add NEW Second Third weathered "casolare di campagna" masonry textures + S2 road signs!
        using (var brD = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "rough_plaster_brick_02_diff.jpg"), 512, 1.08, 1.04, 0.96, 6, true))
        using (var brN = PbrTexKit.LoadResized(Path.Combine(phTex, "rough_plaster_brick_02_nor.jpg"), 512, 512))
        using (var dmD = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "damaged_plaster_diff.jpg"), 512, 0.98, 0.98, 0.95, 2, true))
        using (var dmN = PbrTexKit.LoadResized(Path.Combine(phTex, "damaged_plaster_nor.jpg"), 512, 512))
        using (var wpD = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "worn_plaster_wall_diff.jpg"), 512, 1.18, 1.15, 1.08, 12, true))
        using (var wpN = PbrTexKit.LoadResized(Path.Combine(phTex, "worn_plaster_wall_nor.jpg"), 512, 512))
        using (var wwD = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "white_plaster_rough_02_diff.jpg"), 512, 0.92, 0.91, 0.88, 0, true))
        using (var wwN = PbrTexKit.LoadResized(Path.Combine(phTex, "white_plaster_rough_02_nor.jpg"), 512, 512)) {
            kb.AddTexture("s2_sgarup_brick.dds", brD, false); kb.AddTexture("s2_sgarup_brick_nm.dds", brN, false);
            kb.AddTexture("s2_sgarup_grey.dds",  dmD, false); kb.AddTexture("s2_sgarup_grey_nm.dds",  dmN, false);
            kb.AddTexture("s2_worn_plaster.dds", wpD, false); kb.AddTexture("s2_worn_plaster_nm.dds", wpN, false);
            kb.AddTexture("s2_white_wall.dds",   wwD, false); kb.AddTexture("s2_white_wall_nm.dds",   wwN, false);
        }
        kb.AddTexture("s2_rust_red_door.dds", TexRustyRedBarnDoor(), false);
        kb.AddTexture("s2_green_door.dds",    TexGreenGarageDoor(), false);
        kb.AddTexture("s2_dark_int.dds",      TexSolid(Color.FromArgb(20, 22, 20)), false);
        using (var ghD = PbrTexKit.BuildGreenhousePolyTex(512))
        using (var ghN = PbrTexKit.BuildNormalFromDiffuse(ghD, 1.8)) {
            kb.AddTexture("s2_greenhouse.dds", ghD, false);
            kb.AddTexture("s2_greenhouse_nm.dds", ghN, false);
        }

        kb.AddTexture("s2_sign_stop.dds",     SignStopOctagon(), true);
        kb.AddTexture("s2_sign_giveway.dds",  SignGiveWay(), true);
        kb.AddTexture("s2_sign_albera.dds",   SignBlueLocArrow("Loc. ALBERA"), false);
        kb.AddTexture("s2_sign_cisari.dds",   SignBlueLocArrow("Loc. CISARI"), false);
        kb.AddTexture("s2_sign_strzerbi.dds", SignWhiteStreet("Str. Zerbi"), false);
        kb.AddTexture("s2_sign_strsp.dds",    SignWhiteStreet("Str. S. Pietro"), false);
        kb.AddTexture("s2_sign_agritur.dds",  SignAgriturismo3(), false);

        int matSgarBrick = kb.AddMaterialNM("MAT_S2_SGARUP_BRICK", "s2_sgarup_brick.dds", "s2_sgarup_brick_nm.dds", 0.32f, 0.24f, 0.03f, 8f);
        int matSgarGrey  = kb.AddMaterialNM("MAT_S2_SGARUP_GREY",  "s2_sgarup_grey.dds",  "s2_sgarup_grey_nm.dds",  0.30f, 0.24f, 0.03f, 8f);
        int matWornPlast = kb.AddMaterialNM("MAT_S2_WORN_PLASTER", "s2_worn_plaster.dds", "s2_worn_plaster_nm.dds", 0.33f, 0.25f, 0.03f, 8f);
        int matRustDoor  = kb.AddMaterial("MAT_S2_RUST_DOOR",  "ksPerPixel", "s2_rust_red_door.dds", false, 0.30f, 0.22f, 0.08f, 14f);
        int matGrnDoor   = kb.AddMaterial("MAT_S2_GREEN_DOOR", "ksPerPixel", "s2_green_door.dds",    false, 0.28f, 0.22f, 0.06f, 12f);
        int matDarkInt   = kb.AddMaterial("MAT_S2_DARK_INT",   "ksPerPixel", "s2_dark_int.dds",      false, 0.10f, 0.08f, 0.00f, 2f);
        int matWhiteWall = kb.AddMaterialNM("MAT_S2_WHITE_WALL", "s2_white_wall.dds", "s2_white_wall_nm.dds", 0.30f, 0.24f, 0.03f, 8f);
        int matGreenH    = kb.AddMaterialNM("MAT_S2_GREENHOUSE", "s2_greenhouse.dds", "s2_greenhouse_nm.dds", 0.38f, 0.30f, 0.22f, 22f);

        int matStop      = kb.AddMaterial("MAT_S2_SIGN_STOP",    "ksPerPixelAT", "s2_sign_stop.dds",     true,  0.40f, 0.30f, 0.14f, 20f);
        int matGiveWay   = kb.AddMaterial("MAT_S2_SIGN_GIVEWAY", "ksPerPixelAT", "s2_sign_giveway.dds",  true,  0.40f, 0.30f, 0.14f, 20f);
        int matAlbera    = kb.AddMaterial("MAT_S2_SIGN_ALBERA",  "ksPerPixel",   "s2_sign_albera.dds",   false, 0.38f, 0.28f, 0.14f, 18f);
        int matCisari    = kb.AddMaterial("MAT_S2_SIGN_CISARI",  "ksPerPixel",   "s2_sign_cisari.dds",   false, 0.38f, 0.28f, 0.14f, 18f);
        int matStrZerbi  = kb.AddMaterial("MAT_S2_SIGN_ZERBI",   "ksPerPixel",   "s2_sign_strzerbi.dds", false, 0.40f, 0.30f, 0.12f, 16f);
        int matStrSP     = kb.AddMaterial("MAT_S2_SIGN_STRSP",   "ksPerPixel",   "s2_sign_strsp.dds",    false, 0.40f, 0.30f, 0.12f, 16f);
        int matAgritur   = kb.AddMaterial("MAT_S2_SIGN_AGRITUR", "ksPerPixel",   "s2_sign_agritur.dds",  false, 0.40f, 0.30f, 0.12f, 16f);

        // Load real Poly Haven 3D glTF models
        var gltfPole  = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"modular_electricity_poles\modular_electricity_poles_1k.gltf"), "pole");
        var gltfIns   = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"modular_electricity_poles\modular_electricity_poles_1k.gltf"), "connection_single_01");
        var gltfShrub = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"shrub_02\shrub_02_1k.gltf"), "shrub_02_b");

        // Mesh containers for Second Third
        int matSideSh = MatByName("MAT_SHOULDER_DIRT");
        var mSideAsp = new MeshAcc { Name = "0SIDE_s2_asphalt", MatIdx = matSideAsp, CastShadows = false };
        var mSideGrv = new MeshAcc { Name = "0SIDE_s2_gravel",  MatIdx = matSideGrv, CastShadows = false };
        var mSideSh2 = new MeshAcc { Name = "0SIDE_s2_skirts",  MatIdx = matSideSh,  CastShadows = false };
        var mSPole   = new MeshAcc { Name = "0SIGN_s2_poles",   MatIdx = matPole };
        var mSStop   = new MeshAcc { Name = "0SIGN_s2_stop",    MatIdx = matStop };
        var mSGive   = new MeshAcc { Name = "0SIGN_s2_giveway", MatIdx = matGiveWay };
        var mSAlb    = new MeshAcc { Name = "0SIGN_s2_albera",  MatIdx = matAlbera };
        var mSCis    = new MeshAcc { Name = "0SIGN_s2_cisari",  MatIdx = matCisari };
        var mSZerbi  = new MeshAcc { Name = "0SIGN_s2_zerbi",   MatIdx = matStrZerbi };
        var mSSp     = new MeshAcc { Name = "0SIGN_s2_strsp",   MatIdx = matStrSP };
        var mSAgri   = new MeshAcc { Name = "0SIGN_s2_agritur", MatIdx = matAgritur };
        var mSDop    = new MeshAcc { Name = "0SIGN_s2_doppia",  MatIdx = matDoppiaC };
        var mS50     = new MeshAcc { Name = "0SIGN_s2_50",      MatIdx = mat50 };

        var mOak     = new ChunkedMesh("0ENV2_trees_oak",    matOak,       true,  true);
        var mPop     = new ChunkedMesh("0ENV2_trees_poplar", matPop,       true,  true);
        var mPine    = new ChunkedMesh("0ENV2_trees_pine",   matPine,      true,  true);
        var mCyp     = new ChunkedMesh("0ENV2_cypress",      matCyp,       true,  true);
        var mRob     = new ChunkedMesh("0ENV2_trees_robinia",matRob,       true,  true);
        var mCarp    = new ChunkedMesh("0ENV2_trees_carpino",matCarp,      true,  true);
        var mOlivo   = new ChunkedMesh("0ENV2_trees_olivo",  matOlivo,     true,  true);
        var mBush    = new ChunkedMesh("0ENV2_bushes_bank",  matBush,      true,  true);
        var mHedge   = new ChunkedMesh("0ENV2_hedges",       matHedge,     true,  true);
        var mHSolid  = new ChunkedMesh("0ENV2_hedges_solid", matHSolid,    true,  false);
        var mGreenH  = new ChunkedMesh("0ENV2_greenhouses",  matGreenH,    true,  false);
        var mIsGrass = new MeshAcc { Name = "0ISLAND_s2_triangles", MatIdx = matIsGrass, CastShadows = false };
        var mLines   = new MeshAcc { Name = "0ROAD_s2_lines",       MatIdx = matLine,    CastShadows = false };
        var mCorn    = new ChunkedMesh("0ENV2_corn",         matCorn,      true,  true);
        var mVine    = new ChunkedMesh("0ENV2_vineyards",    matVine,      true,  true);
        var mBark    = new ChunkedMesh("0ENV2_trunks",       matBark,      true,  false);
        var mStone   = new ChunkedMesh("0ENV2_stone_walls",  matStoneB,    true,  false);
        var mSgarBr  = new ChunkedMesh("0ENV2_cascine_brick",matSgarBrick, true,  false);
        var mSgarGr  = new ChunkedMesh("0ENV2_cascine_grey", matSgarGrey,  true,  false);
        var mWornPl  = new ChunkedMesh("0ENV2_cascine_plst", matWornPlast, true,  false);
        var mRoof    = new ChunkedMesh("0ENV2_cascine_roof", matRoof,      true,  false);
        var mShut    = new ChunkedMesh("0ENV2_cascine_shut", matShut,      true,  false);
        var mGlass   = new ChunkedMesh("0ENV2_cascine_glas", matGlass,     false, false);
        var mRustD   = new ChunkedMesh("0ENV2_door_rust",    matRustDoor,  true,  false);
        var mGrnD    = new ChunkedMesh("0ENV2_door_green",   matGrnDoor,   true,  false);
        var mDarkI   = new ChunkedMesh("0ENV2_open_garage",  matDarkInt,   false, false);
        var mWood    = new ChunkedMesh("0ENV2_wood_detail",  matWood,      true,  false);
        var mWWall   = new ChunkedMesh("0ENV2_white_wall",   matWhiteWall, true,  false);
        var mGPole   = new ChunkedMesh("0ENV2_gltf_poles",   matGPole,     true,  true);
        var mGIns    = new ChunkedMesh("0ENV2_gltf_insul",   matGIns,      true,  true);
        var mGShrb   = new ChunkedMesh("0ENV2_gltf_shrubs",  matGShrb,     true,  true);
        var mSteel   = new ChunkedMesh("0ENV2_hv_pylons",    matSteel,     true,  false);
        var mWire    = new ChunkedMesh("0ENV2_wires",        matWire,      false, false);

        // 1) BUILD ALL S2 OSM SIDE ROADS (cleanly edge-trimmed to main road, grounded embankment skirts -> ZERO floating slabs!)
        List<List<double[]>> aspPolys, grvPolys;
        GetSideRoadPolys(out aspPolys, out grvPolys);
        for (int i = 0; i < aspPolys.Count; i++) {
            bool cones = (i != 2 && i != 4 && i != 5);
            BuildPolish.BuildCleanSideRoad(terBeforeCarve, mSideAsp, mSideSh2, aspPolys[i], 0.018, 0.65, 5.5, true, cones, "S2_Asp_" + i);
        }
        for (int i = 0; i < grvPolys.Count; i++)
            BuildPolish.BuildCleanSideRoad(terBeforeCarve, mSideGrv, mSideSh2, grvPolys[i], 0.016, 0.45, 5.0, false, true, "S2_Grv_" + i);
        // Grassy center triangle island right inside Bivio Strada San Pietro - Strada Zerbi ((-970,-826), (-982,-826), (-975,-816))!
        {
            double[][] triZ = { new double[] { -970.5, -826.2 }, new double[] { -982.5, -826.2 }, new double[] { -975.2, -816.5 } };
            int a = mIsGrass.AddVert(triZ[0][0], ter.SampleY(triZ[0][0], triZ[0][1], 77.2) + 0.09, triZ[0][1], 0, 1, 0, 0, 0);
            int b = mIsGrass.AddVert(triZ[1][0], ter.SampleY(triZ[1][0], triZ[1][1], 77.2) + 0.09, triZ[1][1], 0, 1, 0, 2, 0);
            int c = mIsGrass.AddVert(triZ[2][0], ter.SampleY(triZ[2][0], triZ[2][1], 77.2) + 0.09, triZ[2][1], 0, 1, 0, 1, 2);
            mIsGrass.AddTri(a, c, b); mIsGrass.AddTri(a, b, c);
        }
        // White junction edge strip at 017s Str. San Pietro Nord (hd_17.png!) + STOP bar at Bivio Zerbi + Give-Way dashed line at Zerbi->SP74!
        {
            double x0, z0, y0, fx0, fz0, rx0, rz0; RoadPose(2316, out x0, out z0, out y0, out fx0, out fz0, out rx0, out rz0);
            double x1, z1, y1, fx1, fz1, rx1, rz1; RoadPose(2332, out x1, out z1, out y1, out fx1, out fz1, out rx1, out rz1);
            AddRoadStrip(ter, mLines, new List<double[]> { new double[] { x0 + rx0 * 3.8, z0 + rz0 * 3.8, 0.24 }, new double[] { x1 + rx1 * 4.4, z1 + rz1 * 4.4, 0.24 } }, 0.036, 2.0);

            // STOP line across Strada Zerbi entrance at Bivio San Pietro / Zerbi (-975, -812)
            double sx0, sz0, sy0, sfx, sfz, srx, srz; RoadPose(2824, out sx0, out sz0, out sy0, out sfx, out sfz, out srx, out srz);
            AddRoadStrip(ter, mLines, new List<double[]> { new double[] { sx0 - srx * 2.1, sz0 - srz * 2.1, 0.22 }, new double[] { sx0 + srx * 2.1, sz0 + srz * 2.1, 0.22 } }, 0.038, 2.0);

            // Dashed Give-Way bar across mouth of Strada Zerbi entering SP74 (d=4267m, 5 white blocks)
            double gx0, gz0, gy0, gfx, gfz, grx, grz; RoadPose(4267, out gx0, out gz0, out gy0, out gfx, out gfz, out grx, out grz);
            for (int b = 0; b < 5; b++) {
                double l0 = -2.1 + b * 0.90, l1 = l0 + 0.45;
                AddRoadStrip(ter, mLines, new List<double[]> { new double[] { gx0 + grx * l0, gz0 + grz * l0, 0.16 }, new double[] { gx0 + grx * l1, gz0 + grz * l1, 0.16 } }, 0.038, 1.0);
            }
        }

        var rnd = new Random(4042);
        int treeCount = 0, cypCount = 0, shrubCount = 0;

        Action<double, double, double, double, int, bool> PlaceTreeXZ = (x, z, h, r, kind, tallT) => {
            var cm = kind == 0 ? mOak : (kind == 1 ? mPop : (kind == 2 ? mPine : (kind == 3 ? mRob : (kind == 4 ? mCarp : mOlivo))));
            double lx = (rnd.NextDouble() - 0.5) * 0.14 * h, lz = (rnd.NextDouble() - 0.5) * 0.14 * h;
            AddTree3D(ter, cm, mBark, x, z, h, r, rnd.NextDouble() * Math.PI, tallT, lx, lz);
            treeCount++;
        };
        Action<double, double, double, double, int, bool> PlaceTreeD = (d, latRight, h, r, kind, tallT) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            var cm = kind == 0 ? mOak : (kind == 1 ? mPop : (kind == 2 ? mPine : (kind == 3 ? mRob : (kind == 4 ? mCarp : mOlivo))));
            double inward = latRight > 0 ? -1.0 : 1.0;
            double leanMag = (0.04 + rnd.NextDouble() * 0.08) * h * inward;
            AddTree3D(ter, cm, mBark, x + rx * latRight, z + rz * latRight, h, r, rnd.NextDouble() * Math.PI, tallT, rx * leanMag, rz * leanMag);
            treeCount++;
        };
        Action<double, double, double, double> PlaceCypD = (d, latRight, h, r) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddCypress3D(ter, mCyp, x + rx * latRight, z + rz * latRight, h, r, rnd.NextDouble() * Math.PI);
            cypCount++;
        };
        Action<double, double, double> PlaceShrubD = (d, latRight, h) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double px = x + rx * latRight, pz = z + rz * latRight;
            if (BuildPolish.IsNearSideRoad(px, pz, 2.8)) return;
            double yg = ter.SampleY(px, pz, y) - 0.12;
            GltfLoader.AddInstance(mGShrb.Cur(gltfShrub.VCount + 16), gltfShrub, px, yg, pz, h, rnd.NextDouble() * Math.PI * 2);
            shrubCount++;
        };
        Func<int> PickMorenicheKind = () => {
            double p = rnd.NextDouble();
            if (p < 0.30) return 3;
            if (p < 0.52) return 4;
            if (p < 0.72) return 0;
            if (p < 0.84) return 1;
            if (p < 0.94) return 5;
            return 2;
        };
        Action<double, double, int, double, double, double, int, bool> AddTreeBelt = (d0, d1, sideSign, latMin, latMax, spacing, depthLayers, tallT) => {
            for (int lay = 0; lay < depthLayers; lay++) {
                for (double d = d0 + lay * spacing * 0.45; d <= d1; d += spacing * (0.8 + rnd.NextDouble() * 0.45)) {
                    double lat = sideSign * (latMin + lay * 6.0 + rnd.NextDouble() * (latMax - latMin));
                    double h = 9.0 + rnd.NextDouble() * 6.5, r = 3.6 + rnd.NextDouble() * 2.4;
                    int knd = PickMorenicheKind();
                    if (knd == 5) { h = 6.2 + rnd.NextDouble() * 2.2; r = 2.8 + rnd.NextDouble() * 1.1; }
                    PlaceTreeD(d, lat, h, r, knd, tallT);
                }
            }
        };

        // =========================================================================
        // 2) ALL OBSERVED SECOND THIRD ROAD SIGNS (ZERO INVENTED!)
        // =========================================================================
        Action<double, double, Action<double, double, double, double, double, double, double>> AtRoad = (d, lat, fn) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double px = x + rx * lat, pz = z + rz * lat, py = ter.SampleY(px, pz, y);
            fn(px, py, pz, fx, fz, rx, rz);
        };

        // S12 & S13: Incrocio Str. San Pietro Nord (017s, d=2326m, hd_17.png!)
        AtRoad(2320, +6.2, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.55, z, 0.032, 8);
            AddSignPlate(mSAgri, mSPole, x, y + 2.25, z, 1.15, 0.58, -fx, -fz, 0);
        });
        AtRoad(2330, +4.8, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.45, z, 0.032, 8);
            AddSignPlate(mSSp, mSPole, x, y + 2.22, z, 0.78, 0.22, -fx, -fz, 0);
        });
        AtRoad(2355, +4.4, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.30, z, 0.032, 8);
            AddSignPlate(mS50, mSPole, x, y + 2.00, z, 0.60, 0.60, -fx, -fz, 0);
        });

        // S15, S16, S17: BIVIO STRADA SAN PIETRO / STRADA ZERBI (038s-041s, hd_41.png!) positioned cleanly on the REAL OSM triangle (-970,-826 / -982,-826 / -975,-816)!
        {
            double tx = -975.8, tz = -823.8, ty = ter.SampleY(tx, tz, 77.2) + 0.06;
            mSPole.AddCylinder(tx, ty - 0.35, ty + 2.85, tz, 0.036, 8);
            AddSignPlate(mSStop, mSPole, tx, ty + 2.60, tz, 0.86, 0.86, 0.35, 0.94, 0);
            AddSignPlate(mSSp,   mSPole, tx, ty + 1.95, tz, 0.72, 0.22, 0.35, 0.94, 0);
            double bx = -973.8, bz = -821.0, by = ter.SampleY(bx, bz, 77.2) + 0.06;
            mSPole.AddCylinder(bx, by - 0.35, by + 2.75, bz, 0.036, 8);
            AddSignPlate(mSAlb,   mSPole, bx, by + 2.52, bz, 1.30, 0.34, 0.75, 0.66, 0);
            AddSignPlate(mSCis,   mSPole, bx, by + 2.14, bz, 1.30, 0.34, 0.75, 0.66, 0);
            AddSignPlate(mSZerbi, mSPole, bx, by + 1.76, bz, 1.12, 0.30, 0.75, 0.66, 0);
            // Doppia Curva + 50 along Strada San Pietro continuing West
            double wx = -996.0, wz = -834.0, wy = ter.SampleY(wx, wz, 77.2);
            mSPole.AddCylinder(wx, wy - 0.35, wy + 2.45, wz, 0.032, 8);
            AddSignPlate(mSDop, mSPole, wx, wy + 2.20, wz, 0.80, 0.72, 0.98, 0.18, 0);
            AddSignPlate(mS50,  mSPole, wx, wy + 1.50, wz, 0.60, 0.60, 0.98, 0.18, 0);
        }

        // S18 & S19: IMMISSIONE STRADA ZERBI SU SP74 (REAL OSM JUNCTION at d=4255..4272m, (-59.7, 41.5), Photo 5 & hd_137.png!)
        AtRoad(4252, +3.6, (x, y, z, fx, fz, rx, rz) => {
            // Leaning Give-Way inverted triangle on right edge before SP74!
            mSPole.AddCylinder(x, y - 0.35, y + 2.10, z, 0.032, 8);
            AddSignPlate(mSGive, mSPole, x, y + 1.90, z, 0.84, 0.76, -fx, -fz, 0.14);
        });
        AtRoad(4262, -4.4, (x, y, z, fx, fz, rx, rz) => {
            // Blue directional signs <- Loc. ALBERA / <- Loc. CISARI + white Str. Zerbi visible on left edge in Photo 5!
            mSPole.AddCylinder(x, y - 0.35, y + 2.55, z, 0.032, 8);
            AddSignPlate(mSZerbi, mSPole, x, y + 2.40, z, 0.90, 0.26, +fx, +fz, 0);
            AddSignPlate(mSAlb,   mSPole, x, y + 2.02, z, 1.18, 0.30, +fx, +fz, 0);
            AddSignPlate(mSCis,   mSPole, x, y + 1.66, z, 1.18, 0.30, +fx, +fz, 0);
        });

        // =========================================================================
        // 3) HERO OLD CASCINE ("SGARUPPATE" & OPEN GARAGES — GUARANTEED PASSABLE!)
        // =========================================================================

        // --- A) BORGO DI CISARI (054s-064s, d=2955..3060m): narrowed Str. Zerbi (4.7m), walls cleanly at >= 3.7m from centerline (>= 7.4m clear corridor!) ---
        // Aged stone wall approaching Cisari on right (054s-055s!)
        AddRoadWall(ter, mStone, 2952, 2982, +3.6, 2.05, 0.55, 5.0);
        // Left (18 Str. Zerbi, hd_60.png): 2-story cream Lombardy farmhouse with green shutters!
        AddRoadsideCascina(ter, mWornPl, mRoof, mStone, mShut, mGlass, mRustD, mDarkI, mWood, 3004, -1, 4.1, 24.0, 9.5, 6.2, 8.2, 0);
        // Left (17 Str. Zerbi, hd_61.png): Cream barn with ICONIC RUSTY-RED STEEL DOUBLE BARN DOOR!
        AddRoadsideCascina(ter, mWornPl, mRoof, mStone, mShut, mGlass, mRustD, mDarkI, mWood, 3032, -1, 3.85, 16.0, 8.5, 6.0, 7.8, 1);
        // Right (hd_60.png): Long weathered brick/stone rustic barn ("sgaruppata")!
        AddRoadsideCascina(ter, mSgarBr, mRoof, mStone, mShut, mGlass, mRustD, mDarkI, mWood, 3006, +1, 4.4, 24.0, 9.0, 5.8, 7.6, 4);
        // Right (hd_61.png): ICONIC OPEN 3D GARAGE / BARN BAY with swung-open gate & dark 3D interior room!
        AddRoadsideCascina(ter, mSgarBr, mRoof, mStone, mShut, mGlass, mRustD, mDarkI, mWood, 3036, +1, 3.9, 14.5, 8.5, 5.6, 7.4, 2);
        // Real 3D hero flowering shrubs along 18 Str. Zerbi curb (hd_60.png!)
        PlaceShrubD(2996, -3.5, 1.3); PlaceShrubD(3012, -3.5, 1.5); PlaceShrubD(3022, -3.6, 1.9);

        // --- B) BORGO DI ALBERA (085s-090s, d=3310..3425m): guaranteed >= 3.8m wall clearance on BOTH sides (>= 7.6m clean corridor, ZERO stuck cars!) ---
        // Right (9 Str. Zerbi, hd_85.png): Tall weathered grey-plaster farmhouse with sage-green shutters!
        AddRoadsideCascina(ter, mSgarGr, mRoof, mStone, mShut, mGlass, mGrnD, mDarkI, mWood, 3332, +1, 3.9, 22.0, 9.5, 6.6, 8.6, 4);
        // Left (14 Str. Zerbi, hd_88.png): Exposed stone/brick "sgaruppata" barn with GREEN GARAGE DOOR + attached OPEN 3D TIMBER HAY SHED!
        AddRoadsideCascina(ter, mSgarBr, mRoof, mStone, mShut, mGlass, mGrnD, mDarkI, mWood, 3375, -1, 3.9, 14.5, 8.5, 5.8, 7.6, 3);
        // Right (opposite 14 Str. Zerbi, hd_88.png): Weathered grey-stone 2-story farmhouse!
        AddRoadsideCascina(ter, mSgarGr, mRoof, mStone, mShut, mGlass, mGrnD, mDarkI, mWood, 3380, +1, 4.0, 20.0, 9.0, 6.4, 8.2, 4);
        // Outbuilding set safely back past Albera exit
        AddRoadsideCascina(ter, mSgarBr, mRoof, mStone, mShut, mGlass, mGrnD, mDarkI, mWood, 3424, -1, 8.5, 13.0, 8.0, 4.8, 6.4, 4);
        // Lone leafy tree at Albera entrance (hd_85.png!)
        PlaceTreeD(3324, -5.8, 10.5, 4.2, 0, false);

        // --- C) 2 STR. ZERBI (112s, d=3935..3980m, hd_112.png): Weathered plaster wall + stone coping + SOLID GAP-FREE trimmed hedge + umbrella pine + cream house! ---
        AddRoadWall(ter, mWWall, 3928, 3982, -3.7, 0.82, 0.30, 5.0, mStone);
        AddTrimmedHedge(ter, mHSolid, mHedge, 3928, 3982, -4.1, 1.85, 1.10, 5.0, 0.35);
        PlaceTreeD(3955, -5.8, 13.5, 5.5, 2, true);
        AddRoadsideCascina(ter, mWornPl, mRoof, mStone, mShut, mGlass, mGrnD, mDarkI, mWood, 3954, -1, 10.5, 17.0, 10.5, 6.2, 8.2, 0);

        // --- D) REAL 3D ARCHED WHITE POLY-TUNNEL GREENHOUSES ("SERRE" - Vivaio K Floricoltura, replacing ugly grey industrial boxes!) ---
        // Visible approaching Bivio Zerbi & RIGHT beside the left edge of Strada Zerbi (098s-100s!)
        for (int gi = 0; gi < 5; gi++) {
            AddGreenhouse3D(ter, mGreenH, mSteel, mDarkI, -876.0, -818.0 + gi * 10.8, 42.0, 8.2, 3.6, 0.08);
        }
        AddGreenhouse3D(ter, mGreenH, mSteel, mDarkI, -830.0, -782.0, 34.0, 8.0, 3.5, 0.08);
        double[][] extraGH = { new double[] { -912.0, -778.0 }, new double[] { -909.0, -764.0 }, new double[] { -906.0, -750.0 } };
        foreach (var gp in extraGH) {
            AddGreenhouse3D(ter, mGreenH, mSteel, mDarkI, gp[0], gp[1], 26.0, 7.4, 3.5, 0.08);
        }

        // --- E) UPGRADED REAL 3D LOMBARDY FARMHOUSES replacing ALL remaining rough/grey OSM boxes along Chiesetta -> Bivio Zerbi & Zerbi right! ---
        AddStandaloneFarmhouse(ter, mWornPl, mRoof, mStone, mShut, mGlass, mWood, -778.2, -866.2, 16.5, 10.5, 6.2, 8.2, 0.14);
        AddStandaloneFarmhouse(ter, mSgarBr, mRoof, mStone, mShut, mGlass, mWood, -830.7, -845.9, 14.0,  9.5, 5.6, 7.4, 0.14);
        AddStandaloneFarmhouse(ter, mWornPl, mRoof, mStone, mShut, mGlass, mWood, -927.2, -892.5, 17.0, 11.0, 6.4, 8.4, 0.22);
        AddStandaloneFarmhouse(ter, mSgarBr, mRoof, mStone, mShut, mGlass, mWood, -993.9, -640.2, 18.0, 10.0, 5.8, 7.6, 1.55); // Replaces 26-tri grey box right of Cisari!
        AddStandaloneFarmhouse(ter, mWornPl, mRoof, mStone, mShut, mGlass, mWood, -427.4,  -46.0, 15.5, 10.0, 6.0, 8.0, 0.45); // Replaces 14-tri grey box right of Str. Zerbi!

        // =========================================================================
        // 4) UPGRADED PHOTOREALISTIC VEGETATION, FENCES, BUSHES, VINEYARDS, CORN, POLES & PYLONS (000s -> 139s)
        // =========================================================================

        // 002s-007s (d=2095..2175m): Solid gap-free right hedge ending + lone tall poplar + hero 3D shrubs!
        AddTrimmedHedge(ter, mHSolid, mHedge, 2095, 2140, +5.0, 2.15, 1.20, 5.0, 0);
        PlaceShrubD(2143, +5.0, 1.8); PlaceShrubD(2154, +5.4, 1.6);
        PlaceTreeD(2162, +5.8, 13.5, 4.2, 1, true);

        // 008s-016s (d=2175..2318m): Cornfields -> Garda vineyard on right + wooden fence + wooden poles + hero 3D shrubs!
        AddCornField(ter, mCorn, 2175, 2245, -1, 5.4, 2.35);
        AddCornField(ter, mCorn, 2175, 2235, +1, 5.4, 2.35);
        AddVineyard(ter, mVine, mBark, 2240, 2316, +1, 6.0, 9, 3.2);
        AddWoodenFence(ter, mWood, 2245, 2316, +4.9, 4.5);
        PlaceShrubD(2305, -5.2, 1.7); PlaceShrubD(2318, -5.4, 1.9);
        {
            var poles = new List<double[]>();
            for (double d = 2210; d <= 2495; d += 48.0) { double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz); poles.Add(new double[] { x + rx * 4.9, z + rz * 4.9 }); }
            AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, poles, 7.6, 2);
        }

        // 017s-023s (d=2320..2485m): Bivio Str. San Pietro Nord (lone tall tree on center triangle + olives/trees atop steep right bank + left vineyard & corn!)
        PlaceTreeD(2332, +5.8, 12.5, 3.6, 1, true);
        PlaceShrubD(2330, +4.6, 1.5);
        AddTreeBelt(2338, 2450, +1, 8.0, 16.0, 11.0, 1, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 2345, 2445, +6.5, 1.1, 2.0, 3.8);
        AddVineyard(ter, mVine, mBark, 2330, 2420, -1, 6.2, 8, 3.2);
        AddCornField(ter, mCorn, 2425, 2480, -1, 5.4, 2.35);

        // 024s-036s (d=2485..2795m): Shady curve -> long Garda vineyard right + wooden fence (027s-030s) -> solid trimmed hedge right & lush wild woodland left (031s-035s)!
        AddTreeBelt(2490, 2565, -1, 6.0, 13.0, 8.5, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 2490, 2565, -5.3, 1.1, 2.1, 3.2);
        AddVineyard(ter, mVine, mBark, 2570, 2675, +1, 6.2, 10, 3.2);
        AddWoodenFence(ter, mWood, 2575, 2672, +5.0, 5.0);
        AddTrimmedHedge(ter, mHSolid, mHedge, 2678, 2742, +5.2, 2.35, 1.30, 5.0, 0);
        AddTreeBelt(2660, 2795, -1, 6.2, 14.0, 9.5, 2, false);
        AddWildBushBelt(ter, mBush, mOak, rnd, 2665, 2790, -5.4, 1.2, 2.2, 3.4);
        PlaceCypD(2685, -6.2, 12.5, 1.55); PlaceCypD(2748, +6.8, 13.0, 1.60);
        PlaceTreeD(2772, +7.2, 11.0, 4.6, 0, false);

        // 038s-054s (d=2820..2965m): Narrow Strada Zerbi -> lone trees at Bivio + HV pylon north of Str. S. Pietro West -> lush organic 3D wild tree/bush tunnel into Cisari!
        {
            double x, z, y, fx, fz, rx, rz; RoadPose(2810, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x + rx * 48, z + rz * 48, 0.4, 26.5, -75, 50);
        }
        PlaceTreeD(2832, -5.8, 9.5, 3.6, 1, false);
        PlaceShrubD(2848, +5.2, 1.6);
        AddTreeBelt(2860, 2962, +1, 5.4, 12.0, 8.0, 2, false);
        AddTreeBelt(2865, 2962, -1, 5.6, 13.0, 9.5, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 2865, 2952, +4.5, 1.1, 2.1, 3.0);
        AddWildBushBelt(ter, mBush, mOak, rnd, 2885, 2962, -4.5, 1.1, 2.1, 3.1);

        // 065s-084s (d=3058..3308m): Exiting Cisari -> HV pylon + SOLID GAP-FREE trimmed hedge right -> wild bush woods -> CORN LEFT -> steep grassy bank right!
        {
            double x, z, y, fx, fz, rx, rz; RoadPose(3110, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x - rx * 18, z - rz * 18, 0.25, 26.5, 70, 55);
        }
        AddTrimmedHedge(ter, mHSolid, mHedge, 3058, 3115, +4.2, 2.35, 1.25, 5.0, 0);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 3115, 3190, +4.5, 1.2, 2.2, 3.0);
        AddTreeBelt(3068, 3195, +1, 5.6, 13.0, 9.0, 2, false);
        AddCornField(ter, mCorn, 3175, 3300, -1, 4.4, 2.35);
        PlaceTreeD(3218, +8.2, 12.5, 5.2, 0, false);
        PlaceTreeD(3235, +9.4, 11.8, 4.8, 0, false);
        AddWildBushBelt(ter, mBush, mOak, rnd, 3265, 3306, +4.5, 1.2, 2.2, 2.9);
        AddTreeBelt(3265, 3306, +1, 5.8, 12.0, 8.5, 1, false);
        {
            var poles = new List<double[]>();
            for (double d = 3075; d <= 3305; d += 46.0) { double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz); poles.Add(new double[] { x - rx * 4.3, z - rz * 4.3 }); }
            AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, poles, 7.6, 2);
        }

        {
            double x, z, y, fx, fz, rx, rz; RoadPose(3360, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x - rx * 65, z - rz * 65, 0.2, 27.0, 75, 40);
        }

        // 092s-113s (d=3430..3985m): Below Albera -> organic wild bush bank right (097s-101s) -> corn left (100s) -> organic 3D tree/bush tunnel (102s-110s)!
        AddWildBushBelt(ter, mBush, mCarp, rnd, 3530, 3665, +4.5, 1.2, 2.2, 3.1);
        AddTreeBelt(3545, 3665, +1, 6.0, 14.0, 9.5, 2, false);
        AddCornField(ter, mCorn, 3615, 3685, -1, 4.4, 2.35);
        AddTreeBelt(3685, 3925, -1, 5.2, 12.5, 8.5, 2, false);
        AddTreeBelt(3685, 3965, +1, 5.2, 12.5, 8.5, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 3690, 3922, -4.4, 1.2, 2.2, 3.0);
        AddWildBushBelt(ter, mBush, mOak, rnd, 3690, 3965, +4.4, 1.2, 2.2, 3.0);
        PlaceShrubD(3720, +4.2, 1.8); PlaceShrubD(3810, -4.2, 1.8); PlaceShrubD(3880, +4.2, 1.7);
        // Wooden utility pole line descending below Albera (092s-100s!)
        {
            var poles = new List<double[]>();
            for (double d = 3450; d <= 3680; d += 46.0) { double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz); poles.Add(new double[] { x + rx * 4.4, z + rz * 4.4 }); }
            AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, poles, 7.6, 2);
        }

        // 114s-139s (d=3975..4255m): Final run along Strada Zerbi into real SP74 junction (-59.7, 41.5)!
        AddCornField(ter, mCorn, 3975, 4018, +1, 4.5, 2.35);
        AddCornField(ter, mCorn, 3985, 4018, -1, 4.5, 2.35);
        PlaceCypD(4008, +4.8, 12.8, 1.55); // Iconic lone cypress (115s-116s!)
        PlaceTreeD(4032, +5.6, 10.5, 4.0, 0, false);
        PlaceTreeD(4042, -5.6, 11.2, 4.4, 0, false);
        AddCornField(ter, mCorn, 4048, 4245, -1, 4.8, 2.40); // Tall corn wall left entering SP74 (hd_137.png!)
        AddCornField(ter, mCorn, 4065, 4225, +1, 5.4, 2.35); // Corn field right stopping cleanly BEFORE SP74 West (-59.7,41.5)!

        // Flush all S2 meshes into kb!
        var staticMeshes = new MeshAcc[] { mSideAsp, mSideGrv, mSideSh2, mIsGrass, mLines, mSPole, mSStop, mSGive, mSAlb, mSCis, mSZerbi, mSSp, mSAgri, mSDop, mS50 };
        int totV = 0, totT = 0, mCnt = 0;
        foreach (var ma in staticMeshes) {
            if (ma.I.Count == 0) continue;
            var node = ma.ToNode(ma.Name.Contains("poles") || ma.Name.StartsWith("0SIDE_"));
            kb.Nodes.Add(node); totV += node.VCount; totT += node.Idx.Length / 3; mCnt++;
        }
        var groups = new ChunkedMesh[] { mOak, mPop, mPine, mCyp, mRob, mCarp, mOlivo, mBush, mHedge, mHSolid, mGreenH, mCorn, mVine, mBark, mStone, mSgarBr, mSgarGr, mWornPl, mRoof, mShut, mGlass, mRustD, mGrnD, mDarkI, mWood, mWWall, mGPole, mGIns, mGShrb, mSteel, mWire };
        foreach (var grp in groups) foreach (var ma in grp.Chunks) {
            if (ma.I.Count == 0) continue;
            var node = grp.PreserveNormals ? ma.ToNodePreserveNormals() : ma.ToNode(ma.Name.Contains("trunks"));
            kb.Nodes.Add(node); totV += node.VCount; totT += node.Idx.Length / 3; mCnt++;
        }
        log.AppendLine(string.Format("Merged Second Third (Str. S. Pietro + Cisari + Albera + Str. Zerbi) into scenery_streetview.kn5: {0} meshes, {1:N0} verts, {2:N0} tris ({3} trees, {4} cypresses, {5} 3D glTF shrubs, 10 detailed rustic cascine incl. open 3D garages/haylofts, 8 signs)", mCnt, totV, totT, treeCount, cypCount, shrubCount));
    }
}
