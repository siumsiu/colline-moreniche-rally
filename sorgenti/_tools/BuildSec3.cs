using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Drawing.Text;
using System.IO;
using System.Linq;
using System.Text;

public static class BuildSec3 {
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
        if (dist >= totalL) dist -= totalL;
        int i = 0; while (i + 1 < N && ccw[i + 1][3] < dist) i++;
        int i1 = (i + 1) % N;
        double d0 = ccw[i][3], d1 = (i1 == 0) ? totalL + 2.0 : ccw[i1][3];
        double t = (d1 > d0 + 1e-6) ? Math.Max(0, Math.Min(1, (dist - d0) / (d1 - d0))) : 0;
        x = ccw[i][0] + (ccw[i1][0] - ccw[i][0]) * t; z = ccw[i][1] + (ccw[i1][1] - ccw[i][1]) * t; y = ccw[i][2] + (ccw[i1][2] - ccw[i][2]) * t;
        int pa = (i - 3 + N) % N, pb = (i + 3) % N;
        fx = ccw[pb][0] - ccw[pa][0]; fz = ccw[pb][1] - ccw[pa][1];
        double l = Math.Sqrt(fx * fx + fz * fz); fx /= l; fz /= l; rx = -fz; rz = fx;
    }

    // ==================== SP74 ROAD SIGNS (hd_15.png, hd_37.png, sheet_4) ====================
    static Bitmap SignSlippery() {
        int s = 256; var bmp = new Bitmap(s, s, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(0, 200, 28, 28)); g.SmoothingMode = SmoothingMode.AntiAlias;
            PointF[] o = { new PointF(128, 16), new PointF(242, 232), new PointF(14, 232) };
            PointF[] inn = { new PointF(128, 56), new PointF(204, 206), new PointF(52, 206) };
            using (var br = new SolidBrush(Color.FromArgb(255, 204, 28, 30))) g.FillPolygon(br, o);
            using (var br = new SolidBrush(Color.FromArgb(255, 244, 244, 240))) g.FillPolygon(br, inn);
            // Car silhouette + wavy skid lines
            using (var br = new SolidBrush(Color.Black)) { g.FillRectangle(br, 102, 118, 52, 24); g.FillPolygon(br, new PointF[] { new PointF(108, 118), new PointF(116, 102), new PointF(140, 102), new PointF(148, 118) }); }
            using (var p = new Pen(Color.Black, 6)) { g.DrawBezier(p, 106, 144, 92, 162, 122, 178, 96, 198); g.DrawBezier(p, 148, 144, 134, 162, 164, 178, 138, 198); }
        }
        return bmp;
    }

    static Bitmap SignIceBlue() {
        int w = 256, h = 128; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 22, 86, 176)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAlias;
            using (var p = new Pen(Color.White, 5)) g.DrawRectangle(p, 4, 4, w - 8, h - 8);
            // Two white snowflakes
            foreach (int cx in new int[] { 78, 178 }) using (var p = new Pen(Color.White, 6)) {
                for (int k = 0; k < 3; k++) { double a = k * Math.PI / 3.0; g.DrawLine(p, (float)(cx - Math.Cos(a) * 34), (float)(64 - Math.Sin(a) * 34), (float)(cx + Math.Cos(a) * 34), (float)(64 + Math.Sin(a) * 34)); }
            }
        }
        return bmp;
    }

    static Bitmap SignDistPanel(string text) {
        int w = 256, h = 96; var bmp = new Bitmap(w, h, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) {
            g.Clear(Color.FromArgb(255, 238, 238, 232)); g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = TextRenderingHint.AntiAlias;
            using (var p = new Pen(Color.Black, 5)) g.DrawRectangle(p, 4, 4, w - 8, h - 8);
            using (var f = new Font("Arial", 32, FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                g.DrawString(text, f, Brushes.Black, new RectangleF(6, 4, w - 12, h - 8), sf);
        }
        return bmp;
    }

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
            double yc = ter.SampleY(x, z, 28.0);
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
        double y0 = ter.SampleY(x, z, 28.0) - 0.28;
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
        double y0 = ter.SampleY(x, z, 28.0) - 0.22;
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
                cm.AddQuad(new double[] { prev[2][0], prev[2][1] - height * 0.42, prev[2][2] }, new double[] { cur[2][0], cur[2][1] - height * 0.42, cur[2][2] }, new double[] { cur[2][0], cur[2][1] + height * 0.20, cur[2][2] }, new double[] { prev[2][0], prev[2][1] + height * 0.20, prev[2][2] }, u0, 0.0, u1, 0.42, true);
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
            double x = polePts[i][0], z = polePts[i][1], yg = ter.SampleY(x, z, 28.0);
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
            double sag = Math.Min(1.4, dist * 0.022);
            for (int w = 0; w < wireCount; w++) {
                double wOff = (w - (wireCount - 1) * 0.5) * 0.36;
                double nx = -dz / Math.Max(1, dist) * wOff, nz = dx / Math.Max(1, dist) * wOff;
                for (int s = 0; s < 6; s++) {
                    double t0 = s / 6.0, t1 = (s + 1) / 6.0;
                    double y0 = a[1] * (1 - t0) + b[1] * t0 - sag * 4 * t0 * (1 - t0), y1 = a[1] * (1 - t1) + b[1] * t1 - sag * 4 * t1 * (1 - t1);
                    double x0 = a[0] + dx * t0 + nx, z0 = a[2] + dz * t0 + nz, x1 = a[0] + dx * t1 + nx, z1 = a[2] + dz * t1 + nz;
                    wireM.Cur(8).AddQuad(new double[] { x0, y0 - 0.03, z0 }, new double[] { x1, y1 - 0.03, z1 }, new double[] { x1, y1 + 0.03, z1 }, new double[] { x0, y0 + 0.03, z0 }, 0, 0, 1, 1, true);
                }
            }
        }
    }

    static void AddHighVoltagePylon(TerrainSampler ter, ChunkedMesh steelM, ChunkedMesh wireM, double cx, double cz, double yawRad, double height, double wireSpanX, double wireSpanZ) {
        double yg = ter.SampleY(cx, cz, 25.0) - 0.5;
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

    static void AddVilla3D(TerrainSampler ter, ChunkedMesh wallM, ChunkedMesh roofM, ChunkedMesh stoneM, ChunkedMesh shutM, ChunkedMesh glassM, double cx, double cz, double len, double wid, double hWall, double hRidge, double yaw, bool balcony) {
        double yg = ter.SampleY(cx, cz, 24.0);
        double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, yg + ly, cz - lx * sn + lz * cs };
        double hx = len / 2, hz = wid / 2;
        stoneM.Cur(32).AddBoxClean(cx, yg - 2.2, cz, len + 0.25, 2.85, wid + 0.25, yaw, 2.5, true, false);
        wallM.Cur(32).AddBoxClean(cx, yg + 0.55, cz, len, hWall - 0.55, wid, yaw, 4.5, false, false);
        Action<double[], double[], double[]> tri = (p0, p1, p2) => {
            var wm = wallM.Cur(4);
            int a = wm.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
            int b = wm.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 2, 0);
            int c = wm.AddVert(p2[0], p2[1], p2[2], 0, 1, 0, 1, 0.7);
            wm.AddTri(a, b, c);
        };
        tri(L(hx, hWall, hz), L(hx, hWall, -hz), L(hx, hRidge, 0));
        tri(L(-hx, hWall, -hz), L(-hx, hWall, hz), L(-hx, hRidge, 0));
        int winCols = Math.Max(3, (int)Math.Round(len / 3.6));
        for (int fl = 0; fl < 2; fl++) {
            double wy = 1.4 + fl * 2.5;
            if (wy + 1.25 > hWall) continue;
            for (int c = 0; c < winCols; c++) {
                double lx = -hx + len * (c + 0.5) / winCols;
                foreach (int side in new int[] { -1, +1 }) {
                    var gp = L(lx, wy, side * (hz + 0.05));
                    glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 1.0, 1.25, 0.08, yaw, 1.0, false, false);
                    var sp = L(lx, wy - 0.09, side * (hz + 0.09));
                    stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 1.22, 0.12, 0.22, yaw, 1.2, true, true);
                    var shL = L(lx - 0.70, wy, side * (hz + 0.07)); var shR = L(lx + 0.70, wy, side * (hz + 0.07));
                    shutM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.42, 1.26, 0.08, yaw, 1.4, true, false);
                    shutM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.42, 1.26, 0.08, yaw, 1.4, true, false);
                }
            }
        }
        // Ground-floor wooden entrance door + stone threshold + corner rainwater downspouts
        {
            var df = L(0, 0.0, hz + 0.06);
            stoneM.Cur(24).AddBoxClean(df[0], df[1], df[2], 1.50, 2.40, 0.14, yaw, 1.5, true, false);
            shutM.Cur(24).AddBoxClean(df[0], df[1] + 0.06, df[2], 1.15, 2.25, 0.18, yaw, 1.6, true, false);
            foreach (double cxOff in new double[] { -hx + 0.08, hx - 0.08 }) {
                var dsp = L(cxOff, 0.0, hz + 0.08);
                glassM.Cur(24).AddBoxClean(dsp[0], dsp[1], dsp[2], 0.08, hWall, 0.08, yaw, 1.0, false, false);
            }
        }
        if (balcony) {
            double bw = len * 0.55;
            var bp = L(0, 3.55, hz + 0.65);
            stoneM.Cur(24).AddBoxClean(bp[0], bp[1], bp[2], bw, 0.18, 1.35, yaw, 1.5, true, true);
            var rail = L(0, 4.45, hz + 1.25);
            glassM.Cur(24).AddBoxClean(rail[0], rail[1], rail[2], bw, 0.08, 0.06, yaw, 1.5, true, true);
            // Wrought-iron vertical balustrade spindles every 0.32m
            int nSp = Math.Max(4, (int)Math.Floor(bw / 0.32));
            for (int si = 0; si <= nSp; si++) {
                double lx = -bw * 0.5 + (double)si / nSp * bw;
                var spP = L(lx, 3.72, hz + 1.25);
                glassM.Cur(24).AddBoxClean(spP[0], spP[1], spP[2], 0.035, 0.74, 0.035, yaw, 1.0, true, false);
            }
        }
        double oh = 0.58, rTh = 0.18, eY = hWall - oh * (hRidge - hWall) / hz;
        var rm = roofM.Cur(48);
        rm.AddQuad(L(-hx - oh, eY + rTh, hz + oh), L(hx + oh, eY + rTh, hz + oh), L(hx + oh, hRidge + rTh, 0), L(-hx - oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        rm.AddQuad(L(hx + oh, eY + rTh, -hz - oh), L(-hx - oh, eY + rTh, -hz - oh), L(-hx - oh, hRidge + rTh, 0), L(hx + oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        shutM.Cur(16).AddQuad(L(hx + oh, eY, hz + oh), L(-hx - oh, eY, hz + oh), L(-hx - oh, hRidge, 0), L(hx + oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        shutM.Cur(16).AddQuad(L(-hx - oh, eY, -hz - oh), L(hx + oh, eY, -hz - oh), L(hx + oh, hRidge, 0), L(-hx - oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        var rc = L(0, hRidge + rTh - 0.04, 0);
        roofM.Cur(24).AddBoxClean(rc[0], rc[1], rc[2], len + 2 * oh, 0.18, 0.26, yaw, 1.5, true, false);
    }

    // ==================== COLLECT S3 OSM SIDE ROADS (REAL SP74 WEST AT -59.7,41.5 + STRADA SABBIONI + ALL TRACKS) ====================
    public static List<List<double[]>> GetSideRoadPolys(out List<List<double[]>> aspPolys, out List<List<double[]>> grvPolys) {
        aspPolys = new List<List<double[]>>();
        grvPolys = new List<List<double[]>>();
        // 1) REAL SP74 WEST continuation coming from the RIGHT at the actual Strada Zerbi / SP74 junction (-59.7, 41.5, d=4275m, OSM[1651] pt[78]->pt[90]!)
        var sp74Full = OsmLoader.GetWay(1651, false);
        int bestIdx = 78; double bd = 1e18;
        for (int i = 0; i < sp74Full.Count; i++) {
            double dd = (sp74Full[i][0] + 59.7) * (sp74Full[i][0] + 59.7) + (sp74Full[i][1] - 41.5) * (sp74Full[i][1] - 41.5);
            if (dd < bd) { bd = dd; bestIdx = i; }
        }
        var sp74West = new List<double[]>();
        for (int i = bestIdx; i < Math.Min(sp74Full.Count, bestIdx + 14); i++) sp74West.Add(sp74Full[i]);
        if (sp74West.Count >= 2) aspPolys.Add(OsmLoader.Resample(sp74West, 4.0, 260.0, 7.8, 7.0, 18.0));
        // 2) Strada Sabbioni (OSM[400] at d=5285m, 049s-050s!)
        var sab = OsmLoader.GetWay(400, false);
        if (sab.Count >= 2) aspPolys.Add(OsmLoader.Resample(sab, 4.0, 130.0, 6.2, 4.8, 14.0));
        // 3) Side gravel tracks along SP74 (OSM 367 north at d=4345m, 401, 500, 501, 502, 505, 506, 507, 679)
        var t367 = OsmLoader.GetWay(367, false);
        if (t367.Count >= 2) grvPolys.Add(OsmLoader.Resample(t367, 4.0, 95.0, 4.4, 3.2, 12.0));
        foreach (int tid in new int[] { 401, 500, 501, 502, 505, 506, 507, 679 }) {
            var trk = OsmLoader.GetWay(tid, false);
            if (trk.Count >= 2) grvPolys.Add(OsmLoader.Resample(trk, 4.0, 75.0, 4.4, 3.2, 12.0));
        }

        var all = new List<List<double[]>>();
        all.AddRange(aspPolys); all.AddRange(grvPolys);
        return all;
    }

    // ==================== MAIN APPEND INTO scenery_streetview.kn5 ====================
    public static void AppendTo(string projectDir, Kn5 k, Kn5Builder kb, BuildPolish.TerrainSampler terBeforeCarve, StringBuilder log) {
        string phMod = Path.Combine(projectDir, @"_assets_cc0\models");
        BuildCCW(k);
        var ter = new TerrainSampler();
        foreach (var n in k.Root.Children)
            if (n.Cls == 2 && (n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("7FIELD_") || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_") || n.Name.StartsWith("3SHOULDER_")))
                ter.AddMesh(n);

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
        int matCorn    = MatByName("MAT_ENV_CORN");
        int matVine    = MatByName("MAT_ENV_VINE");
        int matBark    = MatByName("MAT_ENV_BARK");
        int matStoneB  = MatByName("MAT_ENV_STONE_BASE");
        int matOchre   = MatByName("MAT_ENV_HOUSE_OCHRE");
        int matCream   = MatByName("MAT_ENV_HOUSE_CREAM");
        int matRoof    = MatByName("MAT_ENV_HOUSE_ROOF");
        int matShut    = MatByName("MAT_ENV_SHUTTERS");
        int matGlass   = MatByName("MAT_ENV_GLASS");
        int matGPole   = MatByName("MAT_ENV_GLTF_POLE");
        int matGIns    = MatByName("MAT_ENV_GLTF_INS");
        int matGShrb   = MatByName("MAT_ENV_GLTF_SHRUB");
        int matSteel   = MatByName("MAT_ENV_STEEL");
        int matWire    = MatByName("MAT_ENV_WIRE");
        int matPole    = MatByName("MAT_SIGN_POLE");
        int matDoppiaC = MatByName("MAT_SIGN_DOPPIAC");
        int mat50      = MatByName("MAT_SIGN_50");

        // New SP74 authentic road sign textures (hd_15.png, hd_37.png!)
        kb.AddTexture("s3_sign_slippery.dds", SignSlippery(), true);
        kb.AddTexture("s3_sign_ice.dds",      SignIceBlue(), false);
        kb.AddTexture("s3_sign_400m.dds",     SignDistPanel("↑ 400 m ↑"), false);
        kb.AddTexture("s3_sign_500m.dds",     SignDistPanel("↑ 500 m ↑"), false);
        kb.AddTexture("s3_sign_sabbioni.dds", SignDistPanel("CORTE TOSINA →"), false);

        int matSlip    = kb.AddMaterial("MAT_S3_SIGN_SLIP",  "ksPerPixelAT", "s3_sign_slippery.dds", true,  0.40f, 0.30f, 0.14f, 20f);
        int matIce     = kb.AddMaterial("MAT_S3_SIGN_ICE",   "ksPerPixel",   "s3_sign_ice.dds",      false, 0.38f, 0.28f, 0.14f, 18f);
        int mat400m    = kb.AddMaterial("MAT_S3_SIGN_400M",  "ksPerPixel",   "s3_sign_400m.dds",     false, 0.40f, 0.30f, 0.12f, 16f);
        int mat500m    = kb.AddMaterial("MAT_S3_SIGN_500M",  "ksPerPixel",   "s3_sign_500m.dds",     false, 0.40f, 0.30f, 0.12f, 16f);
        int matSabSign = kb.AddMaterial("MAT_S3_SIGN_SABB",  "ksPerPixel",   "s3_sign_sabbioni.dds", false, 0.40f, 0.30f, 0.12f, 16f);

        var gltfPole  = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"modular_electricity_poles\modular_electricity_poles_1k.gltf"), "pole");
        var gltfIns   = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"modular_electricity_poles\modular_electricity_poles_1k.gltf"), "connection_single_01");
        var gltfShrub = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"shrub_02\shrub_02_1k.gltf"), "shrub_02_b");

        int matSideSh = MatByName("MAT_SHOULDER_DIRT");
        int matLine   = MatByName("MAT_ROAD_LINES");
        var mSideAsp = new MeshAcc { Name = "0SIDE_s3_asphalt", MatIdx = matSideAsp, CastShadows = false };
        var mSideGrv = new MeshAcc { Name = "0SIDE_s3_gravel",  MatIdx = matSideGrv, CastShadows = false };
        var mSideSh3 = new MeshAcc { Name = "0SIDE_s3_skirts",  MatIdx = matSideSh,  CastShadows = false };
        var mLines   = new MeshAcc { Name = "0ROAD_s3_lines",   MatIdx = matLine,    CastShadows = false };
        var mSPole   = new MeshAcc { Name = "0SIGN_s3_poles",   MatIdx = matPole };
        var mSDop    = new MeshAcc { Name = "0SIGN_s3_doppia",  MatIdx = matDoppiaC };
        var mSSlip   = new MeshAcc { Name = "0SIGN_s3_slip",    MatIdx = matSlip };
        var mSIce    = new MeshAcc { Name = "0SIGN_s3_ice",     MatIdx = matIce };
        var mS400    = new MeshAcc { Name = "0SIGN_s3_400m",    MatIdx = mat400m };
        var mS500    = new MeshAcc { Name = "0SIGN_s3_500m",    MatIdx = mat500m };
        var mSSab    = new MeshAcc { Name = "0SIGN_s3_sabb",    MatIdx = matSabSign };
        var mS50     = new MeshAcc { Name = "0SIGN_s3_50",      MatIdx = mat50 };

        var mOak    = new ChunkedMesh("0ENV3_trees_oak",    matOak,   true,  true);
        var mPop    = new ChunkedMesh("0ENV3_trees_poplar", matPop,   true,  true);
        var mPine   = new ChunkedMesh("0ENV3_trees_pine",   matPine,  true,  true);
        var mCyp    = new ChunkedMesh("0ENV3_cypress",      matCyp,   true,  true);
        var mRob    = new ChunkedMesh("0ENV3_trees_robinia",matRob,   true,  true);
        var mCarp   = new ChunkedMesh("0ENV3_trees_carpino",matCarp,  true,  true);
        var mOlivo  = new ChunkedMesh("0ENV3_trees_olivo",  matOlivo, true,  true);
        var mBush   = new ChunkedMesh("0ENV3_bushes_bank",  matBush,  true,  true);
        var mHedge  = new ChunkedMesh("0ENV3_hedges",       matHedge,  true,  true);
        var mHSolid = new ChunkedMesh("0ENV3_hedges_solid", matHSolid, true,  false);
        var mCorn   = new ChunkedMesh("0ENV3_corn",         matCorn,  true,  true);
        var mVine   = new ChunkedMesh("0ENV3_vineyards",    matVine,  true,  true);
        var mBark   = new ChunkedMesh("0ENV3_trunks",       matBark,  true,  false);
        var mStone  = new ChunkedMesh("0ENV3_stone",        matStoneB,true,  false);
        var mOchre  = new ChunkedMesh("0ENV3_villas_ochre", matOchre, true,  false);
        var mCream  = new ChunkedMesh("0ENV3_villas_cream", matCream, true,  false);
        var mRoof   = new ChunkedMesh("0ENV3_villas_roof",  matRoof,  true,  false);
        var mShut   = new ChunkedMesh("0ENV3_villas_shut",  matShut,  true,  false);
        var mGlass  = new ChunkedMesh("0ENV3_villas_glas",  matGlass, false, false);
        var mGPole  = new ChunkedMesh("0ENV3_gltf_poles",   matGPole, true,  true);
        var mGIns   = new ChunkedMesh("0ENV3_gltf_insul",   matGIns,  true,  true);
        var mGShrb  = new ChunkedMesh("0ENV3_gltf_shrubs",  matGShrb, true,  true);
        var mSteel  = new ChunkedMesh("0ENV3_hv_pylons",    matSteel, true,  false);
        var mWire   = new ChunkedMesh("0ENV3_wires",        matWire,  false, false);

        // 1) BUILD SP74 SIDE ROADS CLEANLY (edge-trimmed, grounded embankment skirts -> ZERO floating slabs!)
        List<List<double[]>> aspPolys, grvPolys;
        GetSideRoadPolys(out aspPolys, out grvPolys);
        for (int i = 0; i < aspPolys.Count; i++)
            BuildPolish.BuildCleanSideRoad(terBeforeCarve, mSideAsp, mSideSh3, aspPolys[i], 0.018, 0.65, 5.5, true, true, "S3_Asp_" + i);
        for (int i = 0; i < grvPolys.Count; i++)
            BuildPolish.BuildCleanSideRoad(terBeforeCarve, mSideGrv, mSideSh3, grvPolys[i], 0.016, 0.45, 5.0, false, true, "S3_Grv_" + i);

        // 1b) REAL SP74 / STRADA MOSCATELLO WHITE ROAD MARKINGS (continuous edges ±3.15m + dashed/solid center line!)
        {
            double stepM = 4.0, edgeHW = 0.065, ctrHW = 0.060, yLiftL = 0.036;
            Func<double, bool> isSolidCenter = d => (d >= 4455 && d <= 4565) || (d >= 4795 && d <= 5255) || (d >= 5420 && d <= 5660);
            foreach (double latSign in new double[] { -1.0, +1.0 }) {
                var run = new List<double[]>();
                for (double d = 4280; d <= 5925; d += stepM) {
                    if (latSign > 0 && d >= 5274 && d <= 5298) {
                        if (run.Count >= 2) AddRoadStrip(ter, mLines, run, yLiftL, 4.0);
                        run.Clear(); continue;
                    }
                    double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
                    double px = x + rx * (latSign * 3.15), pz = z + rz * (latSign * 3.15);
                    if (BuildPolish.IsNearSideRoad(px, pz, 0.5)) {
                        if (run.Count >= 2) AddRoadStrip(ter, mLines, run, yLiftL, 4.0);
                        run.Clear(); continue;
                    }
                    run.Add(new double[] { px, pz, edgeHW });
                }
                if (run.Count >= 2) AddRoadStrip(ter, mLines, run, yLiftL, 4.0);
            }
            // Center line: continuous on blind curves/crests, dashed (4m paint / 5m gap) on straights/open stretches
            {
                var run = new List<double[]>();
                double dashPos = 0.0;
                for (double d = 4290; d <= 5915; d += 2.0) {
                    bool paint = isSolidCenter(d) || ((dashPos % 9.0) < 4.0);
                    dashPos += 2.0;
                    double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
                    if (paint) {
                        run.Add(new double[] { x, z, ctrHW });
                    } else {
                        if (run.Count >= 2) AddRoadStrip(ter, mLines, run, yLiftL, 4.0);
                        run.Clear();
                    }
                }
                if (run.Count >= 2) AddRoadStrip(ter, mLines, run, yLiftL, 4.0);
            }
            // Edge lines along SP74 West continuation (aspPolys[0], starting 8m past junction mouth)
            if (aspPolys.Count > 0 && aspPolys[0].Count > 4) {
                var w = aspPolys[0];
                foreach (double latSign in new double[] { -1.0, +1.0 }) {
                    var er = new List<double[]>();
                    double accL = 0;
                    for (int i = 1; i < w.Count; i++) {
                        double dx = w[i][0] - w[i - 1][0], dz = w[i][1] - w[i - 1][1];
                        double sl = Math.Sqrt(dx * dx + dz * dz); accL += sl;
                        if (accL < 8.0 || sl < 0.01) continue;
                        double rx = -dz / sl, rz = dx / sl;
                        er.Add(new double[] { w[i][0] + rx * (latSign * 3.15), w[i][1] + rz * (latSign * 3.15), edgeHW });
                    }
                    if (er.Count >= 2) AddRoadStrip(ter, mLines, er, yLiftL, 4.0);
                }
            }
        }

        var rnd = new Random(6064);
        int treeCount = 0, cypCount = 0;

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
        Action<double, double, Action<double, double, double, double, double, double, double>> AtRoad = (d, lat, fn) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double px = x + rx * lat, pz = z + rz * lat, py = ter.SampleY(px, pz, y);
            fn(px, py, pz, fx, fz, rx, rz);
        };

        // =========================================================================
        // 2) ALL OBSERVED SP74 ROAD SIGNS (hd_15.png, hd_37.png, sheet_3, sheet_4)
        // =========================================================================
        // S20 (015s, d=4315m, hd_15.png): Doppia Curva + 400m on right corn edge (past SP74 West junction!)
        AtRoad(4315, +4.4, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.45, z, 0.032, 8);
            AddSignPlate(mSDop, mSPole, x, y + 2.22, z, 0.88, 0.80, -fx, -fz, 0);
            AddSignPlate(mS400, mSPole, x, y + 1.56, z, 0.72, 0.28, -fx, -fz, 0);
        });
        // S21 (037s, d=5035m, hd_37.png): Iconic 4-panel stack: Slippery + Blue Snowflakes + 500m!
        AtRoad(5035, +4.4, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.75, z, 0.034, 8);
            AddSignPlate(mSSlip, mSPole, x, y + 2.48, z, 0.88, 0.80, -fx, -fz, 0);
            AddSignPlate(mSIce,  mSPole, x, y + 1.84, z, 0.78, 0.38, -fx, -fz, 0);
            AddSignPlate(mS500,  mSPole, x, y + 1.42, z, 0.78, 0.28, -fx, -fz, 0);
        });
        // S22 (039s-041s, d=5105m): Doppia Curva on right edge!
        AtRoad(5105, +4.4, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.35, z, 0.032, 8);
            AddSignPlate(mSDop, mSPole, x, y + 2.12, z, 0.86, 0.78, -fx, -fz, 0);
        });
        // S23 (048s-049s, d=5265m): White signboard at Strada Sabbioni / Corte di Tosina junction!
        AtRoad(5265, +5.0, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.30, z, 0.034, 8);
            AddSignPlate(mSSab, mSPole, x, y + 1.88, z, 1.35, 0.75, -fx, -fz, 0);
        });
        // S24 (065s, d=5560m): 50 sign on right edge!
        AtRoad(5560, +4.4, (x, y, z, fx, fz, rx, rz) => {
            mSPole.AddCylinder(x, y - 0.35, y + 2.30, z, 0.032, 8);
            AddSignPlate(mS50, mSPole, x, y + 2.02, z, 0.62, 0.62, -fx, -fz, 0);
        });

        // =========================================================================
        // 3) RECOGNIZABLE 3D VILLAS & FARMHOUSES ALONG SP74 (replacing rough OSM boxes!)
        // =========================================================================
        // A) 22 SP74 (021s-023s, d=4465..4505m, right side): Low white country villa + ochre terrace house behind trimmed hedge!
        AddVilla3D(ter, mCream, mRoof, mStone, mShut, mGlass, 114.0, 49.2, 18.0, 10.5, 4.4, 6.2, 0.25, false);
        AddVilla3D(ter, mOchre, mRoof, mStone, mShut, mGlass, 145.3, 61.8, 15.5, 10.0, 6.2, 8.2, 0.25, true);

        // B) 8 SP74 / CORTE DI TOSINA (045s, d=5215m, left side, hd_45.png!): Ochre 2-story villa with front balcony + HUGE umbrella pine!
        AddVilla3D(ter, mOchre, mRoof, mStone, mShut, mGlass, 688.6, 375.8, 18.5, 11.5, 6.4, 8.6, -0.58, true);
        AddVilla3D(ter, mOchre, mRoof, mStone, mShut, mGlass, 719.7, 390.2, 13.0,  9.5, 5.8, 7.6, -0.58, false);
        PlaceTreeD(5225, -5.8, 16.5, 6.2, 2, true); // Iconic huge tall pine right beside 8 SP74 gate (hd_45.png!)
        PlaceShrubD(5210, -5.2, 1.5); PlaceShrubD(5234, -5.2, 1.4);

        // C) White 2-story house on left bend (051s, d=5313m, sheet_4.png!)
        AddVilla3D(ter, mCream, mRoof, mStone, mShut, mGlass, 763.5, 407.3, 14.0, 10.0, 6.4, 8.4, -0.25, false);

        // D) 6 SP74 (052s-054s, right side, hd_53.png!): Ochre-yellow 2-story villa with balcony + white agricultural barn beside it!
        {
            double x, z, y, fx, fz, rx, rz; RoadPose(5385, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddVilla3D(ter, mOchre, mRoof, mStone, mShut, mGlass, x + rx * 28, z + rz * 28, 14.5, 10.5, 6.6, 8.8, 0.12, true);
            AddVilla3D(ter, mCream, mRoof, mStone, mShut, mGlass, x + rx * 45 + fx * 12, z + rz * 45 + fz * 12, 16.0, 9.5, 4.4, 5.8, 0.12, false);
        }

        // E) Houses along 5505..5550m left (behind wooded bank)
        AddVilla3D(ter, mOchre, mRoof, mStone, mShut, mGlass, 982.4, 404.2, 16.0, 10.0, 6.0, 8.0, 0.08, false);
        AddVilla3D(ter, mCream, mRoof, mStone, mShut, mGlass, 1003.9, 406.4, 13.0, 9.5, 5.6, 7.4, 0.08, false);

        // =========================================================================
        // 4) FULL FRAME-BY-FRAME ENVIRONMENT ON SP74 (010s -> 092s, d=4110..5958m)
        // =========================================================================

        // 010s-017s (d=4290..4375m, past SP74 West junction!): Tall cornfields BOTH sides -> open green meadow + dense treeline ahead
        AddCornField(ter, mCorn, 4285, 4355, -1, 5.2, 2.35);
        AddCornField(ter, mCorn, 4298, 4365, +1, 5.4, 2.35);
        AddTreeBelt(4260, 4365, -1, 18.0, 32.0, 14.0, 1, false); // Distant woodland clump visible left in hd_15.png!

        // 018s-028s (d=4365..4670m): Shady trees -> 22 SP74 villas behind solid trimmed hedge right -> ICONIC LONE OAK ON CREST!
        AddTreeBelt(4365, 4445, -1, 6.0, 13.0, 9.0, 2, false);
        AddTreeBelt(4365, 4440, +1, 6.0, 13.0, 9.0, 2, false);
        AddTrimmedHedge(ter, mHSolid, mHedge, 4445, 4535, +5.2, 2.0, 1.2, 5.0, 0);
        AddTreeBelt(4445, 4515, -1, 6.5, 14.0, 10.0, 1, false);
        PlaceTreeD(4585, +6.2, 13.5, 5.6, 0, false);
        AddTreeBelt(4565, 4635, +1, 10.0, 18.0, 12.0, 1, false);

        // 029s-035s (d=4670..4965m): Tall slender Italian cypresses -> organic wild bush woodland wall right!
        PlaceCypD(4725, +5.8, 14.0, 1.70);
        PlaceCypD(4735, +6.4, 13.0, 1.60);
        PlaceCypD(4785, +5.6, 13.8, 1.68);
        PlaceTreeD(4715, -6.8, 10.5, 4.4, 0, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 4800, 4965, +5.4, 1.2, 2.2, 3.1);
        AddTreeBelt(4800, 4965, +1, 6.2, 14.0, 9.0, 2, false);

        // 036s-047s (d=4965..5255m): LONG GARDA VINEYARD LEFT + iconic tall pines left + organic wild bush/woodland wall right!
        AddVineyard(ter, mVine, mBark, 4965, 5145, -1, 6.0, 10, 3.2);
        PlaceTreeD(5135, -7.2, 14.5, 5.2, 2, true);
        PlaceTreeD(5152, -8.5, 13.8, 4.8, 2, true);
        AddWildBushBelt(ter, mBush, mOak, rnd, 4965, 5255, +5.4, 1.2, 2.2, 3.0);
        AddTreeBelt(4965, 5255, +1, 6.4, 15.0, 9.0, 2, false);

        // 048s-058s (d=5255..5490m): Strada Sabbioni -> shady trees right -> solid trimmed hedge left (hd_53.png!) + lone tree -> shady stretch!
        AddTreeBelt(5260, 5310, +1, 6.5, 14.0, 9.0, 2, false);
        AddTrimmedHedge(ter, mHSolid, mHedge, 5330, 5405, -5.0, 2.1, 1.2, 5.0, 0);
        PlaceTreeD(5415, -5.6, 14.8, 5.2, 0, true);
        AddTreeBelt(5425, 5495, +1, 6.0, 14.0, 9.0, 2, false);
        AddTreeBelt(5430, 5495, -1, 6.2, 13.0, 10.0, 1, false);

        // 059s-069s (d=5495..5655m): Tall wooded bank LEFT with organic wild bushes + LONG SUNLIT GARDA VINEYARD RIGHT!
        AddTreeBelt(5495, 5655, -1, 6.0, 14.5, 8.5, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 5495, 5655, -5.4, 1.2, 2.2, 3.1);
        AddVineyard(ter, mVine, mBark, 5510, 5635, +1, 6.0, 10, 3.2);
        {
            var poles = new List<double[]>();
            for (double d = 5505; d <= 5895; d += 48.0) { double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz); poles.Add(new double[] { x - rx * 4.9, z - rz * 4.9 }); }
            AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, poles, 7.6, 2);
        }

        // 070s-080s (d=5655..5815m): 2 HV STEEL PYLONS + cables crossing SP74 (070s, 073s, 075s!) + lone oak on curve (073s-074s) + GARDA VINEYARD RIGHT (075s-080s!)
        {
            double x, z, y, fx, fz, rx, rz;
            RoadPose(5695, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x + rx * 38, z + rz * 38, 0.45, 27.0, -80, 48);
            RoadPose(5770, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x - rx * 42, z - rz * 42, 0.45, 27.0, 80, -48);
        }
        PlaceTreeD(5675, -5.8, 13.0, 5.2, 0, true);
        PlaceTreeD(5735, -6.2, 12.2, 4.8, 0, false); // Lone prominent round oak at curve (073s-074s!)
        AddVineyard(ter, mVine, mBark, 5745, 5815, +1, 5.8, 10, 3.2);

        // 081s-092s (d=5815..5935m): Final sprint into Bivio Est -> tall cornfield LEFT (082s-087s) + lone tree right + seamless join to giant Bivio Est platano!
        AddCornField(ter, mCorn, 5820, 5915, -1, 5.4, 2.35);
        PlaceTreeD(5875, +6.5, 11.2, 4.4, 0, false);
        AddTreeBelt(5820, 5910, +1, 48.0, 68.0, 16.0, 1, false); // Distant horizon treeline visible right in 082s-086s!

        // Flush all S3 meshes into kb!
        var staticMeshes = new MeshAcc[] { mSideAsp, mSideGrv, mSideSh3, mLines, mSPole, mSDop, mSSlip, mSIce, mS400, mS500, mSSab, mS50 };
        int totV = 0, totT = 0, mCnt = 0;
        foreach (var ma in staticMeshes) {
            if (ma.I.Count == 0) continue;
            var node = ma.ToNode(ma.Name.Contains("poles") || ma.Name.StartsWith("0SIDE_"));
            kb.Nodes.Add(node); totV += node.VCount; totT += node.Idx.Length / 3; mCnt++;
        }
        var groups = new ChunkedMesh[] { mOak, mPop, mPine, mCyp, mRob, mCarp, mOlivo, mBush, mHedge, mHSolid, mCorn, mVine, mBark, mStone, mOchre, mCream, mRoof, mShut, mGlass, mGPole, mGIns, mGShrb, mSteel, mWire };
        foreach (var grp in groups) foreach (var ma in grp.Chunks) {
            if (ma.I.Count == 0) continue;
            var node = grp.PreserveNormals ? ma.ToNodePreserveNormals() : ma.ToNode(ma.Name.Contains("trunks"));
            kb.Nodes.Add(node); totV += node.VCount; totT += node.Idx.Length / 3; mCnt++;
        }
        log.AppendLine(string.Format("Merged Third Third (SP74 / Strada Moscatello -> Bivio Est) into scenery_streetview.kn5: {0} meshes, {1:N0} verts, {2:N0} tris ({3} trees, {4} cypresses, 9 detailed 3D villas/barns, 5 SP74 signs, 2 HV pylons)", mCnt, totV, totT, treeCount, cypCount));
    }
}
