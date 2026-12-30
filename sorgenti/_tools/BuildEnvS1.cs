using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Text;

public static class BuildEnvS1 {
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
            if (Chunks.Count == 0 || Chunks[Chunks.Count - 1].VCount + needVerts > 48000) {
                Chunks.Add(new MeshAcc { Name = baseName + "_" + Chunks.Count, MatIdx = matIdx, CastShadows = shadows });
            }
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

    static Bitmap TexSolid(Color c) {
        var bmp = new Bitmap(64, 64, PixelFormat.Format32bppArgb);
        using (var g = Graphics.FromImage(bmp)) g.Clear(c);
        return bmp;
    }

    // ==================== VOLUMETRIC 3D TREES WITH SPHERICAL HEMISPHERICAL NORMALS & NATURAL TRUNK LEAN ====================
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

    static void AddTree3D(TerrainSampler ter, ChunkedMesh canopyM, ChunkedMesh trunkM, double x, double z, double height, double radius, double rotRad, bool tallTrunk, double leanX = 0, double leanZ = 0, bool bypassSideCheck = false) {
        if (!bypassSideCheck && BuildPolish.IsNearSideRoad(x, z, 3.8)) return;
        double y0 = ter.SampleY(x, z, 40.0) - 0.28;
        double trR = Math.Max(0.14, radius * 0.062);
        double trTopF = tallTrunk ? 0.36 : 0.28;
        AddTiltedTrunk(trunkM.Cur(60), x, y0, z, x + leanX * trTopF, y0 + height * trTopF, z + leanZ * trTopF, trR * 1.18, trR * 0.72, 7);

        // 3 crossed vertical photorealistic sprite planes at 60 deg tilting naturally with the trunk!
        var cm = canopyM.Cur(48);
        int sv = cm.VCount;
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
        var cm = cypM.Cur(32);
        int sv = cm.VCount;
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
        if (flip) {
            sm.AddTri(i0, i2, i1); sm.AddTri(i0, i3, i2); sm.AddTri(i0, i4, i3);
        } else {
            sm.AddTri(i0, i1, i2); sm.AddTri(i0, i2, i3); sm.AddTri(i0, i3, i4);
        }
    }

    // 100% GAP-FREE SOLID CHAMFERED TRIMMED HEDGE with closed start/end caps and side-road clearance!
    static void AddTrimmedHedge(TerrainSampler ter, ChunkedMesh solidM, ChunkedMesh crestM, double d0, double d1, double latRight, double height, double thickness, double stepM, double yOffset) {
        double[][] prev = null; double vAcc = 0;
        double ht = thickness * 0.5;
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
                new double[] { hx - rx * ht,        yg,                hz - rz * ht },
                new double[] { hx - rx * ht * 0.92, yg + height * 0.80, hz - rz * ht * 0.92 },
                new double[] { hx,                  yg + height,        hz },
                new double[] { hx + rx * ht * 0.92, yg + height * 0.80, hz + rz * ht * 0.92 },
                new double[] { hx + rx * ht,        yg,                hz + rz * ht }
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
                cm.AddQuad(
                    new double[] { prev[2][0], prev[2][1] - height * 0.42, prev[2][2] },
                    new double[] { cur[2][0],  cur[2][1]  - height * 0.42, cur[2][2] },
                    new double[] { cur[2][0],  cur[2][1]  + height * 0.20, cur[2][2] },
                    new double[] { prev[2][0], prev[2][1] + height * 0.20, prev[2][2] },
                    u0, 0.0, u1, 0.42, true);
                PbrTexKit.ApplySphericalNormals(cm, sv, hx, yg + height * 0.5, hz, 2.5);
                vAcc += stepM;
            }
            prev = cur;
        }
        if (prev != null) CloseHedgeCap(solidM, prev, true);
    }

    // DEDICATED EMBANKMENT WILD BRAMBLE/HAWTHORN BUSH BELT (wide mounds flush onto sloped embankments, clearing all side roads!)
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
            var bm = (rnd.NextDouble() < 0.80 ? bushM : altShrubM).Cur(48);
            int sv = bm.VCount;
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

    static void AddRoadStoneWall(TerrainSampler ter, ChunkedMesh stoneM, double d0, double d1, double latRight, double height, double thickness, double stepM) {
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
            stoneM.Cur(24).AddBoxClean(mx, wy - 0.5, mz, segL, height + 0.5, thickness, yaw, 2.2, true, false);
        }
    }

    // Lush 5-row staggered wavy parallel corn rows (ZERO perpendicular cross-quad stripes!) + clean side-road breaks!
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
                    var cm = cornM.Cur(16);
                    int sv = cm.VCount;
                    cm.AddQuad(prevB, curB, curT, prevT, uAcc / 3.4, 0, (uAcc + step) / 3.4, 1, true);
                    for (int v = sv; v < cm.VCount; v++) { cm.V[v * 11 + 3] = 0f; cm.V[v * 11 + 4] = 0.92f; cm.V[v * 11 + 5] = 0.38f; }
                    uAcc += step;
                }
                prevB = curB; prevT = curT;
            }
        }
    }

    // Vineyard rows cleanly clipped away from EVERY side road (fixes Fattoria Pepe 012s/230s!)
    static void AddVineyard(TerrainSampler ter, ChunkedMesh vineM, ChunkedMesh postM, double d0, double d1, int sideSign, double startLat, int rowCount, double rowSpacing) {
        double rowLen = rowCount * rowSpacing;
        for (double d = d0; d <= d1; d += 3.2) {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            double[] prevB = null, prevT = null; double uAcc = 0;
            int segs = 5; double segL = rowLen / segs;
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

    // REAL Poly Haven 3D glTF Electricity Poles + Insulators + 3D Catenary Wires!
    static void AddRealGltfPowerLine(TerrainSampler ter, GltfMeshData gltfPole, GltfMeshData gltfIns, ChunkedMesh poleM, ChunkedMesh insM, ChunkedMesh wireM, List<double[]> polePts, double poleH, int wireCount) {
        var tops = new List<double[]>();
        for (int i = 0; i < polePts.Count; i++) {
            double x = polePts[i][0], z = polePts[i][1], yg = ter.SampleY(x, z, 40.0);
            double yaw = 0;
            if (i + 1 < polePts.Count) yaw = Math.Atan2(-(polePts[i + 1][1] - z), polePts[i + 1][0] - x);
            else if (i > 0) yaw = Math.Atan2(-(z - polePts[i - 1][1]), x - polePts[i - 1][0]);
            GltfLoader.AddInstance(poleM.Cur(gltfPole.VCount + 16), gltfPole, x, yg - 0.35, z, poleH + 0.35, yaw);
            // Mount real 3D ceramic insulator bracket near pole top!
            GltfLoader.AddInstance(insM.Cur(gltfIns.VCount + 16), gltfIns, x, yg + poleH - 0.45, z, 0.42, yaw + Math.PI / 2);
            tops.Add(new double[] { x, yg + poleH - 0.24, z });
        }
        for (int i = 0; i + 1 < tops.Count; i++) {
            var a = tops[i]; var b = tops[i + 1];
            double dx = b[0] - a[0], dz = b[2] - a[2], dist = Math.Sqrt(dx * dx + dz * dz);
            double sag = Math.Min(1.5, dist * 0.022);
            int segs = 6;
            for (int w = 0; w < wireCount; w++) {
                double wOff = (w - (wireCount - 1) * 0.5) * 0.36;
                double nx = -dz / Math.Max(1, dist) * wOff, nz = dx / Math.Max(1, dist) * wOff;
                for (int s = 0; s < segs; s++) {
                    double t0 = (double)s / segs, t1 = (double)(s + 1) / segs;
                    double y0 = a[1] * (1 - t0) + b[1] * t0 - sag * 4 * t0 * (1 - t0);
                    double y1 = a[1] * (1 - t1) + b[1] * t1 - sag * 4 * t1 * (1 - t1);
                    double x0 = a[0] + dx * t0 + nx, z0 = a[2] + dz * t0 + nz;
                    double x1 = a[0] + dx * t1 + nx, z1 = a[2] + dz * t1 + nz;
                    double rW = 0.032;
                    wireM.Cur(8).AddQuad(new double[] { x0, y0 - rW, z0 }, new double[] { x1, y1 - rW, z1 }, new double[] { x1, y1 + rW, z1 }, new double[] { x0, y0 + rW, z0 }, 0, 0, 1, 1, true);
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
            for (int c = 0; c < 4; c++) {
                int c2 = (c + 1) % 4;
                Strut(b[c], u[c], 0.22); Strut(u[c], u[c2], 0.15); Strut(b[c], u[c2], 0.13); Strut(b[c2], u[c], 0.13);
            }
        }
        double[] armH = { height * 0.68, height * 0.86 };
        double[] armW = { 4.8, 3.8 };
        for (int ai = 0; ai < 2; ai++) {
            double ah = armH[ai], aw = armW[ai];
            var tipL = L(-aw, ah, 0); var tipR = L(aw, ah, 0);
            Strut(L(-0.8, ah - 0.8, 0), tipL, 0.16); Strut(L(-0.6, ah + 0.9, 0), tipL, 0.14);
            Strut(L(0.8, ah - 0.8, 0), tipR, 0.16);  Strut(L(0.6, ah + 0.9, 0), tipR, 0.14);
            foreach (var tip in new double[][] { tipL, tipR }) {
                foreach (double dir in new double[] { -1.0, 1.0 }) {
                    double ex = tip[0] + wireSpanX * dir, ez = tip[2] + wireSpanZ * dir;
                    int segs = 6; double sag = 3.2;
                    for (int s = 0; s < segs; s++) {
                        double t0 = (double)s / segs, t1 = (double)(s + 1) / segs;
                        double x0 = tip[0] + (ex - tip[0]) * t0, z0 = tip[2] + (ez - tip[2]) * t0;
                        double x1 = tip[0] + (ex - tip[0]) * t1, z1 = tip[2] + (ez - tip[2]) * t1;
                        double y0 = tip[1] - sag * 4 * t0 * (1 - t0), y1 = tip[1] - sag * 4 * t1 * (1 - t1);
                        wireM.Cur(8).AddQuad(new double[] { x0, y0 - 0.055, z0 }, new double[] { x1, y1 - 0.055, z1 }, new double[] { x1, y1 + 0.055, z1 }, new double[] { x0, y0 + 0.055, z0 }, 0, 0, 1, 1, true);
                    }
                }
            }
        }
    }

    // UPGRADED ARCHITECTURAL 3D ITALIAN FARMHOUSE (Real 3D stone plinth + recessed dark glass windows + 3D shutters + 3D stone sills + overhanging coppi roof + chimney!)
    static void AddHouse3D(TerrainSampler ter, ChunkedMesh wallM, ChunkedMesh roofM, ChunkedMesh stoneM, ChunkedMesh shutterM, ChunkedMesh glassM, double cx, double cz, double len, double wid, double hWall, double hRidge, double yaw, bool isTower, bool chimney) {
        double yg = ter.SampleY(cx, cz, 50.0);
        double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { cx + lx * cs + lz * sn, yg + ly, cz - lx * sn + lz * cs };
        double hx = len / 2, hz = wid / 2;

        // 1) Stone foundation plinth + main plastered body
        stoneM.Cur(32).AddBoxClean(cx, yg - 2.4, cz, len + 0.28, 3.05, wid + 0.28, yaw, 2.5, true, false);
        wallM.Cur(32).AddBoxClean(cx, yg + 0.55, cz, len, hWall - 0.55, wid, yaw, 4.5, false, false);

        // 2) Plastered gables
        Action<double[], double[], double[]> tri = (p0, p1, p2) => {
            var wm = wallM.Cur(4);
            int a = wm.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
            int b = wm.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 2, 0);
            int c = wm.AddVert(p2[0], p2[1], p2[2], 0, 1, 0, 1, 0.7);
            wm.AddTri(a, b, c);
        };
        tri(L(hx, hWall, hz), L(hx, hWall, -hz), L(hx, hRidge, 0));
        tri(L(-hx, hWall, -hz), L(-hx, hWall, hz), L(-hx, hRidge, 0));

        // 3) Real 3D Windows + Stone Sills + Open Wooden Shutters on BOTH long facades & ends!
        int floors = isTower ? 3 : 2;
        int winCols = Math.Max(2, (int)Math.Round(len / 3.4));
        for (int fl = 0; fl < floors; fl++) {
            double wy = 1.45 + fl * ((hWall - 2.2) / Math.Max(1, floors - 0.5));
            if (wy + 1.3 > hWall) continue;
            for (int c = 0; c < winCols; c++) {
                double lx = -hx + len * (c + 0.5) / winCols;
                foreach (int side in new int[] { -1, +1 }) {
                    double lz = side * (hz + 0.04);
                    // Dark glass pane
                    var gp = L(lx, wy, lz);
                    glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 0.96, 1.25, 0.08, yaw, 1.0, false, false);
                    // Stone window sill below
                    var sp = L(lx, wy - 0.10, side * (hz + 0.09));
                    stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 1.18, 0.12, 0.22, yaw, 1.2, true, true);
                    // Left & Right 3D open wooden shutters!
                    var shL = L(lx - 0.70, wy, side * (hz + 0.07));
                    var shR = L(lx + 0.70, wy, side * (hz + 0.07));
                    shutterM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.42, 1.26, 0.08, yaw, 1.4, true, false);
                    shutterM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.42, 1.26, 0.08, yaw, 1.4, true, false);
                }
            }
            // End-facade windows (2 per floor)
            foreach (int endS in new int[] { -1, +1 }) {
                var gp = L(endS * (hx + 0.04), wy, 0);
                glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 0.08, 1.25, 0.96, yaw, 1.0, false, false);
                var sp = L(endS * (hx + 0.09), wy - 0.10, 0);
                stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 0.22, 0.12, 1.18, yaw, 1.2, true, true);
                var shL = L(endS * (hx + 0.07), wy, -0.70);
                var shR = L(endS * (hx + 0.07), wy, +0.70);
                shutterM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.08, 1.26, 0.42, yaw, 1.4, true, false);
                shutterM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.08, 1.26, 0.42, yaw, 1.4, true, false);
            }
        }

        // 4) Ground-floor wooden entrance door + stone threshold, overhanging terracotta coppi roof + wooden under-eave soffits + corner downspouts + chimney
        {
            var df = L(0, 0.0, hz + 0.06);
            stoneM.Cur(24).AddBoxClean(df[0], df[1], df[2], 1.50, 2.40, 0.14, yaw, 1.5, true, false);
            shutterM.Cur(24).AddBoxClean(df[0], df[1] + 0.06, df[2], 1.16, 2.26, 0.18, yaw, 1.6, true, false);
            foreach (double cxOff in new double[] { -hx + 0.08, hx - 0.08 }) {
                var dsp = L(cxOff, 0.0, hz + 0.08);
                glassM.Cur(24).AddBoxClean(dsp[0], dsp[1], dsp[2], 0.08, hWall, 0.08, yaw, 1.0, false, false);
            }
        }
        double oh = 0.55, rTh = 0.18, eY = hWall - oh * (hRidge - hWall) / hz;
        var rm = roofM.Cur(48);
        rm.AddQuad(L(-hx - oh, eY + rTh, hz + oh), L(hx + oh, eY + rTh, hz + oh), L(hx + oh, hRidge + rTh, 0), L(-hx - oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        rm.AddQuad(L(hx + oh, eY + rTh, -hz - oh), L(-hx - oh, eY + rTh, -hz - oh), L(-hx - oh, hRidge + rTh, 0), L(hx + oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        shutterM.Cur(16).AddQuad(L(hx + oh, eY, hz + oh), L(-hx - oh, eY, hz + oh), L(-hx - oh, hRidge, 0), L(hx + oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        shutterM.Cur(16).AddQuad(L(-hx - oh, eY, -hz - oh), L(hx + oh, eY, -hz - oh), L(hx + oh, hRidge, 0), L(-hx - oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        var rc = L(0, hRidge + rTh - 0.04, 0);
        roofM.Cur(24).AddBoxClean(rc[0], rc[1], rc[2], len + 2 * oh, 0.18, 0.26, yaw, 1.5, true, false);
        if (chimney) {
            var cp = L(hx * 0.42, hRidge - 0.4, hz * 0.25);
            wallM.Cur(24).AddBoxClean(cp[0], cp[1], cp[2], 0.68, 1.55, 0.68, yaw, 2.0, true, false);
            roofM.Cur(24).AddBoxClean(cp[0], cp[1] + 1.52, cp[2], 0.84, 0.14, 0.84, yaw, 1.0, true, true);
        }
    }

    // ==================== APPEND PHOTOREALISTIC ENVIRONMENT DIRECTLY INTO scenery_streetview.kn5 ====================
    public static void AppendTo(string projectDir, Kn5 k, Kn5Builder kb, StringBuilder log) {
        string phTex = Path.Combine(projectDir, @"_assets_cc0\tex");
        string phMod = Path.Combine(projectDir, @"_assets_cc0\models");

        BuildCCW(k);
        var ter = new TerrainSampler();
        foreach (var n in k.Root.Children)
            if (n.Cls == 2 && (n.Name.StartsWith("7GRASS_") || n.Name.StartsWith("7FIELD_") || n.Name.StartsWith("1ROAD_") || n.Name.StartsWith("2ROAD_") || n.Name.StartsWith("3SHOULDER_")))
                ter.AddMesh(n);

        // 1) Load 11 PHOTOREALISTIC CHROMA-KEYED BOTANICAL SPRITES (incl. Colline Moreniche Robinia, Carpino, Olivo & embankment bramble bush!)
        using (var tOak    = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_broadleaf.jpg"),    512, 512, false, false))
        using (var tPop    = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_poplar.jpg"),       512, 512, false, false))
        using (var tPine   = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_pine.jpg"),         512, 512, false, false))
        using (var tCyp    = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_cypress.jpg"),      256, 512, false, false))
        using (var tRob    = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_robinia.jpg"),      512, 512, false, false))
        using (var tCarp   = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_carpino.jpg"),      512, 512, false, false))
        using (var tOlivo  = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_olivo.jpg"),        512, 512, false, false))
        using (var tBush   = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_bush_scarpata.jpg"),512, 512, true,  false))
        using (var tHedge  = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_hedge.jpg"),        512, 512, true,  false))
        using (var tCorn   = PbrTexKit.BuildEnhancedCornTex(Path.Combine(phTex, "gen_corn.jpg"), 512))
        using (var tVine   = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_vineyard.jpg"),     512, 512, true,  false)) {
            PbrTexKit.GradeFoliageRich(tOak,   0.72, 0.78, 0.68, 1.24);
            PbrTexKit.GradeFoliageRich(tPop,   0.70, 0.76, 0.66, 1.26);
            PbrTexKit.GradeFoliageRich(tPine,  0.74, 0.78, 0.70, 1.18);
            PbrTexKit.GradeFoliageRich(tCyp,   0.76, 0.80, 0.72, 1.15);
            PbrTexKit.GradeFoliageRich(tRob,   0.80, 0.86, 0.66, 1.15);
            PbrTexKit.GradeFoliageRich(tCarp,  0.72, 0.78, 0.66, 1.22);
            PbrTexKit.GradeFoliageRich(tOlivo, 0.78, 0.82, 0.74, 1.16);
            PbrTexKit.GradeFoliageRich(tBush,  0.74, 0.80, 0.64, 1.18);
            PbrTexKit.GradeFoliageRich(tHedge, 0.96, 1.04, 0.92, 0.95);
            PbrTexKit.GradeFoliageRich(tVine,  0.68, 0.76, 0.62, 1.26);
            kb.AddTexture("env_tree_oak.dds",     tOak,   true);
            kb.AddTexture("env_tree_poplar.dds",  tPop,   true);
            kb.AddTexture("env_tree_pine.dds",    tPine,  true);
            kb.AddTexture("env_cypress.dds",      tCyp,   true);
            kb.AddTexture("env_tree_robinia.dds", tRob,   true);
            kb.AddTexture("env_tree_carpino.dds", tCarp,  true);
            kb.AddTexture("env_tree_olivo.dds",   tOlivo, true);
            kb.AddTexture("env_bush_bank.dds",    tBush,  true);
            kb.AddTexture("env_hedge.dds",        tHedge, true);
            kb.AddTexture("env_corn.dds",         tCorn,  true);
            kb.AddTexture("env_vine.dds",         tVine,  true);
        }
        using (var tHSol  = PbrTexKit.BuildOpaqueHedgeDiffuse(Path.Combine(phTex, "gen_hedge.jpg"), 512))
        using (var tHSolN = PbrTexKit.BuildNormalFromDiffuse(tHSol, 0.85)) {
            kb.AddTexture("env_hedge_solid.dds",    tHSol,  false);
            kb.AddTexture("env_hedge_solid_nm.dds", tHSolN, false);
        }

        // 2) Load REAL POLY HAVEN CC0 PBR DIFFUSE + NORMAL MAPS!
        using (var barkD  = PbrTexKit.LoadResized(Path.Combine(phTex, "bark_platanus_diff.jpg"), 512, 512))
        using (var barkN  = PbrTexKit.LoadResized(Path.Combine(phTex, "bark_platanus_nor.jpg"), 512, 512))
        using (var stD    = PbrTexKit.LoadGraded(Path.Combine(phTex, "rustic_stone_wall_02_diff.jpg"), 512, 512, 1.08, 1.08, 1.04, 4))
        using (var stN    = PbrTexKit.LoadResized(Path.Combine(phTex, "rustic_stone_wall_02_nor.jpg"), 512, 512))
        using (var ochD   = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "yellow_plaster_diff.jpg"), 512, 1.18, 1.08, 0.86, 10, true))
        using (var ochN   = PbrTexKit.LoadResized(Path.Combine(phTex, "yellow_plaster_nor.jpg"), 512, 512))
        using (var crmD   = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "yellow_plaster_diff.jpg"), 512, 1.30, 1.29, 1.28, 18, true))
        using (var roofD  = PbrTexKit.LoadGraded(Path.Combine(phTex, "clay_roof_tiles_02_diff.jpg"), 512, 512, 1.05, 0.95, 0.88, 0))
        using (var roofN  = PbrTexKit.LoadResized(Path.Combine(phTex, "clay_roof_tiles_02_nor.jpg"), 512, 512))
        using (var shutD  = PbrTexKit.LoadGraded(Path.Combine(phTex, "rough_wood_diff.jpg"), 512, 512, 0.42, 0.72, 0.44, 6))
        using (var shutN  = PbrTexKit.LoadResized(Path.Combine(phTex, "rough_wood_nor.jpg"), 512, 512))
        using (var poleD  = PbrTexKit.LoadResized(Path.Combine(phMod, @"modular_electricity_poles\textures\modular_electricity_poles_diff_1k.jpg"), 512, 512))
        using (var poleN  = PbrTexKit.LoadResized(Path.Combine(phMod, @"modular_electricity_poles\textures\modular_electricity_poles_nor_gl_1k.jpg"), 512, 512))
        using (var insD   = PbrTexKit.LoadResized(Path.Combine(phMod, @"modular_electricity_poles\textures\modular_electricity_poles_pieces_diff_1k.jpg"), 512, 512))
        using (var insN   = PbrTexKit.LoadResized(Path.Combine(phMod, @"modular_electricity_poles\textures\modular_electricity_poles_pieces_nor_gl_1k.jpg"), 512, 512))
        using (var shrbD  = PbrTexKit.LoadResized(Path.Combine(phMod, @"shrub_02\textures\shrub_02_diff_1k.jpg"), 512, 512))
        using (var shrbN  = PbrTexKit.LoadResized(Path.Combine(phMod, @"shrub_02\textures\shrub_02_nor_gl_1k.jpg"), 512, 512)) {
            kb.AddTexture("env_bark.dds",       barkD, false); kb.AddTexture("env_bark_nm.dds",       barkN, false);
            kb.AddTexture("env_stone_base.dds", stD,   false); kb.AddTexture("env_stone_base_nm.dds", stN,   false);
            kb.AddTexture("env_house_ochre.dds",ochD,  false); kb.AddTexture("env_house_plaster_nm.dds", ochN, false);
            kb.AddTexture("env_house_cream.dds",crmD,  false);
            kb.AddTexture("env_house_roof.dds", roofD, false); kb.AddTexture("env_house_roof_nm.dds", roofN, false);
            kb.AddTexture("env_shutters.dds",   shutD, false); kb.AddTexture("env_shutters_nm.dds",   shutN, false);
            kb.AddTexture("env_gltf_pole.dds",  poleD, false); kb.AddTexture("env_gltf_pole_nm.dds",  poleN, false);
            kb.AddTexture("env_gltf_ins.dds",   insD,  false); kb.AddTexture("env_gltf_ins_nm.dds",   insN,  false);
            kb.AddTexture("env_gltf_shrub.dds", shrbD, false); kb.AddTexture("env_gltf_shrub_nm.dds", shrbN, false);
        }
        kb.AddTexture("env_glass.dds", TexSolid(Color.FromArgb(26, 36, 44)), false);
        kb.AddTexture("env_steel.dds", TexSolid(Color.FromArgb(136, 142, 148)), false);
        kb.AddTexture("env_wire.dds",  TexSolid(Color.FromArgb(30, 32, 36)), false);

        // 3) Materials: Kunos-calibrated AC linear-HDR values (ZERO blown-out white foliage, ZERO pitch-black hedges, natural muted terracotta roofs!)
        int matOak    = kb.AddMaterial("MAT_ENV_TREE_OAK",     "ksPerPixelAT", "env_tree_oak.dds",     true,  0.25f, 0.22f, 0.01f, 5f);
        int matPop    = kb.AddMaterial("MAT_ENV_TREE_BRIGHT",  "ksPerPixelAT", "env_tree_poplar.dds",  true,  0.26f, 0.22f, 0.01f, 5f);
        int matPine   = kb.AddMaterial("MAT_ENV_TREE_PINE",    "ksPerPixelAT", "env_tree_pine.dds",    true,  0.25f, 0.22f, 0.01f, 5f);
        int matCyp    = kb.AddMaterial("MAT_ENV_CYPRESS",      "ksPerPixelAT", "env_cypress.dds",      true,  0.25f, 0.22f, 0.01f, 5f);
        int matRob    = kb.AddMaterial("MAT_ENV_TREE_ROBINIA", "ksPerPixelAT", "env_tree_robinia.dds", true,  0.25f, 0.22f, 0.01f, 5f);
        int matCarp   = kb.AddMaterial("MAT_ENV_TREE_CARPINO", "ksPerPixelAT", "env_tree_carpino.dds", true,  0.25f, 0.22f, 0.01f, 5f);
        int matOlivo  = kb.AddMaterial("MAT_ENV_TREE_OLIVO",   "ksPerPixelAT", "env_tree_olivo.dds",   true,  0.25f, 0.22f, 0.01f, 5f);
        int matBush   = kb.AddMaterial("MAT_ENV_BUSH_BANK",    "ksPerPixelAT", "env_bush_bank.dds",    true,  0.25f, 0.22f, 0.01f, 5f);
        int matHedge  = kb.AddMaterial("MAT_ENV_HEDGE",        "ksPerPixelAT", "env_hedge.dds",        true,  0.24f, 0.22f, 0.02f, 6f);
        int matHSolid = kb.AddMaterialNM("MAT_ENV_HEDGE_SOLID","env_hedge_solid.dds", "env_hedge_solid_nm.dds", 0.24f, 0.22f, 0.02f, 6f);
        int matCorn   = kb.AddMaterial("MAT_ENV_CORN",         "ksPerPixelAT", "env_corn.dds",         true,  0.25f, 0.21f, 0.02f, 6f);
        int matVine   = kb.AddMaterial("MAT_ENV_VINE",         "ksPerPixelAT", "env_vine.dds",         true,  0.25f, 0.21f, 0.02f, 6f);

        int matBark   = kb.AddMaterialNM("MAT_ENV_BARK",        "env_bark.dds",        "env_bark_nm.dds",          0.28f, 0.22f, 0.03f, 8f);
        int matStoneB = kb.AddMaterialNM("MAT_ENV_STONE_BASE",  "env_stone_base.dds",  "env_stone_base_nm.dds",    0.30f, 0.23f, 0.04f, 8f);
        int matOchre  = kb.AddMaterialNM("MAT_ENV_HOUSE_OCHRE", "env_house_ochre.dds", "env_house_plaster_nm.dds", 0.32f, 0.25f, 0.03f, 8f);
        int matCream  = kb.AddMaterialNM("MAT_ENV_HOUSE_CREAM", "env_house_cream.dds", "env_house_plaster_nm.dds", 0.33f, 0.26f, 0.03f, 8f);
        int matRoof   = kb.AddMaterialNM("MAT_ENV_HOUSE_ROOF",  "env_house_roof.dds",  "env_house_roof_nm.dds",    0.28f, 0.22f, 0.04f, 10f);
        int matShut   = kb.AddMaterialNM("MAT_ENV_SHUTTERS",    "env_shutters.dds",    "env_shutters_nm.dds",      0.28f, 0.22f, 0.04f, 10f);
        int matGPole  = kb.AddMaterialNM("MAT_ENV_GLTF_POLE",   "env_gltf_pole.dds",   "env_gltf_pole_nm.dds",     0.28f, 0.22f, 0.04f, 10f);
        int matGIns   = kb.AddMaterialNM("MAT_ENV_GLTF_INS",    "env_gltf_ins.dds",    "env_gltf_ins_nm.dds",      0.34f, 0.25f, 0.28f, 28f);
        int matGShrb  = kb.AddMaterialNM("MAT_ENV_GLTF_SHRUB",  "env_gltf_shrub.dds",  "env_gltf_shrub_nm.dds",    0.26f, 0.24f, 0.02f, 6f);
        int matGlass  = kb.AddMaterial("MAT_ENV_GLASS", "ksPerPixel", "env_glass.dds", false, 0.18f, 0.14f, 0.55f, 55f);
        int matSteel  = kb.AddMaterial("MAT_ENV_STEEL", "ksPerPixel", "env_steel.dds", false, 0.32f, 0.24f, 0.22f, 22f);
        int matWire   = kb.AddMaterial("MAT_ENV_WIRE",  "ksPerPixel", "env_wire.dds",  false, 0.20f, 0.20f, 0.04f, 8f);

        // 4) Load REAL CC0 Poly Haven 3D glTF Models!
        var gltfPole  = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"modular_electricity_poles\modular_electricity_poles_1k.gltf"), "pole");
        var gltfIns   = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"modular_electricity_poles\modular_electricity_poles_1k.gltf"), "connection_single_01");
        var gltfShrub = GltfLoader.LoadNodeByName(Path.Combine(phMod, @"shrub_02\shrub_02_1k.gltf"), "shrub_02_b");

        var mOak    = new ChunkedMesh("0ENV_trees_oak",      matOak,   true,  true);
        var mPop    = new ChunkedMesh("0ENV_trees_poplar",   matPop,   true,  true);
        var mPine   = new ChunkedMesh("0ENV_trees_pine",     matPine,  true,  true);
        var mCyp    = new ChunkedMesh("0ENV_cypress",        matCyp,   true,  true);
        var mRob    = new ChunkedMesh("0ENV_trees_robinia",  matRob,   true,  true);
        var mCarp   = new ChunkedMesh("0ENV_trees_carpino",  matCarp,  true,  true);
        var mOlivo  = new ChunkedMesh("0ENV_trees_olivo",    matOlivo, true,  true);
        var mBush   = new ChunkedMesh("0ENV_bushes_bank",    matBush,  true,  true);
        var mHedge  = new ChunkedMesh("0ENV_hedges",         matHedge,  true,  true);
        var mHSolid = new ChunkedMesh("0ENV_hedges_solid",   matHSolid, true,  false);
        var mCorn   = new ChunkedMesh("0ENV_corn",           matCorn,  true,  true);
        var mVine   = new ChunkedMesh("0ENV_vineyards",      matVine,  true,  true);
        var mBark   = new ChunkedMesh("0ENV_trunks_stakes",  matBark,  true,  false);
        var mStoneB = new ChunkedMesh("0ENV_stone_walls",    matStoneB,true,  false);
        var mOchre  = new ChunkedMesh("0ENV_houses_ochre",   matOchre, true,  false);
        var mCream  = new ChunkedMesh("0ENV_houses_cream",   matCream, true,  false);
        var mRoof   = new ChunkedMesh("0ENV_houses_roof",    matRoof,  true,  false);
        var mShut   = new ChunkedMesh("0ENV_houses_shutters",matShut,  true,  false);
        var mGlass  = new ChunkedMesh("0ENV_houses_glass",   matGlass, false, false);
        var mGPole  = new ChunkedMesh("0ENV_gltf_poles",     matGPole, true,  true);
        var mGIns   = new ChunkedMesh("0ENV_gltf_insulators",matGIns,  true,  true);
        var mGShrb  = new ChunkedMesh("0ENV_gltf_shrubs",    matGShrb, true,  true);
        var mSteel  = new ChunkedMesh("0ENV_hv_pylons",      matSteel, true,  false);
        var mWire   = new ChunkedMesh("0ENV_wires",          matWire,  false, false);

        var rnd = new Random(2026);
        int treeCount = 0, cypCount = 0, shrubCount = 0;

        Action<double, double, double, double, int, bool> PlaceTreeXZ = (x, z, h, r, kind, tallT) => {
            var cm = kind == 0 ? mOak : (kind == 1 ? mPop : (kind == 2 ? mPine : (kind == 3 ? mRob : (kind == 4 ? mCarp : mOlivo))));
            double lx = (rnd.NextDouble() - 0.5) * 0.14 * h, lz = (rnd.NextDouble() - 0.5) * 0.14 * h;
            AddTree3D(ter, cm, mBark, x, z, h, r, rnd.NextDouble() * Math.PI, tallT, lx, lz);
            treeCount++;
        };
        Action<double, double, double, double> PlaceCypXZ = (x, z, h, r) => {
            AddCypress3D(ter, mCyp, x, z, h, r, rnd.NextDouble() * Math.PI);
            cypCount++;
        };
        Action<double, double, double, double, int, bool> PlaceTreeD = (d, latRight, h, r, kind, tallT) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            var cm = kind == 0 ? mOak : (kind == 1 ? mPop : (kind == 2 ? mPine : (kind == 3 ? mRob : (kind == 4 ? mCarp : mOlivo))));
            // Lean slightly inward toward sunken road for natural phototropism!
            double inward = latRight > 0 ? -1.0 : 1.0;
            double leanMag = (0.04 + rnd.NextDouble() * 0.08) * h * inward;
            AddTree3D(ter, cm, mBark, x + rx * latRight, z + rz * latRight, h, r, rnd.NextDouble() * Math.PI, tallT, rx * leanMag, rz * leanMag);
            treeCount++;
        };
        Action<double, double, double, double> PlaceCypD = (d, latRight, h, r) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            PlaceCypXZ(x + rx * latRight, z + rz * latRight, h, r);
        };
        Action<double, double, double> PlaceHeroShrubXZ = (x, z, h) => {
            if (BuildPolish.IsNearSideRoad(x, z, 2.8)) return;
            double yg = ter.SampleY(x, z, 40.0) - 0.12;
            GltfLoader.AddInstance(mGShrb.Cur(gltfShrub.VCount + 16), gltfShrub, x, yg, z, h, rnd.NextDouble() * Math.PI * 2);
            shrubCount++;
        };
        Action<double, double, double> PlaceHeroShrubD = (d, latRight, h) => {
            double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
            PlaceHeroShrubXZ(x + rx * latRight, z + rz * latRight, h);
        };

        // Authentic Colline Moreniche mixed woodland species distribution:
        // Robinia (30%), Carpino/Orniello (22%), Roverella/Oak (20%), Pioppo (12%), Ulivo (10%), Pino (6%)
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
                    double h = 9.0 + rnd.NextDouble() * 6.5;
                    double r = 3.6 + rnd.NextDouble() * 2.4;
                    int knd = PickMorenicheKind();
                    if (knd == 5) { h = 6.2 + rnd.NextDouble() * 2.2; r = 2.8 + rnd.NextDouble() * 1.1; } // olive proportions!
                    PlaceTreeD(d, lat, h, r, knd, tallT);
                }
            }
        };

        // =========================================================================
        // FULL PHOTOREALISTIC FRAME-BY-FRAME ENVIRONMENT (000s -> 097s)
        // =========================================================================

        // 1) BIVIO EST (000s-001s): Iconic giant platano restored on grassy triangle (bypass side-road exclusion!) + real 3D glTF poles + hero 3D shrubs
        AddTree3D(ter, mOak, mBark, 1330.6, 340.5, 16.5, 7.2, 0.4, false, 0, 0, true);
        treeCount++;
        PlaceHeroShrubXZ(1328.8, 341.8, 1.35);
        AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, new List<double[]> { new double[] { 1339.0, 326.0 }, new double[] { 1374.0, 314.0 }, new double[] { 1414.0, 300.0 } }, 9.2, 3);

        // 2) RETTILINEO MAIS (002s-007s) — split left side cleanly around 1PITLANE_gravel (matching satellite Image 1 + Street View Image 2!)
        AddCornField(ter, mCorn, 12, 40, -1, 5.2, 2.35);
        AddCornField(ter, mCorn, 55, 225, -1, 23.2, 2.40);
        AddCornField(ter, mCorn, 250, 298, -1, 10.6, 2.45);
        AddCornField(ter, mCorn, 15, 185, +1, 5.2, 2.35);
        AddCornField(ter, mCorn, 185, 295, +1, 7.0, 2.50);
        AddCornField(ter, mCorn, 295, 342, +1, 7.2, 2.35);
        {
            double x, z, y, fx, fz, rx, rz;
            RoadPose(155, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x + rx * 52, z + rz * 52, 0.55, 27.0, -78, 46);
            RoadPose(105, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x + rx * 115, z + rz * 115, 0.55, 27.0, -78, 46);
        }

        // 3) VIALE ALBERATO A SINISTRA + 8 ROBINIE INCLINATE SU SCARPATA DESTRA (008s-023s — exact Street View comparison spot!)
        for (double d = 186; d <= 344; d += 10.5) PlaceTreeD(d, -5.8 - rnd.NextDouble() * 2.2, 10.5 + rnd.NextDouble() * 4.5, 4.0 + rnd.NextDouble() * 1.4, rnd.NextDouble() < 0.60 ? 3 : 4, true);
        AddTreeBelt(185, 345, -1, 9.5, 15.0, 12.0, 1, true);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 185, 345, -5.1, 1.0, 2.0, 2.9);
        // 8 slender slightly leaning Robinia trees atop the 1.55m right embankment (14-20m spacing)
        double[] robRightDs = { 196, 212, 229, 248, 266, 285, 305, 326 };
        foreach (double rd in robRightDs) {
            PlaceTreeD(rd, +6.3 + rnd.NextDouble() * 0.7, 9.8 + rnd.NextDouble() * 3.2, 3.4 + rnd.NextDouble() * 1.1, 3, true);
        }
        AddWildBushBelt(ter, mBush, mOak, rnd, 188, 346, +5.2, 0.9, 1.9, 2.7);

        // 4) 2 STR. S. PIETRO / FATTORIA PEPE ENTRANCE + CURVE OMBROSE IN TRINCEA (024s-030s — matches Image 2 Street View!)
        // Right foreground: dense colonnade of 10 tall slender Robinia/Carpino trees + layered bramble bushes + 3 glTF shrubs
        double[] pepeRightDs = { 245, 250.5, 256, 261.5, 267, 272.5, 278, 283.5, 289, 294 };
        foreach (double pd in pepeRightDs) {
            PlaceTreeD(pd, +5.2 + rnd.NextDouble() * 0.8, 10.0 + rnd.NextDouble() * 3.5, 3.2 + rnd.NextDouble() * 1.0, rnd.NextDouble() < 0.65 ? 3 : 4, true);
        }
        AddWildBushBelt(ter, mBush, mCarp, rnd, 242, 295, +4.9, 1.1, 2.2, 2.2);
        PlaceHeroShrubD(252, +5.1, 1.65);
        PlaceHeroShrubD(270, +5.1, 1.75);
        PlaceHeroShrubD(287, +5.1, 1.60);

        // Lush wooded hill grove flanking uphill Fattoria Pepe driveway (behind S6/S7 signs & way[942]/[943] — filtered by IsNearSideRoad!)
        AddTreeBelt(296, 355, +1, 9.5, 28.0, 7.2, 2, false);
        double[][] pepeHillPts = {
            new double[] { 1221, 44 }, new double[] { 1228, 39 }, new double[] { 1235, 34 }, new double[] { 1244, 30 },
            new double[] { 1252, 26 }, new double[] { 1259, 20 }, new double[] { 1224, 24 }, new double[] { 1233, 18 },
            new double[] { 1243, 14 }, new double[] { 1254, 10 }, new double[] { 1219, 14 }, new double[] { 1229, 9  }
        };
        foreach (var hp in pepeHillPts) {
            PlaceTreeXZ(hp[0], hp[1], 11.0 + rnd.NextDouble() * 5.0, 4.2 + rnd.NextDouble() * 2.0, rnd.NextDouble() < 0.45 ? 3 : (rnd.NextDouble() < 0.6 ? 4 : 0), false);
        }
        AddWildBushBelt(ter, mBush, mOak, rnd, 296, 355, +7.2, 1.2, 2.4, 2.8);

        // Left bend hillside behind Fattoria Pepe (matching Image 2 lush green horizon!)
        AddTreeBelt(305, 358, -1, 7.0, 22.0, 7.5, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 305, 355, -5.8, 1.2, 2.3, 2.8);

        AddTreeBelt(355, 452, -1, 6.2, 13.0, 8.5, 2, false);
        AddTreeBelt(365, 450, +1, 6.8, 14.0, 9.0, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 355, 452, -5.3, 1.2, 2.2, 3.0);
        AddWildBushBelt(ter, mBush, mOak, rnd, 368, 445, +5.5, 1.2, 2.2, 3.2);

        // 5) VILLA 031s + CAMPI APERTI + REAL 3D GLTF ELECTRICITY POLES + ORIZZONTE ALBERATO (031s-037s)
        AddTrimmedHedge(ter, mHSolid, mHedge, 458, 595, -5.2, 1.9, 1.1, 5.0, 0);
        AddHouse3D(ter, mOchre, mRoof, mStoneB, mShut, mGlass, 1046.5, -79.1, 16.0, 11.5, 6.4, 8.6, 0.78, false, true);
        PlaceCypXZ(1062, -72, 13.5, 1.7); PlaceCypXZ(1056, -67, 12.0, 1.6); PlaceTreeXZ(1050, -96, 14.5, 5.5, 2, false);
        PlaceHeroShrubD(472, -5.0, 1.6); PlaceHeroShrubD(488, -5.0, 1.5);
        AddTreeBelt(462, 635, -1, 7.8, 16.5, 8.8, 2, false);
        PlaceCypD(494, +5.6, 6.2, 1.0);
        PlaceHeroShrubD(506, +7.2, 2.4);
        AddTreeBelt(490, 650, +1, 55.0, 72.0, 16.0, 1, false);

        // 6) I 3 CIPRESSI ICONICI (038s) + CIPRESSO SINISTRO (040s) + VIGNETO #1 + MAIS #2 (038s-045s)
        PlaceCypD(650, +5.1, 14.2, 1.80);
        PlaceCypD(658, +5.1, 13.4, 1.70);
        PlaceCypD(666, +5.4, 14.8, 1.85);
        PlaceCypD(702, -5.8, 13.0, 1.65);
        AddVineyard(ter, mVine, mBark, 675, 785, +1, 6.8, 9, 3.2);
        AddWildBushBelt(ter, mBush, mOak, rnd, 645, 725, -5.5, 1.1, 2.1, 3.4);
        AddCornField(ter, mCorn, 725, 800, -1, 5.8, 2.3);

        // REAL 3D Poly Haven glTF wooden electricity poles + ceramic insulators + catenary wires (034s -> 051s!)
        {
            var polesR = new List<double[]>();
            for (double d = 510; d <= 1040; d += 44.0) {
                double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
                polesR.Add(new double[] { x + rx * 4.9, z + rz * 4.9 });
            }
            AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, polesR, 7.6, 2);
        }

        // 7) VARIANTE STERRATA + GRANDE VIGNETO #2 + CAMPI ARATI APERTI (046s-055s)
        AddVineyard(ter, mVine, mBark, 822, 955, +1, 6.8, 10, 3.2);
        AddCornField(ter, mCorn, 818, 935, -1, 5.8, 2.3);
        AddTreeBelt(935, 1138, -1, 6.5, 16.0, 8.0, 3, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 945, 1138, -5.5, 1.2, 2.2, 3.2);
        AddTreeBelt(965, 1140, +1, 75.0, 92.0, 18.0, 1, false);

        // 8) INCROCIO TURRINI-BARONI -> GRANDE VIGNETO #3 + BOSCO A SINISTRA (058s-069s)
        PlaceHeroShrubXZ(546.5, -461.5, 1.5);
        AddVineyard(ter, mVine, mBark, 1158, 1488, +1, 6.4, 12, 3.2);
        AddTreeBelt(1155, 1485, -1, 6.4, 14.0, 9.5, 2, false);
        AddWildBushBelt(ter, mBush, mCarp, rnd, 1155, 1485, -5.5, 1.2, 2.2, 3.2);

        // 9) MAIS #3 A SINISTRA + VIGNETO #4 + TRALICCIO ALTA TENSIONE #2 (070s-075s)
        AddCornField(ter, mCorn, 1495, 1695, -1, 5.4, 2.35);
        AddVineyard(ter, mVine, mBark, 1495, 1670, +1, 6.4, 10, 3.2);
        PlaceTreeD(1555, +6.8, 10.5, 4.6, 0, false);
        {
            double x, z, y, fx, fz, rx, rz; RoadPose(1548, out x, out z, out y, out fx, out fz, out rx, out rz);
            AddHighVoltagePylon(ter, mSteel, mWire, x + rx * 32, z + rz * 32, 0.35, 27.5, -75, 55);
        }

        // 10) AVVALLAMENTO BOSCOSO PRIMA DELLA CHIESETTA (075s-077s)
        AddTreeBelt(1695, 1820, +1, 6.2, 15.0, 7.6, 3, false);
        AddWildBushBelt(ter, mBush, mOak, rnd, 1698, 1815, +5.5, 1.2, 2.2, 3.2);
        AddTreeBelt(1735, 1810, -1, 8.5, 16.5, 9.0, 2, false);

        // 11) ZONA CHIESETTA DI SAN PIETRO + CASCINA CON TORRETTA + CASCINA BIANCA + SIEPE SU MURETTO (078s-097s)
        PlaceCypD(1916, -6.2, 13.2, 1.65);
        PlaceCypD(1922, -5.8, 14.2, 1.75);
        PlaceCypD(1928, -5.8, 12.6, 1.60);
        PlaceCypD(1934, -5.8, 13.2, 1.65);
        PlaceCypD(1940, -6.5, 11.4, 1.50);
        PlaceHeroShrubD(1912, -8.4, 2.2);
        PlaceHeroShrubD(1942, -5.5, 1.6);

        PlaceTreeD(1948, -6.8, 13.5, 6.2, 2, true);
        PlaceTreeD(1958, -7.8, 12.8, 6.0, 2, true);
        PlaceTreeD(1968, -7.2, 11.5, 5.2, 2, true);

        AddTreeBelt(1922, 1952, +1, 7.0, 14.5, 8.0, 2, false);
        PlaceHeroShrubD(1940, +5.4, 1.8);
        for (int i = 0; i < 6; i++) {
            double t = (double)i / 5.0;
            double dx = -153 - 15 * t, dz = -776 - 42 * t;
            PlaceTreeXZ(dx + 6.5, dz + 2.0, 10.5 + rnd.NextDouble() * 3.5, 4.4 + rnd.NextDouble() * 1.4, 0, false);
        }

        double tfYaw = Math.Atan2(0.55, -0.83);
        AddHouse3D(ter, mOchre, mRoof, mStoneB, mShut, mGlass, -176.7, -826.2, 13.5, 10.5, 6.2, 8.4, tfYaw, false, true);
        AddHouse3D(ter, mCream, mRoof, mStoneB, mShut, mGlass, -168.7, -821.8,  7.6,  7.4, 8.8, 10.4, tfYaw, true,  false);
        PlaceTreeXZ(-184.0, -818.0, 11.0, 4.8, 0, false); PlaceTreeXZ(-165.0, -834.0, 12.5, 5.2, 0, false);

        // Iconic STONE-BASE WALL + SOLID GAP-FREE TRIMMED DARK-GREEN HEDGE along right road edge past Chiesetta (f_084s-f_097s!)
        AddRoadStoneWall(ter, mStoneB, 1956, 2095, +4.9, 1.05, 0.55, 5.0);
        AddTrimmedHedge(ter, mHSolid, mHedge, 1956, 2095, +5.05, 1.85, 1.20, 5.0, 0.90);
        PlaceCypD(1955, +6.6, 12.0, 1.50);
        AddTreeBelt(1975, 2090, +1, 8.5, 15.5, 13.0, 1, false);

        // WHITE COURTYARD FARMHOUSE + RED-ROOF BARN in open left background past Chiesetta
        AddHouse3D(ter, mCream, mRoof, mStoneB, mShut, mGlass, -286.7, -743.2, 26.0, 11.0, 5.2, 7.2, 0.35, false, true);
        AddHouse3D(ter, mCream, mRoof, mStoneB, mShut, mGlass, -268.0, -752.0, 14.0,  9.5, 4.8, 6.6, 0.35 + Math.PI / 2, false, false);
        AddHouse3D(ter, mCream, mRoof, mStoneB, mShut, mGlass, -238.0, -708.0, 16.0,  9.0, 4.4, 6.2, 0.15, false, false);
        for (double d = 1990; d <= 2075; d += 14.0) PlaceTreeD(d, -16.0 - (d - 1990) * 0.15, 4.5, 2.4, 1, false);

        // REAL 3D Poly Haven glTF wooden electricity poles around Chiesetta (f_079s-f_097s!)
        {
            var polesC = new List<double[]>();
            for (double d = 1865; d <= 2110; d += 48.0) {
                double x, z, y, fx, fz, rx, rz; RoadPose(d, out x, out z, out y, out fx, out fz, out rx, out rz);
                polesC.Add(new double[] { x + rx * 4.85, z + rz * 4.85 });
            }
            AddRealGltfPowerLine(ter, gltfPole, gltfIns, mGPole, mGIns, mWire, polesC, 7.8, 2);
        }

        // Flush all environment meshes into kb (preserving spherical & glTF smooth normals!)
        var groups = new ChunkedMesh[] { mOak, mPop, mPine, mCyp, mRob, mCarp, mOlivo, mBush, mHedge, mHSolid, mCorn, mVine, mBark, mStoneB, mOchre, mCream, mRoof, mShut, mGlass, mGPole, mGIns, mGShrb, mSteel, mWire };
        int totV = 0, totT = 0, mCnt = 0;
        foreach (var grp in groups) {
            foreach (var ma in grp.Chunks) {
                if (ma.I.Count == 0) continue;
                var node = grp.PreserveNormals ? ma.ToNodePreserveNormals() : ma.ToNode(ma.Name.Contains("trunks"));
                kb.Nodes.Add(node);
                totV += node.VCount; totT += node.Idx.Length / 3; mCnt++;
            }
        }
        log.AppendLine(string.Format("Merged Photorealistic EnvS1 into scenery_streetview.kn5: {0} meshes, {1:N0} verts, {2:N0} tris ({3} trees, {4} cypresses, {5} real 3D glTF shrubs, 22 real 3D glTF power poles + insulators, 4 detailed 3D farmhouses)", mCnt, totV, totT, treeCount, cypCount, shrubCount));
    }
}
