using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Text;

public static class BuildPolish {
    public class TerrainSampler {
        struct Tri { public float ax, ay, az, bx, by, bz, cx, cy, cz, x0, x1, z0, z1; }
        List<Tri> tris = new List<Tri>();
        Dictionary<long, List<int>> grid = new Dictionary<long, List<int>>();
        const double CELL = 16.0;
        static long K(int gx, int gz) { return ((long)gx + 100000) * 1000003L + ((long)gz + 100000); }
        public void AddMesh(Kn5Node n) {
            if (n == null || n.Idx == null) return;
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

    public class ChunkedMesh {
        string baseName; int matIdx; bool shadows;
        public List<MeshAcc> Chunks = new List<MeshAcc>();
        public ChunkedMesh(string name, int mat, bool castShadows) { baseName = name; matIdx = mat; shadows = castShadows; }
        public MeshAcc Cur(int needVerts) {
            if (Chunks.Count == 0 || Chunks[Chunks.Count - 1].VCount + needVerts > 48000)
                Chunks.Add(new MeshAcc { Name = baseName + "_" + Chunks.Count, MatIdx = matIdx, CastShadows = shadows });
            return Chunks[Chunks.Count - 1];
        }
    }

    public class BldgSpec {
        public double CX, CZ, Len, Wid, Yaw;
        public bool IsIndustrial;
        public double DistRoad;
    }

    public class JunctionMouth {
        public double X, Z, DirX, DirZ, HalfW, MouthY;
        public bool IsAsphalt, HasMouthY;
        public string Label;
    }

    public static List<BldgSpec> CollectedBuildings = new List<BldgSpec>();
    public static List<JunctionMouth> RecordedMouths = new List<JunctionMouth>();

    // ==================== GLOBAL SIDE-ROAD EXCLUSION INDEX ====================
    public struct SideSeg { public double AX, AZ, BX, BZ, HW; }
    public static List<SideSeg> SideRoadSegs = new List<SideSeg>();

    static double DistToSeg2D(double px, double pz, double ax, double az, double bx, double bz) {
        double dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz;
        if (l2 < 1e-8) return Math.Sqrt((px - ax) * (px - ax) + (pz - az) * (pz - az));
        double t = Math.Max(0.0, Math.Min(1.0, ((px - ax) * dx + (pz - az) * dz) / l2));
        double qx = ax + t * dx, qz = az + t * dz;
        return Math.Sqrt((px - qx) * (px - qx) + (pz - qz) * (pz - qz));
    }

    // Register ALL OSM side roads + pre-existing 4GRAVEL_FIRM_* tracks (spspur, sanpietro, albera) so NOTHING ever spawns across a side road!
    public static void RegisterAllSideRoads(Kn5 k, List<List<double[]>> sidePolys) {
        SideRoadSegs.Clear();
        if (sidePolys != null) {
            foreach (var poly in sidePolys) {
                if (poly == null || poly.Count < 2) continue;
                for (int i = 0; i + 1 < poly.Count; i++) {
                    double ax = poly[i][0], az = poly[i][1], bx = poly[i + 1][0], bz = poly[i + 1][1];
                    double hw = Math.Max(poly[i][2], poly[i + 1][2]);
                    // Only skip points strictly deep inside the main carriageway center (keep junction mouth protected!)
                    double adA, adB, ry, rx, rz;
                    double dA = NearestCCW(ax, az, out adA, out ry, out rx, out rz);
                    double dB = NearestCCW(bx, bz, out adB, out ry, out rx, out rz);
                    if (adA < MainRoadHalfWidthAt(dA) - 0.5 && adB < MainRoadHalfWidthAt(dB) - 0.5) continue;
                    SideRoadSegs.Add(new SideSeg { AX = ax, AZ = az, BX = bx, BZ = bz, HW = hw });
                }
            }
        }
        // Extract centerline edges from pre-existing 4GRAVEL_FIRM_* meshes in anello_demo.kn5!
        if (k != null && k.Root != null) {
            foreach (var n in k.Root.Children) {
                if (n.Cls != 2 || n.Idx == null || !n.Name.StartsWith("4GRAVEL_FIRM_")) continue;
                // Sample triangle centroids with safe half-width ~2.6m (grouped at ~5m stride to keep list compact)
                for (int t = 0; t < n.Idx.Length / 3; t += 2) {
                    int a = n.Idx[t * 3], b = n.Idx[t * 3 + 1], c = n.Idx[t * 3 + 2];
                    double mx = (n.V[a * 11] + n.V[b * 11] + n.V[c * 11]) / 3.0;
                    double mz = (n.V[a * 11 + 2] + n.V[b * 11 + 2] + n.V[c * 11 + 2]) / 3.0;
                    double ad, ry, rx, rz;
                    double d = NearestCCW(mx, mz, out ad, out ry, out rx, out rz);
                    if (ad < MainRoadHalfWidthAt(d) - 0.4) continue;
                    SideRoadSegs.Add(new SideSeg { AX = mx, AZ = mz, BX = mx + 0.1, BZ = mz + 0.1, HW = 2.8 });
                }
            }
        }
    }

    public static bool IsNearSideRoad(double x, double z, double extraMargin) {
        for (int i = 0; i < SideRoadSegs.Count; i++) {
            var s = SideRoadSegs[i];
            double pad = s.HW + extraMargin;
            if (x < Math.Min(s.AX, s.BX) - pad || x > Math.Max(s.AX, s.BX) + pad) continue;
            if (z < Math.Min(s.AZ, s.BZ) - pad || z > Math.Max(s.AZ, s.BZ) + pad) continue;
            if (DistToSeg2D(x, z, s.AX, s.AZ, s.BX, s.BZ) < pad) return true;
        }
        return false;
    }

    // Smoothly returns 0.0 inside/right beside any side road -> 1.0 at clearDist away (keeps embankments cleanly open at every junction!)
    public static double SideRoadClearanceFactor(double x, double z, double clearDist) {
        double minD = 1e9;
        for (int i = 0; i < SideRoadSegs.Count; i++) {
            var s = SideRoadSegs[i];
            double pad = s.HW + clearDist;
            if (x < Math.Min(s.AX, s.BX) - pad || x > Math.Max(s.AX, s.BX) + pad) continue;
            if (z < Math.Min(s.AZ, s.BZ) - pad || z > Math.Max(s.AZ, s.BZ) + pad) continue;
            double d = DistToSeg2D(x, z, s.AX, s.AZ, s.BX, s.BZ) - s.HW;
            if (d < minD) minD = d;
        }
        if (minD <= 1.5) return 0.0;
        if (minD >= clearDist) return 1.0;
        double t = (minD - 1.5) / (clearDist - 1.5);
        return t * t * (3.0 - 2.0 * t);
    }

    static List<double[]> ccw = new List<double[]>();
    public static void InitCenterline(Kn5 k) {
        RoadTool.BuildCenterline(k, new string[] { "1ROAD_sp74", "2ROAD_rural" });
        var ch = RoadTool.Chains[0].P; int N = ch.Count; ccw.Clear(); double acc = 0;
        for (int step = 0; step < N; step++) {
            int idx = (N - step) % N; var p = ch[idx];
            if (step > 0) { var pr = ccw[step - 1]; acc += Math.Sqrt((p[0] - pr[0]) * (p[0] - pr[0]) + (p[1] - pr[1]) * (p[1] - pr[1])); }
            ccw.Add(new double[] { p[0], p[1], p[2], acc });
        }
    }

    public static void RoadPoseAt(double dist, out double x, out double z, out double y, out double fx, out double fz, out double rx, out double rz) {
        int N = ccw.Count; double totalL = ccw[N - 1][3];
        while (dist < 0) dist += totalL;
        while (dist >= totalL) dist -= totalL;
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

    public static void AddDrivewayGate3D(TerrainSampler ter, ChunkedMesh ironM, ChunkedMesh stoneM, double cx, double cz, double yawRad, double gateW, double gateH, bool slightlyOpen) {
        double cs = Math.Cos(yawRad), sn = Math.Sin(yawRad);
        double hw = gateW * 0.5;
        // Safety guard: keep both pillars cleanly outside main road carriageway!
        double pxL = cx - hw * cs, pzL = cz + hw * sn;
        double pxR = cx + hw * cs, pzR = cz - hw * sn;
        double adL, ryL, rxL, rzL, adR, ryR, rxR, rzR;
        double dL = NearestCCW(pxL, pzL, out adL, out ryL, out rxL, out rzL);
        double dR = NearestCCW(pxR, pzR, out adR, out ryR, out rxR, out rzR);
        if (adL < MainRoadHalfWidthAt(dL) + 1.4 || adR < MainRoadHalfWidthAt(dR) + 1.4) return;
        double yg = Math.Min(ter.SampleY(pxL, pzL, ryL), ter.SampleY(pxR, pzR, ryR));
        double pilH = gateH + 0.30;

        // Gate pillars + stone cap slabs
        stoneM.Cur(24).AddBoxClean(pxL, yg - 0.35, pzL, 0.52, pilH + 0.35, 0.52, yawRad, 1.5, true, false);
        stoneM.Cur(24).AddBoxClean(pxL, yg + pilH, pzL, 0.66, 0.14, 0.66, yawRad, 1.5, true, true);
        stoneM.Cur(24).AddBoxClean(pxR, yg - 0.35, pzR, 0.52, pilH + 0.35, 0.52, yawRad, 1.5, true, false);
        stoneM.Cur(24).AddBoxClean(pxR, yg + pilH, pzR, 0.66, 0.14, 0.66, yawRad, 1.5, true, true);

        // Low flanking masonry wing walls (2.0m each side) + stone coping
        double wingL = 2.0, wingH = 1.05;
        double wxL = cx - (hw + 0.26 + wingL * 0.5) * cs, wzL = cz + (hw + 0.26 + wingL * 0.5) * sn;
        double wxR = cx + (hw + 0.26 + wingL * 0.5) * cs, wzR = cz - (hw + 0.26 + wingL * 0.5) * sn;
        stoneM.Cur(24).AddBoxClean(wxL, yg - 0.35, wzL, wingL, wingH + 0.35, 0.34, yawRad, 2.0, true, false);
        stoneM.Cur(24).AddBoxClean(wxL, yg + wingH, wzL, wingL + 0.08, 0.10, 0.44, yawRad, 2.0, true, true);
        stoneM.Cur(24).AddBoxClean(wxR, yg - 0.35, wzR, wingL, wingH + 0.35, 0.34, yawRad, 2.0, true, false);
        stoneM.Cur(24).AddBoxClean(wxR, yg + wingH, wzR, wingL + 0.08, 0.10, 0.44, yawRad, 2.0, true, true);

        // Double wrought-iron gate leaves (rails + vertical spindles every 0.22m)
        double leafW = Math.Max(0.8, hw - 0.28);
        Action<double, double, double, double> EmitLeaf = (hx, hz, leafYaw, dirSign) => {
            double lcs = Math.Cos(leafYaw), lsn = Math.Sin(leafYaw);
            double lcx = hx + dirSign * (leafW * 0.5) * lcs, lcz = hz - dirSign * (leafW * 0.5) * lsn;
            // Top, mid, bottom horizontal rails
            foreach (double ry in new double[] { 0.16, gateH * 0.48, gateH - 0.14 })
                ironM.Cur(24).AddBoxClean(lcx, yg + ry, lcz, leafW, 0.06, 0.05, leafYaw, 1.0, true, true);
            // Vertical iron bars every 0.22m + end stiles
            int nBars = Math.Max(4, (int)Math.Floor(leafW / 0.22));
            for (int bi = 0; bi <= nBars; bi++) {
                double off = (double)bi / nBars * leafW;
                double bx = hx + dirSign * off * lcs, bz = hz - dirSign * off * lsn;
                double th = (bi == 0 || bi == nBars) ? 0.065 : 0.028;
                ironM.Cur(24).AddBoxClean(bx, yg + 0.14, bz, th, gateH - 0.18, th, leafYaw, 1.0, true, false);
            }
        };
        double hLx = cx - (hw - 0.26) * cs, hLz = cz + (hw - 0.26) * sn;
        double hRx = cx + (hw - 0.26) * cs, hRz = cz - (hw - 0.26) * sn;
        EmitLeaf(hLx, hLz, yawRad, +1.0);
        EmitLeaf(hRx, hRz, slightlyOpen ? (yawRad + 0.49) : yawRad, -1.0); // 28° ajar if slightlyOpen!
    }

    public static double MainRoadHalfWidthAt(double dCCW) {
        // Matches Strada Zerbi narrowing (d = 2815..4275 m!)
        if (dCCW <= 2815 || dCCW >= 4275) return 3.50;
        double hw = 2.45;
        if (dCCW < 2865) { double t = 0.5 * (1 - Math.Cos(Math.PI * (dCCW - 2815) / 50.0)); hw = 3.50 - (3.50 - 2.45) * t; }
        else if (dCCW > 4225) { double t = 0.5 * (1 - Math.Cos(Math.PI * (dCCW - 4225) / 50.0)); hw = 2.45 + (3.50 - 2.45) * t; }
        if (dCCW >= 2965 && dCCW <= 3065) hw -= 0.10 * Math.Sin(Math.PI * (dCCW - 2965) / 100.0);
        if (dCCW >= 3295 && dCCW <= 3420) hw -= 0.10 * Math.Sin(Math.PI * (dCCW - 3295) / 125.0);
        return hw;
    }

    public static double NearestCCW(double x, double z, out double absDist, out double roadY, out double rx, out double rz) {
        int best = 0; double bd = 1e18;
        for (int i = 0; i < ccw.Count; i++) {
            double dd = (ccw[i][0] - x) * (ccw[i][0] - x) + (ccw[i][1] - z) * (ccw[i][1] - z);
            if (dd < bd) { bd = dd; best = i; }
        }
        int N = ccw.Count, pa = (best - 3 + N) % N, pb = (best + 3) % N;
        double fx = ccw[pb][0] - ccw[pa][0], fz = ccw[pb][1] - ccw[pa][1];
        double l = Math.Sqrt(fx * fx + fz * fz); fx /= l; fz /= l;
        rx = -fz; rz = fx;
        absDist = Math.Sqrt(bd);
        roadY = ccw[best][2];
        return ccw[best][3];
    }

    // ==================== 1) CLEAN EDGE-TRIMMED SIDE ROADS (ZERO MAIN-ROAD OVERLAP / ZERO Z-FIGHTING!) ====================
    // Trims any side road polyline so it starts cleanly AT the outer edge of the main road (never clipping into the carriageway!)
    // and flattens cross-slope cleanly so side roads never tilt 35cm sideways!
    public static List<double[]> TrimPolyToMainRoadEdge(List<double[]> rawPoly, out double mouthRoadY, out bool startsAtMainRoad) {
        mouthRoadY = 25.0; startsAtMainRoad = false;
        if (rawPoly == null || rawPoly.Count < 2) return null;

        // Orient polyline so point 0 is the end closest to the main loop!
        double dStart, dEnd, ryS, ryE, rx0, rz0;
        NearestCCW(rawPoly[0][0], rawPoly[0][1], out dStart, out ryS, out rx0, out rz0);
        NearestCCW(rawPoly[rawPoly.Count - 1][0], rawPoly[rawPoly.Count - 1][1], out dEnd, out ryE, out rx0, out rz0);
        var pts = new List<double[]>(rawPoly);
        if (dEnd < dStart) pts.Reverse();

        // Walk outward from index 0 and skip all points strictly inside the main road carriageway (absDist < mainHW + 0.05)
        var outPts = new List<double[]>();
        bool exited = false;
        for (int i = 0; i < pts.Count; i++) {
            double ad, ry, rx, rz;
            double dCCW = NearestCCW(pts[i][0], pts[i][1], out ad, out ry, out rx, out rz);
            double edgeDist = MainRoadHalfWidthAt(dCCW) + 0.04; // cleanly starts right AT the outer asphalt edge!
            if (!exited) {
                if (ad >= edgeDist) {
                    exited = true;
                    if (i > 0) {
                        // Interpolate EXACT crossing point right on the outer edge of the main road!
                        double adPrev, ryPrev, rxP, rzP;
                        NearestCCW(pts[i - 1][0], pts[i - 1][1], out adPrev, out ryPrev, out rxP, out rzP);
                        double t = (ad > adPrev + 1e-4) ? Math.Max(0.0, Math.Min(1.0, (edgeDist - adPrev) / (ad - adPrev))) : 0.0;
                        double mx = pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * t;
                        double mz = pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * t;
                        double mw = pts[i - 1][2] + (pts[i][2] - pts[i - 1][2]) * t;
                        mouthRoadY = ryPrev + (ry - ryPrev) * t;
                        startsAtMainRoad = true;
                        outPts.Add(new double[] { mx, mz, mw });
                    } else if (ad < edgeDist + 6.0) {
                        mouthRoadY = ry; startsAtMainRoad = true;
                    }
                    if (outPts.Count == 0 || Math.Sqrt(Math.Pow(pts[i][0] - outPts[0][0], 2) + Math.Pow(pts[i][1] - outPts[0][1], 2)) > 0.6)
                        outPts.Add(pts[i]);
                }
            } else {
                // Stop if this side road curves back into the main road (e.g. short connector leg!)
                if (ad < edgeDist - 0.15 && outPts.Count >= 2) {
                    double adPrev, ryPrev, rxP, rzP;
                    NearestCCW(pts[i - 1][0], pts[i - 1][1], out adPrev, out ryPrev, out rxP, out rzP);
                    double t = (adPrev > ad + 1e-4) ? Math.Max(0.0, Math.Min(1.0, (adPrev - edgeDist) / (adPrev - ad))) : 0.0;
                    double mx = pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * t;
                    double mz = pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * t;
                    double mw = pts[i - 1][2] + (pts[i][2] - pts[i - 1][2]) * t;
                    outPts.Add(new double[] { mx, mz, mw });
                    break;
                }
                outPts.Add(pts[i]);
            }
        }
        return outPts.Count >= 2 ? outPts : null;
    }

    // Build a clean, non-interpenetrating, level-cross-slope side road mesh with smooth ground-hugging side skirts + record junction mouth for rally cones!
    public static void BuildCleanSideRoad(
        TerrainSampler terBeforeCarve, MeshAcc roadM, MeshAcc shM, List<double[]> rawPoly,
        double yLift, double shW, double uvLenScale, bool isAsphalt, bool recordConeMouth, string label)
    {
        double mouthRoadY; bool startsAtMain;
        var pts = TrimPolyToMainRoadEdge(rawPoly, out mouthRoadY, out startsAtMain);
        if (pts == null || pts.Count < 2) return;

        // Compute running distance along trimmed side road
        double[] dists = new double[pts.Count];
        for (int i = 1; i < pts.Count; i++)
            dists[i] = dists[i - 1] + Math.Sqrt(Math.Pow(pts[i][0] - pts[i - 1][0], 2) + Math.Pow(pts[i][1] - pts[i - 1][1], 2));

        // Smooth centerline heights along side road (blend cleanly over 14m from main road edge to natural terrain!)
        double[] ycArr = new double[pts.Count];
        for (int i = 0; i < pts.Count; i++) {
            double yt = terBeforeCarve.SampleY(pts[i][0], pts[i][1], mouthRoadY);
            if (startsAtMain && dists[i] < 14.0) {
                double blend = Math.Max(0.0, Math.Min(1.0, dists[i] / 14.0));
                double s = blend * blend * (3.0 - 2.0 * blend);
                ycArr[i] = (mouthRoadY - 0.005) * (1.0 - s) + (yt + 0.012) * s;
            } else {
                ycArr[i] = yt + Math.Min(yLift, 0.014);
            }
        }
        // Record junction mouth with exact road surface Y at cone position!
        if (recordConeMouth && startsAtMain && pts.Count >= 2) {
            double dx = pts[1][0] - pts[0][0], dz = pts[1][1] - pts[0][1];
            double dl = Math.Sqrt(dx * dx + dz * dz);
            if (dl > 0.2) {
                double sampleD = isAsphalt ? 2.6 : 2.1;
                double my = ycArr[0];
                for (int i = 1; i < pts.Count; i++) {
                    if (dists[i] >= sampleD || i == pts.Count - 1) {
                        double seg = Math.Max(1e-4, dists[i] - dists[i - 1]);
                        double t = Math.Max(0, Math.Min(1, (sampleD - dists[i - 1]) / seg));
                        my = ycArr[i - 1] + (ycArr[i] - ycArr[i - 1]) * t;
                        break;
                    }
                }
                RecordedMouths.Add(new JunctionMouth {
                    X = pts[0][0], Z = pts[0][1], DirX = dx / dl, DirZ = dz / dl,
                    HalfW = pts[0][2], MouthY = my, HasMouthY = true, IsAsphalt = isAsphalt, Label = label
                });
            }
        }
        // Check if far end also rejoins main road (e.g. triangle connector at Bivio Est / Bivio Zerbi)
        double endAd, endRy, erx, erz;
        double endDCCW = NearestCCW(pts[pts.Count - 1][0], pts[pts.Count - 1][1], out endAd, out endRy, out erx, out erz);
        if (endAd < MainRoadHalfWidthAt(endDCCW) + 1.5 && dists[pts.Count - 1] > 4.0) {
            double totalL = dists[pts.Count - 1];
            for (int i = 0; i < pts.Count; i++) {
                double rem = totalL - dists[i];
                if (rem < 10.0) {
                    double blend = Math.Max(0.0, Math.Min(1.0, rem / 10.0));
                    double s = blend * blend * (3.0 - 2.0 * blend);
                    ycArr[i] = (endRy - 0.008) * (1.0 - s) + ycArr[i] * s;
                }
            }
        }

        double[] prevL = null, prevR = null, prevSL = null, prevSR = null;
        for (int i = 0; i < pts.Count; i++) {
            // Smooth entrance bell-mouth flare (1.28x at d=0 tapering smoothly to 1.0x at d=7m!)
            double flare = (startsAtMain && dists[i] < 7.0) ? (1.0 + 0.28 * Math.Pow(1.0 - dists[i] / 7.0, 2.0)) : 1.0;
            double x = pts[i][0], z = pts[i][1], hw = pts[i][2] * flare;
            int i0 = Math.Max(0, i - 1), i1 = Math.Min(pts.Count - 1, i + 1);
            double fx = pts[i1][0] - pts[i0][0], fz = pts[i1][1] - pts[i0][1];
            double fl = Math.Sqrt(fx * fx + fz * fz); if (fl < 1e-6) continue;
            fx /= fl; fz /= fl; double rx = -fz, rz = fx;

            // Clamp cross-slope cleanly (<= 0.030m across half-width!) so side roads NEVER tilt sideways or step up!
            double lx = x - rx * hw, lz = z - rz * hw, rxx = x + rx * hw, rzz = z + rz * hw;
            double yc = ycArr[i];
            double ylRaw = terBeforeCarve.SampleY(lx, lz, yc) + 0.012;
            double yrRaw = terBeforeCarve.SampleY(rxx, rzz, yc) + 0.012;
            double maxTilt = (startsAtMain && dists[i] < 9.0) ? 0.010 : 0.030;
            double yl = yc + Math.Max(-maxTilt, Math.Min(maxTilt, (ylRaw - yc) * 0.30));
            double yr = yc + Math.Max(-maxTilt, Math.Min(maxTilt, (yrRaw - yc) * 0.30));

            // Snap mouth (i == 0) flush -0.008m under outer main asphalt lip (eliminates rectangular slab step & z-fighting!)
            if (i == 0 && startsAtMain) {
                double adL, ryL, rxL, rzL; double dL = NearestCCW(lx, lz, out adL, out ryL, out rxL, out rzL);
                double adR, ryR, rxR, rzR; double dR = NearestCCW(rxx, rzz, out adR, out ryR, out rxR, out rzR);
                double hwL = MainRoadHalfWidthAt(dL) - 0.16, hwR = MainRoadHalfWidthAt(dR) - 0.16;
                if (adL > hwL + 0.06 && adL < hwL + 6.0) { double pull = adL - hwL; lx -= fx * pull; lz -= fz * pull; yl = ryL - 0.008; }
                else if (adL < hwL) { double push = hwL - adL; lx += fx * push; lz += fz * push; yl = ryL - 0.008; }
                if (adR > hwR + 0.06 && adR < hwR + 6.0) { double pull = adR - hwR; rxx -= fx * pull; rzz -= fz * pull; yr = ryR - 0.008; }
                else if (adR < hwR) { double push = hwR - adR; rxx += fx * push; rzz += fz * push; yr = ryR - 0.008; }
            }

            double[] curL = new double[] { lx, yl, lz }, curR = new double[] { rxx, yr, rzz };
            double[] curSL = null, curSR = null;
            double effShW = Math.Max(shW, 0.85);
            if (shM != null && effShW > 0) {
                double slx = lx - rx * effShW, slz = lz - rz * effShW;
                double srx = rxx + rx * effShW, srz = rzz + rz * effShW;
                // Wide soft embankment skirt (-0.35m below terrain) fading seamlessly into meadow grass!
                curSL = new double[] { slx, Math.Min(yl - 0.14, terBeforeCarve.SampleY(slx, slz, yl) - 0.35), slz };
                curSR = new double[] { srx, Math.Min(yr - 0.14, terBeforeCarve.SampleY(srx, srz, yr) - 0.35), srz };
            }
            if (prevL != null) {
                double v0 = dists[i - 1] / uvLenScale, v1 = dists[i] / uvLenScale;
                double uRep = Math.Max(1.0, (hw * 2.0) / 4.5);
                roadM.AddQuad(prevL, prevR, curR, curL, 0, v0, uRep, v1, false);
                if (shM != null && prevSL != null) {
                    // Note: u=0 touches asphalt edge, u=1 dips into matching meadow grass!
                    shM.AddQuad(prevSL, prevL, curL, curSL, 1.0, v0, 0.0, v1, false);
                    shM.AddQuad(prevR, prevSR, curSR, curR, 0.0, v0, 1.0, v1, false);
                }
            }
            prevL = curL; prevR = curR; prevSL = curSL; prevSR = curSR;
        }
    }

    // ==================== 2) COLLECT ALL REMAINING ANONYMOUS BOX BUILDINGS FROM anello_demo.kn5 ====================
    // Captures every remaining building footprint (excluding already-replaced hero landmarks) so 100% of plain boxes are replaced by rich 3D Italian farmhouses!
    public static void CollectAndClearAllAnonymousBuildings(Kn5 k, double[][] alreadyReplacedZones, StringBuilder log) {
        CollectedBuildings.Clear();
        InitCenterline(k);

        foreach (var nm in new string[] { "0BLDG_cascine_walls", "0BLDG_industrial_walls" }) {
            bool isInd = nm.Contains("industrial");
            var bn = k.Root.Children.FirstOrDefault(x => x.Name == nm);
            if (bn == null || bn.Idx.Length == 0) continue;

            // Gather triangle centroids & vertex XZ points
            var clusters = new List<Tuple<List<double>, List<double>>>();
            for (int t = 0; t < bn.Idx.Length / 3; t++) {
                int a = bn.Idx[t * 3], b = bn.Idx[t * 3 + 1], c = bn.Idx[t * 3 + 2];
                double mx = (bn.V[a * 11] + bn.V[b * 11] + bn.V[c * 11]) / 3.0;
                double mz = (bn.V[a * 11 + 2] + bn.V[b * 11 + 2] + bn.V[c * 11 + 2]) / 3.0;
                // Skip if inside an already-manually-replaced custom hero landmark zone
                bool skip = false;
                foreach (var rz in alreadyReplacedZones)
                    if (Math.Abs(mx - rz[0]) < rz[2] && Math.Abs(mz - rz[1]) < rz[2]) { skip = true; break; }
                if (skip) continue;

                Tuple<List<double>, List<double>> hit = null;
                foreach (var cl in clusters) {
                    if (Math.Abs(mx - cl.Item1[0]) < 24.0 && Math.Abs(mz - cl.Item2[0]) < 24.0) { hit = cl; break; }
                }
                if (hit == null) { hit = Tuple.Create(new List<double>(), new List<double>()); clusters.Add(hit); }
                hit.Item1.Add(bn.V[a * 11]); hit.Item1.Add(bn.V[b * 11]); hit.Item1.Add(bn.V[c * 11]);
                hit.Item2.Add(bn.V[a * 11 + 2]); hit.Item2.Add(bn.V[b * 11 + 2]); hit.Item2.Add(bn.V[c * 11 + 2]);
            }

            foreach (var cl in clusters) {
                if (cl.Item1.Count < 9) continue;
                double cx = cl.Item1.Average(), cz = cl.Item2.Average();
                // PCA orientation for natural alignment!
                double sxx = 0, szz = 0, sxz = 0;
                for (int i = 0; i < cl.Item1.Count; i++) {
                    double dx = cl.Item1[i] - cx, dz = cl.Item2[i] - cz;
                    sxx += dx * dx; szz += dz * dz; sxz += dx * dz;
                }
                double yaw = 0.5 * Math.Atan2(-2.0 * sxz, sxx - szz);
                double cs = Math.Cos(yaw), sn = Math.Sin(yaw);
                double minL = 1e9, maxL = -1e9, minW = 1e9, maxW = -1e9;
                for (int i = 0; i < cl.Item1.Count; i++) {
                    double dx = cl.Item1[i] - cx, dz = cl.Item2[i] - cz;
                    double lx = dx * cs - dz * sn, lz = dx * sn + dz * cs;
                    if (lx < minL) minL = lx; if (lx > maxL) maxL = lx;
                    if (lz < minW) minW = lz; if (lz > maxW) maxW = lz;
                }
                double len = Math.Max(9.5, Math.Min(26.0, maxL - minL));
                double wid = Math.Max(7.2, Math.Min(13.5, maxW - minW));
                if (wid > len) { double tmp = len; len = wid; wid = tmp; yaw += Math.PI * 0.5; }
                double ad, ry, rx, rz;
                NearestCCW(cx, cz, out ad, out ry, out rx, out rz);
                // Ensure zero overlap with existing collected buildings
                bool dup = false;
                foreach (var ex in CollectedBuildings)
                    if (Math.Sqrt((ex.CX - cx) * (ex.CX - cx) + (ex.CZ - cz) * (ex.CZ - cz)) < 14.0) { dup = true; break; }
                if (!dup && ad > Math.Max(10.0, wid * 0.5 + 5.5)) {
                    CollectedBuildings.Add(new BldgSpec { CX = cx, CZ = cz, Len = len, Wid = wid, Yaw = yaw, IsIndustrial = isInd, DistRoad = ad });
                }
            }
        }

        // Completely EMPTY all 5 anonymous box-building meshes in anello_demo.kn5 -> ZERO ugly parallelepipeds left anywhere!
        foreach (var nm in new string[] { "0BLDG_cascine_walls", "0BLDG_cascine_roofs", "0BLDG_industrial_walls", "0BLDG_industrial_roofs", "1WALL_buildings" }) {
            var bn = k.Root.Children.FirstOrDefault(x => x.Name == nm);
            if (bn == null) continue;
            bn.Idx = new ushort[0];
            bn.Active = false;
            bn.Renderable = 0;
        }
        log.AppendLine("Cleared 100% of anonymous box buildings in anello_demo.kn5; captured " + CollectedBuildings.Count + " countryside footprints for detailed 3D farmhouse replacement!");
    }

    // ==================== 3) BUILD RICH 3D COUNTRYSIDE FARMHOUSES & 3D RALLY TRAFFIC CONES ====================
    static void AddDetailedRuralHouse3D(
        TerrainSampler ter, ChunkedMesh wallM, ChunkedMesh roofM, ChunkedMesh stoneM, ChunkedMesh shutM, ChunkedMesh glassM, ChunkedMesh woodM,
        BldgSpec b, Random rnd)
    {
        double yg = ter.SampleY(b.CX, b.CZ, 40.0);
        double cs = Math.Cos(b.Yaw), sn = Math.Sin(b.Yaw);
        Func<double, double, double, double[]> L = (lx, ly, lz) => new double[] { b.CX + lx * cs + lz * sn, yg + ly, b.CZ - lx * sn + lz * cs };
        double len = b.Len, wid = b.Wid, hx = len * 0.5, hz = wid * 0.5;
        bool isBarn = b.IsIndustrial && rnd.NextDouble() < 0.65;
        double hWall  = isBarn ? (4.8 + rnd.NextDouble() * 1.1) : (5.8 + rnd.NextDouble() * 1.1);
        double hRidge = hWall + Math.Max(1.6, wid * 0.22);

        // 1) Stone foundation plinth + plastered masonry body
        stoneM.Cur(32).AddBoxClean(b.CX, yg - 2.6, b.CZ, len + 0.30, 3.25, wid + 0.30, b.Yaw, 2.4, true, false);
        wallM.Cur(32).AddBoxClean(b.CX, yg + 0.55, b.CZ, len, hWall - 0.55, wid, b.Yaw, 4.2, false, false);

        // 2) Gables
        Action<double[], double[], double[]> tri = (p0, p1, p2) => {
            var wm = wallM.Cur(4);
            int a = wm.AddVert(p0[0], p0[1], p0[2], 0, 1, 0, 0, 0);
            int bb = wm.AddVert(p1[0], p1[1], p1[2], 0, 1, 0, 2, 0);
            int c = wm.AddVert(p2[0], p2[1], p2[2], 0, 1, 0, 1, 0.7);
            wm.AddTri(a, bb, c);
        };
        tri(L(hx, hWall, hz), L(hx, hWall, -hz), L(hx, hRidge, 0));
        tri(L(-hx, hWall, -hz), L(-hx, hWall, hz), L(-hx, hRidge, 0));

        // 3) Architectural facades: real 3D recessed windows, stone sills, wooden shutters + timber front door / rustic barn portone!
        int winCols = Math.Max(2, (int)Math.Round(len / 3.8));
        int floors = isBarn ? 1 : 2;
        for (int fl = 0; fl < floors; fl++) {
            double wy = isBarn ? 2.4 : (1.35 + fl * 2.55);
            if (wy + 1.25 > hWall) continue;
            for (int c = 0; c < winCols; c++) {
                double lx = -hx + len * (c + 0.5) / winCols;
                foreach (int side in new int[] { -1, +1 }) {
                    // Ground floor center: rustic wooden entrance door / portone on one side!
                    if (fl == 0 && side == 1 && c == winCols / 2) {
                        double dw = isBarn ? 3.2 : 1.35, dh = isBarn ? 3.2 : 2.35;
                        var df = L(lx, 0.0, side * (hz + 0.05));
                        stoneM.Cur(24).AddBoxClean(df[0], df[1], df[2], dw + 0.28, dh + 0.16, 0.14, b.Yaw, 1.5, true, false);
                        var dp = L(lx, 0.05, side * (hz + 0.09));
                        woodM.Cur(24).AddBoxClean(dp[0], dp[1], dp[2], dw, dh, 0.10, b.Yaw, 1.6, true, false);
                        continue;
                    }
                    var gp = L(lx, wy, side * (hz + 0.05));
                    glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 0.96, 1.25, 0.08, b.Yaw, 1.0, false, false);
                    var sp = L(lx, wy - 0.09, side * (hz + 0.09));
                    stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 1.18, 0.12, 0.22, b.Yaw, 1.2, true, true);
                    if (!isBarn) {
                        var shL = L(lx - 0.68, wy, side * (hz + 0.07));
                        var shR = L(lx + 0.68, wy, side * (hz + 0.07));
                        shutM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.40, 1.26, 0.08, b.Yaw, 1.4, true, false);
                        shutM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.40, 1.26, 0.08, b.Yaw, 1.4, true, false);
                    }
                }
            }
            // End-facade windows
            foreach (int endS in new int[] { -1, +1 }) {
                var gp = L(endS * (hx + 0.05), wy, 0);
                glassM.Cur(24).AddBoxClean(gp[0], gp[1], gp[2], 0.08, 1.25, 0.96, b.Yaw, 1.0, false, false);
                var sp = L(endS * (hx + 0.09), wy - 0.09, 0);
                stoneM.Cur(24).AddBoxClean(sp[0], sp[1], sp[2], 0.22, 0.12, 1.18, b.Yaw, 1.2, true, true);
                if (!isBarn) {
                    var shL = L(endS * (hx + 0.07), wy, -0.68);
                    var shR = L(endS * (hx + 0.07), wy, +0.68);
                    shutM.Cur(24).AddBoxClean(shL[0], shL[1], shL[2], 0.08, 1.26, 0.40, b.Yaw, 1.4, true, false);
                    shutM.Cur(24).AddBoxClean(shR[0], shR[1], shR[2], 0.08, 1.26, 0.40, b.Yaw, 1.4, true, false);
                }
            }
        }

        // 4) Overhanging terracotta roof + wooden under-eave soffits + ridge tiles + corner rainwater downspouts + brick chimney!
        double oh = 0.60, rTh = 0.18, eY = hWall - oh * (hRidge - hWall) / hz;
        var rm = roofM.Cur(48);
        rm.AddQuad(L(-hx - oh, eY + rTh, hz + oh), L(hx + oh, eY + rTh, hz + oh), L(hx + oh, hRidge + rTh, 0), L(-hx - oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        rm.AddQuad(L(hx + oh, eY + rTh, -hz - oh), L(-hx - oh, eY + rTh, -hz - oh), L(-hx - oh, hRidge + rTh, 0), L(hx + oh, hRidge + rTh, 0), 0, 0, len / 2.6, wid / 2.2, true);
        woodM.Cur(16).AddQuad(L(hx + oh, eY, hz + oh), L(-hx - oh, eY, hz + oh), L(-hx - oh, hRidge, 0), L(hx + oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        woodM.Cur(16).AddQuad(L(-hx - oh, eY, -hz - oh), L(hx + oh, eY, -hz - oh), L(hx + oh, hRidge, 0), L(-hx - oh, hRidge, 0), 0, 0, len / 2.5, wid / 2.0, false);
        // Corner vertical rainwater downspouts on front facade
        foreach (double cxOff in new double[] { -hx + 0.08, hx - 0.08 }) {
            var dsp = L(cxOff, 0.0, hz + 0.09);
            woodM.Cur(24).AddBoxClean(dsp[0], dsp[1], dsp[2], 0.08, hWall, 0.08, b.Yaw, 1.0, false, false);
        }
        var rc = L(0, hRidge + rTh - 0.04, 0);
        roofM.Cur(24).AddBoxClean(rc[0], rc[1], rc[2], len + 2 * oh, 0.18, 0.26, b.Yaw, 1.5, true, false);
        if (!isBarn) {
            var chP = L(hx * 0.38, hRidge - 0.35, hz * 0.22);
            wallM.Cur(24).AddBoxClean(chP[0], chP[1], chP[2], 0.68, 1.55, 0.68, b.Yaw, 2.0, true, false);
            roofM.Cur(24).AddBoxClean(chP[0], chP[1] + 1.52, chP[2], 0.84, 0.14, 0.84, b.Yaw, 1.0, true, true);
        }
    }

    // Crisp 3D Italian Rally Traffic Cone (weighted octagonal rubber base + 12-sided fluorescent orange body + 2 reflective white bands + hollow top!)
    static void AddTrafficCone3D(MeshAcc m, double x, double yg, double z) {
        int sides = 12;
        double baseR = 0.21, baseH = 0.055;
        double coneR0 = 0.145, coneR1 = 0.036, coneH = 0.72;
        double y0 = yg - 0.015;
        // 1) Weighted black octagonal rubber base (maps to v=0.86..0.99 = matte black!)
        int bSides = 8;
        for (int i = 0; i < bSides; i++) {
            double a0 = 2 * Math.PI * i / bSides + Math.PI / 8.0, a1 = 2 * Math.PI * (i + 1) / bSides + Math.PI / 8.0;
            double c0 = Math.Cos(a0), s0 = Math.Sin(a0), c1 = Math.Cos(a1), s1 = Math.Sin(a1);
            // Outer side skirt of base
            m.AddQuad(
                new double[] { x + baseR * c1, y0, z + baseR * s1 },
                new double[] { x + baseR * c0, y0, z + baseR * s0 },
                new double[] { x + baseR * 0.90 * c0, y0 + baseH, z + baseR * 0.90 * s0 },
                new double[] { x + baseR * 0.90 * c1, y0 + baseH, z + baseR * 0.90 * s1 },
                0, 0.86, 1, 0.98, false);
            // Top collar of rubber base
            m.AddQuad(
                new double[] { x + baseR * 0.90 * c1, y0 + baseH, z + baseR * 0.90 * s1 },
                new double[] { x + baseR * 0.90 * c0, y0 + baseH, z + baseR * 0.90 * s0 },
                new double[] { x + coneR0 * c0, y0 + baseH + 0.01, z + coneR0 * s0 },
                new double[] { x + coneR0 * c1, y0 + baseH + 0.01, z + coneR0 * s1 },
                0, 0.86, 1, 0.96, false);
        }
        // 2) Tapered 12-sided fluorescent orange + 2 reflective white bands body (v=0.06 at top -> v=0.83 at base!)
        for (int i = 0; i < sides; i++) {
            double a0 = 2 * Math.PI * i / sides, a1 = 2 * Math.PI * (i + 1) / sides;
            double c0 = Math.Cos(a0), s0 = Math.Sin(a0), c1 = Math.Cos(a1), s1 = Math.Sin(a1);
            double u0 = (double)i / sides, u1 = (double)(i + 1) / sides;
            m.AddQuad(
                new double[] { x + coneR0 * c1, y0 + baseH, z + coneR0 * s1 },
                new double[] { x + coneR0 * c0, y0 + baseH, z + coneR0 * s0 },
                new double[] { x + coneR1 * c0, y0 + coneH, z + coneR1 * s0 },
                new double[] { x + coneR1 * c1, y0 + coneH, z + coneR1 * s1 },
                u0, 0.07, u1, 0.82, false);
            // Dark hollow top cap (v=0.01..0.05)
            int i0 = m.AddVert(x, y0 + coneH - 0.01, z, 0, 1, 0, 0.5, 0.02);
            int i1 = m.AddVert(x + coneR1 * c1, y0 + coneH, z + coneR1 * s1, 0, 1, 0, 0.2, 0.04);
            int i2 = m.AddVert(x + coneR1 * c0, y0 + coneH, z + coneR1 * s0, 0, 1, 0, 0.8, 0.04);
            m.AddTri(i0, i1, i2);
        }
    }

    public static void AppendTo(string projectDir, Kn5 k, Kn5Builder kb, TerrainSampler terSculpted, TerrainSampler terBeforeCarve, StringBuilder log) {
        string phTex = Path.Combine(projectDir, @"_assets_cc0\tex");
        InitCenterline(k);

        Func<string, int> MatByName = (nm) => {
            for (int i = 0; i < kb.Materials.Count; i++) if (kb.Materials[i].Name == nm) return i;
            throw new Exception("Material not found: " + nm);
        };

        // Add authentic weathered Italian "casolare di campagna" walls (high-detail Poly Haven PBR sets!), Rally Cone, and CONTINUOUS Roadside Grass!
        using (var tpD = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "broken_brick_wall_diff.jpg"), 512, 1.12, 0.98, 0.88, 6, true))
        using (var tpN = PbrTexKit.LoadResized(Path.Combine(phTex, "broken_brick_wall_nor.jpg"), 512, 512))
        using (var bw1D = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "worn_plaster_wall_diff.jpg"), 512, 1.16, 1.10, 0.98, 10, true))
        using (var bw1N = PbrTexKit.LoadResized(Path.Combine(phTex, "worn_plaster_wall_nor.jpg"), 512, 512))
        using (var bw2D = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "damaged_plaster_diff.jpg"), 512, 1.12, 1.04, 0.92, 6, true))
        using (var bw2N = PbrTexKit.LoadResized(Path.Combine(phTex, "damaged_plaster_nor.jpg"), 512, 512))
        using (var bmD  = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "brick_moss_001_diff.jpg"), 512, 1.04, 0.98, 0.90, 6, true))
        using (var bmN  = PbrTexKit.LoadResized(Path.Combine(phTex, "brick_moss_001_nor.jpg"), 512, 512))
        using (var bsD  = PbrTexKit.BuildCasolareWall(Path.Combine(phTex, "byzantine_stone_wall_diff.jpg"), 512, 1.08, 1.04, 0.96, 6, true))
        using (var bsN  = PbrTexKit.LoadResized(Path.Combine(phTex, "byzantine_stone_wall_nor.jpg"), 512, 512))
        using (var cD   = PbrTexKit.BuildRallyConeTex(256))
        using (var cN   = PbrTexKit.BuildNormalFromDiffuse(cD, 0.8))
        using (var rgD  = PbrTexKit.ChromaKeyMagenta(Path.Combine(phTex, "gen_roadgrass.jpg"), 512, 512, true, true)) {
            PbrTexKit.GradeFoliageRich(rgD, 0.68, 0.76, 0.58, 1.20);
            kb.AddTexture("pol_terracotta_wall.dds", tpD, false);  kb.AddTexture("pol_terracotta_wall_nm.dds", tpN, false);
            kb.AddTexture("pol_beige_casolare.dds",  bw1D, false); kb.AddTexture("pol_beige_casolare_nm.dds",  bw1N, false);
            kb.AddTexture("pol_stucc_aged.dds",      bw2D, false); kb.AddTexture("pol_stucc_aged_nm.dds",      bw2N, false);
            kb.AddTexture("pol_brick_moss.dds",      bmD, false);  kb.AddTexture("pol_brick_moss_nm.dds",      bmN, false);
            kb.AddTexture("pol_stone_rural.dds",     bsD, false);  kb.AddTexture("pol_stone_rural_nm.dds",     bsN, false);
            kb.AddTexture("prop_rally_cone.dds",     cD, false);   kb.AddTexture("prop_rally_cone_nm.dds",     cN, false);
            kb.AddTexture("env_roadside_grass.dds",  rgD, true);
        }

        int matTerraWall = kb.AddMaterialNM("MAT_POL_TERRACOTTA_WALL", "pol_terracotta_wall.dds", "pol_terracotta_wall_nm.dds", 0.30f, 0.24f, 0.03f, 8f);
        int matBeigeCas  = kb.AddMaterialNM("MAT_POL_BEIGE_CASOLARE",  "pol_beige_casolare.dds",  "pol_beige_casolare_nm.dds",  0.32f, 0.25f, 0.03f, 8f);
        int matStuccAged = kb.AddMaterialNM("MAT_POL_STUCC_AGED",      "pol_stucc_aged.dds",      "pol_stucc_aged_nm.dds",      0.32f, 0.25f, 0.03f, 8f);
        int matBrickMoss = kb.AddMaterialNM("MAT_POL_BRICK_MOSS",      "pol_brick_moss.dds",      "pol_brick_moss_nm.dds",      0.28f, 0.22f, 0.03f, 8f);
        int matStoneRur  = kb.AddMaterialNM("MAT_POL_STONE_RURAL",     "pol_stone_rural.dds",     "pol_stone_rural_nm.dds",     0.29f, 0.23f, 0.04f, 8f);
        int matCone      = kb.AddMaterialNM("MAT_RALLY_CONE",          "prop_rally_cone.dds",     "prop_rally_cone_nm.dds",     0.38f, 0.28f, 0.24f, 26f);
        var gateBmp = new Bitmap(32, 32, PixelFormat.Format32bppArgb);
        using (var gg = Graphics.FromImage(gateBmp)) gg.Clear(Color.FromArgb(255, 36, 40, 44));
        kb.AddTexture("gate_iron.dds", gateBmp, false);
        gateBmp.Dispose();
        int matGateIron  = kb.AddMaterial("MAT_GATE_IRON", "ksPerPixel", "gate_iron.dds", false, 0.26f, 0.20f, 0.28f, 28f);
        int matRoadGrass = kb.AddMaterial("MAT_ENV_ROADGRASS", "ksPerPixelAT", "env_roadside_grass.dds", true, 0.24f, 0.22f, 0.01f, 5f);
        int matAo        = MatByName("MAT_AO_SHADOW");

        int matOchre = MatByName("MAT_ENV_HOUSE_OCHRE");
        int matCream = MatByName("MAT_ENV_HOUSE_CREAM");
        int matBrick = MatByName("MAT_S2_SGARUP_BRICK");
        int matRoof  = MatByName("MAT_ENV_HOUSE_ROOF");
        int matStone = MatByName("MAT_ENV_STONE_BASE");
        int matShut  = MatByName("MAT_ENV_SHUTTERS");
        int matGlass = MatByName("MAT_ENV_GLASS");
        int matWood  = MatByName("MAT_CHIESA_WOOD");

        // 8 authentic varied weathered Italian "casolare" wall materials!
        var wallPal = new ChunkedMesh[] {
            new ChunkedMesh("0POL_houses_ochre",   matOchre,     true),
            new ChunkedMesh("0POL_houses_cream",   matCream,     true),
            new ChunkedMesh("0POL_houses_terra",   matTerraWall, true),
            new ChunkedMesh("0POL_houses_brick",   matBrick,     true),
            new ChunkedMesh("0POL_houses_beige",   matBeigeCas,  true),
            new ChunkedMesh("0POL_houses_stucc",   matStuccAged, true),
            new ChunkedMesh("0POL_houses_bmoss",   matBrickMoss, true),
            new ChunkedMesh("0POL_houses_rstone",  matStoneRur,  true)
        };
        var mRoof   = new ChunkedMesh("0POL_houses_roof",   matRoof,      true);
        var mStone  = new ChunkedMesh("0POL_houses_stone",  matStone,     true);
        var mShut   = new ChunkedMesh("0POL_houses_shut",   matShut,      true);
        var mGlass  = new ChunkedMesh("0POL_houses_glass",  matGlass,     false);
        var mWood   = new ChunkedMesh("0POL_houses_wood",   matWood,      true);
        var mGateI  = new ChunkedMesh("0POL_gates_iron",    matGateIron,  true);
        var mGateS  = new ChunkedMesh("0POL_gates_stone",   matStone,     true);
        var mCones  = new ChunkedMesh("0PROP_rally_cones",  matCone,      true);
        var mRGrass = new ChunkedMesh("0ENV_roadside_grass",matRoadGrass, false);
        var mAoTrk  = new ChunkedMesh("0DECAL_ao_track",    matAo,        false);

        // 1) BUILD ALL REALISTIC COUNTRYSIDE FARMHOUSES + DRIVEWAY GATES (CANCELLI)
        var rnd = new Random(8899);
        int gateCount = 0;
        for (int i = 0; i < CollectedBuildings.Count; i++) {
            var b = CollectedBuildings[i];
            int palIdx = b.IsIndustrial ? (new int[] { 3, 6, 7, 4 }[i % 4]) : ((i * 5 + 3) % wallPal.Length);
            AddDetailedRuralHouse3D(terSculpted, wallPal[palIdx], mRoof, mStone, mShut, mGlass, mWood, b, rnd);
            // Automatic roadside driveway gate for houses right along the circuit (< 28m from road centerline!)
            if (b.DistRoad < 28.0 && !b.IsIndustrial) {
                double adB, ryB, rxB, rzB;
                double dB = NearestCCW(b.CX, b.CZ, out adB, out ryB, out rxB, out rzB);
                double pX0, pZ0, pY0, pFx, pFz, pRx, pRz;
                RoadPoseAt(dB, out pX0, out pZ0, out pY0, out pFx, out pFz, out pRx, out pRz);
                double dotR = (b.CX - pX0) * pRx + (b.CZ - pZ0) * pRz;
                double sgn = dotR >= 0 ? 1.0 : -1.0;
                double gx = pX0 + pRx * sgn * (MainRoadHalfWidthAt(dB) + 2.4);
                double gz = pZ0 + pRz * sgn * (MainRoadHalfWidthAt(dB) + 2.4);
                if (!IsNearSideRoad(gx, gz, 3.8)) {
                    double gyaw = Math.Atan2(-pFz, pFx);
                    AddDrivewayGate3D(terSculpted, mGateI, mGateS, gx, gz, gyaw, 3.8, 1.55, (i % 3 == 0));
                    gateCount++;
                }
            }
        }
        // Prominent roadside landmark gates across S1, S2, S3!
        double[][] heroGates = {
            new double[] {  478, -1, 5.4, 3.8, 1.65, 1 }, // 031s Villa S1
            new double[] { 2020, -1, 5.4, 4.0, 1.60, 0 }, // White farmhouse past Chiesetta
            new double[] { 3018, -1, 4.2, 3.5, 1.50, 1 }, // Cisari courtyard
            new double[] { 3355, +1, 4.2, 3.5, 1.50, 0 }, // Albera courtyard
            new double[] { 3954, -1, 4.0, 3.6, 1.55, 1 }, // 2 Str. Zerbi
            new double[] { 4480, +1, 5.4, 4.0, 1.65, 0 }, // 22 SP74
            new double[] { 5218, -1, 5.4, 4.2, 1.70, 1 }, // 8 SP74 Corte di Tosina
            new double[] { 5313, -1, 5.4, 3.8, 1.55, 0 }, // White bend house SP74
            new double[] { 5385, +1, 5.4, 4.0, 1.65, 0 }  // 6 SP74
        };
        foreach (var hg in heroGates) {
            double gx, gz, gy, gfx, gfz, grx, grz;
            RoadPoseAt(hg[0], out gx, out gz, out gy, out gfx, out gfz, out grx, out grz);
            double px = gx + grx * hg[1] * hg[2], pz = gz + grz * hg[1] * hg[2];
            if (!IsNearSideRoad(px, pz, 2.2)) {
                AddDrivewayGate3D(terSculpted, mGateI, mGateS, px, pz, Math.Atan2(-gfz, gfx), hg[3], hg[4], hg[5] > 0.5);
                gateCount++;
            }
        }
        // Chiesetta tower farmhouse driveway gate (-154, -776)
        AddDrivewayGate3D(terSculpted, mGateI, mGateS, -154.0, -776.0, 1.15, 3.8, 1.60, true);
        gateCount++;

        // 2) PLACE 3D RALLY TRAFFIC CONES (BIRILLI) ACROSS EVERY INTERSECTION & SIDE-ROAD MOUTH!
        // Also add mouths for the 3 pre-existing gravel roads in anello_demo.kn5 (spspur, sanpietro, albera)
        var allMouths = new List<JunctionMouth>(RecordedMouths);
        // Existing gravel variant entrance (858.4, -303.9) -> goes NE
        allMouths.Add(new JunctionMouth { X = 861.5, Z = -301.2, DirX = 0.72, DirZ = 0.69, HalfW = 2.6, IsAsphalt = false, Label = "Variante_spspur" });
        // Existing gravel variant re-entry (767.9, -418.7) -> goes NE
        allMouths.Add(new JunctionMouth { X = 770.8, Z = -415.2, DirX = 0.70, DirZ = 0.71, HalfW = 2.8, IsAsphalt = false, Label = "Variante_sanpietro" });
        // Existing gravel Albera south track (-765, -342) -> goes S
        allMouths.Add(new JunctionMouth { X = -767.0, Z = -337.0, DirX = 0.20, DirZ = 0.98, HalfW = 2.5, IsAsphalt = false, Label = "Variante_albera" });

        // Deduplicate closely spaced mouths (e.g. twin legs < 7m apart) & place neat perpendicular cone rows 2.4m into each side road!
        var placedMouths = new List<double[]>();
        int coneCount = 0;
        foreach (var m in allMouths) {
            // Skip tiny connector stub that runs immediately along a triangle where main arm already gets cones
            if (m.Label != null && m.Label.Contains("NoCones")) continue;
            // Shift 2.4m outward along side-road direction so cones sit clearly inside the side road & NEVER obstruct the main racing line!
            double push = m.IsAsphalt ? 2.6 : 2.1;
            double cx = m.X + m.DirX * push, cz = m.Z + m.DirZ * push;
            // Verify clear of main road carriageway (>= mainHW + 1.2m!)
            double ad, ry, mrx, mrz;
            double dCCW = NearestCCW(cx, cz, out ad, out ry, out mrx, out mrz);
            double minClear = MainRoadHalfWidthAt(dCCW) + 1.25;
            if (ad < minClear) {
                double extra = minClear - ad + 0.5;
                cx += m.DirX * extra; cz += m.DirZ * extra;
            }
            bool nearDup = false;
            foreach (var pm in placedMouths)
                if (Math.Sqrt((pm[0] - cx) * (pm[0] - cx) + (pm[1] - cz) * (pm[1] - cz)) < 5.2) { nearDup = true; break; }
            if (nearDup) continue;
            placedMouths.Add(new double[] { cx, cz });

            double px = -m.DirZ, pz = m.DirX; // perpendicular across side road width
            int nCones = m.IsAsphalt ? Math.Max(4, Math.Min(6, (int)Math.Round(m.HalfW * 2.0 / 1.15) + 1))
                                     : Math.Max(3, Math.Min(4, (int)Math.Round(m.HalfW * 2.0 / 1.15) + 1));
            double span = Math.Max(2.2, m.HalfW * 1.75);
            for (int c = 0; c < nCones; c++) {
                double frac = (nCones == 1) ? 0.0 : ((double)c / (nCones - 1) - 0.5);
                // Slight natural chevron bow (center cones 0.25m further forward toward driver for high visibility!)
                double bow = (0.25 - Math.Abs(frac) * 0.5) * 0.45;
                double qx = cx + px * (frac * span) - m.DirX * bow;
                double qz = cz + pz * (frac * span) - m.DirZ * bow;
                // Double-check each individual cone stays strictly outside main carriageway!
                double qad, qry, qrx, qrz;
                double qd = NearestCCW(qx, qz, out qad, out qry, out qrx, out qrz);
                if (qad < MainRoadHalfWidthAt(qd) + 0.75) continue;
                double qy = m.HasMouthY ? m.MouthY : (terBeforeCarve.SampleY(qx, qz, qry) + 0.032);
                AddTrafficCone3D(mCones.Cur(180), qx, qy, qz);
                coneCount++;
            }
        }

        // 3) CONTINUOUS DENSE LOW-PROFILE ROADSIDE GRASS RIBBONS (NO isolated X-crosses!)
        // Hugs BOTH verges continuously along the entire 5.96 km loop, interrupting cleanly at EVERY side road!
        int grassRibbons = 0;
        double totalLoopLen = ccw[ccw.Count - 1][3];
        for (double d = 14.0; d < totalLoopLen - 14.0; d += 1.65) {
            if ((d > 2962 && d < 3058) || (d > 3305 && d < 3422)) continue;
            int idx = 0; while (idx + 1 < ccw.Count && ccw[idx + 1][3] < d) idx++;
            int pa = (idx - 3 + ccw.Count) % ccw.Count, pb = (idx + 3) % ccw.Count;
            double rx0 = ccw[idx][0], rz0 = ccw[idx][1], ry0 = ccw[idx][2];
            double fx = ccw[pb][0] - ccw[pa][0], fz = ccw[pb][1] - ccw[pa][1];
            double fl = Math.Sqrt(fx * fx + fz * fz); fx /= fl; fz /= fl;
            double rx = -fz, rz = fx;
            double hw = MainRoadHalfWidthAt(d);

            foreach (int side in new int[] { -1, +1 }) {
                // Two subtle staggered parallel verge strips for natural grassy fullness along shoulders & embankments
                for (int layer = 0; layer < 2; layer++) {
                    double latBase = layer == 0 ? (hw + 0.48 + rnd.NextDouble() * 0.28) : (hw + 1.05 + rnd.NextDouble() * 0.50);
                    double gx = rx0 + rx * side * latBase, gz = rz0 + rz * side * latBase;
                    if (IsNearSideRoad(gx, gz, 2.4)) continue;
                    double yg = terSculpted.SampleY(gx, gz, ry0) - 0.05;
                    double gh = layer == 0 ? (0.30 + rnd.NextDouble() * 0.16) : (0.38 + rnd.NextDouble() * 0.20);
                    double halfLen = 0.96 + rnd.NextDouble() * 0.28;
                    double a = Math.Atan2(fz, fx) + (rnd.NextDouble() - 0.5) * 0.36; // gently angled ±10 deg along road edge!
                    double dx = Math.Cos(a) * halfLen, dz = Math.Sin(a) * halfLen;
                    var gm = mRGrass.Cur(16); int sv = gm.VCount;
                    gm.AddQuad(
                        new double[] { gx - dx, yg, gz - dz },
                        new double[] { gx + dx, yg, gz + dz },
                        new double[] { gx + dx, yg + gh, gz + dz },
                        new double[] { gx - dx, yg + gh, gz - dz },
                        rnd.NextDouble() * 0.4, 0, 1.0, 1.0, true);
                    for (int v = sv; v < gm.VCount; v++) { gm.V[v * 11 + 3] = 0f; gm.V[v * 11 + 4] = 0.96f; gm.V[v * 11 + 5] = 0.25f; }
                    grassRibbons++;
                }
            }
        }

        // 4) TRACK-WIDE CONTACT AMBIENT OCCLUSION (soft shadow bands at embankment feet, Cisari/Albera cascine bases, 2 Str. Zerbi wall!)
        int aoSegs = 0;
        Action<double, double, int, double, double> EmitAoAlong = (dStart, dEnd, sideSign, latFromCenter, widthOut) => {
            double step = 5.0;
            for (double d = dStart; d < dEnd - 0.5; d += step) {
                double d1 = Math.Min(d + step, dEnd);
                int i0 = 0; while (i0 + 1 < ccw.Count && ccw[i0 + 1][3] < d) i0++;
                int i1 = 0; while (i1 + 1 < ccw.Count && ccw[i1 + 1][3] < d1) i1++;
                int pa0 = (i0 - 2 + ccw.Count) % ccw.Count, pb0 = (i0 + 2) % ccw.Count;
                double fx0 = ccw[pb0][0] - ccw[pa0][0], fz0 = ccw[pb0][1] - ccw[pa0][1]; double l0 = Math.Sqrt(fx0 * fx0 + fz0 * fz0); fx0 /= l0; fz0 /= l0;
                double rx0 = -fz0, rz0 = fx0;
                int pa1 = (i1 - 2 + ccw.Count) % ccw.Count, pb1 = (i1 + 2) % ccw.Count;
                double fx1 = ccw[pb1][0] - ccw[pa1][0], fz1 = ccw[pb1][1] - ccw[pa1][1]; double l1 = Math.Sqrt(fx1 * fx1 + fz1 * fz1); fx1 /= l1; fz1 /= l1;
                double rx1 = -fz1, rz1 = fx1;

                double x0 = ccw[i0][0] + rx0 * sideSign * latFromCenter, z0 = ccw[i0][1] + rz0 * sideSign * latFromCenter;
                double x1 = ccw[i1][0] + rx1 * sideSign * latFromCenter, z1 = ccw[i1][1] + rz1 * sideSign * latFromCenter;
                if (IsNearSideRoad((x0 + x1) * 0.5, (z0 + z1) * 0.5, 2.2)) continue;
                // Extend inward toward road edge so contact AO darkens the foot of the slope/wall!
                double ox0 = x0 - rx0 * sideSign * widthOut, oz0 = z0 - rz0 * sideSign * widthOut;
                double ox1 = x1 - rx1 * sideSign * widthOut, oz1 = z1 - rz1 * sideSign * widthOut;
                double y0 = terSculpted.SampleY(x0, z0, ccw[i0][2]) + 0.035;
                double y1 = terSculpted.SampleY(x1, z1, ccw[i1][2]) + 0.035;
                double oy0 = terSculpted.SampleY(ox0, oz0, ccw[i0][2]) + 0.032;
                double oy1 = terSculpted.SampleY(ox1, oz1, ccw[i1][2]) + 0.032;
                double ny = (oz0 - z0) * (x1 - x0) - (ox0 - x0) * (z1 - z0);
                double[] a = { x0, y0, z0 }, b = { ox0, oy0, oz0 }, c = { ox1, oy1, oz1 }, dd = { x1, y1, z1 };
                if (ny >= 0) mAoTrk.Cur(16).AddQuad(a, b, c, dd, 0, 0, 1, 1, false);
                else mAoTrk.Cur(16).AddQuad(dd, c, b, a, 0, 0, 1, 1, false);
                aoSegs++;
            }
        };
        // Embankment foot AO (matches CarveAndSculptTrack ranges!)
        EmitAoAlong(180, 345, +1, 4.6, 1.35); EmitAoAlong(180, 345, -1, 4.6, 1.35);
        EmitAoAlong(355, 452, +1, 4.6, 1.35); EmitAoAlong(355, 452, -1, 4.6, 1.35);
        EmitAoAlong(950, 1130, -1, 4.6, 1.35); EmitAoAlong(1155, 1485, -1, 4.6, 1.35);
        EmitAoAlong(1695, 1820, +1, 4.6, 1.35); EmitAoAlong(1835, 1922, -1, 4.6, 1.35);
        EmitAoAlong(2365, 2485, +1, 4.6, 1.35); EmitAoAlong(2665, 2785, -1, 4.6, 1.35);
        EmitAoAlong(2860, 2955, +1, 3.8, 1.25); EmitAoAlong(2860, 2955, -1, 3.8, 1.25);
        EmitAoAlong(3180, 3285, +1, 3.8, 1.25); EmitAoAlong(3535, 3665, +1, 3.8, 1.25);
        EmitAoAlong(3690, 3920, +1, 3.8, 1.25); EmitAoAlong(3690, 3920, -1, 3.8, 1.25);
        EmitAoAlong(3985, 4060, -1, 3.8, 1.25);
        EmitAoAlong(4370, 4445, +1, 4.6, 1.35); EmitAoAlong(4370, 4445, -1, 4.6, 1.35);
        EmitAoAlong(4680, 4800, -1, 4.6, 1.35); EmitAoAlong(4810, 5205, +1, 4.6, 1.35);
        EmitAoAlong(5430, 5650, -1, 4.6, 1.35);
        // Cisari & Albera roadside cascine base AO + 2 Str. Zerbi wall AO!
        EmitAoAlong(2985, 3050, -1, 3.7, 1.45); EmitAoAlong(2985, 3050, +1, 3.7, 1.45);
        EmitAoAlong(3315, 3410, -1, 3.7, 1.45); EmitAoAlong(3315, 3410, +1, 3.7, 1.45);
        EmitAoAlong(3928, 3982, -1, 3.55, 1.25);

        // 5) OSM WOODLAND GROVES + MID-GROUND HEDGEROWS + DISTANT WOODLAND AO + 360° GARDA/PREALPI HORIZON BACKDROP!
        int matWoodRob  = MatByName("MAT_ENV_TREE_ROBINIA");
        int matWoodCarp = MatByName("MAT_ENV_TREE_CARPINO");
        int matWoodOak  = MatByName("MAT_ENV_TREE_OAK");
        int matWoodPop  = MatByName("MAT_ENV_TREE_BRIGHT");
        int matWoodOlv  = MatByName("MAT_ENV_TREE_OLIVO");
        int matWoodPine = MatByName("MAT_ENV_TREE_PINE");
        int matWoodBark = MatByName("MAT_ENV_BARK");

        var mWR = new ChunkedMesh("0POL_woods_robinia", matWoodRob,  true);
        var mWC = new ChunkedMesh("0POL_woods_carpino", matWoodCarp, true);
        var mWO = new ChunkedMesh("0POL_woods_oak",     matWoodOak,  true);
        var mWP = new ChunkedMesh("0POL_woods_poplar",  matWoodPop,  true);
        var mWV = new ChunkedMesh("0POL_woods_olivo",   matWoodOlv,  true);
        var mWI = new ChunkedMesh("0POL_woods_pine",    matWoodPine, true);
        var mWB = new ChunkedMesh("0POL_woods_trunks",  matWoodBark, true);
        var mAoWood = new ChunkedMesh("0DECAL_ao_woodland", matAo,   false);

        Action<double, double, double, double, int> AddPolTree = (tx, tz, th, tr, knd) => {
            double y0 = terSculpted.SampleY(tx, tz, 40.0) - 0.30;
            // Tapered 6-sided trunk
            mWB.Cur(48).AddCylinder(tx, y0, y0 + th * 0.30, tz, Math.Max(0.14, tr * 0.062), 6);
            var cm = knd == 0 ? mWR : (knd == 1 ? mWC : (knd == 2 ? mWO : (knd == 3 ? mWP : (knd == 4 ? mWV : mWI))));
            var mc = cm.Cur(32); int sv = mc.VCount;
            double rot0 = rnd.NextDouble() * Math.PI;
            for (int kk = 0; kk < 2; kk++) { // 2 crossed cards for light distant/mid woodland draw cost!
                double a = rot0 + kk * Math.PI * 0.5;
                double dx = Math.Cos(a) * tr, dz = Math.Sin(a) * tr;
                mc.AddQuad(new double[] { tx - dx, y0, tz - dz }, new double[] { tx + dx, y0, tz + dz }, new double[] { tx + dx, y0 + th, tz + dz }, new double[] { tx - dx, y0 + th, tz - dz }, 0, 0, 1, 1, true);
            }
            PbrTexKit.ApplySphericalNormals(mc, sv, tx, y0 + th * 0.45, tz, th * 0.42);
        };
        Action<double, double, double> AddWoodAo = (ax, az, rad) => {
            double yc = terSculpted.SampleY(ax, az, 40.0) + 0.06;
            double y0 = terSculpted.SampleY(ax - rad, az - rad, yc) + 0.06;
            double y1 = terSculpted.SampleY(ax + rad, az - rad, yc) + 0.06;
            double y2 = terSculpted.SampleY(ax + rad, az + rad, yc) + 0.06;
            double y3 = terSculpted.SampleY(ax - rad, az + rad, yc) + 0.06;
            mAoWood.Cur(12).AddQuad(new double[] { ax - rad, y0, az - rad }, new double[] { ax - rad, y3, az + rad }, new double[] { ax + rad, y2, az + rad }, new double[] { ax + rad, y1, az - rad }, 0, 0, 1, 1, false);
        };
        Func<double, double, bool> IsClearForWood = (tx, tz) => {
            double ad, ry, mrx, mrz;
            double d = NearestCCW(tx, tz, out ad, out ry, out mrx, out mrz);
            if (ad < MainRoadHalfWidthAt(d) + 6.0) return false;
            if (IsNearSideRoad(tx, tz, 4.5)) return false;
            for (int bi = 0; bi < CollectedBuildings.Count; bi++) {
                var b = CollectedBuildings[bi];
                double dx = tx - b.CX, dz = tz - b.CZ;
                if (dx * dx + dz * dz < 225.0) return false;
            }
            return true;
        };

        int woodTrees = 0, clumpTrees = 0, woodAoCnt = 0;
        // A) Real OSM "wood" / "forest" polygons within 650m of centerline (jittered 14m grid, cap ~850 trees)
        foreach (var poly in OsmLoader.LandusePolys) {
            if (poly.Kind != "wood" || woodTrees >= 850) continue;
            double pcx = (poly.MinX + poly.MaxX) * 0.5, pcz = (poly.MinZ + poly.MaxZ) * 0.5;
            double pad, pry, prx, prz;
            NearestCCW(pcx, pcz, out pad, out pry, out prx, out prz);
            if (pad > 650.0) continue;
            double stepW = 14.5;
            for (double gx = poly.MinX + 4; gx <= poly.MaxX - 4 && woodTrees < 850; gx += stepW) {
                for (double gz = poly.MinZ + 4; gz <= poly.MaxZ - 4 && woodTrees < 850; gz += stepW) {
                    double tx = gx + (rnd.NextDouble() - 0.5) * 9.0, tz = gz + (rnd.NextDouble() - 0.5) * 9.0;
                    if (!OsmLoader.PointInPoly(poly, tx, tz)) continue;
                    if (!IsClearForWood(tx, tz)) continue;
                    double p = rnd.NextDouble();
                    int knd = p < 0.30 ? 0 : (p < 0.54 ? 1 : (p < 0.74 ? 2 : (p < 0.86 ? 3 : (p < 0.94 ? 4 : 5))));
                    double th = knd == 4 ? (6.8 + rnd.NextDouble() * 2.2) : (10.0 + rnd.NextDouble() * 6.5);
                    double tr = knd == 4 ? (3.0 + rnd.NextDouble() * 1.1) : (4.2 + rnd.NextDouble() * 2.2);
                    AddPolTree(tx, tz, th, tr, knd);
                    woodTrees++;
                    if (woodTrees % 3 == 0) { AddWoodAo(tx, tz, 9.5); woodAoCnt++; }
                }
            }
        }
        // B) Mid-ground hillside hedgerows & wooded clumps (ad = 25..135m) so the Colline Moreniche look authentically wooded!
        for (double d = 50.0; d < totalLoopLen - 50.0 && clumpTrees < 320; d += 68.0) {
            int idx = 0; while (idx + 1 < ccw.Count && ccw[idx + 1][3] < d) idx++;
            int pa = (idx - 3 + ccw.Count) % ccw.Count, pb = (idx + 3) % ccw.Count;
            double fx = ccw[pb][0] - ccw[pa][0], fz = ccw[pb][1] - ccw[pa][1];
            double fl = Math.Sqrt(fx * fx + fz * fz); fx /= fl; fz /= fl;
            double rx = -fz, rz = fx;
            int side = rnd.Next(0, 2) == 0 ? -1 : +1;
            double distOut = 28.0 + rnd.NextDouble() * 98.0;
            double cx = ccw[idx][0] + rx * side * distOut, cz = ccw[idx][1] + rz * side * distOut;
            int nInClump = 3 + rnd.Next(0, 3);
            bool aoPlaced = false;
            for (int t = 0; t < nInClump && clumpTrees < 320; t++) {
                double tx = cx + (rnd.NextDouble() - 0.5) * 18.0, tz = cz + (rnd.NextDouble() - 0.5) * 18.0;
                if (!IsClearForWood(tx, tz)) continue;
                double p = rnd.NextDouble();
                int knd = p < 0.30 ? 0 : (p < 0.54 ? 1 : (p < 0.74 ? 2 : (p < 0.86 ? 3 : (p < 0.94 ? 4 : 5))));
                double th = knd == 4 ? (6.8 + rnd.NextDouble() * 2.2) : (10.5 + rnd.NextDouble() * 6.0);
                double tr = knd == 4 ? (3.0 + rnd.NextDouble() * 1.1) : (4.3 + rnd.NextDouble() * 2.0);
                AddPolTree(tx, tz, th, tr, knd);
                clumpTrees++;
                if (!aoPlaced) { AddWoodAo(cx, cz, 12.0); woodAoCnt++; aoPlaced = true; }
            }
        }

        // C) 360° Seamless Panoramic Horizon Backdrop Ring (Prealpi / Monte Baldo / Colline Moreniche — blends with ANY AC/CSP sky!)
        using (var bgBmp = PbrTexKit.BuildHorizonBackdrop(Path.Combine(phTex, "forest_ground_04_diff.jpg"), 2048, 512)) {
            kb.AddTexture("bg_horizon_garda.dds", bgBmp, true);
        }
        int matBg = kb.AddMaterial("MAT_BG_HORIZON", "ksPerPixelAT", "bg_horizon_garda.dds", true, 0.22f, 0.30f, 0.0f, 2f);
        var mBg = new MeshAcc { Name = "0BG_horizon_backdrop", MatIdx = matBg, CastShadows = false };
        {
            double bgCx = 160.0, bgCz = -240.0, bgR = 2850.0, yBot = -180.0, yTop = 440.0;
            int segs = 48;
            for (int s = 0; s < segs; s++) {
                double a0 = 2.0 * Math.PI * s / segs, a1 = 2.0 * Math.PI * (s + 1) / segs;
                double x0 = bgCx + Math.Cos(a0) * bgR, z0 = bgCz + Math.Sin(a0) * bgR;
                double x1 = bgCx + Math.Cos(a1) * bgR, z1 = bgCz + Math.Sin(a1) * bgR;
                double u0 = 2.0 * s / segs, u1 = 2.0 * (s + 1) / segs;
                // Inward-facing quad: p0=(x1)->u1, p1=(x0)->u0 so U increases smoothly around the cylinder with ZERO mirroring!
                mBg.AddQuad(
                    new double[] { x1, yBot, z1 },
                    new double[] { x0, yBot, z0 },
                    new double[] { x0, yTop, z0 },
                    new double[] { x1, yTop, z1 },
                    u1, 0, u0, 1, false);
            }
        }
        var bgNode = mBg.ToNodePreserveNormals();
        bgNode.LodOut = 0f;
        kb.Nodes.Add(bgNode);

        // Flush all Polish meshes into kb!
        var allGroups = new List<ChunkedMesh>();
        allGroups.AddRange(wallPal);
        allGroups.AddRange(new ChunkedMesh[] { mRoof, mStone, mShut, mGlass, mWood, mGateI, mGateS, mCones, mRGrass, mAoTrk, mWR, mWC, mWO, mWP, mWV, mWI, mWB, mAoWood });
        int totV = 0, totT = 0, mCnt = 0;
        foreach (var grp in allGroups) foreach (var ma in grp.Chunks) {
            if (ma.I.Count == 0) continue;
            bool preserveN = ma.Name.Contains("roadside_grass") || ma.Name.StartsWith("0POL_woods_") && !ma.Name.Contains("trunks");
            var node = preserveN ? ma.ToNodePreserveNormals() : ma.ToNode(ma.Name.Contains("cones") || ma.Name.Contains("trunks"));
            if (ma.Name.StartsWith("0DECAL_ao_")) node.B2 = 1; // AlphaBlend AO!
            kb.Nodes.Add(node); totV += node.VCount; totT += node.Idx.Length / 3; mCnt++;
        }
        log.AppendLine(string.Format("Merged Polish pass: {0} meshes, {1:N0} verts, {2:N0} tris ({3} casolari across 8 walls, {4} driveway gates, {5} rally cones across {6} mouths, {7} continuous grass ribbons, {8} track AO + {9} wood AO, {10} OSM wood + {11} clump trees, 360° horizon ring!)",
            mCnt, totV, totT, CollectedBuildings.Count, gateCount, coneCount, placedMouths.Count, grassRibbons, aoSegs, woodAoCnt, woodTrees, clumpTrees));
    }
}
