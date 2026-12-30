using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

public class Chain { public List<double[]> P = new List<double[]>(); } // each: x,z,y

public static class RoadTool {
    public static List<Chain> Chains = new List<Chain>();
    static List<double[]> allPts = new List<double[]>(); // x,z,y,chainIdx,ptIdx

    // Centerline = vertices with uv.x==0.5 in road meshes; order by uv.y; split on jumps
    public static void BuildCenterline(Kn5 k, string[] names) {
        Chains.Clear();
        var pts = new List<double[]>(); // x,z,y,v,i,type
        foreach (var n in k.Root.Children) {
            if (!names.Contains(n.Name)) continue;
            int typ = Array.IndexOf(names, n.Name);
            for (int i = 0; i < n.VCount; i++) {
                float u = n.V[i * 11 + 6];
                if (Math.Abs(u - 0.5f) < 1e-3) pts.Add(new double[] { n.V[i * 11], n.V[i * 11 + 2], n.V[i * 11 + 1], n.V[i * 11 + 7], i, typ });
            }
        }
        // greedy chaining by proximity (road vertices are ~2m apart)
        var used = new bool[pts.Count];
        // grid index
        var grid = new Dictionary<long, List<int>>();
        Func<double, double, long> key = (x, z) => ((long)Math.Floor(x / 6.0) + 100000) * 1000003L + ((long)Math.Floor(z / 6.0) + 100000);
        for (int i = 0; i < pts.Count; i++) { long g = key(pts[i][0], pts[i][1]); if (!grid.ContainsKey(g)) grid[g] = new List<int>(); grid[g].Add(i); }
        Func<double, double, int, int> nn = (x, z, ex) => {
            int best = -1; double bd = 1e18;
            int gx = (int)Math.Floor(x / 6.0), gz = (int)Math.Floor(z / 6.0);
            for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) {
                long g = ((long)(gx + a) + 100000) * 1000003L + ((long)(gz + b) + 100000);
                List<int> l; if (!grid.TryGetValue(g, out l)) continue;
                foreach (int j in l) { if (used[j] || j == ex) continue; double d = (pts[j][0] - x) * (pts[j][0] - x) + (pts[j][1] - z) * (pts[j][1] - z); if (d < bd) { bd = d; best = j; } }
            }
            return (best >= 0 && bd < 25.0) ? best : -1; // max 5 m link
        };
        for (int s = 0; s < pts.Count; s++) {
            if (used[s]) continue;
            // grow both ways from s
            var fwd = new List<int>(); var bwd = new List<int>();
            used[s] = true;
            int cur = s;
            while (true) { int nx = nn(pts[cur][0], pts[cur][1], -1); if (nx < 0) break; used[nx] = true; fwd.Add(nx); cur = nx; }
            cur = s;
            while (true) { int nx = nn(pts[cur][0], pts[cur][1], -1); if (nx < 0) break; used[nx] = true; bwd.Add(nx); cur = nx; }
            var ch = new Chain();
            for (int i = bwd.Count - 1; i >= 0; i--) ch.P.Add(new double[] { pts[bwd[i]][0], pts[bwd[i]][1], pts[bwd[i]][2], pts[bwd[i]][5] });
            ch.P.Add(new double[] { pts[s][0], pts[s][1], pts[s][2], pts[s][5] });
            foreach (int f in fwd) ch.P.Add(new double[] { pts[f][0], pts[f][1], pts[f][2], pts[f][5] });
            Chains.Add(ch);
        }
        // spatial index of samples
        allPts.Clear(); gridS.Clear();
        for (int c = 0; c < Chains.Count; c++) for (int i = 0; i < Chains[c].P.Count; i++) {
            var p = Chains[c].P[i]; allPts.Add(new double[] { p[0], p[1], p[2], c, i, p[3] });
        }
        for (int i = 0; i < allPts.Count; i++) { long g = GK(allPts[i][0], allPts[i][1]); if (!gridS.ContainsKey(g)) gridS[g] = new List<int>(); gridS[g].Add(i); }
    }
    static Dictionary<long, List<int>> gridS = new Dictionary<long, List<int>>();
    const double CELL = 20.0;
    static long GK(double x, double z) { return ((long)Math.Floor(x / CELL) + 100000) * 1000003L + ((long)Math.Floor(z / CELL) + 100000); }

    // returns nearest sample; outputs signed lateral distance d (left positive) and y of centerline
    public static bool Nearest(double x, double z, double maxDist, out double d, out double along, out int sample, out double nx, out double nz) {
        d = 0; along = 0; sample = -1; nx = 0; nz = 0;
        int gx = (int)Math.Floor(x / CELL), gz = (int)Math.Floor(z / CELL);
        int r = (int)Math.Ceiling(maxDist / CELL);
        double bd = 1e18; int bi = -1;
        for (int a = -r; a <= r; a++) for (int b = -r; b <= r; b++) {
            long g = ((long)(gx + a) + 100000) * 1000003L + ((long)(gz + b) + 100000);
            List<int> l; if (!gridS.TryGetValue(g, out l)) continue;
            foreach (int j in l) { double dd = (allPts[j][0] - x) * (allPts[j][0] - x) + (allPts[j][1] - z) * (allPts[j][1] - z); if (dd < bd) { bd = dd; bi = j; } }
        }
        if (bi < 0 || bd > maxDist * maxDist) return false;
        var s = allPts[bi]; var ch = Chains[(int)s[3]]; int idx = (int)s[4];
        int i0 = Math.Max(0, idx - 1), i1 = Math.Min(ch.P.Count - 1, idx + 1);
        double tx = ch.P[i1][0] - ch.P[i0][0], tz = ch.P[i1][1] - ch.P[i0][1];
        double tl = Math.Sqrt(tx * tx + tz * tz); if (tl < 1e-6) return false;
        tx /= tl; tz /= tl;
        nx = -tz; nz = tx;
        d = (x - s[0]) * nx + (z - s[1]) * nz;
        along = (x - s[0]) * tx + (z - s[1]) * tz;
        sample = bi;
        return true;
    }
    public static double SampleY(int sample) { return allPts[sample][2]; }
    public static int SampleCount() { return allPts.Count; }
    public static double[] Sample(int sample) { return allPts[sample]; }
}

