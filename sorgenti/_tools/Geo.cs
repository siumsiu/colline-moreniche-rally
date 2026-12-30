using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

public static class Geo {
    public static void Bounds(Kn5Node n) {
        double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18, z0 = 1e18, z1 = -1e18;
        for (int i = 0; i < n.VCount; i++) {
            double x = n.V[i * 11], y = n.V[i * 11 + 1], z = n.V[i * 11 + 2];
            x0 = Math.Min(x0, x); x1 = Math.Max(x1, x); y0 = Math.Min(y0, y); y1 = Math.Max(y1, y); z0 = Math.Min(z0, z); z1 = Math.Max(z1, z);
        }
        double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2, r = 0;
        for (int i = 0; i < n.VCount; i++) { double dx = n.V[i * 11] - cx, dy = n.V[i * 11 + 1] - cy, dz = n.V[i * 11 + 2] - cz; r = Math.Max(r, Math.Sqrt(dx * dx + dy * dy + dz * dz)); }
        n.Sphere[0] = (float)cx; n.Sphere[1] = (float)cy; n.Sphere[2] = (float)cz; n.Sphere[3] = (float)r;
    }

    // Recompute normals (area weighted) and tangents (from UV). weld=true merges vertices at same position.
    public static void NormalsTangents(Kn5Node n, bool weld) {
        int vc = n.VCount; var nm = new double[vc * 3]; var tg = new double[vc * 3];
        for (int t = 0; t < n.Idx.Length / 3; t++) {
            int a = n.Idx[t * 3], b = n.Idx[t * 3 + 1], c = n.Idx[t * 3 + 2];
            double ux = n.V[b * 11] - n.V[a * 11], uy = n.V[b * 11 + 1] - n.V[a * 11 + 1], uz = n.V[b * 11 + 2] - n.V[a * 11 + 2];
            double vx = n.V[c * 11] - n.V[a * 11], vy = n.V[c * 11 + 1] - n.V[a * 11 + 1], vz = n.V[c * 11 + 2] - n.V[a * 11 + 2];
            double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx; // area weighted
            double du1 = n.V[b * 11 + 6] - n.V[a * 11 + 6], dv1 = n.V[b * 11 + 7] - n.V[a * 11 + 7];
            double du2 = n.V[c * 11 + 6] - n.V[a * 11 + 6], dv2 = n.V[c * 11 + 7] - n.V[a * 11 + 7];
            double det = du1 * dv2 - du2 * dv1; double tx = 0, ty = 0, tz = 0;
            if (Math.Abs(det) > 1e-12) { double f = 1.0 / det; tx = f * (dv2 * ux - dv1 * vx); ty = f * (dv2 * uy - dv1 * vy); tz = f * (dv2 * uz - dv1 * vz); }
            foreach (int i in new int[] { a, b, c }) { nm[i * 3] += nx; nm[i * 3 + 1] += ny; nm[i * 3 + 2] += nz; tg[i * 3] += tx; tg[i * 3 + 1] += ty; tg[i * 3 + 2] += tz; }
        }
        if (weld) {
            var grp = new Dictionary<long, List<int>>();
            for (int i = 0; i < vc; i++) {
                long key = ((long)Math.Round(n.V[i * 11] * 50) + 2000000) * 40000007L + ((long)Math.Round(n.V[i * 11 + 2] * 50) + 2000000);
                List<int> l; if (!grp.TryGetValue(key, out l)) { l = new List<int>(); grp[key] = l; } l.Add(i);
            }
            foreach (var l in grp.Values) if (l.Count > 1) {
                double sx = 0, sy = 0, sz = 0, tx = 0, ty = 0, tz = 0;
                foreach (int i in l) { sx += nm[i * 3]; sy += nm[i * 3 + 1]; sz += nm[i * 3 + 2]; tx += tg[i * 3]; ty += tg[i * 3 + 1]; tz += tg[i * 3 + 2]; }
                foreach (int i in l) { nm[i * 3] = sx; nm[i * 3 + 1] = sy; nm[i * 3 + 2] = sz; tg[i * 3] = tx; tg[i * 3 + 1] = ty; tg[i * 3 + 2] = tz; }
            }
        }
        for (int i = 0; i < vc; i++) {
            double x = nm[i * 3], y = nm[i * 3 + 1], z = nm[i * 3 + 2]; double l = Math.Sqrt(x * x + y * y + z * z);
            if (l < 1e-12) { x = 0; y = 1; z = 0; l = 1; }
            x /= l; y /= l; z /= l;
            double tx = tg[i * 3], ty = tg[i * 3 + 1], tz = tg[i * 3 + 2];
            double d = tx * x + ty * y + tz * z; tx -= d * x; ty -= d * y; tz -= d * z;
            double tl = Math.Sqrt(tx * tx + ty * ty + tz * tz);
            if (tl < 1e-9) { tx = 1; ty = 0; tz = 0; d = tx * x + ty * y + tz * z; tx -= d * x; ty -= d * y; tz -= d * z; tl = Math.Sqrt(tx * tx + ty * ty + tz * tz); if (tl < 1e-9) { tx = 0; ty = 0; tz = 1; tl = 1; } }
            n.V[i * 11 + 3] = (float)x; n.V[i * 11 + 4] = (float)y; n.V[i * 11 + 5] = (float)z;
            n.V[i * 11 + 8] = (float)(tx / tl); n.V[i * 11 + 9] = (float)(ty / tl); n.V[i * 11 + 10] = (float)(tz / tl);
        }
    }

    public static string DumpTangents(Kn5 k) {
        var sb = new StringBuilder();
        foreach (var name in new string[] { "1ROAD_sp74", "7GRASS_terrain_c00", "0TERRAIN_mid_c00", "0BLDG_cascine_walls" }) {
            var n = k.Root.Children.First(x => x.Name == name);
            var cp = new Kn5Node { V = (float[])n.V.Clone(), Idx = n.Idx };
            NormalsTangents(cp, name.StartsWith("0BLDG") ? false : true);
            for (int i = 100; i < 103; i++)
                sb.AppendLine(string.Format("{0} v{1} stored n=({2:F2},{3:F2},{4:F2}) t=({5:F2},{6:F2},{7:F2}) | computed n=({8:F2},{9:F2},{10:F2}) t=({11:F2},{12:F2},{13:F2}) uv=({14:F2},{15:F2})", name, i,
                    n.V[i * 11 + 3], n.V[i * 11 + 4], n.V[i * 11 + 5], n.V[i * 11 + 8], n.V[i * 11 + 9], n.V[i * 11 + 10],
                    cp.V[i * 11 + 3], cp.V[i * 11 + 4], cp.V[i * 11 + 5], cp.V[i * 11 + 8], cp.V[i * 11 + 9], cp.V[i * 11 + 10], n.V[i * 11 + 6], n.V[i * 11 + 7]));
            sb.AppendLine(name + " sphere stored=(" + string.Join(",", n.Sphere.Select(x => x.ToString("F1"))) + ")");
            Bounds(cp); sb.AppendLine(name + " sphere computed=(" + string.Join(",", cp.Sphere.Select(x => x.ToString("F1"))) + ")");
        }
        return sb.ToString();
    }
}
