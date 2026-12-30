using System;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;

public static class OsmLoader {
    static object[] features;

    public static void Load(string geojsonPath) {
        var ser = new JavaScriptSerializer { MaxJsonLength = 50000000 };
        var root = (Dictionary<string, object>)ser.DeserializeObject(File.ReadAllText(geojsonPath));
        features = (object[])root["features"];
    }

    // Exact WGS84 -> UTM Zone 32N -> AC (X = E - 630721.0, Z = -(N - 5027855.0))
    public static void ToAC(double latDeg, double lonDeg, out double x, out double z) {
        double a = 6378137.0, f = 1.0 / 298.257223563, k0 = 0.9996;
        double e2 = f * (2 - f), ep2 = e2 / (1 - e2);
        double lat = latDeg * Math.PI / 180.0, lon = lonDeg * Math.PI / 180.0, lon0 = 9.0 * Math.PI / 180.0;
        double s = Math.Sin(lat), c = Math.Cos(lat), t = Math.Tan(lat);
        double N = a / Math.Sqrt(1 - e2 * s * s), T = t * t, C = ep2 * c * c, A = c * (lon - lon0);
        double M = a * ((1 - e2 / 4 - 3 * e2 * e2 / 64 - 5 * e2 * e2 * e2 / 256) * lat
            - (3 * e2 / 8 + 3 * e2 * e2 / 32 + 45 * e2 * e2 * e2 / 1024) * Math.Sin(2 * lat)
            + (15 * e2 * e2 / 256 + 45 * e2 * e2 * e2 / 1024) * Math.Sin(4 * lat)
            - (35 * e2 * e2 * e2 / 3072) * Math.Sin(6 * lat));
        double E = 500000.0 + k0 * N * (A + (1 - T + C) * A * A * A / 6 + (5 - 18 * T + T * T + 72 * C - 58 * ep2) * Math.Pow(A, 5) / 120);
        double No = k0 * (M + N * t * (A * A / 2 + (5 - T + 9 * C + 4 * C * C) * Math.Pow(A, 4) / 24 + (61 - 58 * T + T * T + 600 * C - 330 * ep2) * Math.Pow(A, 6) / 720));
        x = E - 630721.0; z = -(No - 5027855.0);
    }

    public static List<double[]> GetWay(int idx, bool reverse) {
        var f = (Dictionary<string, object>)features[idx];
        var g = (Dictionary<string, object>)f["geometry"];
        var cs = (object[])g["coordinates"];
        var pts = new List<double[]>();
        foreach (object[] cc in cs) {
            double x, z; ToAC(Convert.ToDouble(cc[1]), Convert.ToDouble(cc[0]), out x, out z);
            pts.Add(new double[] { x, z });
        }
        if (reverse) pts.Reverse();
        return pts;
    }

    public static List<double[]> ConcatWays(params Tuple<int, bool>[] specs) {
        var res = new List<double[]>();
        foreach (var sp in specs) {
            var w = GetWay(sp.Item1, sp.Item2);
            foreach (var p in w) {
                if (res.Count > 0) {
                    var last = res[res.Count - 1];
                    if ((p[0] - last[0]) * (p[0] - last[0]) + (p[1] - last[1]) * (p[1] - last[1]) < 0.25) continue;
                }
                res.Add(p);
            }
        }
        return res;
    }

    // Resample polyline to uniform spacing `stepM`, capped at `maxLen`, attaching half-width transitioning from wStart (over first flareLen m) to wEnd
    public static List<double[]> Resample(List<double[]> raw, double stepM, double maxLen, double wStart, double wEnd, double flareLen) {
        var res = new List<double[]>();
        if (raw.Count < 2) return res;
        double acc = 0;
        Func<double, double> hwAt = d => {
            if (flareLen <= 0.1 || d >= flareLen) return wEnd * 0.5;
            double t = d / flareLen; return (wStart * (1 - t) + wEnd * t) * 0.5;
        };
        res.Add(new double[] { raw[0][0], raw[0][1], hwAt(0) });
        double nextSample = stepM;
        for (int i = 1; i < raw.Count; i++) {
            double x0 = raw[i - 1][0], z0 = raw[i - 1][1], x1 = raw[i][0], z1 = raw[i][1];
            double segL = Math.Sqrt((x1 - x0) * (x1 - x0) + (z1 - z0) * (z1 - z0));
            if (segL < 1e-6) continue;
            while (nextSample <= acc + segL && nextSample <= maxLen) {
                double f = (nextSample - acc) / segL;
                res.Add(new double[] { x0 + (x1 - x0) * f, z0 + (z1 - z0) * f, hwAt(nextSample) });
                nextSample += stepM;
            }
            acc += segL;
            if (acc >= maxLen) break;
        }
        if (acc < maxLen) {
            var last = raw[raw.Count - 1];
            res.Add(new double[] { last[0], last[1], hwAt(acc) });
        }
        return res;
    }

    // ==================== OSM LANDUSE POLYGONS & REAL AGRICULTURAL FIELD MOSAIC ====================
    public class LandusePoly {
        public string Kind; // "wood", "vineyard", "farmland", "grass"
        public int HashId;
        public double MinX, MaxX, MinZ, MaxZ;
        public List<double[]> Pts;
    }

    public static List<LandusePoly> LandusePolys = new List<LandusePoly>();

    static void AddRing(List<LandusePoly> dst, object[] ring, string kind, int id) {
        if (ring == null || ring.Length < 4) return;
        var pts = new List<double[]>(ring.Length);
        double minX = 1e18, maxX = -1e18, minZ = 1e18, maxZ = -1e18;
        foreach (object[] cc in ring) {
            double x, z;
            ToAC(Convert.ToDouble(cc[1]), Convert.ToDouble(cc[0]), out x, out z);
            pts.Add(new double[] { x, z });
            if (x < minX) minX = x; if (x > maxX) maxX = x;
            if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
        }
        if (maxX < -2800 || minX > 2800 || maxZ < -2200 || minZ > 2200) return;
        dst.Add(new LandusePoly { Kind = kind, HashId = id, MinX = minX, MaxX = maxX, MinZ = minZ, MaxZ = maxZ, Pts = pts });
    }

    public static void LoadLanduse(string geojsonPath) {
        LandusePolys.Clear();
        if (!File.Exists(geojsonPath)) return;
        var ser = new JavaScriptSerializer { MaxJsonLength = 50000000 };
        var root = (Dictionary<string, object>)ser.DeserializeObject(File.ReadAllText(geojsonPath));
        var feats = (object[])root["features"];
        int id = 0;
        foreach (Dictionary<string, object> f in feats) {
            id++;
            if (!f.ContainsKey("properties") || !f.ContainsKey("geometry")) continue;
            var props = (Dictionary<string, object>)f["properties"];
            var geom = (Dictionary<string, object>)f["geometry"];
            string gtype = geom.ContainsKey("type") ? Convert.ToString(geom["type"]) : "";
            if (gtype != "Polygon" && gtype != "MultiPolygon") continue;

            string lu = props.ContainsKey("landuse") ? Convert.ToString(props["landuse"]) : "";
            string nat = props.ContainsKey("natural") ? Convert.ToString(props["natural"]) : "";
            string kind = null;
            if (lu == "forest" || nat == "wood" || nat == "scrub") kind = "wood";
            else if (lu == "vineyard" || lu == "orchard") kind = "vineyard";
            else if (lu == "farmland" || lu == "allotments" || lu == "plant_nursery") kind = "farmland";
            else if (lu == "grass" || lu == "meadow" || lu == "residential" || lu == "farmyard" || lu == "recreation_ground") kind = "grass";
            if (kind == null) continue;

            var coords = (object[])geom["coordinates"];
            if (gtype == "Polygon" && coords.Length > 0) {
                AddRing(LandusePolys, (object[])coords[0], kind, id);
            } else if (gtype == "MultiPolygon") {
                foreach (object[] poly in coords) {
                    if (poly.Length > 0) AddRing(LandusePolys, (object[])poly[0], kind, id);
                }
            }
        }
    }

    public static bool PointInPoly(LandusePoly p, double x, double z) {
        if (x < p.MinX || x > p.MaxX || z < p.MinZ || z > p.MaxZ) return false;
        bool inside = false;
        var pts = p.Pts;
        for (int i = 0, j = pts.Count - 1; i < pts.Count; j = i++) {
            double xi = pts[i][0], zi = pts[i][1];
            double xj = pts[j][0], zj = pts[j][1];
            if (((zi > z) != (zj > z)) && (x < (xj - xi) * (z - zi) / ((zj - zi) + 1e-12) + xi))
                inside = !inside;
        }
        return inside;
    }

    static int HashInt(int a, int b) {
        unchecked {
            int h = a * 374761393 + b * 668265263;
            h = (h ^ (h >> 13)) * 1274126177;
            return (h ^ (h >> 16)) & 0x7FFFFFFF;
        }
    }

    // Returns:
    //   0 = Green meadow / grass (MAT_TERRAIN_MORENICO)
    //   1 = Plowed brown earth (MAT_GRAVEL_LOOSE)
    //   2 = Golden-yellow summer crop / wheat stubble (MAT_GRAVEL_REG)
    //   3 = Dark shaded woodland / vineyard earth (MAT_WALL_INDUSTRIAL)
    public static int ClassifyField(double x, double z) {
        // Priority: explicit OSM woodland/vineyard/farmland/grass polygons
        int matched = -1;
        for (int i = 0; i < LandusePolys.Count; i++) {
            var p = LandusePolys[i];
            if (!PointInPoly(p, x, z)) continue;
            if (p.Kind == "wood" || p.Kind == "vineyard") return 3;
            if (p.Kind == "grass") { matched = 0; continue; }
            if (p.Kind == "farmland") {
                int r = HashInt(p.HashId, 77) % 100;
                if (r < 45) return 1;
                if (r < 80) return 2;
                return 0;
            }
        }
        if (matched == 0) return 0;

        // Outside tagged polygons: rotated Colline Moreniche agricultural plot mosaic (22 deg, 115m x 78m parcels + slight organic edge jitter)
        double ca = 0.92718385, sa = 0.37460659; // cos/sin 22 deg
        double rx = x * ca - z * sa;
        double rz = x * sa + z * ca;
        double jitX = Math.Sin(rz * 0.042) * 8.0 + Math.Cos(rx * 0.019) * 5.0;
        double jitZ = Math.Cos(rx * 0.036) * 7.0 + Math.Sin(rz * 0.021) * 4.0;
        int ix = (int)Math.Floor((rx + jitX) / 115.0);
        int iz = (int)Math.Floor((rz + jitZ) / 78.0);
        int v = HashInt(ix, iz) % 100;
        if (v < 34) return 0; // green meadow/pasture
        if (v < 62) return 1; // brown plowed earth
        if (v < 86) return 2; // golden yellow summer crop/stubble
        return 3;             // dark woodland / inter-row earth
    }
}
