using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;

public class GltfMeshData {
    public float[] Pos;   // 3 floats/vert
    public float[] Norm;  // 3 floats/vert
    public float[] Uv;    // 2 floats/vert
    public int[] Idx;
    public int VCount { get { return Pos.Length / 3; } }
    public float MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
}

public static class GltfLoader {
    static int DInt(Dictionary<string, object> d, string k, int def) {
        object v; return d != null && d.TryGetValue(k, out v) && v != null ? Convert.ToInt32(v) : def;
    }

    static byte[] ReadAccessorBytes(Dictionary<string, object> root, byte[] bin, int accIdx, out int count, out int compType, out string typeStr, out int stride) {
        var accs = (object[])root["accessors"];
        var bvs  = (object[])root["bufferViews"];
        var acc  = (Dictionary<string, object>)accs[accIdx];
        var bv   = (Dictionary<string, object>)bvs[DInt(acc, "bufferView", 0)];
        count    = DInt(acc, "count", 0);
        compType = DInt(acc, "componentType", 5126);
        typeStr  = (string)acc["type"];
        int bvOff = DInt(bv, "byteOffset", 0);
        int aOff  = DInt(acc, "byteOffset", 0);
        stride    = DInt(bv, "byteStride", 0);
        int compSize = (compType == 5126 || compType == 5125) ? 4 : ((compType == 5123 || compType == 5122) ? 2 : 1);
        int numComp  = typeStr == "VEC3" ? 3 : (typeStr == "VEC2" ? 2 : (typeStr == "VEC4" ? 4 : 1));
        if (stride == 0) stride = compSize * numComp;
        int start = bvOff + aOff;
        int len = Math.Min(bin.Length - start, count * stride);
        byte[] outB = new byte[len];
        Buffer.BlockCopy(bin, start, outB, 0, len);
        return outB;
    }

    public static GltfMeshData LoadNodeByName(string gltfPath, string nodeName) {
        var ser = new JavaScriptSerializer { MaxJsonLength = 64 * 1024 * 1024 };
        var root = (Dictionary<string, object>)ser.DeserializeObject(File.ReadAllText(gltfPath));
        string dir = Path.GetDirectoryName(gltfPath);
        var bufs = (object[])root["buffers"];
        var b0 = (Dictionary<string, object>)bufs[0];
        byte[] bin = File.ReadAllBytes(Path.Combine(dir, (string)b0["uri"]));

        var nodes = (object[])root["nodes"];
        var meshes = (object[])root["meshes"];
        int meshIdx = -1;
        foreach (Dictionary<string, object> nd in nodes) {
            object nm; if (nd.TryGetValue("name", out nm) && (string)nm == nodeName) { meshIdx = DInt(nd, "mesh", -1); break; }
        }
        if (meshIdx < 0) throw new Exception("glTF node not found: " + nodeName);
        var mesh = (Dictionary<string, object>)meshes[meshIdx];
        var prims = (object[])mesh["primitives"];

        var allPos = new List<float>();
        var allNorm = new List<float>();
        var allUv = new List<float>();
        var allIdx = new List<int>();

        foreach (Dictionary<string, object> p in prims) {
            var attrs = (Dictionary<string, object>)p["attributes"];
            int baseV = allPos.Count / 3;
            int cnt, ct, st; string ts;
            byte[] pb = ReadAccessorBytes(root, bin, DInt(attrs, "POSITION", 0), out cnt, out ct, out ts, out st);
            for (int i = 0; i < cnt; i++) {
                allPos.Add(BitConverter.ToSingle(pb, i * st + 0));
                allPos.Add(BitConverter.ToSingle(pb, i * st + 4));
                allPos.Add(BitConverter.ToSingle(pb, i * st + 8));
            }
            if (attrs.ContainsKey("NORMAL")) {
                byte[] nb = ReadAccessorBytes(root, bin, DInt(attrs, "NORMAL", 0), out cnt, out ct, out ts, out st);
                for (int i = 0; i < cnt; i++) {
                    allNorm.Add(BitConverter.ToSingle(nb, i * st + 0));
                    allNorm.Add(BitConverter.ToSingle(nb, i * st + 4));
                    allNorm.Add(BitConverter.ToSingle(nb, i * st + 8));
                }
            } else { for (int i = 0; i < cnt; i++) { allNorm.Add(0); allNorm.Add(1); allNorm.Add(0); } }
            if (attrs.ContainsKey("TEXCOORD_0")) {
                byte[] ub = ReadAccessorBytes(root, bin, DInt(attrs, "TEXCOORD_0", 0), out cnt, out ct, out ts, out st);
                for (int i = 0; i < cnt; i++) {
                    allUv.Add(BitConverter.ToSingle(ub, i * st + 0));
                    allUv.Add(BitConverter.ToSingle(ub, i * st + 4));
                }
            } else { for (int i = 0; i < cnt; i++) { allUv.Add(0); allUv.Add(0); } }

            if (p.ContainsKey("indices")) {
                byte[] ib = ReadAccessorBytes(root, bin, DInt(p, "indices", 0), out cnt, out ct, out ts, out st);
                for (int i = 0; i < cnt; i++) {
                    int idx = (ct == 5125) ? (int)BitConverter.ToUInt32(ib, i * st) : (ct == 5123 ? BitConverter.ToUInt16(ib, i * st) : ib[i * st]);
                    allIdx.Add(baseV + idx);
                }
            }
        }

        var g = new GltfMeshData { Pos = allPos.ToArray(), Norm = allNorm.ToArray(), Uv = allUv.ToArray(), Idx = allIdx.ToArray() };
        g.MinX = g.MinY = g.MinZ = 1e9f; g.MaxX = g.MaxY = g.MaxZ = -1e9f;
        for (int i = 0; i < g.VCount; i++) {
            float x = g.Pos[i * 3], y = g.Pos[i * 3 + 1], z = g.Pos[i * 3 + 2];
            if (x < g.MinX) g.MinX = x; if (x > g.MaxX) g.MaxX = x;
            if (y < g.MinY) g.MinY = y; if (y > g.MaxY) g.MaxY = y;
            if (z < g.MinZ) g.MinZ = z; if (z > g.MaxZ) g.MaxZ = z;
        }
        return g;
    }

    // Stamp a loaded glTF mesh into an Assetto Corsa MeshAcc at (cx, yBottom, cz) scaled to targetHeight with yaw rotation!
    public static void AddInstance(MeshAcc dst, GltfMeshData src, double cx, double yBottom, double cz, double targetHeight, double yawRad) {
        double h = Math.Max(1e-4, src.MaxY - src.MinY);
        double sc = targetHeight / h;
        double mx = 0.5 * (src.MinX + src.MaxX), mz = 0.5 * (src.MinZ + src.MaxZ);
        double cs = Math.Cos(yawRad), sn = Math.Sin(yawRad);
        int baseV = dst.VCount;
        for (int i = 0; i < src.VCount; i++) {
            double lx = (src.Pos[i * 3 + 0] - mx) * sc;
            double ly = (src.Pos[i * 3 + 1] - src.MinY) * sc;
            double lz = (src.Pos[i * 3 + 2] - mz) * sc;
            double wx = cx + lx * cs + lz * sn;
            double wy = yBottom + ly;
            double wz = cz - lx * sn + lz * cs;
            double nx = src.Norm[i * 3 + 0] * cs + src.Norm[i * 3 + 2] * sn;
            double ny = src.Norm[i * 3 + 1];
            double nz = -src.Norm[i * 3 + 0] * sn + src.Norm[i * 3 + 2] * cs;
            dst.AddVert(wx, wy, wz, nx, ny, nz, src.Uv[i * 2 + 0], src.Uv[i * 2 + 1]);
        }
        for (int i = 0; i < src.Idx.Length; i += 3) {
            dst.AddTri(baseV + src.Idx[i], baseV + src.Idx[i + 1], baseV + src.Idx[i + 2]);
        }
    }
}
