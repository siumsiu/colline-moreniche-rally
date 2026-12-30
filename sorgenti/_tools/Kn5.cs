using System;
using System.IO;
using System.Text;
using System.Collections.Generic;

public class Kn5Node {
    public int Cls; public string Name; public bool Active;
    public byte[] Matrix;            // dummy only (64 bytes)
    public byte B0, B1, B2;          // mesh flags
    public float[] V;                // 11 floats per vertex
    public ushort[] Idx;
    public int Mat, Layer; public float LodIn, LodOut;
    public float[] Sphere = new float[4];
    public byte Renderable;
    public List<Kn5Node> Children = new List<Kn5Node>();
    public int VCount { get { return V == null ? 0 : V.Length / 11; } }
}

public class Kn5 {
    public byte[] Prefix;            // header + textures + materials, raw
    public List<string> MatNames = new List<string>();
    public Kn5Node Root;

    static string Str(BinaryReader r) { int n = r.ReadInt32(); return Encoding.UTF8.GetString(r.ReadBytes(n)); }
    static void WStr(BinaryWriter w, string s) { var b = Encoding.UTF8.GetBytes(s); w.Write(b.Length); w.Write(b); }

    public static Kn5 Load(string path) {
        var k = new Kn5();
        var all = File.ReadAllBytes(path);
        var ms = new MemoryStream(all);
        var r = new BinaryReader(ms);
        r.ReadBytes(6); int ver = r.ReadInt32(); if (ver > 5) r.ReadInt32();
        int tc = r.ReadInt32();
        for (int i = 0; i < tc; i++) { r.ReadInt32(); Str(r); int sz = r.ReadInt32(); r.ReadBytes(sz); }
        int mc = r.ReadInt32();
        for (int i = 0; i < mc; i++) {
            k.MatNames.Add(Str(r)); Str(r); r.ReadBytes(2); if (ver > 4) r.ReadInt32();
            int pc = r.ReadInt32();
            for (int j = 0; j < pc; j++) { Str(r); r.ReadBytes(40); }
            int t = r.ReadInt32();
            for (int j = 0; j < t; j++) { Str(r); r.ReadInt32(); Str(r); }
        }
        int pre = (int)ms.Position;
        k.Prefix = new byte[pre]; Array.Copy(all, k.Prefix, pre);
        k.Root = ReadNode(r);
        if (ms.Position != ms.Length) throw new Exception("Trailing bytes: " + (ms.Length - ms.Position));
        return k;
    }

    static Kn5Node ReadNode(BinaryReader r) {
        var n = new Kn5Node();
        n.Cls = r.ReadInt32(); n.Name = Str(r); int ch = r.ReadInt32(); n.Active = r.ReadByte() != 0;
        if (n.Cls == 1) n.Matrix = r.ReadBytes(64);
        else if (n.Cls == 2) {
            n.B0 = r.ReadByte(); n.B1 = r.ReadByte(); n.B2 = r.ReadByte();
            int vc = r.ReadInt32(); n.V = new float[vc * 11];
            var buf = r.ReadBytes(vc * 44); Buffer.BlockCopy(buf, 0, n.V, 0, buf.Length);
            int ic = r.ReadInt32(); n.Idx = new ushort[ic];
            var ib = r.ReadBytes(ic * 2); Buffer.BlockCopy(ib, 0, n.Idx, 0, ib.Length);
            n.Mat = r.ReadInt32(); n.Layer = r.ReadInt32(); n.LodIn = r.ReadSingle(); n.LodOut = r.ReadSingle();
            for (int i = 0; i < 4; i++) n.Sphere[i] = r.ReadSingle();
            n.Renderable = r.ReadByte();
        } else throw new Exception("class " + n.Cls);
        for (int i = 0; i < ch; i++) n.Children.Add(ReadNode(r));
        return n;
    }

    // overwrite texture data in-place (same size required)
    public void PatchTexture(string name, byte[] data) {
        var r = new BinaryReader(new MemoryStream(Prefix));
        r.ReadBytes(6); int ver = r.ReadInt32(); if (ver > 5) r.ReadInt32();
        int tc = r.ReadInt32();
        for (int i = 0; i < tc; i++) {
            r.ReadInt32(); string nm = Str(r); int sz = r.ReadInt32(); int pos = (int)r.BaseStream.Position;
            if (nm == name) { if (sz != data.Length) throw new Exception("size mismatch " + sz + " vs " + data.Length); Array.Copy(data, 0, Prefix, pos, sz); return; }
            r.ReadBytes(sz);
        }
        throw new Exception("texture not found " + name);
    }

    // overwrite material scalar property in-place (works in BOTH vanilla AC and CSP!)
    public void PatchMaterialProp(string matName, string propName, float val) {
        var r = new BinaryReader(new MemoryStream(Prefix));
        r.ReadBytes(6); int ver = r.ReadInt32(); if (ver > 5) r.ReadInt32();
        int tc = r.ReadInt32();
        for (int i = 0; i < tc; i++) { r.ReadInt32(); Str(r); int sz = r.ReadInt32(); r.ReadBytes(sz); }
        int mc = r.ReadInt32();
        for (int i = 0; i < mc; i++) {
            string mn = Str(r); Str(r); r.ReadBytes(2); if (ver > 4) r.ReadInt32();
            int pc = r.ReadInt32();
            for (int j = 0; j < pc; j++) {
                string pn = Str(r);
                int valPos = (int)r.BaseStream.Position;
                r.ReadBytes(40);
                if (mn == matName && pn == propName) {
                    var b = BitConverter.GetBytes(val);
                    Array.Copy(b, 0, Prefix, valPos, 4);
                    return;
                }
            }
            int t = r.ReadInt32();
            for (int j = 0; j < t; j++) { Str(r); r.ReadInt32(); Str(r); }
        }
    }

    public void Save(string path) {
        using (var fs = File.Create(path)) {
            var w = new BinaryWriter(fs);
            w.Write(Prefix);
            WriteNode(w, Root);
        }
    }

    static void WriteNode(BinaryWriter w, Kn5Node n) {
        w.Write(n.Cls); WStr(w, n.Name); w.Write(n.Children.Count); w.Write((byte)(n.Active ? 1 : 0));
        if (n.Cls == 1) w.Write(n.Matrix);
        else {
            w.Write(n.B0); w.Write(n.B1); w.Write(n.B2);
            int vc = n.V.Length / 11; w.Write(vc);
            var buf = new byte[n.V.Length * 4]; Buffer.BlockCopy(n.V, 0, buf, 0, buf.Length); w.Write(buf);
            w.Write(n.Idx.Length);
            var ib = new byte[n.Idx.Length * 2]; Buffer.BlockCopy(n.Idx, 0, ib, 0, ib.Length); w.Write(ib);
            w.Write(n.Mat); w.Write(n.Layer); w.Write(n.LodIn); w.Write(n.LodOut);
            for (int i = 0; i < 4; i++) w.Write(n.Sphere[i]);
            w.Write(n.Renderable);
        }
        foreach (var c in n.Children) WriteNode(w, c);
    }
}
