using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;
using System.Text;

public class DdsEnc {
    static int P565(int r, int g, int b) { return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3); }
    static void U565(int c, out int r, out int g, out int b) {
        int r5 = (c >> 11) & 31, g6 = (c >> 5) & 63, b5 = c & 31;
        r = (r5 << 3) | (r5 >> 2); g = (g6 << 2) | (g6 >> 4); b = (b5 << 3) | (b5 >> 2);
    }

    static void WriteHeader(BinaryWriter w, int width, int height, int mips, bool dxt5) {
        w.Write(Encoding.ASCII.GetBytes("DDS "));
        w.Write(124); // dwSize
        w.Write(0x1 | 0x2 | 0x4 | 0x1000 | 0x20000 | 0x80000); // CAPS|HEIGHT|WIDTH|PIXELFORMAT|MIPMAPCOUNT|LINEARSIZE
        w.Write(height);
        w.Write(width);
        int lin = Math.Max(1, (width + 3) / 4) * Math.Max(1, (height + 3) / 4) * (dxt5 ? 16 : 8);
        w.Write(lin);
        w.Write(0); // depth
        w.Write(mips);
        for (int i = 0; i < 11; i++) w.Write(0);
        // DDS_PIXELFORMAT (32 bytes)
        w.Write(32);
        w.Write(0x4); // DDPF_FOURCC
        w.Write(Encoding.ASCII.GetBytes(dxt5 ? "DXT5" : "DXT1"));
        w.Write(0); w.Write(0); w.Write(0); w.Write(0); w.Write(0);
        // caps
        w.Write(0x401008); // COMPLEX | MIPMAP | TEXTURE
        w.Write(0); w.Write(0); w.Write(0); w.Write(0);
    }

    static void WriteAlphaBlock(BinaryWriter w, int[] a16) {
        int mn = 255, mx = 0;
        for (int i = 0; i < 16; i++) { if (a16[i] < mn) mn = a16[i]; if (a16[i] > mx) mx = a16[i]; }
        byte a0 = (byte)mx, a1 = (byte)mn;
        w.Write(a0); w.Write(a1);
        if (a0 == a1) { w.Write((ushort)0); w.Write((uint)0); return; }
        int[] pal = new int[8];
        pal[0] = a0; pal[1] = a1;
        for (int k = 1; k <= 6; k++) pal[k + 1] = ((7 - k) * a0 + k * a1) / 7;
        ulong bits = 0;
        for (int i = 0; i < 16; i++) {
            int best = 0, bd = 9999;
            for (int j = 0; j < 8; j++) { int d = Math.Abs(a16[i] - pal[j]); if (d < bd) { bd = d; best = j; } }
            bits |= ((ulong)best) << (3 * i);
        }
        for (int k = 0; k < 6; k++) w.Write((byte)((bits >> (8 * k)) & 0xFF));
    }

    static void WriteColorBlock(BinaryWriter w, int[] rgb48, bool dxt5) {
        int minr = 255, ming = 255, minb = 255, maxr = 0, maxg = 0, maxb = 0;
        for (int i = 0; i < 16; i++) {
            int r = rgb48[i * 3], g = rgb48[i * 3 + 1], b = rgb48[i * 3 + 2];
            if (r < minr) minr = r; if (r > maxr) maxr = r;
            if (g < ming) ming = g; if (g > maxg) maxg = g;
            if (b < minb) minb = b; if (b > maxb) maxb = b;
        }
        int ir = (maxr - minr) / 16, ig = (maxg - ming) / 16, ib = (maxb - minb) / 16;
        int c0 = P565(Math.Max(0, maxr - ir), Math.Max(0, maxg - ig), Math.Max(0, maxb - ib));
        int c1 = P565(Math.Min(255, minr + ir), Math.Min(255, ming + ig), Math.Min(255, minb + ib));
        if (c0 < c1) { int t = c0; c0 = c1; c1 = t; }
        if (c0 == c1) {
            w.Write((ushort)c0); w.Write((ushort)c1); w.Write((uint)0); return;
        }
        int r0, g0, b0, r1, g1, b1;
        U565(c0, out r0, out g0, out b0); U565(c1, out r1, out g1, out b1);
        int[,] pal = new int[4, 3] {
            { r0, g0, b0 }, { r1, g1, b1 },
            { (2 * r0 + r1) / 3, (2 * g0 + g1) / 3, (2 * b0 + b1) / 3 },
            { (r0 + 2 * r1) / 3, (g0 + 2 * g1) / 3, (b0 + 2 * b1) / 3 }
        };
        uint bits = 0;
        for (int i = 0; i < 16; i++) {
            int r = rgb48[i * 3], g = rgb48[i * 3 + 1], b = rgb48[i * 3 + 2];
            int best = 0, bd = int.MaxValue;
            for (int j = 0; j < 4; j++) {
                int dr = r - pal[j, 0], dg = g - pal[j, 1], db = b - pal[j, 2];
                int d = dr * dr + dg * dg + db * db;
                if (d < bd) { bd = d; best = j; }
            }
            bits |= ((uint)best) << (2 * i);
        }
        w.Write((ushort)c0); w.Write((ushort)c1); w.Write(bits);
    }

    public static byte[] Encode(Bitmap bmp, bool dxt5) {
        int w = bmp.Width, h = bmp.Height;
        int mips = 1; int tw = w, th = h;
        while (tw > 1 || th > 1) { tw = Math.Max(1, tw / 2); th = Math.Max(1, th / 2); mips++; }
        float[] cur = new float[w * h * 4];
        var bd = bmp.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb);
        byte[] raw = new byte[w * h * 4];
        System.Runtime.InteropServices.Marshal.Copy(bd.Scan0, raw, 0, raw.Length);
        bmp.UnlockBits(bd);
        for (int i = 0; i < w * h; i++) {
            cur[i * 4 + 0] = raw[i * 4 + 2]; // R
            cur[i * 4 + 1] = raw[i * 4 + 1]; // G
            cur[i * 4 + 2] = raw[i * 4 + 0]; // B
            cur[i * 4 + 3] = raw[i * 4 + 3]; // A
        }
        var ms = new MemoryStream();
        var bw = new BinaryWriter(ms);
        WriteHeader(bw, w, h, mips, dxt5);
        int cw = w, ch = h;
        int[] rgb48 = new int[48], a16 = new int[16];
        for (int m = 0; m < mips; m++) {
            int bxCount = Math.Max(1, (cw + 3) / 4), byCount = Math.Max(1, (ch + 3) / 4);
            for (int by = 0; by < byCount; by++) for (int bx = 0; bx < bxCount; bx++) {
                for (int py = 0; py < 4; py++) for (int px = 0; px < 4; px++) {
                    int x = Math.Min(cw - 1, bx * 4 + px), y = Math.Min(ch - 1, by * 4 + py);
                    int idx = (y * cw + x) * 4, o = py * 4 + px;
                    rgb48[o * 3 + 0] = (int)Math.Max(0, Math.Min(255, Math.Round(cur[idx + 0])));
                    rgb48[o * 3 + 1] = (int)Math.Max(0, Math.Min(255, Math.Round(cur[idx + 1])));
                    rgb48[o * 3 + 2] = (int)Math.Max(0, Math.Min(255, Math.Round(cur[idx + 2])));
                    a16[o] = (int)Math.Max(0, Math.Min(255, Math.Round(cur[idx + 3])));
                }
                if (dxt5) WriteAlphaBlock(bw, a16);
                WriteColorBlock(bw, rgb48, dxt5);
            }
            if (m + 1 < mips) {
                int nw = Math.Max(1, cw / 2), nh = Math.Max(1, ch / 2);
                float[] nx = new float[nw * nh * 4];
                for (int y = 0; y < nh; y++) for (int x = 0; x < nw; x++) {
                    float sr = 0, sg = 0, sb = 0, sa = 0, wa = 0; int cnt = 0;
                    for (int dy = 0; dy < 2; dy++) for (int dx = 0; dx < 2; dx++) {
                        int xx = Math.Min(cw - 1, x * 2 + dx), yy = Math.Min(ch - 1, y * 2 + dy);
                        int id = (yy * cw + xx) * 4;
                        float a = cur[id + 3];
                        float wt = dxt5 ? Math.Max(0.01f, a / 255f) : 1f;
                        sr += cur[id] * wt; sg += cur[id + 1] * wt; sb += cur[id + 2] * wt; wa += wt;
                        sa += a; cnt++;
                    }
                    int oi = (y * nw + x) * 4;
                    nx[oi] = sr / wa; nx[oi + 1] = sg / wa; nx[oi + 2] = sb / wa; nx[oi + 3] = sa / cnt;
                }
                cur = nx; cw = nw; ch = nh;
            }
        }
        return ms.ToArray();
    }
}

public class Kn5MatDef {
    public string Name, Shader;
    public byte BlendMode, AlphaTested;
    public int DepthMode;
    public List<KeyValuePair<string, float>> Props = new List<KeyValuePair<string, float>>();
    public List<Tuple<string, int, string>> Tex = new List<Tuple<string, int, string>>();
}

public class MeshAcc {
    public string Name;
    public int MatIdx;
    public bool CastShadows = true;
    public List<float> V = new List<float>();
    public List<ushort> I = new List<ushort>();
    public int VCount { get { return V.Count / 11; } }

    public int AddVert(double x, double y, double z, double nx, double ny, double nz, double u, double v) {
        int id = VCount;
        V.Add((float)x); V.Add((float)y); V.Add((float)z);
        V.Add((float)nx); V.Add((float)ny); V.Add((float)nz);
        V.Add((float)u); V.Add((float)v);
        V.Add(1f); V.Add(0f); V.Add(0f); // tangent recomputed later
        return id;
    }

    public void AddTri(int a, int b, int c) { I.Add((ushort)a); I.Add((ushort)b); I.Add((ushort)c); }

    // Quad p0-p1-p2-p3 (CCW when viewed from front; AC winding uses u x v = normal)
    public void AddQuad(double[] p0, double[] p1, double[] p2, double[] p3, double u0, double v0, double u1, double v1, bool doubleSided) {
        double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
        double vx = p3[0] - p0[0], vy = p3[1] - p0[1], vz = p3[2] - p0[2];
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        double l = Math.Sqrt(nx * nx + ny * ny + nz * nz); if (l < 1e-9) return;
        nx /= l; ny /= l; nz /= l;
        // check winding: Geo.NormalsTangents computes (b-a) x (c-a)
        int a = AddVert(p0[0], p0[1], p0[2], nx, ny, nz, u0, v1);
        int b = AddVert(p1[0], p1[1], p1[2], nx, ny, nz, u1, v1);
        int c = AddVert(p2[0], p2[1], p2[2], nx, ny, nz, u1, v0);
        int d = AddVert(p3[0], p3[1], p3[2], nx, ny, nz, u0, v0);
        AddTri(a, b, c); AddTri(a, c, d);
        if (doubleSided) {
            int a2 = AddVert(p0[0], p0[1], p0[2], -nx, -ny, -nz, u0, v1);
            int b2 = AddVert(p1[0], p1[1], p1[2], -nx, -ny, -nz, u1, v1);
            int c2 = AddVert(p2[0], p2[1], p2[2], -nx, -ny, -nz, u1, v0);
            int d2 = AddVert(p3[0], p3[1], p3[2], -nx, -ny, -nz, u0, v0);
            AddTri(a2, c2, b2); AddTri(a2, d2, c2);
        }
    }

    static double[] RotY(double lx, double ly, double lz, double cx, double cy, double cz, double yaw) {
        double c = Math.Cos(yaw), s = Math.Sin(yaw);
        return new double[] { cx + lx * c + lz * s, cy + ly, cz - lx * s + lz * c };
    }

    public void AddBox(double cx, double y0, double cz, double sx, double sy, double sz, double yaw, double uvScale) {
        double hx = sx / 2, hz = sz / 2;
        double[][] b = new double[4][];
        double[][] t = new double[4][];
        b[0] = RotY(-hx, 0, -hz, cx, y0, cz, yaw); b[1] = RotY(hx, 0, -hz, cx, y0, cz, yaw);
        b[2] = RotY(hx, 0, hz, cx, y0, cz, yaw);  b[3] = RotY(-hx, 0, hz, cx, y0, cz, yaw);
        t[0] = RotY(-hx, sy, -hz, cx, y0, cz, yaw); t[1] = RotY(hx, sy, -hz, cx, y0, cz, yaw);
        t[2] = RotY(hx, sy, hz, cx, y0, cz, yaw);  t[3] = RotY(-hx, sy, hz, cx, y0, cz, yaw);
        double ux = sx / uvScale, uz = sz / uvScale, uy = sy / uvScale;
        // outward normals (using (b-a)x(c-a)):
        // -Z face: b0->t0->t1->b1 -> (0,sy,0)x(sx,0,0) = (0,0,-1)
        AddQuad(b[0], b[1], t[1], t[0], 0, 0, ux, uy, false); // wait check: (b1-b0)=(+x), (t0-b0)=(+y) -> +x X +y = +z! So reverse!
        // Let's use explicit oriented helper AddFaceOut
    }

    public void AddBoxClean(double cx, double y0, double cz, double sx, double sy, double sz, double yaw, double uvScale, bool topFace, bool bottomFace) {
        double hx = sx / 2, hz = sz / 2;
        double[][] b = new double[4][], t = new double[4][];
        b[0] = RotY(-hx, 0, -hz, cx, y0, cz, yaw); b[1] = RotY(hx, 0, -hz, cx, y0, cz, yaw);
        b[2] = RotY(hx, 0, hz, cx, y0, cz, yaw);  b[3] = RotY(-hx, 0, hz, cx, y0, cz, yaw);
        t[0] = RotY(-hx, sy, -hz, cx, y0, cz, yaw); t[1] = RotY(hx, sy, -hz, cx, y0, cz, yaw);
        t[2] = RotY(hx, sy, hz, cx, y0, cz, yaw);  t[3] = RotY(-hx, sy, hz, cx, y0, cz, yaw);
        double ux = sx / uvScale, uz = sz / uvScale, uy = sy / uvScale;
        // Outward faces (right-hand rule: (p1-p0) x (p3-p0) points outward):
        AddQuad(b[1], b[0], t[0], t[1], 0, 0, ux, uy, false); // -Z face
        AddQuad(b[2], b[1], t[1], t[2], 0, 0, uz, uy, false); // +X face
        AddQuad(b[3], b[2], t[2], t[3], 0, 0, ux, uy, false); // +Z face
        AddQuad(b[0], b[3], t[3], t[0], 0, 0, uz, uy, false); // -X face
        if (topFace) AddQuad(t[0], t[3], t[2], t[1], 0, 0, uz, ux, false); // +Y face: (+z) x (+x) = +y
        if (bottomFace) AddQuad(b[0], b[1], b[2], b[3], 0, 0, ux, uz, false); // -Y face
    }

    public void AddCylinder(double cx, double y0, double y1, double cz, double r, int sides) {
        for (int i = 0; i < sides; i++) {
            double a0 = 2 * Math.PI * i / sides, a1 = 2 * Math.PI * (i + 1) / sides;
            double c0 = Math.Cos(a0), s0 = Math.Sin(a0), c1 = Math.Cos(a1), s1 = Math.Sin(a1);
            // outward normal at (c,0,s): p0=(c1,y0,s1), p1=(c0,y0,s0), p2=(c0,y1,s0), p3=(c1,y1,s1)
            AddQuad(
                new double[] { cx + r * c1, y0, cz + r * s1 },
                new double[] { cx + r * c0, y0, cz + r * s0 },
                new double[] { cx + r * c0, y1, cz + r * s0 },
                new double[] { cx + r * c1, y1, cz + r * s1 },
                (double)i / sides, 0, (double)(i + 1) / sides, (y1 - y0) / (2 * Math.PI * r), false);
        }
        // top cap
        double[] topC = new double[] { cx, y1, cz };
        int tc = AddVert(cx, y1, cz, 0, 1, 0, 0.5, 0.5);
        for (int i = 0; i < sides; i++) {
            double a0 = 2 * Math.PI * i / sides, a1 = 2 * Math.PI * (i + 1) / sides;
            int v0 = AddVert(cx + r * Math.Cos(a0), y1, cz + r * Math.Sin(a0), 0, 1, 0, 0.5 + 0.5 * Math.Cos(a0), 0.5 + 0.5 * Math.Sin(a0));
            int v1 = AddVert(cx + r * Math.Cos(a1), y1, cz + r * Math.Sin(a1), 0, 1, 0, 0.5 + 0.5 * Math.Cos(a1), 0.5 + 0.5 * Math.Sin(a1));
            AddTri(tc, v1, v0);
        }
    }

    public Kn5Node ToNode(bool weldNormals) {
        var n = new Kn5Node();
        n.Cls = 2; n.Name = Name; n.Active = true;
        n.B0 = (byte)(CastShadows ? 1 : 0); n.B1 = 1; n.B2 = 0;
        n.V = V.ToArray(); n.Idx = I.ToArray();
        n.Mat = MatIdx; n.Layer = 0; n.LodIn = 0; n.LodOut = 0; n.Renderable = 1;
        Geo.NormalsTangents(n, weldNormals);
        Geo.Bounds(n);
        return n;
    }

    // Preserves authored smooth/spherical/glTF vertex normals while computing valid tangents & bounding sphere!
    public Kn5Node ToNodePreserveNormals() {
        var n = new Kn5Node();
        n.Cls = 2; n.Name = Name; n.Active = true;
        n.B0 = (byte)(CastShadows ? 1 : 0); n.B1 = 1; n.B2 = 0;
        n.V = V.ToArray(); n.Idx = I.ToArray();
        n.Mat = MatIdx; n.Layer = 0; n.LodIn = 0; n.LodOut = 0; n.Renderable = 1;
        float[] savedN = new float[n.VCount * 3];
        for (int i = 0; i < n.VCount; i++) { savedN[i * 3] = n.V[i * 11 + 3]; savedN[i * 3 + 1] = n.V[i * 11 + 4]; savedN[i * 3 + 2] = n.V[i * 11 + 5]; }
        Geo.NormalsTangents(n, false);
        for (int i = 0; i < n.VCount; i++) { n.V[i * 11 + 3] = savedN[i * 3]; n.V[i * 11 + 4] = savedN[i * 3 + 1]; n.V[i * 11 + 5] = savedN[i * 3 + 2]; }
        Geo.Bounds(n);
        return n;
    }
}

public class Kn5Builder {
    public List<Tuple<string, byte[]>> Textures = new List<Tuple<string, byte[]>>();
    public List<Kn5MatDef> Materials = new List<Kn5MatDef>();
    public List<Kn5Node> Nodes = new List<Kn5Node>();

    public void AddTexture(string name, Bitmap bmp, bool dxt5) {
        Textures.Add(Tuple.Create(name, DdsEnc.Encode(bmp, dxt5)));
    }

    public int AddMaterial(string name, string shader, string diffTex, bool alphaTest, float diff, float amb, float spec, float specExp) {
        var m = new Kn5MatDef();
        m.Name = name; m.Shader = shader;
        m.BlendMode = 0; m.AlphaTested = (byte)(alphaTest ? 1 : 0); m.DepthMode = 0;
        m.Props.Add(new KeyValuePair<string, float>("ksDiffuse", diff));
        m.Props.Add(new KeyValuePair<string, float>("ksAmbient", amb));
        m.Props.Add(new KeyValuePair<string, float>("ksSpecular", spec));
        m.Props.Add(new KeyValuePair<string, float>("ksSpecularEXP", specExp));
        if (alphaTest) m.Props.Add(new KeyValuePair<string, float>("ksAlphaRef", 0.5f));
        m.Tex.Add(Tuple.Create("txDiffuse", 0, diffTex));
        Materials.Add(m);
        return Materials.Count - 1;
    }

    public int AddMaterialNM(string name, string diffTex, string normTex, float diff, float amb, float spec, float specExp) {
        var m = new Kn5MatDef();
        m.Name = name; m.Shader = "ksPerPixelNM_UVMult";
        m.BlendMode = 0; m.AlphaTested = 0; m.DepthMode = 0;
        m.Props.Add(new KeyValuePair<string, float>("ksDiffuse", diff));
        m.Props.Add(new KeyValuePair<string, float>("ksAmbient", amb));
        m.Props.Add(new KeyValuePair<string, float>("ksSpecular", spec));
        m.Props.Add(new KeyValuePair<string, float>("ksSpecularEXP", specExp));
        m.Props.Add(new KeyValuePair<string, float>("ksEmissive", 0f));
        m.Props.Add(new KeyValuePair<string, float>("diffuseMult", 1f));
        m.Props.Add(new KeyValuePair<string, float>("normalMult", 1f));
        m.Tex.Add(Tuple.Create("txDiffuse", 0, diffTex));
        m.Tex.Add(Tuple.Create("txNormal", 1, normTex));
        Materials.Add(m);
        return Materials.Count - 1;
    }

    public int AddAlphaBlendMaterial(string name, string diffTex, float diff = 0.15f, float amb = 0.15f) {
        var m = new Kn5MatDef();
        m.Name = name; m.Shader = "ksPerPixelAlpha";
        m.BlendMode = 1; m.AlphaTested = 0; m.DepthMode = 1; // AlphaBlend + DepthNoWrite (perfect soft AO decals & feathered hillside fields!)
        m.Props.Add(new KeyValuePair<string, float>("ksDiffuse", diff));
        m.Props.Add(new KeyValuePair<string, float>("ksAmbient", amb));
        m.Props.Add(new KeyValuePair<string, float>("ksSpecular", 0.0f));
        m.Props.Add(new KeyValuePair<string, float>("ksSpecularEXP", 1.0f));
        m.Props.Add(new KeyValuePair<string, float>("alpha", 1.0f));
        m.Tex.Add(Tuple.Create("txDiffuse", 0, diffTex));
        Materials.Add(m);
        return Materials.Count - 1;
    }

    static void WStr(BinaryWriter w, string s) { var b = Encoding.UTF8.GetBytes(s); w.Write(b.Length); w.Write(b); }

    public void Save(string path) {
        using (var fs = File.Create(path))
        using (var w = new BinaryWriter(fs)) {
            w.Write(Encoding.ASCII.GetBytes("sc6969"));
            w.Write(5); // version 5
            // Textures
            w.Write(Textures.Count);
            foreach (var t in Textures) {
                w.Write(1); // active
                WStr(w, t.Item1);
                w.Write(t.Item2.Length);
                w.Write(t.Item2);
            }
            // Materials
            w.Write(Materials.Count);
            foreach (var m in Materials) {
                WStr(w, m.Name); WStr(w, m.Shader);
                w.Write(m.BlendMode); w.Write(m.AlphaTested); w.Write(m.DepthMode);
                w.Write(m.Props.Count);
                foreach (var p in m.Props) {
                    WStr(w, p.Key);
                    w.Write(p.Value);
                    for (int z = 0; z < 9; z++) w.Write(0f); // v2(2)+v3(3)+v4(4) = 9 floats
                }
                w.Write(m.Tex.Count);
                foreach (var tx in m.Tex) { WStr(w, tx.Item1); w.Write(tx.Item2); WStr(w, tx.Item3); }
            }
            // Root dummy node
            var root = new Kn5Node { Cls = 1, Name = "SCENERY_ROOT", Active = true, Matrix = new byte[64] };
            // Identity matrix
            float[] id = new float[] { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };
            Buffer.BlockCopy(id, 0, root.Matrix, 0, 64);
            root.Children.AddRange(Nodes);
            WriteNode(w, root);
        }
    }

    static void WriteNode(BinaryWriter w, Kn5Node n) {
        w.Write(n.Cls); WStr(w, n.Name); w.Write(n.Children.Count); w.Write((byte)(n.Active ? 1 : 0));
        if (n.Cls == 1) w.Write(n.Matrix);
        else {
            w.Write(n.B0); w.Write(n.B1); w.Write(n.B2);
            w.Write(n.V.Length / 11);
            byte[] vb = new byte[n.V.Length * 4]; Buffer.BlockCopy(n.V, 0, vb, 0, vb.Length); w.Write(vb);
            w.Write(n.Idx.Length);
            byte[] ib = new byte[n.Idx.Length * 2]; Buffer.BlockCopy(n.Idx, 0, ib, 0, ib.Length); w.Write(ib);
            w.Write(n.Mat); w.Write(n.Layer); w.Write(n.LodIn); w.Write(n.LodOut);
            for (int i = 0; i < 4; i++) w.Write(n.Sphere[i]);
            w.Write(n.Renderable);
        }
        foreach (var c in n.Children) WriteNode(w, c);
    }
}
