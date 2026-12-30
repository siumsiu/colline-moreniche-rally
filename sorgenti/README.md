# Sorgenti — Colline Moreniche Rally v1.0

Questa cartella contiene **solo i file attivi** necessari per rigenerare `colline_moreniche_rally` da zero in locale:

- `_tools/` — `13` moduli C# attivi + `2` dataset OpenStreetMap (`osm_roads.geojson`, `osm_landuse.geojson`)
- `_backup_originale/anello_base_v01b.kn5` — file base pulito di partenza usato da `BuildSceneryS1.Run`
- `_assets_cc0/` — modelli glTF (`modular_electricity_poles`, `shrub_02`) e `54` texture PBR/botaniche realmente referenziate dai moduli C#

## Come rigenerare la pista (Windows PowerShell 5.1)

1. Copia la cartella `..\pista-pronta\colline_moreniche_rally` in `.\tracks\colline_moreniche_rally` (serve per mantenere i file `ui/`, `data/`, `extension/`, `models_demo_loop_cw.ini` e `map.png` in cui il generatore salva i nuovi `.kn5` e `.ai`).
2. Apri Windows PowerShell 5.1 dentro questa cartella (`sorgenti/`) ed esegui:

```powershell
$files = @(
  'Kn5.cs','Geo.cs','RoadTool.cs','TexTool.cs','SceneryKit.cs','PbrTexKit.cs',
  'GltfLoader.cs','OsmLoader.cs','BuildPolish.cs','BuildEnvS1.cs','BuildSec2.cs',
  'BuildSec3.cs','BuildSceneryS1.cs'
)
$usings = [System.Collections.Generic.HashSet[string]]::new()
$sb = [System.Text.StringBuilder]::new()
foreach ($f in $files) {
  $txt = [System.IO.File]::ReadAllText((Join-Path '_tools' $f), [System.Text.Encoding]::UTF8)
  foreach ($m in [regex]::Matches($txt, '(?m)^\s*using\s+[A-Za-z0-9_.]+\s*;\s*$')) { [void]$usings.Add($m.Value.Trim()) }
  $body = [regex]::Replace($txt, '(?m)^\s*using\s+[A-Za-z0-9_.]+\s*;\s*$', '')
  [void]$sb.AppendLine("// ===== $f =====")
  [void]$sb.AppendLine($body)
}
$header = ($usings | Sort-Object) -join "`r`n"
[System.IO.File]::WriteAllText('_tools\AllFullLoop.cs', $header + "`r`n`r`n" + $sb.ToString(), [System.Text.Encoding]::UTF8)
& 'C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe' /nologo /target:library /optimize+ /out:_tools\AllFullLoop.dll /r:System.Drawing.dll /r:System.Web.Extensions.dll _tools\AllFullLoop.cs
[void][System.Reflection.Assembly]::Load([System.IO.File]::ReadAllBytes((Resolve-Path '_tools\AllFullLoop.dll')))
[BuildSceneryS1]::Run((Get-Location).Path, '')
```

Al termine, la pista rigenerata si troverà in `sorgenti\tracks\colline_moreniche_rally\`.
