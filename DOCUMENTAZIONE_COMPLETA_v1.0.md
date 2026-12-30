# Colline Moreniche Rally — **v1.0** · Documentazione Completa di Tutti i File

> **Pacchetto:** `colline_moreniche_rally` · Layout: `demo_loop_cw` (`Colline Moreniche Rally – v1.0 (Anello)`)  
> **Località reale:** Monzambano / Ponti sul Mincio (MN), Lombardia — Colline Moreniche del Garda  
> **Lunghezza anello:** `5.966 km` (Strada San Pietro → Strada Zerbi → SP74 Moscatello → Bivio Est)  
> **Stato verifiche:** Audit offline completo su file `.kn5`, `.ai`, `.ini`, `.json` e render 3D software (conferma finale in pista su Assetto Corsa consigliata).

---

## 1. Panoramica & Architettura della Build `v1.0`

| Voce | Valore finale `v1.0` |
| :--- | :--- |
| `anello_demo.kn5` | `26,021,525 B` (`81` nodi, `0` NaN/Inf) |
| `scenery_streetview.kn5` | `48,535,826 B` (`172` nodi, `0` NaN/Inf) |
| `fast_lane.ai` | Versione `7`, `182,732 B`, `1,986` nodi, `5,966.4 m` |
| `pit_lane.ai` | Versione `7`, `182,640 B`, `1,985` nodi, `5,968.5 m`, cap `22.0 m/s` nei box |
| Corsia box fisica | `1PITLANE_gravel` (`MAT_GRAVEL_FIRM`, `804` tris, `257.3 m`, `maxGrade = 13.1%`, `IS_PITLANE=1`) |
| Griglia & Box | `12` slot `AC_START_0..11` (su asfalto) + `12` slot `AC_PIT_0..11` (su `1PITLANE_gravel`) |
| Dummy `AC_*` | `31` totali, tutti dritti (`Uy = 0.990–1.000`, `det = +1.000`) |
| Architettura | `63` casolari su `8` muri PBR invecchiati + case hero + `11` cancelli italiani + serre Vivaio K |
| Segnaletica & sicurezza | Cartelli reali `S1–S11`, `START / ARRIVO`, `BOX / PIT LANE ↙`, sbarra aperta a `78°`, `135` birilli su `36` imbocchi |
| Vegetazione & sfondo | `439` alberi S1 + `296` S2 + `241` S3 + `381` bosco OSM + `320` clump, `13,171` ciuffi erba, orizzonte Prealpi `360°` |
| Campi agricoli OSM | `204` poligoni `landuse` (`green=65,310`, `plowedBrown=44,901`, `goldenCrop=40,959`, `woodVine=27,114` tris) |
| Maschera stradine laterali | `2,496` segmenti di esclusione globale (incl. `OSM[949]`, `OSM[1371]`, `4` accessi su Zerbi e diramazione SW box) |

### Pipeline di generazione

```mermaid
flowchart TD
    Base["_backup_originale/anello_base_v01b.kn5"] --> Builder
    OSM["_tools/osm_roads.geojson + osm_landuse.geojson"] --> Builder
    Assets["_assets_cc0/ (glTF + PBR CC0 + gen_*.jpg)"] --> Builder
    Builder["_tools/AllFullLoop.dll ([BuildSceneryS1]::Run)"] --> Track["tracks/colline_moreniche_rally/anello_demo.kn5"]
    Builder --> Scenery["tracks/colline_moreniche_rally/scenery_streetview.kn5"]
    Builder --> AI["demo_loop_cw/ai/fast_lane.ai + pit_lane.ai"]
    Config["surfaces.ini, sections.ini, ext_config.ini, ui_track.json, preview.png"] --> AC["Assetto Corsa + CSP"]
    Track --> AC
    Scenery --> AC
    AI --> AC
```

---

## 2. Storia Completa delle Modifiche (`v0.1 → v1.0`)

1. **`v0.1 → v0.1b` (Base geometrica):**
   - Carreggiata uniformata a `7.0 m` su tutto l'anello, quote altimetriche moltiplicate per `1.8×` (pendenza max `12% → 21.6%`).
   - Chiusura dei buchi nel terreno rendendo fisici `7GRASS_mid_*` e `7GRASS_far`.
   - Ricalcolo di normali e tangenti; rimozione mesh sovrapposte `5GRAVEL_REG_*` e `6GRAVEL_LOOSE_*`.
2. **Primo Terzo — `S1` (Bivio Est → Chiesetta di San Pietro):**
   - Ricostruzione 3D della **Chiesetta di San Pietro**, cortile in cotto, muretto a secco, cascina con torretta e casolare bianco.
   - Cartellonistica reale da Street View (`S1–S11`, specchio parabolico, cartelli variante e Turrini-Baroni).
   - Aggiunta strade laterali OSM reali (Bivio Est, `2 Str. S. Pietro`, Turrini-Baroni, accessi Chiesetta) e ambiente fotorealistico `BuildEnvS1` con pali elettrici e arbusti 3D glTF Poly Haven.
3. **Secondo Terzo — `S2` (Chiesetta → Cisari → Albera → Strada Zerbi):**
   - Restringimento realistico di Strada Zerbi (`7.0 m → 4.9 m` e `4.7 m` nei passaggi stretti tra case).
   - Incrocio reale Strada San Pietro–Strada Zerbi, cascine con garage aperti, borghi Cisari e Albera, serre ad arco **Vivaio K** e cartelli `S2`.
4. **Terzo Terzo — `S3` (SP74 Moscatello → Bivio Est):**
   - Incrocio obliquo reale Via Zerbi–SP74, stradine laterali (inclusa Strada Sabbioni), ville/cascine SP74, tralicci alta tensione e chiusura dell'anello al Bivio Est.
5. **Polish & `v3` Realismo:**
   - Rimozione del 100% dei parallelepipedi anonimi in `anello_demo.kn5` e sostituzione con `63` casolari dettagliati su `8` muri PBR invecchiati.
   - Mosaico reale di campi agricoli da OSM (`7FIELD_plowed_*`, `7FIELD_golden_*`, `7FIELD_wood_*`, `7GRASS_*`).
   - Scarpate incassate da Street View, `4` sprite botanici morenici (*Robinia*, *Carpino*, *Ulivo*, *Cespuglio scarpata*), siepi chiuse alle estremità, `13,171` ciuffi d'erba continua, AO di contatto e `135` birilli rally su `36` imbocchi.
6. **`v4` Fix + Asfalto 2K + Orizzonte `360°`:**
   - Texture asfalto 2K PBR (`asphalt_06` + `road_damaged_2`), superfici fisiche `FIELD_PLOWED`, `FIELD_GOLDEN`, `FIELD_WOOD`, `FIELD` in `surfaces.ini`.
   - Scarpate potenziate (`+25–30%`) con `0` triangoli affioranti sulla strada principale.
   - Serre Vivaio K spostate fuori carreggiata (`min 19.93 m`), ripristinato il grande platano del Bivio Est, strisce bianche reali su SP74/S2, `+701` alberi boschivi OSM e anello orizzonte `360°` Prealpi/Monte Baldo.
7. **`v5` Race-Ready:**
   - Risolto il bug dello spawn verticale: ricostruiti tutti i `31` dummy `AC_*` con matrice destrorsa AC (`Uy = 0.990–1.000`, `det = +1.000`).
   - Linea partenza/arrivo a scacchi (`0ROAD_start_finish`, `24` tris su `12` strisce trasversali anti-taglio), `12` caselle bianche a U e `2` cartelli `START / ARRIVO`.
   - Settori riordinati (`AC_TIME_0 → AC_TIME_1 → AC_TIME_2`), generazione `fast_lane.ai` v7 e `IS_VALID_TRACK=0` sulle deviazioni sterrate e fuori pista.
   - `11` cancelli carrabili in ferro battuto, dettagli facciate (porte, soglie, gronde, pluviali, balaustre) e stradine mancanti `OSM[949]` (San Pietro), `OSM[1371]` (Zerbi) e `4` accessi agricoli su Zerbi.
8. **`v6` / Release `v1.0`:**
   - Nuova **corsia box sterrata fisica** `1PITLANE_gravel` (`d = 46–304 m`, `IS_PITLANE=1`) sul lato sinistro di Strada San Pietro con **sbarra aperta bianco-rossa** a `78°`, cartello `BOX / PIT LANE ↙`, diramazione agricola SW con `3` birilli, `12` box `AC_PIT_0..11` dedicati, `AC_TIME_0_L` esteso a `-22.5 m` e `pit_lane.ai` v7.
   - Upgrade vegetazione ingresso **Fattoria Pepe** (`d = 242–355 m`): mais diviso attorno alla corsia box, filare di `10` robinie/carpini slanciati, cespugli, `3` arbusti glTF e boschetto collinare (`~58` alberi, `~77` cespugli, `0` tronchi su `way[942]`/`way[943]`).
   - Aggiornamento completo del nome versione a **`v1.0`** in `ui_track.json`, `preview.png`, `ext_config.ini` e `LEGGIMI.txt`.

---

## 3. Inventario Completo di Tutti i File del Progetto

### 3.1 File di gioco (`tracks\colline_moreniche_rally\`, 15 file)

Questi sono gli **unici file necessari ad Assetto Corsa**.

| Percorso | Dimensione | Stato | Spiegazione |
| :--- | ---: | :--- | :--- |
| `tracks\colline_moreniche_rally\anello_demo.kn5` | `26,021,525 B` | Modificato/Rigenerato | Geometria fisica principale: strade (`1ROAD_sp74`, `2ROAD_rural`), banchine, sterrati base, mosaico campi `7FIELD_*`/`7GRASS_*`, `1PITLANE_gravel` e `31` dummy `AC_*` dritti (`81` nodi). |
| `tracks\colline_moreniche_rally\scenery_streetview.kn5` | `48,535,826 B` | Creato | Tutto lo scenery 3D ricostruito: Chiesetta, cascine e `63` casolari, `11` cancelli, serre Vivaio K, alberi/boschi/vigneti/mais, strade laterali OSM, cartelli `S1–S11`, linea a scacchi, sbarra aperta box, `135` birilli, AO, pali glTF e orizzonte `360°` (`172` nodi). |
| `tracks\colline_moreniche_rally\models_demo_loop_cw.ini` | `343 B` | Creato | Collega `anello_demo.kn5` e `scenery_streetview.kn5` nel caricamento del layout `demo_loop_cw`. |
| `tracks\colline_moreniche_rally\demo_loop_cw\ai\fast_lane.ai` | `182,732 B` | Creato | Spline IA binaria versione `7` lungo l'anello principale (`1,986` nodi, `5,966.4 m`, partenza a `d = 234 m`). |
| `tracks\colline_moreniche_rally\demo_loop_cw\ai\pit_lane.ai` | `182,640 B` | Creato | Spline IA binaria versione `7` passante per `1PITLANE_gravel` e i `12` box (`1,985` nodi, `5,968.5 m`, cap `22.0 m/s` nei box). |
| `tracks\colline_moreniche_rally\demo_loop_cw\data\lighting.ini` | `93 B` | Originale | Coordinate geografiche (`45.392, 10.670`), angolo solare e nuvole per il layout. |
| `tracks\colline_moreniche_rally\demo_loop_cw\data\map.ini` | `138 B` | Originale | Parametri di scala e offset per la minimappa `map.png`. |
| `tracks\colline_moreniche_rally\demo_loop_cw\data\sections.ini` | `290 B` | Modificato | Definisce i `3` settori dell'anello in ordine di marcia (`0.0000–0.3250–0.6570–1.0000`). |
| `tracks\colline_moreniche_rally\demo_loop_cw\data\surfaces.ini` | `5,134 B` | Modificato | Fisica di tutte le `14` superfici (`ROAD`, `ROAD_OLD`, `SHOULDER`, `GRAVEL_*`, `GRASS`, `MUD`, `COBBLESTONE`, `FIELD_*` e `PITLANE`). |
| `tracks\colline_moreniche_rally\demo_loop_cw\map.png` | `13,736 B` | Originale | Immagine minimappa usata dall'HUD di Assetto Corsa. |
| `tracks\colline_moreniche_rally\extension\ext_config.ini` | `4,569 B` | Modificato | Configurazione CSP (`VERSION = 1.0`): GrassFX con occlusione su strade/box/case, shader linear-HDR Kunos e RainFX. |
| `tracks\colline_moreniche_rally\extension\trees.txt` | `3,305 B` | Modificato (`v0.1b`) | Elenco posizioni alberi originario riscalato per la quota `1.8×`. |
| `tracks\colline_moreniche_rally\ui\demo_loop_cw\outline.png` | `100,760 B` | Originale | Sagoma bianco/grigio del tracciato mostrata nel menu di Content Manager. |
| `tracks\colline_moreniche_rally\ui\demo_loop_cw\preview.png` | `460,543 B` | Modificato | Anteprima `1024×576` con badge aggiornato a **`COLLINE MORENICHE RALLY — v1.0`**. |
| `tracks\colline_moreniche_rally\ui\demo_loop_cw\ui_track.json` | `794 B` | Modificato | Metadati visibili in Assetto Corsa / Content Manager (`Colline Moreniche Rally – v1.0 (Anello)`, `length: "5966"`, `pitboxes: "12"`, `version: "1.0"`). |

---

### 3.2 Root del workspace & Backup (`5` file + questo documento)

| Percorso | Dimensione | Stato | Spiegazione |
| :--- | ---: | :--- | :--- |
| `LEGGIMI.txt` | `1,828 B` | Modificato | Istruzioni di installazione e riepilogo contenuti aggiornati alla `v1.0`. |
| `NOTE_MODIFICHE.txt` | `1,641 B` | Storico (`v0.1b`) | Appunti storici delle prime modifiche `v0.1 → v0.1b` (`7.0 m`, `1.8×`, buchi terreno). |
| `DOCUMENTAZIONE_COMPLETA_v1.0.md` | *(questo file)* | Creato | Documentazione completa e inventario integrale di tutto il progetto `v1.0`. |
| `_backup_originale\anello_base_v01b.kn5` | `24,995,073 B` | Backup intatto | Sorgente pulito di partenza da cui `BuildSceneryS1.Run` rigenera sempre la pista `v1.0`. |
| `_backup_originale\anello_demo.kn5` | `25,247,571 B` | Backup originale | File `v0.1` originale intatto di sicurezza. |
| `_backup_originale\trees.txt` | `3,292 B` | Backup originale | File `trees.txt` originale intatto di sicurezza. |

---

### 3.3 Pipeline di build e strumenti C# (`_tools\`, 33 file)

#### A) Moduli C# attivi nella pipeline `AllFullLoop.dll` (13 file, in ordine di concatenazione)

| Percorso | Dimensione | Ruolo |
| :--- | ---: | :--- |
| `_tools\Kn5.cs` | `5,980 B` | Lettura/scrittura binaria del formato `.kn5` (nodi, mesh, matrici dummy, `PatchTexture`, `PatchMaterialProp`). |
| `_tools\Geo.cs` | `5,339 B` | Calcolo normali, tangenti e bounding sphere per le mesh Assetto Corsa. |
| `_tools\RoadTool.cs` | `5,460 B` | Ricostruzione della centerline dell'anello dalle mesh `1ROAD_sp74` / `2ROAD_rural`. |
| `_tools\TexTool.cs` | `7,837 B` | Utilità di manipolazione bitmap/texture. |
| `_tools\SceneryKit.cs` | `20,257 B` | `DdsEnc` (encoder DDS DXT1/DXT5 con mipmap), `Kn5Builder`, `MeshAcc` (`AddQuad`, `AddBoxClean`, `AddCylinder`, `ToNode`). |
| `_tools\PbrTexKit.cs` | `54,791 B` | Elaborazione texture PBR Poly Haven: asfalto 2K `asphalt_06+road_damaged_2`, campi (`plowed`, `golden`, `woodland`), `8` muri casolare invecchiati, chroma-key magenta botanico, mais v2, normal map da diffusa e anello orizzonte `360°`. |
| `_tools\GltfLoader.cs` | `6,937 B` | Caricamento e istanziamento di modelli 3D glTF CC0 (`modular_electricity_poles`, `shrub_02`). |
| `_tools\OsmLoader.cs` | `9,943 B` | Parser GeoJSON OpenStreetMap per strade (`osm_roads.geojson`) e usi del suolo (`osm_landuse.geojson`). |
| `_tools\BuildPolish.cs` | `69,056 B` | `TerrainSampler`, `RegisterAllSideRoads` (`2,496` segmenti), `RoadPoseAt`, `BuildCleanSideRoad`, `63` casolari PBR, `11` cancelli italiani in ferro battuto, `135` birilli rally, `13,171` ciuffi erba continua, AO, boschi OSM (`+701` alberi) e anello orizzonte `360°`. |
| `_tools\BuildEnvS1.cs` | `59,063 B` | Ambiente del Primo Terzo (`S1`): `439` alberi, `13` cipressi, `9` arbusti glTF, `22` pali elettrici glTF, vigneti, campi di mais attorno alla corsia box, ingresso Fattoria Pepe (`d = 242–355 m`) e `4` case dettagliate. |
| `_tools\BuildSec2.cs` | `91,096 B` | Secondo Terzo (`S2`): Cisari, Albera, `10` cascine con garage aperti, serre ad arco Vivaio K, `296` alberi, `10` arbusti glTF, cartelli `S2`, `OSM[1371]` e `4` accessi agricoli su Zerbi. |
| `_tools\BuildSec3.cs` | `57,866 B` | Terzo Terzo (`S3`): SP74 Moscatello fino a Bivio Est, `9` ville/cascine con balaustre e pluviali, `241` alberi, cartelli `S3`, segnaletica orizzontale SP74 e tralicci alta tensione. |
| `_tools\BuildSceneryS1.cs` | `161,834 B` | **Orchestratore principale (`[BuildSceneryS1]::Run`)**: restringimento Strada Zerbi, scarpate + taglio sotto stradine laterali, split mosaico campi OSM, `BuildPitLanePoly` + `BuildPhysicalPitLane` (`1PITLANE_gravel`), `RebuildAcDummiesAndAi` (`31` dummy + `fast_lane.ai` + `pit_lane.ai`), Chiesetta, cartelli `S1–S11`, linea a scacchi, sbarra aperta, cartello `BOX / PIT LANE ↙`, merge S1/S2/S3/Polish e salvataggio finale. |

#### B) Dataset geografici OpenStreetMap (`2` file)

| Percorso | Dimensione | Spiegazione |
| :--- | ---: | :--- |
| `_tools\osm_roads.geojson` | `877,657 B` | Rete stradale reale OpenStreetMap dell'area Monzambano / Ponti sul Mincio (strade principali, laterali, sterrate e accessi). |
| `_tools\osm_landuse.geojson` | `357,002 B` | `204` poligoni reali OSM di campi agricoli, vigneti, prati e boschi per il mosaico del terreno. |

#### C) Bundle sorgenti e DLL compilate (`11` file)

| Percorso | Dimensione | Stato | Spiegazione |
| :--- | ---: | :--- | :--- |
| `_tools\AllFullLoop.cs` | `554,301 B` | Attivo | Concatenazione automatica dei `13` moduli C# attivi sopra elencati. |
| `_tools\AllFullLoop.dll` | `320,512 B` | Attivo | Libreria compilata `.NET Framework 4` che genera l'intera `v1.0`. |
| `_tools\All.cs` | `52,246 B` | Storico | Bundle intermedio della fase `v0.1b`. |
| `_tools\AllEnv.cs` | `193,061 B` | Storico | Bundle intermedio del primo test ambiente S1. |
| `_tools\AllPhotoreal.cs` | `200,365 B` | Storico | Bundle intermedio dell'upgrade asset fotorealistici S1. |
| `_tools\AllPhotoreal.dll` | `131,072 B` | Storico | DLL corrispondente ad `AllPhotoreal.cs`. |
| `_tools\AllS1S2.cs` | `270,502 B` | Storico | Bundle intermedio Primo + Secondo Terzo (`S1+S2`). |
| `_tools\AllS1S2.dll` | `171,008 B` | Storico | DLL corrispondente ad `AllS1S2.cs`. |
| `_tools\AllScenery.cs` | `136,985 B` | Storico | Bundle intermedio solo Chiesetta + cartelli S1. |
| `_tools\AllUnified.cs` | `179,744 B` | Storico | Bundle intermedio unificato prima della divisione S2/S3/Polish. |
| `_tools\AllUnified.dll` | `117,760 B` | Storico | DLL corrispondente ad `AllUnified.cs`. |

*(Nota: i file storici sopra sono `11` contando `AllFullLoop.cs/.dll` = `13`? Verifica esatta: `All.cs`, `AllEnv.cs`, `AllFullLoop.cs`, `AllFullLoop.dll`, `AllPhotoreal.cs`, `AllPhotoreal.dll`, `AllS1S2.cs`, `AllS1S2.dll`, `AllScenery.cs`, `AllUnified.cs`, `AllUnified.dll` = **`11` file**.)*

#### D) Tool storici di analisi, modifica `v0.1b` e verifica (`7` file)

| Percorso | Dimensione | Spiegazione |
| :--- | ---: | :--- |
| `_tools\Analyze.cs` | `3,168 B` | Primo script di ispezione struttura nodi, materiali e bounds di `anello_demo.kn5`. |
| `_tools\Analyze2.cs` | `5,993 B` | Analisi dettagliata larghezze carreggiata e quote altimetriche. |
| `_tools\Analyze3.cs` | `1,492 B` | Analisi copertura mesh terreno/buchi. |
| `_tools\Analyze4.cs` | `3,809 B` | Analisi texture e dummy `AC_*` originali. |
| `_tools\Mod.cs` | `7,212 B` | Modificatore usato per creare `v0.1b` (`7.0 m`, `1.8×`, terreno fisico). |
| `_tools\Render.cs` | `2,771 B` | Piccolo renderer top-down usato nelle verifiche `v0.1b`. |
| `_tools\Verify.cs` | `5,258 B` | Script di verifica integrità `v0.1b`. |

*(Totale `_tools\`: `13 + 2 + 11 + 7 = 33` file esatti.)*

---

### 3.4 Libreria Asset 3D & Texture CC0 (`_assets_cc0\`, 100 file)

#### A) Modelli 3D glTF Poly Haven CC0 (`_assets_cc0\models\`, 24 file)

| Percorso | Dimensione | Utilizzo |
| :--- | ---: | :--- |
| `_assets_cc0\models\modular_electricity_poles\modular_electricity_poles.bin` | `7,215,652 B` | Geometria pali elettrici in legno e isolatori (`BuildEnvS1`). |
| `_assets_cc0\models\modular_electricity_poles\modular_electricity_poles_1k.gltf` | `149,324 B` | Definizione glTF pali elettrici e isolatori ceramici. |
| `_assets_cc0\models\modular_electricity_poles\textures\modular_electricity_poles_arm_1k.jpg` | `748,382 B` | Mappa ARM (AO/Roughness/Metalness) palo. |
| `_assets_cc0\models\modular_electricity_poles\textures\modular_electricity_poles_diff_1k.jpg` | `658,915 B` | Diffusa palo in legno. |
| `_assets_cc0\models\modular_electricity_poles\textures\modular_electricity_poles_nor_gl_1k.jpg` | `931,236 B` | Normal map palo. |
| `_assets_cc0\models\modular_electricity_poles\textures\modular_electricity_poles_pieces_arm_1k.jpg` | `1,052,303 B` | Mappa ARM accessori/isolatori. |
| `_assets_cc0\models\modular_electricity_poles\textures\modular_electricity_poles_pieces_diff_1k.jpg` | `802,771 B` | Diffusa accessori/isolatori. |
| `_assets_cc0\models\modular_electricity_poles\textures\modular_electricity_poles_pieces_nor_gl_1k.jpg` | `865,048 B` | Normal map accessori/isolatori. |
| `_assets_cc0\models\pine_tree_01\pine_tree_01_1k.gltf` | `30,596 B` | Modello 3D pino scaricato come riferimento asset CC0. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_bark_arm_1k.jpg` | `801,278 B` | Mappa ARM corteccia pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_bark_diff_1k.jpg` | `725,265 B` | Diffusa corteccia pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_bark_nor_gl_1k.jpg` | `1,016,849 B` | Normal map corteccia pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_trunk_a_arm_1k.jpg` | `788,967 B` | Mappa ARM tronco A pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_trunk_a_diff_1k.jpg` | `789,806 B` | Diffusa tronco A pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_trunk_a_nor_gl_1k.jpg` | `997,355 B` | Normal map tronco A pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_trunk_b_nor_gl_1k.jpg` | `262,144 B` | Normal map tronco B pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_twig_arm_1k.jpg` | `474,787 B` | Mappa ARM rametti/aghi pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_twig_diff_1k.jpg` | `510,932 B` | Diffusa rametti/aghi pino. |
| `_assets_cc0\models\pine_tree_01\textures\pine_tree_01_twig_nor_gl_1k.jpg` | `797,935 B` | Normal map rametti/aghi pino. |
| `_assets_cc0\models\shrub_02\shrub_02.bin` | `758,692 B` | Geometria arbusto 3D hero (`shrub_02_b`, usato in S1 e S2). |
| `_assets_cc0\models\shrub_02\shrub_02_1k.gltf` | `8,083 B` | Definizione glTF arbusto 3D. |
| `_assets_cc0\models\shrub_02\textures\shrub_02_arm_1k.jpg` | `313,715 B` | Mappa ARM arbusto 3D. |
| `_assets_cc0\models\shrub_02\textures\shrub_02_diff_1k.jpg` | `395,120 B` | Diffusa arbusto 3D. |
| `_assets_cc0\models\shrub_02\textures\shrub_02_nor_gl_1k.jpg` | `490,815 B` | Normal map arbusto 3D. |

#### B) Texture PBR Poly Haven CC0 (`_assets_cc0\tex\`, 64 file non-`gen_*`)

- **Asfalto & strade (12 file):** `asphalt_02_diff.jpg` (`731,707 B`), `asphalt_02_nor.jpg` (`1,259,681 B`), `asphalt_04_diff.jpg` (`3,999,385 B`), `asphalt_04_nor.jpg` (`4,577,649 B`), `asphalt_06_diff.jpg` (`3,588,718 B`, **attiva v1.0**), `asphalt_06_nor.jpg` (`3,933,922 B`, **attiva v1.0**), `road_damaged_2_diff.jpg` (`3,704,366 B`, **attiva v1.0**), `road_damaged_2_nor.jpg` (`4,480,994 B`, **attiva v1.0**), `road_damaged_clean_diff.jpg` (`3,421,266 B`), `road_damaged_clean_nor.jpg` (`4,039,730 B`), `worn_asphalt_diff.jpg` (`914,719 B`), `worn_asphalt_nor.jpg` (`1,500,517 B`) *(12 file)*.
- **Terreni, erba, campi & banchine (16 file):** `aerial_grass_rock_diff.jpg` (`666,655 B`), `aerial_grass_rock_nor.jpg` (`926,798 B`), `dry_ground_01_diff.jpg` (`2,541,635 B`), `dry_ground_01_nor.jpg` (`1,088,034 B`), `forest_ground_04_diff.jpg` (`4,529,321 B`, **base prati/bosco/orizzonte 360°**), `forest_ground_04_nor.jpg` (`5,277,194 B`), `grass_ground_diff.jpg` (`3,787,330 B`), `grass_ground_nor.jpg` (`5,976,142 B`), `leafy_grass_diff.jpg` (`1,195,394 B`), `leafy_grass_nor.jpg` (`1,467,205 B`), `park_dirt_diff.jpg` (`1,146,359 B`, **campi arati**), `park_dirt_nor.jpg` (`1,139,210 B`), `sparse_grass_diff.jpg` (`3,733,797 B`, **prati**), `sparse_grass_nor.jpg` (`5,862,886 B`), `withered_grass_diff.jpg` (`4,632,786 B`, **banchine e stoppie dorate**), `withered_grass_nor.jpg` (`6,200,213 B`).
- **Ghiaia & pavimentazioni (6 file):** `gravel_road_diff.jpg` (`684,038 B`, **corsia box e sterrati**), `gravel_road_nor.jpg` (`982,260 B`), `interlocking_concrete_pavers_diff.jpg` (`693,979 B`, **vialetto Chiesetta**), `interlocking_concrete_pavers_nor.jpg` (`1,075,925 B`), `terracotta_floor_tiles_diff.jpg` (`649,304 B`, **cortile Chiesetta**), `terracotta_floor_tiles_nor.jpg` (`592,898 B`).
- **Muri casolari, pietre, tetti, legno & cortecce (30 file):**
  `bark_brown_02_diff.jpg` (`659,592 B`), `bark_brown_02_nor.jpg` (`1,033,312 B`), `bark_platanus_diff.jpg` (`906,704 B`), `bark_platanus_nor.jpg` (`1,288,933 B`), `beige_wall_001_diff.jpg` (`33,074 B`), `beige_wall_001_nor.jpg` (`154,258 B`), `beige_wall_002_diff.jpg` (`33,581 B`), `beige_wall_002_nor.jpg` (`71,919 B`), `brick_moss_001_diff.jpg` (`248,015 B`), `brick_moss_001_nor.jpg` (`268,134 B`), `broken_brick_wall_diff.jpg` (`740,797 B`), `broken_brick_wall_nor.jpg` (`1,199,756 B`), `byzantine_stone_wall_diff.jpg` (`951,144 B`), `byzantine_stone_wall_nor.jpg` (`1,148,662 B`), `clay_roof_tiles_02_diff.jpg` (`903,929 B`), `clay_roof_tiles_02_nor.jpg` (`991,591 B`), `damaged_plaster_diff.jpg` (`850,524 B`), `damaged_plaster_nor.jpg` (`965,495 B`), `rough_plaster_brick_02_diff.jpg` (`783,123 B`), `rough_plaster_brick_02_nor.jpg` (`429,143 B`), `rough_wood_diff.jpg` (`567,074 B`), `rough_wood_nor.jpg` (`802,591 B`), `rustic_stone_wall_02_diff.jpg` (`794,327 B`), `rustic_stone_wall_02_nor.jpg` (`1,190,070 B`), `white_plaster_rough_02_diff.jpg` (`734,866 B`), `white_plaster_rough_02_nor.jpg` (`465,416 B`), `worn_plaster_wall_diff.jpg` (`750,361 B`), `worn_plaster_wall_nor.jpg` (`682,266 B`), `yellow_plaster_diff.jpg` (`376,961 B`), `yellow_plaster_nor.jpg` (`515,574 B`).

*(Nota: verifica esatta in `_assets_cc0\tex\`: `12 + 16 + 6 + 30 = 64` file PBR Poly Haven + `12` file `gen_*.jpg` = **`76` file** in `_assets_cc0\tex\`, più `24` in `_assets_cc0\models\` = **`100` file** totali in `_assets_cc0\`.)*

#### C) Sprite botanici generati su chroma-key (`_assets_cc0\tex\gen_*.jpg`, 12 file)

| File | Dimensione | Specie / Elemento |
| :--- | ---: | :--- |
| `_assets_cc0\tex\gen_broadleaf.jpg` | `922,166 B` | Latifoglia / Quercia / Platano (`env_tree_oak.dds`). |
| `_assets_cc0\tex\gen_bush_scarpata.jpg` | `776,673 B` | Cespuglio/rovo di scarpata (`env_bush_bank.dds`). |
| `_assets_cc0\tex\gen_carpino.jpg` | `786,431 B` | Carpino nero / Orniello (`env_tree_carpino.dds`). |
| `_assets_cc0\tex\gen_corn.jpg` | `1,000,236 B` | Filare di mais elaborato v2 da `PbrTexKit.BuildEnhancedCornTex` (`env_corn.dds`). |
| `_assets_cc0\tex\gen_cypress.jpg` | `482,613 B` | Cipresso italiano (`env_cypress.dds`). |
| `_assets_cc0\tex\gen_hedge.jpg` | `1,121,033 B` | Siepe mista potata (`env_hedge.dds` e `env_hedge_solid.dds`). |
| `_assets_cc0\tex\gen_olivo.jpg` | `804,771 B` | Ulivo delle Colline Moreniche (`env_tree_olivo.dds`). |
| `_assets_cc0\tex\gen_pine.jpg` | `542,491 B` | Pino domestico (`env_tree_pine.dds`). |
| `_assets_cc0\tex\gen_poplar.jpg` | `703,597 B` | Pioppo cipressino/chiaro (`env_tree_poplar.dds`). |
| `_assets_cc0\tex\gen_roadgrass.jpg` | `922,134 B` | Ciuffo d'erba continua bordo strada (`13,171` nastri). |
| `_assets_cc0\tex\gen_robinia.jpg` | `681,045 B` | Robinia pseudoacacia (`env_tree_robinia.dds`). |
| `_assets_cc0\tex\gen_vineyard.jpg` | `913,588 B` | Filare di vigneto (`env_vine.dds`). |

---

### 3.5 Artefatti di sviluppo, Report & Script di Audit (fuori dalla cartella pista)

Conservati localmente fuori dalla cartella pista (**esclusi da questo repository**, non servono né per giocare né per rigenerare la pista):

- **Report Markdown (`10` file):** `showcase_asset_fotorealistici.md`, `showcase_secondo_terzo.md`, `showcase_terzo_terzo.md`, `showcase_fix_s2_siepi_serre.md`, `showcase_rifinitura_finale.md`, `showcase_luce_e_realismo.md`, `showcase_realismo_v3.md`, `showcase_realismo_v4.md`, `showcase_v5_race_ready.md`, `showcase_v6_pitlane.md`.
- **Anteprime renderizzate (`14` file PNG):** `preview_polyhaven_pbr.png`, `preview_botanical_cutouts.png`, `preview_3d_models_showcase.png`, `preview_s2_showcase.png`, `preview_s3_showcase.png`, `preview_s2_fixes.png`, `preview_final_polish.png`, `preview_ground_pbr.png`, `preview_photoreal_upgrade.png`, `preview_flora_walls_fields.png`, `preview_v3_photoreal.png`, `preview_v4_fixes.png`, `preview_v5_race_ready.png`, `preview_v6_pitlane.png`.
- **Script principali di audit e render in `scratch\`:** `AuditV5.cs/.dll`, `AuditV6.cs/.dll`, `RenderV3Showcase.cs/.dll`, `RenderV4Showcase.cs/.dll`, `RenderV5Showcase.cs/.dll`, `RenderV6Showcase.cs/.dll`, `RenderFinalPolish.cs/.dll`, `DriverView3D.cs/.dll`, `Showcase3D.cs/.dll`, `VerifySec2.cs/.dll`, `VerifySec3.cs/.dll`, `VerifyFixes.cs/.dll` (+ video di riferimento Street View `primo_terzo.mp4`, `secondo_terzo.mp4`, `terzo_terzo.mp4`, `giro.mp4`).

---

## 4. Contenuto Integrale dei File di Configurazione di Assetto Corsa

### `tracks\colline_moreniche_rally\ui\demo_loop_cw\ui_track.json`

```json
{
  "name": "Colline Moreniche Rally – v1.0 (Anello)",
  "description": "Anello stradale e tratti sterrati tra Monzambano e Ponti sul Mincio (Colline Moreniche del Garda, Lombardia). Dislivelli reali su SP74, Colombara Melchiori, Albera, Cisari, Relais La Piana e Strada San Pietro. Per la migliore fisica sterrato attiva CSP SurfacesFX ed Extended Physics.",
  "tags": [
    "rally",
    "italy",
    "lombardia",
    "moreniche",
    "mixed surface",
    "gravel",
    "tarmac",
    "pitlane",
    "ai"
  ],
  "geotags": [
    "lat",
    "lon"
  ],
  "country": "Italy",
  "city": "Monzambano / Ponti sul Mincio (MN)",
  "length": "5966",
  "width": "7.0m",
  "pitboxes": "12",
  "run": "anti-clockwise",
  "author": "Chri",
  "version": "1.0",
  "year": 2026
}
```

### `tracks\colline_moreniche_rally\models_demo_loop_cw.ini`

```ini
; ============================================================================
; MODELS_DEMO_LOOP_CW.INI — Colline Moreniche Rally
; ============================================================================

[MODEL_0]
FILE=anello_demo.kn5
POSITION=0,0,0
ROTATION=0,0,0

[MODEL_1]
FILE=scenery_streetview.kn5
POSITION=0,0,0
ROTATION=0,0,0
```

### `tracks\colline_moreniche_rally\demo_loop_cw\data\sections.ini`

```ini
[SECTION_0]
IN=0.0000
OUT=0.3250
TEXT=Settore 1 · Strada San Pietro → Chiesetta

[SECTION_1]
IN=0.3250
OUT=0.6570
TEXT=Settore 2 · Chiesetta → Cisari / Albera / Strada Zerbi

[SECTION_2]
IN=0.6570
OUT=1.0000
TEXT=Settore 3 · SP74 Moscatello → Bivio Est → Traguardo
```

### `tracks\colline_moreniche_rally\demo_loop_cw\data\lighting.ini`

```ini
[LIGHTING]
SUN_ANGLE=18
TIME_MULT=1.0
CLOUD_SPEED=0.2
LATITUDE=45.392
LONGITUDE=10.670
```

### `tracks\colline_moreniche_rally\demo_loop_cw\data\map.ini`

```ini
[PARAMETERS]
WIDTH=1025
HEIGHT=660
MARGIN=40
SCALE_FACTOR=2.5268
MAX_SIZE=1024
X_OFFSET=1118.86
Z_OFFSET=1065.17
DRAWING_SIZE=10
```

### `tracks\colline_moreniche_rally\demo_loop_cw\data\surfaces.ini`

```ini
; ============================================================================
; TEMPLATE SURFACES.INI — Colline Moreniche Rally (Assetto Corsa + CSP)
; I valori numerici sono una base teorica realistica da rifinire nei test in
; gioco (FFB e grip variano anche in base alle gomme dell'auto rally usata).
; NOTA CSP SurfacesFX: richiede CSP v0.2.4+, Extended Physics attiva e
; gomme gravel configurate con TYPE_HINT=GRAVEL nel tyres.ini dell'auto.
; ============================================================================

[SURFACE_0]
; Asfalto provinciale scorrevole (es. SP74)
KEY=ROAD
FRICTION=0.96
DAMPING=0
WAV=ext_road.wav
WAV_PITCH=1.0
FF_EFFECT=0
DIRT_ADDITIVE=0
IS_VALID_TRACK=1
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.0025
SIN_LENGTH=1.3
IS_PITLANE=0
VIBRATION_GAIN=0.03
VIBRATION_LENGTH=0.5

[SURFACE_1]
; Asfalto secondario datato/rattoppato (es. Strada San Pietro, passaggi rurali)
KEY=ROAD_OLD
FRICTION=0.90
DAMPING=0
WAV=ext_road.wav
WAV_PITCH=0.92
FF_EFFECT=0
DIRT_ADDITIVE=0.05
IS_VALID_TRACK=1
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.005
SIN_LENGTH=0.8
IS_PITLANE=0
VIBRATION_GAIN=0.08
VIBRATION_LENGTH=0.4

[SURFACE_2]
; Banchina e zone di taglio curva con brecciolino / terra sporca
KEY=SHOULDER
FRICTION=0.76
DAMPING=0.04
WAV=sand.wav
WAV_PITCH=0.95
FF_EFFECT=1
DIRT_ADDITIVE=0.6
IS_VALID_TRACK=1
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.010
SIN_LENGTH=0.6
IS_PITLANE=0
VIBRATION_GAIN=0.18
VIBRATION_LENGTH=0.5
_EXT_SURFACE_TYPE=GRAVEL
_EXT_SURFACE_TYPE_MODIFIER=REGULAR

[SURFACE_3]
; Carreggiata sterrata battuta (fasce ruote dei tratti viola)
KEY=GRAVEL_FIRM
FRICTION=0.78
DAMPING=0.06
WAV=sand.wav
WAV_PITCH=0.88
FF_EFFECT=1
DIRT_ADDITIVE=1
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.012
SIN_LENGTH=0.9
IS_PITLANE=0
VIBRATION_GAIN=0.22
VIBRATION_LENGTH=0.6
_EXT_SURFACE_TYPE=GRAVEL
_EXT_SURFACE_TYPE_MODIFIER=FIRM

[SURFACE_4]
; Sterrato medio misto ghiaia/terra morenica (tratti viola principali)
KEY=GRAVEL_REG
FRICTION=0.70
DAMPING=0.10
WAV=sand.wav
WAV_PITCH=0.80
FF_EFFECT=1
DIRT_ADDITIVE=1
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.018
SIN_LENGTH=0.75
IS_PITLANE=0
VIBRATION_GAIN=0.30
VIBRATION_LENGTH=0.5
_EXT_SURFACE_TYPE=GRAVEL
_EXT_SURFACE_TYPE_MODIFIER=REGULAR

[SURFACE_5]
; Ghiaia smossa esterna / bivi non compattati
KEY=GRAVEL_LOOSE
FRICTION=0.60
DAMPING=0.16
WAV=sand.wav
WAV_PITCH=0.72
FF_EFFECT=1
DIRT_ADDITIVE=1
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.024
SIN_LENGTH=0.65
IS_PITLANE=0
VIBRATION_GAIN=0.38
VIBRATION_LENGTH=0.45
_EXT_SURFACE_TYPE=GRAVEL
_EXT_SURFACE_TYPE_MODIFIER=LOOSE

[SURFACE_6]
; Erba / campi adiacenti alla carreggiata
KEY=GRASS
FRICTION=0.58
DAMPING=0.12
WAV=grass.wav
WAV_PITCH=1.0
FF_EFFECT=1
DIRT_ADDITIVE=0.5
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.020
SIN_LENGTH=1.0
IS_PITLANE=0
VIBRATION_GAIN=0.20
VIBRATION_LENGTH=0.7
_EXT_SURFACE_TYPE=GRASS

[SURFACE_7]
; Fondo dei fossi laterali / terra umida o fango
KEY=MUD
FRICTION=0.45
DAMPING=0.28
WAV=sand.wav
WAV_PITCH=0.60
FF_EFFECT=1
DIRT_ADDITIVE=1
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.030
SIN_LENGTH=0.9
IS_PITLANE=0
VIBRATION_GAIN=0.32
VIBRATION_LENGTH=0.6
_EXT_SURFACE_TYPE=DIRT
_EXT_SURFACE_TYPE_MODIFIER=LOOSE

[SURFACE_8]
; Eventuali brevi tratti di ciottoli/porfido nei borghi storici (Alpha/Beta)
KEY=COBBLESTONE
FRICTION=0.86
DAMPING=0
WAV=ext_road.wav
WAV_PITCH=1.12
FF_EFFECT=1
DIRT_ADDITIVE=0
IS_VALID_TRACK=1
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.008
SIN_LENGTH=0.25
IS_PITLANE=0
VIBRATION_GAIN=0.28
VIBRATION_LENGTH=0.22

[SURFACE_9]
; Campi arati marroni (fuori strada - mesh 7FIELD_plowed_*)
KEY=FIELD_PLOWED
FRICTION=0.48
DAMPING=0.22
WAV=sand.wav
WAV_PITCH=0.68
FF_EFFECT=1
DIRT_ADDITIVE=1.0
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.028
SIN_LENGTH=0.85
IS_PITLANE=0
VIBRATION_GAIN=0.34
VIBRATION_LENGTH=0.55
_EXT_SURFACE_TYPE=DIRT
_EXT_SURFACE_TYPE_MODIFIER=LOOSE

[SURFACE_10]
; Campi gialli / stoppie dorate (fuori strada - mesh 7FIELD_golden_*)
KEY=FIELD_GOLDEN
FRICTION=0.56
DAMPING=0.14
WAV=grass.wav
WAV_PITCH=0.95
FF_EFFECT=1
DIRT_ADDITIVE=0.7
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.022
SIN_LENGTH=0.95
IS_PITLANE=0
VIBRATION_GAIN=0.22
VIBRATION_LENGTH=0.65
_EXT_SURFACE_TYPE=GRASS

[SURFACE_11]
; Suolo sottobosco / interfilare vigneti (fuori strada - mesh 7FIELD_wood_*)
KEY=FIELD_WOOD
FRICTION=0.52
DAMPING=0.18
WAV=grass.wav
WAV_PITCH=0.82
FF_EFFECT=1
DIRT_ADDITIVE=0.85
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.024
SIN_LENGTH=0.90
IS_PITLANE=0
VIBRATION_GAIN=0.26
VIBRATION_LENGTH=0.60
_EXT_SURFACE_TYPE=DIRT

[SURFACE_12]
; Fallback generico per eventuali mesh 7FIELD_*
KEY=FIELD
FRICTION=0.56
DAMPING=0.14
WAV=grass.wav
WAV_PITCH=1.0
FF_EFFECT=1
DIRT_ADDITIVE=0.5
IS_VALID_TRACK=0
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.020
SIN_LENGTH=1.0
IS_PITLANE=0
VIBRATION_GAIN=0.20
VIBRATION_LENGTH=0.7
_EXT_SURFACE_TYPE=GRASS

[SURFACE_13]
; Corsia dei box sterrata (mesh 1PITLANE_gravel)
KEY=PITLANE
FRICTION=0.80
DAMPING=0.05
WAV=sand.wav
WAV_PITCH=0.90
FF_EFFECT=1
DIRT_ADDITIVE=0.8
IS_VALID_TRACK=1
BLACK_FLAG_TIME=0
SIN_HEIGHT=0.010
SIN_LENGTH=0.85
IS_PITLANE=1
VIBRATION_GAIN=0.16
VIBRATION_LENGTH=0.6
_EXT_SURFACE_TYPE=GRAVEL
_EXT_SURFACE_TYPE_MODIFIER=FIRM
```

### `tracks\colline_moreniche_rally\extension\ext_config.ini`

```ini
; ============================================================================
; EXT_CONFIG.INI — Colline Moreniche Rally (Assetto Corsa + CSP)
; Include: GrassFX con occlusione completa strade/laterali/cortile,
; shading/occlusione ambientale terreno & asfalto, RainFX.
; ============================================================================

[ABOUT]
AUTHOR = Chri & Antigravity
VERSION = 1.0
NOTES = Colline Moreniche Rally v1.0 — Scenery Street View 360°, corsia box sterrata con sbarra aperta, griglia 12 auto, AI fast_lane + pit_lane

; --- ERBA PROCEDURALE 3D (SOLO su prati/ciglie verdi MAT_TERRAIN_MORENICO, occlusione su campi arati/dorati/strade/laterali/cortile) ---
[GRASS_FX]
GRASS_MATERIALS = MAT_TERRAIN_MORENICO
OCCLUDING_MATERIALS = MAT_ROAD_SP74, MAT_ROAD_OLD, MAT_SIDE_ASPHALT, MAT_SIDE_GRAVEL, MAT_SIDE_PAVERS, MAT_GRAVEL_FIRM, MAT_GRAVEL_REG, MAT_GRAVEL_LOOSE, MAT_WALL_INDUSTRIAL, MAT_SHOULDER_DIRT, MAT_CONCRETE_YARD, MAT_CHIESA_COTTO, MAT_CHIESA_STONE, MAT_CHIESA_WALL, MAT_ENV_STONE_BASE, MAT_ENV_HOUSE_OCHRE, MAT_ENV_HOUSE_CREAM, MAT_POL_TERRACOTTA_WALL, MAT_POL_BEIGE_CASOLARE, MAT_POL_STUCC_AGED, MAT_POL_BRICK_MOSS, MAT_POL_STONE_RURAL, MAT_S2_SGARUP_BRICK, MAT_S2_SGARUP_GREY, MAT_S2_WORN_PLASTER, MAT_S2_DARK_INT, MAT_S2_WHITE_WALL, MAT_S2_GREENHOUSE, MAT_ROAD_LINES, MAT_START_FINISH, MAT_DECAL_POTHOLE, MAT_DECAL_TARPATCH, MAT_AO_SHADOW
OCCLUDING_MESHES = 0SIDE_*, 0ROAD_*, 0CHIESA_*, 0DECAL_*, 0DECAL_ao_track*, 0ENV_houses_*, 0ENV_stone_walls_*, 0ENV2_cascine_*, 0ENV2_stone_walls_*, 0ENV2_open_garage_*, 0ENV2_white_wall_*, 0ENV2_greenhouses_*, 0ENV3_villas_*, 0ENV3_stone_*, 0POL_houses_*, 0PROP_rally_cones*, 1PITLANE_*, 1ROAD_*, 2ROAD_*, 3SHOULDER_*, 4GRAVEL_*
ORIGINAL_GRASS_MATERIALS =
MASK_BLUR = 1
MASK_MAIN_THRESHOLD = 0.36
SHAPE_SIZE = 0.72, 1.05
SHAPE_TIDY = 0.55
SHADOW_MULTIPLIER = 0.64
TRIM_PERIOD = 365

[GRASS_FX_TEXTURE_GROUP_0]
PIECE_0 = 1, 1
PIECE_1 = 2, 1
PIECE_2 = 1, 2
PIECE_3 = 2, 2

; --- SHADING & OCCLUSIONE AMBIENTALE MATERIALI (calibrati Kunos linear-HDR: zero sovraesposizione!) ---
[SHADER_REPLACEMENT_0]
DESCRIPTION = Asfalto e strade laterali realistici italiani (grana minerale fine 2K + micro-usura)
ACTIVE = 1
MATERIALS = MAT_ROAD_SP74, MAT_ROAD_OLD, MAT_SIDE_ASPHALT, MAT_SIDE_PAVERS
PROP_0 = ksAmbient, 0.22
PROP_1 = ksDiffuse, 0.29
PROP_2 = ksSpecular, 0.09
PROP_3 = ksSpecularEXP, 22
CAST_SHADOWS = 1

[SHADER_REPLACEMENT_1]
DESCRIPTION = Sterrati e banchine sfumate naturali
ACTIVE = 1
MATERIALS = MAT_GRAVEL_FIRM, MAT_SHOULDER_DIRT, MAT_SIDE_GRAVEL
PROP_0 = ksAmbient, 0.20
PROP_1 = ksDiffuse, 0.24
PROP_2 = ksSpecular, 0.02
PROP_3 = ksSpecularEXP, 7
CAST_SHADOWS = 1

[SHADER_REPLACEMENT_2]
DESCRIPTION = Terreno collinare e triangoli incroci realistici (UV world-space 10m/28m, zero verde fluo!)
ACTIVE = 1
MATERIALS = MAT_TERRAIN_MORENICO, MAT_ISLAND_GRASS
PROP_0 = ksAmbient, 0.19
PROP_1 = ksDiffuse, 0.24
PROP_2 = ksSpecular, 0.01
PROP_3 = ksSpecularEXP, 6
CAST_SHADOWS = 1

[SHADER_REPLACEMENT_3]
DESCRIPTION = Chiesetta, muretti e cortile con luce naturale equilibrata
ACTIVE = 1
MATERIALS = MAT_CHIESA_WALL, MAT_CHIESA_ROOF, MAT_CHIESA_STONE, MAT_CHIESA_COTTO, MAT_CHIESA_WOOD
PROP_0 = ksAmbient, 0.24
PROP_1 = ksDiffuse, 0.32
PROP_2 = ksSpecular, 0.04
PROP_3 = ksSpecularEXP, 10
CAST_SHADOWS = 1

[SHADER_REPLACEMENT_4]
DESCRIPTION = Mosaico campi agricoli (terra arata, grano/stoppie dorate, sottobosco/vigneto)
ACTIVE = 1
MATERIALS = MAT_GRAVEL_LOOSE
PROP_0 = ksAmbient, 0.18
PROP_1 = ksDiffuse, 0.23
PROP_2 = ksSpecular, 0.01
PROP_3 = ksSpecularEXP, 6
CAST_SHADOWS = 1

[SHADER_REPLACEMENT_5]
DESCRIPTION = Campi gialli estivi / grano maturo e stoppie
ACTIVE = 1
MATERIALS = MAT_GRAVEL_REG
PROP_0 = ksAmbient, 0.20
PROP_1 = ksDiffuse, 0.25
PROP_2 = ksSpecular, 0.01
PROP_3 = ksSpecularEXP, 6
CAST_SHADOWS = 1

[SHADER_REPLACEMENT_6]
DESCRIPTION = Suolo ombroso sottobosco e interfilare vigneti
ACTIVE = 1
MATERIALS = MAT_WALL_INDUSTRIAL
PROP_0 = ksAmbient, 0.17
PROP_1 = ksDiffuse, 0.21
PROP_2 = ksSpecular, 0.01
PROP_3 = ksSpecularEXP, 6
CAST_SHADOWS = 1

; --- PIOGGIA, POZZANGHERE E RIFLESSI BAGNATI ---
[RAIN_FX]
PUDDLES_MATERIALS = MAT_ROAD_SP74, MAT_ROAD_OLD, MAT_SIDE_ASPHALT, MAT_SIDE_PAVERS, MAT_CONCRETE_YARD, MAT_CHIESA_COTTO
SOAKING_MATERIALS = MAT_ROAD_SP74, MAT_ROAD_OLD, MAT_SIDE_ASPHALT, MAT_SIDE_GRAVEL, MAT_SIDE_PAVERS, MAT_SHOULDER_DIRT, MAT_GRAVEL_FIRM
SMOOTH_MATERIALS = MAT_ROAD_SP74, MAT_SIDE_ASPHALT
ROUGH_MATERIALS = MAT_TERRAIN_MORENICO, MAT_ISLAND_GRASS, MAT_GRAVEL_LOOSE, MAT_GRAVEL_REG, MAT_WALL_INDUSTRIAL
LINES_MATERIALS = MAT_ROAD_LINES
```

---

## 5. Installazione in Assetto Corsa & Rigenerazione da Sorgente

### Installazione
1. Chiudi Assetto Corsa e Content Manager.
2. Copia **solo** la cartella `tracks\colline_moreniche_rally\` dentro:
   `...\Steam\steamapps\common\assettocorsa\content\tracks\`
3. Avvia Content Manager e cerca: **`Colline Moreniche Rally – v1.0 (Anello)`**.
4. Impostazioni consigliate: **CSP v0.2.4+**, **Extended Physics** attiva, auto rally con gomme da sterrato o miste.
5. **Controlli consigliati in pista** (poiché tutte le verifiche precedenti sono state svolte offline):
   - spawn in griglia (`AC_START_0..11`) e nei box (`AC_PIT_0..11` su `1PITLANE_gravel`);
   - passaggio dalla **sbarra aperta** e raccordo uscita box verso Fattoria Pepe;
   - avanzamento del contatore giri tagliando `AC_TIME_0 → 1 → 2` (sia da pista sia uscendo dai box);
   - comportamento IA su `fast_lane.ai` e `pit_lane.ai` e track limits sulle deviazioni sterrate.

### Rigenerare la pista dai sorgenti C# (`_tools\`)

Da Windows PowerShell 5.1 nella cartella root del progetto:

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

*(I file sorgente di backup `_backup_originale\anello_base_v01b.kn5`, `_backup_originale\anello_demo.kn5` e `_backup_originale\trees.txt` restano sempre intatti.)*
