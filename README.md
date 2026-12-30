# Colline Moreniche Rally — v1.0 (Assetto Corsa)

![Anteprima Colline Moreniche Rally v1.0](pista-pronta/colline_moreniche_rally/ui/demo_loop_cw/preview.png)

Anello stradale e sterrato tra **Monzambano** e **Ponti sul Mincio (MN)**, nelle **Colline Moreniche del Garda** (Lombardia).

- **Lunghezza:** `5.966 km` (Strada San Pietro → Strada Zerbi → SP74 Moscatello → Bivio Est)
- **Griglia & Box:** `12` auto (`AC_START_0..11` + `AC_PIT_0..11`)
- **Corsia box fisica:** sterrata (`1PITLANE_gravel`, `IS_PITLANE=1`) con sbarra aperta
- **Linee IA:** `fast_lane.ai` e `pit_lane.ai` (v7)
- **Ambientazione:** Street View 360° (Chiesetta di San Pietro, cascine, cancelli in ferro battuto, serre Vivaio K, boschi/campi OSM, orizzonte Prealpi)

---

## 📂 Scegli cosa usare

Questo repository è diviso in **due cartelle separate**, così puoi prendere solo ciò che ti serve:

| Cartella | A chi serve | Peso | Cosa contiene |
| :--- | :--- | :---: | :--- |
| **[`pista-pronta/`](pista-pronta/)** | 🎮 **Chi vuole solo giocare** | `72.0 MB` | Solo i `15` file necessari ad Assetto Corsa (`anello_demo.kn5`, `scenery_streetview.kn5`, AI, config, UI) |
| **[`sorgenti/`](sorgenti/)** | 🛠️ **Chi vuole modificare o rigenerare la pista** | `116.6 MB` | I `13` moduli C# attivi, `2` dataset OpenStreetMap, base `anello_base_v01b.kn5` e i soli asset CC0 effettivamente usati |

---

## 🎮 Installazione rapida (solo per giocare)

1. Chiudi **Assetto Corsa** e **Content Manager**.
2. Scarica il repository (oppure la sola cartella `pista-pronta/colline_moreniche_rally`).
3. Copia la cartella **`colline_moreniche_rally`** dentro:
   ```text
   ...\Steam\steamapps\common\assettocorsa\content\tracks\
   ```
   Alla fine deve esistere `content\tracks\colline_moreniche_rally\anello_demo.kn5`.
4. Avvia Content Manager e cerca: **`Colline Moreniche Rally – v1.0 (Anello)`**.

### Impostazioni consigliate
- **Custom Shaders Patch (CSP)** `v0.2.4` o superiore
- **Extended Physics** attiva nella schermata Drive
- Auto da rally con gomme da sterrato o miste

---

## 🛠️ Rigenerare la pista dai sorgenti

Trovi le istruzioni passo-passo nella cartella [`sorgenti/README.md`](sorgenti/README.md).

---

## 📚 Documentazione inclusa

- [`LEGGIMI.txt`](LEGGIMI.txt) — istruzioni di installazione e riepilogo v1.0
- [`DOCUMENTAZIONE_COMPLETA_v1.0.md`](DOCUMENTAZIONE_COMPLETA_v1.0.md) — inventario tecnico completo, storia delle modifiche (`v0.1 → v1.0`) e contenuti dei file `.ini` / `.json`

---

## 🧹 Cosa è stato escluso dallo zip originale

Per mantenere il repository pulito e leggero (da `287.6 MB` / `214` file a **`~188.7 MB` / `103` file**), sono stati esclusi i file non necessari indicati nella documentazione:

- `_report_e_anteprime/` (`60` file, `27.5 MB`): report intermedi, anteprime di sviluppo e script scratch non necessari né per giocare né per compilare
- `_backup_originale/anello_demo.kn5` e `trees.txt` (`24.1 MB`): vecchio backup `v0.1` superato
- `_tools/`: `11` bundle/DLL intermedi o rigenerabili (`All*.cs`, `All*.dll`) e `7` vecchi tool di analisi `v0.1b`
- `_assets_cc0/models/pine_tree_01/` (`6.9 MB`): modello di riferimento mai usato dal codice
- `_assets_cc0/tex/`: `22` texture PBR (`38.2 MB`) non referenziate dai `13` moduli C# attivi
- `NOTE_MODIFICHE.txt`: appunti storici `v0.1b` già riassunti nella documentazione completa
