"""Build a standalone HTML viewer for the PAHT-CF test coupons (three.js bundled, meshes embedded).

Usage: ~/.venvs/cad/bin/python tools/pacf_viewer/build.py <out.html> [<out2.html> ...]
Needs esbuild via npx (downloaded on first run).
"""
import base64
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
VAULT = Path("/srv/data/obsidian/vault/Buggy/Ansaugung")
COUPONS = VAULT / "Materialtest-PAHT-CF"
ADAPTER = VAULT / "v2-Modular/Ansaugung_v2_Adapter_K100_Tuelle41_1Stueck_Druck.stl"
DENSITY = 1.06

GRP_T, GRP_B, GRP_O = "Zug", "Biegung", "Sonstiges"
# trimmed plan 2026-12-09: id -> pieces (other coupons stay available in part_specs / pacf_test_coupons.py)
PLAN = {"zug-z": 3, "schlag-z": 3, "adapter": 2, "einsatz": 1, "becher-68": 1}

TENSILE_STEPS = [
    "Bolzen oder Karabiner durch beide Augen (Ø 10,5), ein Ende fest anhängen.",
    "Kofferwaage mit Peak/Hold ans andere Ende, Kraft langsam steigern (oder Eimer langsam mit Wasser füllen).",
    "Bruchlast in kg, Bruchstelle und Bruchbild notieren.",
]
BEND_STEPS = [
    "Block (25 mm) bis genau zur Wurzel in den Schraubstock spannen (blau).",
    "Schnur durch das Loch an der Spitze, 50 mm Hebel ab der Wurzel.",
    "Senkrecht zum Stab ziehen (rot), Peak/Hold, langsam.",
    "Bruchlast und Bruchbild notieren: Bricht er an der Wurzel?",
]


def part_specs():
    return [
        dict(id="zug-xy", file="PAHT-CF_Test_Zug_XY_liegend_Querschnitt2x2.stl", group=GRP_T,
             short="Zug XY liegend", title="Zugstab XY, liegend gedruckt",
             purpose="Festigkeit in der Schichtebene. Der 2 mm breite Messbereich besteht nur aus Perimetern, wie eine Wand des Bauteils.",
             count="3 roh + 3 getempert",
             facts=[["Querschnitt", "2 × 2 mm = 4 mm²"], ["Umrechnung", "MPa = 2,45 × kg"],
                    ["Erwartung", "XY-Zugwert aus dem Datenblatt ÷ 2,45 (Wert vorher nachsehen)"]],
             steps=TENSILE_STEPS,
             helpers=[dict(t="pin", r=4.5, from_=[14, 14, -6], to=[14, 14, 11]),
                      dict(t="pin", r=4.5, from_=[136, 14, -6], to=[136, 14, 11]),
                      dict(t="arrow", from_=[150, 14, 2.5], dir=[1, 0, 0], len=35),
                      dict(t="arrow", from_=[0, 14, 2.5], dir=[-1, 0, 0], len=35)]),
        dict(id="zug-z", file="PAHT-CF_Test_Zug_Z_stehend_Querschnitt3x3.stl", group=GRP_T,
             short="Zug Z stehend", title="Zugstab Z, stehend gedruckt",
             purpose="Lagenhaftung: Die Kraft zieht die Schichten auseinander. Das ist die wichtigste Zahl für die Ansaugbrücke.",
             count="3",
             facts=[["Querschnitt", "3 × 3 mm = 9 mm²"], ["Umrechnung", "MPa = 1,09 × kg"],
                    ["Erwartung", "Datenblatt 47 MPa → 43 kg; im Bauteil eher 15–20 MPa → 14–18 kg (Hypothese)"],
                    ["Druck", "mehrere gleichzeitig, Brim, 150 mm hoch"]],
             steps=TENSILE_STEPS,
             helpers=[dict(t="pin", r=4.5, from_=[-6, 14, 14], to=[16, 14, 14]),
                      dict(t="pin", r=4.5, from_=[-6, 14, 136], to=[16, 14, 136]),
                      dict(t="arrow", from_=[5, 14, 150], dir=[0, 0, 1], len=35),
                      dict(t="arrow", from_=[5, 14, 0], dir=[0, 0, -1], len=35)]),
    ] + [
        dict(id=f"biege-{o.lower()}-r{r.replace('.', '')}", file=f"PAHT-CF_Test_Biege_{o}_{'hochkant' if o == 'XY' else 'stehend'}_R{r}.stl",
             group=GRP_B, short=f"Biege {o} R {r.replace('.', ',')}",
             title=f"Biegestab {o}, {'hochkant liegend' if o == 'XY' else 'stehend'}, Wurzel R {r.replace('.', ',')}",
             purpose=("Biegung wie an der Tüllenwurzel, Spannung entlang der Bahnen."
                      if o == "XY" else
                      "Biegung wie an der Tüllenwurzel, die Zugseite reißt die Schichten auf (wie die gebrochene Tülle).")
                     + (" Fast scharfe Wurzel." if r == "0.5" else " Gerundete Wurzel, Vergleich zu R 0,5 zeigt die Kerbwirkung."),
             count="3",
             facts=[["Querschnitt", "6 mm (Biegerichtung) × 10 mm"], ["Hebel", "50 mm ab Wurzel"],
                    ["Umrechnung", "MPa = 8,17 × kg"],
                    ["Erwartung", "Z bei 15–47 MPa → 1,8–5,8 kg (Hypothese)" if o == "Z" else "deutlich höher als Z"]],
             steps=BEND_STEPS,
             helpers=([dict(t="box", mat="jaw", min=[0, -9, -2], max=[25, 0, 12]),
                       dict(t="box", mat="jaw", min=[0, 22, -2], max=[25, 31, 12]),
                       dict(t="pin", r=2.2, from_=[75, 11, -4], to=[75, 11, 14]),
                       dict(t="arrow", from_=[75, 18, 5], dir=[0, 1, 0], len=30)]
                      if o == "XY" else
                      [dict(t="box", mat="jaw", min=[-2, -9, 0], max=[12, 0, 25]),
                       dict(t="box", mat="jaw", min=[-2, 22, 0], max=[12, 31, 25]),
                       dict(t="pin", r=2.2, from_=[-4, 11, 75], to=[14, 11, 75]),
                       dict(t="arrow", from_=[5, 18, 75], dir=[0, 1, 0], len=30)]))
        for o in ("XY", "Z") for r in ("0.5", "4")
    ] + [
        dict(id="schlag-z", file="PAHT-CF_Test_Biege_Z_stehend_R0.5.stl", group="Schlag",
             short="Schlag Z (Fallgewicht)", title="Schlag-Bruchtest Z, Fallgewicht",
             purpose="Bruch durch Schlag statt langsamer Last, wie bei Vibration, Anstoßen oder Montageschlägen. "
                     "Der Schlag reißt die Schichten an der fast scharfen Wurzel auf. Derselbe Stab wie Biege Z R 0,5.",
             count="3",
             facts=[["Querschnitt", "6 mm (Schlagrichtung) × 10 mm"], ["Treffpunkt", "Loch an der Spitze, 50 mm ab Wurzel"],
                    ["Energie", "J = 9,81 × kg × m Fallhöhe (0,5 kg aus 10 cm = 0,49 J)"],
                    ["Erwartung", "Größenordnung 0,5–1 J, also 0,5 kg aus 10–20 cm (grobe Hypothese aus Charpy Z 13,3 kJ/m²)"]],
             steps=["Block bis zur Wurzel waagerecht in den Schraubstock (blau), Stab zeigt waagerecht raus, Pfeilseite nach oben.",
                    "Fallgewicht 0,5 kg (z. B. gefüllte 0,5-l-Flasche oder Gewicht in einem Rohr als Führung) auf die Spitze fallen lassen.",
                    "Mit 4 cm Höhe anfangen, nach jedem Schlag 2 cm höher, bis der Stab bricht.",
                    "Bruchhöhe und Gewicht notieren, alle 3 Stäbe mit demselben Gewicht.",
                    "Schutzbrille, Splitter fliegen."],
             helpers=[dict(t="box", mat="jaw", min=[-2, -9, 0], max=[12, 0, 25]),
                      dict(t="box", mat="jaw", min=[-2, 22, 0], max=[12, 31, 25]),
                      dict(t="arrow", from_=[5, 48, 75], dir=[0, -1, 0], len=30)]),
        dict(id="becher-68", file="PAHT-CF_Test_Becher_Wand6.8.stl", group=GRP_O, short="Becher 6,8 (optional)",
             title="Becher, Wand 6,8 mm (optional)", purpose="Dichtheit der Wand wie am Grundteil (Wand 6,8). Feuchte Außenwand heißt Falschluft.",
             count="1", facts=[["Innen", "Ø 38 mm wie der Kanal"], ["Wand", "6,8 mm"], ["Boden", "3 mm"]],
             steps=["Mit Wasser und einem Tropfen Spüli füllen.", "1 h stehen lassen.", "Außen auf Schwitzen oder Tropfen prüfen."],
             helpers=[dict(t="pin", mat="water", r=18.8, from_=[25.8, 25.8, 3.2], to=[25.8, 25.8, 37])]),
        dict(id="becher-3", file="PAHT-CF_Test_Becher_Wand3.stl", group=GRP_O, short="Becher 3",
             title="Becher, Wand 3 mm", purpose="Dichtheit einer dünnen Wand, etwa wie die Tülle (Wand 3).",
             count="1", facts=[["Innen", "Ø 38 mm"], ["Wand", "3 mm"], ["Boden", "3 mm"]],
             steps=["Mit Wasser und einem Tropfen Spüli füllen.", "1 h stehen lassen.", "Außen auf Schwitzen oder Tropfen prüfen."],
             helpers=[dict(t="pin", mat="water", r=18.8, from_=[22, 22, 3.2], to=[22, 22, 37])]),
        dict(id="einsatz", file="PAHT-CF_Test_Gewindeeinsatz_Platte10.stl", group=GRP_O, short="Einsatzplatte M5",
             title="Platte 10 mm mit M5-Gewindeeinsätzen",
             purpose="Gewindeeinsätze wie im Teil (Bohrung Ø 6,4) und Kriechen unter Wärme: Wird die Schraube bei 100 °C locker?",
             count="1", facts=[["Dicke", "10 mm wie die Endplatte"], ["Bohrungen", "2 × Ø 6,4 (Einsatz), 1 × Ø 5,5 durch"],
                               ["Anzug", "≈ 1–1,5 Nm (Hypothese, aus Ansaugung.md)"]],
             steps=["Zwei M5-Einsätze einschmelzen (gelb).", "Durch Ø 5,5 eine M5 mit Scheibe auf ein Blech schrauben (grau), ≈ 1–1,5 Nm.",
                    "2 h auf das Druckbett bei 100 °C, abkühlen lassen.", "Prüfen, ob die Schraube locker ist. Einsätze danach bis zum Durchdrehen anziehen."],
             helpers=[dict(t="pin", mat="brass", r=3.3, from_=[12, 11, 2], to=[12, 11, 10.3]),
                      dict(t="pin", mat="brass", r=3.3, from_=[30, 11, 2], to=[30, 11, 10.3]),
                      dict(t="pin", r=2.5, from_=[48, 11, -10], to=[48, 11, 11]),
                      dict(t="pin", r=5, from_=[48, 11, 10], to=[48, 11, 11]),
                      dict(t="pin", r=4.2, from_=[48, 11, 11], to=[48, 11, 15])]),
        dict(id="adapter", file=str(ADAPTER), group=GRP_O, short="K100-Adapter (echt)",
             title="K100-Adapter, echtes Teil", purpose="Das echte Teil mit Tülle. Zeigt, ob die Tülle in dieser Druckrichtung den Seitenzug aushält.",
             count="2 (eins zum Zerbrechen, eins bleibt als echtes Teil)", facts=[["Tülle", "außen 41 / innen 35"], ["Flansch", "62 × 52, 4 × M5"], ["Datei", "aus v2-Modular, unverändert"]],
             steps=["Mit 4 × M5 und Scheiben auf ein Brett schrauben.", "Rohr oder Schlauchstück in die Tülle stecken.",
                    "In ≈ 50 mm Höhe über dem Flansch seitlich ziehen, Peak/Hold.", "Bruchlast und Bruchstelle notieren."],
             helpers=[dict(t="box", mat="wood", min=[-20, -15, -12], max=[82, 67, 0]),
                      dict(t="pin", r=13, from_=[31, 26, 18], to=[31, 26, 75]),
                      dict(t="arrow", from_=[47, 26, 60], dir=[1, 0, 0], len=35)]),
    ]


def encode(mesh):
    lo = mesh.bounds[0]
    v = mesh.vertices - lo
    q = v.astype("<f4")
    f = mesh.faces.astype("<u4")
    return base64.b64encode(q.tobytes()).decode(), base64.b64encode(f.tobytes()).decode(), (mesh.bounds[1] - lo).tolist()


def main(outs):
    parts = []
    specs = {s["id"]: s for s in part_specs()}
    for s in (specs[i] for i in PLAN):
        path = Path(s["file"]) if s["file"].startswith("/") else COUPONS / s["file"]
        mesh = trimesh.load(path, process=True)
        if not mesh.is_watertight:
            raise SystemExit(f"{path.name}: not watertight")
        pos, idx, size = encode(mesh)
        s["helpers"] = [{("from" if k == "from_" else k): v for k, v in h.items()} for h in s["helpers"]]
        parts.append(dict(s, file=path.name, pos=pos, idx=idx, size=size, grams=mesh.volume / 1000 * DENSITY))
    plan = sum(p["grams"] * PLAN[p["id"]] for p in parts)
    data = dict(density=DENSITY, planGrams=round(plan), parts=parts)

    js = subprocess.run(["npx", "--yes", "esbuild@0.25.0", str(HERE / "app.js"), "--bundle", "--minify", "--format=iife",
                         "--alias:three=" + str(HERE.parent.parent / "viewer/vendor/three.module.js")],
                        capture_output=True, text=True, check=True).stdout
    html = (HERE / "template.html").read_text(encoding="utf-8")
    html = html.replace("/*DATA*/", "window.PACF_DATA=" + json.dumps(data, ensure_ascii=False, separators=(",", ":")) + ";")
    html = html.replace("/*APP*/", js.replace("</script", "<\\/script"))
    for out in outs:
        out = Path(out)
        tmp = out.with_suffix(".tmp")
        tmp.write_text(html, encoding="utf-8")
        tmp.replace(out)
        print(f"{out}  {out.stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    main(sys.argv[1:])
