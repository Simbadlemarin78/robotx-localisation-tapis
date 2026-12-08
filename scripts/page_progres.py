"""
Page des progrès du robot : CodePi/retours_pi/progres_robot.html.

Un bouton par caractéristique (dépassement, erreur à l'arrivée, accélération
max, reconnaissance des caméras, temps perdu...) : sa courbe, un point par
essai réel dans l'ordre des dates, les versions (code + calibration) en
bandes numérotées V1, V2..., la valeur de chaque version avec son
incertitude, et le verdict de la dernière version comparée à la précédente
(« mieux » ou « moins bien » seulement si l'écart dépasse 2 fois son
incertitude, comme la feuille « Versions » du tableau).

La page est refaite à chaque mise à jour du tableau des essais
(scripts/tableau_essais.py), donc après chaque essai copié par
scripts/rapatrier_pi.py, et elle se recharge seule toutes les 30 s : la
laisser ouverte pendant la séance d'essais. Elle ne dépend de rien (ni
internet, ni serveur) : un double-clic l'ouvre dans le navigateur.

[PC] python -m scripts.tableau_essais     (refait le tableau et la page)
"""

import datetime
import json
import math
import os

from scripts.tableau_essais import INDICATEURS_VERSION, SENS, TITRES, EXPLICATIONS, _stat_essais, verdict

NOM_PAGE = "progres_robot.html"
RECHARGE_S = 30

# (groupe, clés) : l'ordre des boutons de la page.
GROUPES = [
    ("Dépassement", ["depassees_pct", "depassement_moy_mm", "depassement_max_mm", "recul_max_mm"]),
    ("Arrivée", ["atteintes_pct", "erreur_cam_med_mm", "erreur_cam_p90_mm", "arrivees_5mm_pct", "fin_approche_s"]),
    ("Vitesse et accélération", ["vitesse_consigne_max", "vitesse_estimee_max", "acceleration_max",
                                 "acceleration_estimee_max", "freinage_max", "freinage_estime_max", "vmax_reglee"]),
    ("Match", ["score", "fin_partie_s", "derniere_pose_s", "poses"]),
    ("Caméras", ["reco_avant_pct", "reco_arriere_pct", "tours_pose_pct", "tours_par_s", "ecart_cameras_mm",
                 "innovation_med_mm"]),
    ("Position", ["perdu_pct", "estime_pct", "evitement_pct", "episodes_perdu", "trou_max_s", "sauts_par_min",
                  "saut_max_mm", "recalages"]),
    ("Roues et essai", ["glissement_crabe", "duree_s", "cibles"]),
]
# Objectif de Jean : arriver à 5 mm près (ligne pointillée sur la courbe).
OBJECTIFS = {"erreur_cam_med_mm": 5.0, "erreur_cam_p90_mm": 5.0, "depassement_max_mm": 5.0}
DECIMALES = {"score": 0, "poses": 0, "episodes_perdu": 0, "recalages": 0, "cibles": 0, "vmax_reglee": 0,
             "vitesse_consigne_max": 0, "vitesse_estimee_max": 0, "acceleration_max": 0, "freinage_max": 0,
             "acceleration_estimee_max": 0, "freinage_estime_max": 0,
             "fin_approche_s": 2, "trou_max_s": 2, "glissement_crabe": 3}
UNITES = ("mm/s²", "mm/s", "mm", "%", "s", "points")
COMPAREES = {cle for cle, _, _, _ in INDICATEURS_VERSION}


def famille(ligne):
    return "matchs" if str(ligne.get("type", "")).startswith("match") else "cibles"


def _nombre(v):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _propre(x):
    """Rend x écrivable en JSON strict (pas de NaN, pas de types numpy)."""
    if isinstance(x, dict):
        return {str(k): _propre(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_propre(v) for v in x]
    if x is None or isinstance(x, (str, bool)):
        return x
    if isinstance(x, int):
        return x
    return _nombre(x)


def _titre_et_unite(cle):
    """(titre, titre du bouton, unité) : « erreur à l'arrivée, caméras (mm,
    90 %) » donne le bouton « erreur à l'arrivée, caméras (90 %) » et « mm »."""
    titre = TITRES.get(cle, cle)
    if "(" not in titre:
        return titre, titre, ""
    morceaux = [m.strip() for m in titre[titre.index("(") + 1:].rstrip(")").split(",")]
    unite = morceaux.pop(0) if morceaux[0] in UNITES else ""
    court = titre[:titre.index("(")].strip() + (f" ({', '.join(morceaux)})" if morceaux else "")
    return titre, court, unite


def _verdict(avant, apres, sens):
    """Comme tableau_essais.verdict ; pour une caractéristique sans « mieux »
    (vitesse, accélération...) : « plus haut » / « plus bas »."""
    ecart, inc, texte = verdict(avant, apres, sens or 1)
    if not sens and texte in ("mieux", "moins bien"):
        texte = "plus haut" if ecart > 0 else "plus bas"
    return [ecart, inc, texte]


def donnees_page(lignes, groupes, maintenant=None):
    """Tout ce que la page affiche, en JSON : caractéristiques, essais,
    versions et comparaisons."""
    cles = [c for _, cs in GROUPES for c in cs]
    indicateurs = []
    for nom_groupe, cs in GROUPES:
        for cle in cs:
            titre, court, unite = _titre_et_unite(cle)
            indicateurs.append({"cle": cle, "groupe": nom_groupe, "titre": titre, "court": court, "unite": unite,
                                "sens": SENS.get(cle, 0), "explication": EXPLICATIONS.get(cle, ""),
                                "objectif": OBJECTIFS.get(cle), "decimales": DECIMALES.get(cle, 1)})

    # Versions (code + calibration) numérotées dans l'ordre où elles apparaissent.
    numeros, versions = {}, []
    for l in lignes:
        cle_v = (l.get("version"), l.get("calibration"))
        if cle_v not in numeros:
            numeros[cle_v] = len(numeros) + 1
            versions.append({"v": numeros[cle_v], "version": l.get("version"), "calibration": l.get("calibration")})

    essais = []
    for l in lignes:
        date = str(l.get("date") or "")
        essais.append({"date": date.lstrip("~"), "approx": date.startswith("~"), "type": l.get("type") or "",
                       "famille": famille(l), "v": numeros[(l.get("version"), l.get("calibration"))],
                       "dossier": l.get("dossier"), "remarque": l.get("remarque") or "",
                       "valeurs": {c: _nombre(l.get(c)) for c in cles}})

    # Une entrée par (type d'essai, version), comparée à la précédente du même type.
    par_groupe = {}
    for l in lignes:
        par_groupe.setdefault((famille(l), l.get("version"), l.get("calibration")), []).append(l)
    deja = {(g["famille"], g["version"], g["calibration"]): g for g in groupes}
    sortie, precedent = [], {}
    for (fam, version, calib), ls in par_groupe.items():
        g = deja.get((fam, version, calib), {})
        valeurs = {c: (g["valeurs"][c] if c in COMPAREES and g.get("valeurs") else _stat_essais(ls, c)) for c in cles}
        entree = {"famille": fam, "v": numeros[(version, calib)], "essais": len(ls), "valeurs": valeurs,
                  "precedente": None, "comparaison": {}}
        p = precedent.get(fam)
        if p is not None:
            entree["precedente"] = p["v"]
            for c in cles:
                if c in COMPAREES and g.get("comparaison"):
                    entree["comparaison"][c] = list(g["comparaison"][c])
                else:
                    entree["comparaison"][c] = _verdict(p["valeurs"][c], valeurs[c], SENS.get(c, 0))
        precedent[fam] = entree
        sortie.append(entree)

    maintenant = maintenant or datetime.datetime.now()
    return _propre({"genere": maintenant.strftime("%Y-%m-%d %H:%M:%S"), "recharge_s": RECHARGE_S,
                    "indicateurs": indicateurs, "versions": versions, "essais": essais, "groupes": sortie})


def ecrire_page(chemin, lignes, groupes, maintenant=None):
    """Écrit la page (d'un coup : le navigateur qui la recharge ne voit
    jamais un fichier à moitié écrit) ; renvoie son chemin."""
    donnees = json.dumps(donnees_page(lignes, groupes, maintenant), ensure_ascii=False, allow_nan=False)
    page = PAGE.replace("/*DONNEES*/", donnees.replace("</", "<\\/"))
    tmp = chemin + ".tmp"
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        f.write(page)
    os.replace(tmp, chemin)
    return chemin


PAGE = r'''<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Progrès du robot</title>
<style>
:root {
  color-scheme: light;
  --page: #f9f9f9; --surface: #ffffff; --texte: #191919; --texte-2: #666666;
  --grille: #e7e7e7; --axe: #c2c2c2; --bord: rgba(11,11,11,0.10); --bande: #f2f2f2; --survol: rgba(11,11,11,0.05);
  --matchs: #257de0; --cibles: #f47230;
  --bien: #006c10; --mal: #dc3c3d;
}
@media (prefers-color-scheme: dark) {
  :root {
    color-scheme: dark;
    --page: #0b0b0b; --surface: #191919; --texte: #efefef; --texte-2: #9c9c9c;
    --grille: #303030; --axe: #474747; --bord: rgba(255,255,255,0.10); --bande: #222222; --survol: rgba(255,255,255,0.06);
    --matchs: #338ced; --cibles: #e76624;
    --bien: #53c556; --mal: #eb6263;
  }
}
* { box-sizing: border-box; }
body { margin: 0; background: var(--page); color: var(--texte);
       font: 14px/1.45 system-ui, -apple-system, "Segoe UI", sans-serif; }
header { padding: 16px 24px 8px; }
h1 { font-size: 20px; margin: 0 0 2px; }
.sous-titre { color: var(--texte-2); margin: 0; }
.nouveau { display: inline-block; margin-top: 8px; padding: 4px 10px; border-radius: 6px;
           border: 1px solid var(--bord); background: var(--surface); font-weight: 600; }
.filtres { padding: 8px 24px; display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
.filtres span { color: var(--texte-2); margin-right: 4px; }
.segment { display: inline-flex; border: 1px solid var(--bord); border-radius: 8px; overflow: hidden; background: var(--surface); }
.segment button { border: 0; background: none; color: var(--texte); padding: 6px 14px; font: inherit; cursor: pointer; }
.segment button + button { border-left: 1px solid var(--bord); }
.segment button[aria-pressed="true"] { background: var(--texte); color: var(--surface); font-weight: 600; }
.corps { display: grid; grid-template-columns: 300px 1fr; gap: 16px; padding: 8px 24px 32px; align-items: start; }
@media (max-width: 900px) { .corps { grid-template-columns: 1fr; } }
nav { background: var(--surface); border: 1px solid var(--bord); border-radius: 10px; padding: 8px; }
nav h3 { font-size: 12px; text-transform: uppercase; letter-spacing: .04em; color: var(--texte-2); margin: 10px 8px 4px; }
nav button { display: flex; justify-content: space-between; gap: 8px; width: 100%; text-align: left; border: 0;
             background: none; color: var(--texte); font: inherit; padding: 6px 8px; border-radius: 6px; cursor: pointer; }
nav button:hover { background: var(--survol); }
nav button[aria-pressed="true"] { background: var(--texte); color: var(--surface); }
nav button .val { font-variant-numeric: tabular-nums; color: var(--texte-2); white-space: nowrap; }
nav button[aria-pressed="true"] .val { color: var(--surface); }
nav button.vide { opacity: .55; }
main { background: var(--surface); border: 1px solid var(--bord); border-radius: 10px; padding: 16px 20px; min-width: 0; }
h2 { font-size: 18px; margin: 0; }
.sens { color: var(--texte-2); font-size: 13px; margin-left: 6px; font-weight: 400; }
.explication { color: var(--texte-2); margin: 4px 0 10px; }
.verdicts { display: grid; gap: 6px; margin-bottom: 10px; }
.verdict { border: 1px solid var(--bord); border-radius: 8px; padding: 8px 10px; }
.verdict b.mieux { color: var(--bien); } .verdict b.moins { color: var(--mal); }
.legende { display: flex; gap: 16px; flex-wrap: wrap; color: var(--texte-2); font-size: 13px; margin: 4px 0; }
.legende i { display: inline-block; width: 18px; height: 0; border-top: 2px solid; vertical-align: middle; margin-right: 6px; }
.legende i.pointille { border-top-style: dashed; }
.graphe { position: relative; }
svg { display: block; width: 100%; outline: none; }
svg:focus-visible { box-shadow: 0 0 0 2px var(--texte-2); border-radius: 6px; }
svg text { font: 12px system-ui, -apple-system, "Segoe UI", sans-serif; fill: var(--texte-2); }
svg .chiffres { font-variant-numeric: tabular-nums; }
.bulle { position: absolute; pointer-events: none; background: var(--surface); color: var(--texte);
         border: 1px solid var(--bord); border-radius: 8px; padding: 8px 10px; box-shadow: 0 4px 16px rgba(0,0,0,.12);
         max-width: 320px; font-size: 13px; }
.bulle .valeur { font-size: 16px; font-weight: 700; }
.bulle .serie i { display: inline-block; width: 14px; border-top: 2px solid; vertical-align: middle; margin-right: 6px; }
.bulle .petit { color: var(--texte-2); }
.versions { color: var(--texte-2); font-size: 13px; margin: 10px 0 0; padding-left: 18px; }
details { margin-top: 12px; }
summary { cursor: pointer; color: var(--texte-2); }
table { border-collapse: collapse; margin-top: 8px; font-size: 13px; }
th, td { text-align: left; padding: 4px 12px 4px 0; border-bottom: 1px solid var(--grille); }
td.nb { text-align: right; font-variant-numeric: tabular-nums; }
.rien { color: var(--texte-2); padding: 40px 0; text-align: center; }
</style>
</head>
<body>
<header>
  <h1>Progrès du robot, essai après essai</h1>
  <p class="sous-titre" id="maj"></p>
  <div id="nouveau"></div>
</header>
<div class="filtres">
  <span>Essais :</span>
  <div class="segment" id="types">
    <button data-t="tous">Tous</button><button data-t="matchs">Matchs</button><button data-t="cibles">Cibles</button>
  </div>
</div>
<div class="corps">
  <nav id="indicateurs" aria-label="Caractéristiques"></nav>
  <main>
    <h2><span id="titre"></span><span class="sens" id="sens"></span></h2>
    <p class="explication" id="explication"></p>
    <div class="verdicts" id="verdicts"></div>
    <div class="legende" id="legende"></div>
    <div class="graphe" id="graphe">
      <svg id="svg" tabindex="0" role="img"></svg>
      <div class="bulle" id="bulle" hidden></div>
    </div>
    <ul class="versions" id="versions"></ul>
    <details id="details"><summary>Voir les valeurs</summary><table id="table"></table></details>
  </main>
</div>
<script type="application/json" id="donnees">/*DONNEES*/</script>
<script>
"use strict";
const D = JSON.parse(document.getElementById("donnees").textContent);
const IND = Object.fromEntries(D.indicateurs.map(i => [i.cle, i]));
const NOMS = { matchs: "Matchs", cibles: "Cibles" };
const etat = { i: "depassees_pct", t: "tous", survol: null };
const NS = "http://www.w3.org/2000/svg";

function lireAdresse() {
  const p = new URLSearchParams(location.hash.slice(1));
  if (IND[p.get("i")]) etat.i = p.get("i");
  if (["tous", "matchs", "cibles"].includes(p.get("t"))) etat.t = p.get("t");
}
function ecrireAdresse() {
  const h = "#i=" + etat.i + "&t=" + etat.t;
  try { history.replaceState(null, "", h); } catch (e) { location.hash = h; }
}
function nombre(v, d) {
  return v == null ? "–" : v.toLocaleString("fr-FR", { minimumFractionDigits: 0, maximumFractionDigits: d });
}
function valeur(ind, v) {
  if (v == null) return "–";
  return nombre(v, ind.decimales) + (ind.unite ? " " + ind.unite : "");
}
function ecart(ind, v) {
  if (v == null) return "";
  return (v > 0 ? "+" : v < 0 ? "−" : "") + valeur(ind, Math.abs(v));
}
function dateCourte(e) {
  const m = /^(\d{4})-(\d{2})-(\d{2})[ T]?(\d{2}:\d{2})?/.exec(e.date || "");
  if (!m) return e.date || "?";
  return (e.approx ? "~" : "") + m[3] + "/" + m[2] + (m[4] ? " " + m[4] : "");
}
function jour(e) { return (e.date || "").slice(0, 10); }
function versionTexte(v) {
  const x = D.versions[v - 1];
  return "V" + v + " : " + (x.version || "version ?") + " · calibration " + (x.calibration || "?");
}
function el(nom, attrs, parent, texte) {
  const n = document.createElementNS(NS, nom);
  for (const k in attrs) n.setAttribute(k, attrs[k]);
  if (texte != null) n.textContent = texte;
  if (parent) parent.appendChild(n);
  return n;
}
function html(nom, parent, texte, cls) {
  const n = document.createElement(nom);
  if (cls) n.className = cls;
  if (texte != null) n.textContent = texte;
  if (parent) parent.appendChild(n);
  return n;
}
function filtres() { return D.essais.filter(e => etat.t === "tous" || e.famille === etat.t); }

function enTete() {
  const n = D.essais.length;
  const g = D.genere.slice(8, 10) + "/" + D.genere.slice(5, 7) + " à " + D.genere.slice(11, 19);
  document.getElementById("maj").textContent = n + " essai" + (n > 1 ? "s" : "") + " réel" + (n > 1 ? "s" : "") +
    ", un point par essai dans l'ordre des dates. Mise à jour le " + g +
    " ; la page se recharge seule toutes les " + D.recharge_s + " s.";
  const boite = document.getElementById("nouveau");
  boite.textContent = "";
  const dernier = D.essais[n - 1];
  if (dernier && !dernier.approx) {
    const t = Date.parse(dernier.date.replace(" ", "T")), g2 = Date.parse(D.genere.replace(" ", "T"));
    if (g2 - t < 30 * 60 * 1000) html("span", boite, "Nouvel essai : " + dateCourte(dernier) + ", " + dernier.type, "nouveau");
  }
}

function boutons() {
  const nav = document.getElementById("indicateurs");
  nav.textContent = "";
  const ess = filtres();
  let groupe = null;
  for (const ind of D.indicateurs) {
    if (ind.groupe !== groupe) { groupe = ind.groupe; html("h3", nav, groupe); }
    const b = html("button", nav);
    b.setAttribute("aria-pressed", ind.cle === etat.i ? "true" : "false");
    html("span", b, ind.court.charAt(0).toUpperCase() + ind.court.slice(1));
    const avec = ess.filter(e => e.valeurs[ind.cle] != null);
    html("span", b, avec.length ? valeur(ind, avec[avec.length - 1].valeurs[ind.cle]) : "–", "val");
    if (!avec.length) b.classList.add("vide");
    b.title = ind.titre + (avec.length ? " : dernier essai " + dateCourte(avec[avec.length - 1]) : " : pas de mesure");
    b.onclick = () => { etat.i = ind.cle; ecrireAdresse(); tout(); };
  }
  for (const b of document.querySelectorAll("#types button")) {
    b.setAttribute("aria-pressed", b.dataset.t === etat.t ? "true" : "false");
    b.onclick = () => { etat.t = b.dataset.t; ecrireAdresse(); tout(); };
  }
}

function verdicts(ind) {
  const boite = document.getElementById("verdicts");
  boite.textContent = "";
  const familles = etat.t === "tous" ? ["matchs", "cibles"] : [etat.t];
  for (const fam of familles) {
    const gs = D.groupes.filter(g => g.famille === fam);
    if (!gs.length) continue;
    const g = gs[gs.length - 1], v = g.valeurs[ind.cle];
    const d = html("div", boite, null, "verdict");
    html("span", d, NOMS[fam] + ", dernière version V" + g.v + " (" + g.essais + " essai" + (g.essais > 1 ? "s" : "") + ") : ");
    html("b", d, valeur(ind, v ? v[0] : null));
    if (v && v[1] != null) html("span", d, " ± " + valeur(ind, v[1]));
    if (g.precedente == null) { html("span", d, ". Pas de version précédente à comparer."); continue; }
    const c = g.comparaison[ind.cle], p = gs[gs.length - 2].valeurs[ind.cle];
    html("span", d, ". Comparée à V" + g.precedente + " (" + valeur(ind, p ? p[0] : null) + ") : ");
    if (!c || c[0] == null) { html("span", d, "pas de mesure."); continue; }
    const texte = c[2];
    const signe = texte === "mieux" ? "✓ " : texte === "moins bien" ? "✗ " : "";
    const b = html("b", d, signe + texte, texte === "mieux" ? "mieux" : texte === "moins bien" ? "moins" : "");
    html("span", d, ", écart " + ecart(ind, c[0]) + (c[1] != null ? " ± " + valeur(ind, c[1]) : "") + ".");
  }
  if (!boite.childNodes.length) html("div", boite, "Pas encore d'essai de ce type.", "verdict");
}

function graduations(lo, hi) {
  if (lo === hi) { lo -= Math.abs(lo) * 0.1 || 1; hi += Math.abs(hi) * 0.1 || 1; }
  const brut = (hi - lo) / 5, p = Math.pow(10, Math.floor(Math.log10(brut))), f = brut / p;
  const pas = (f <= 1 ? 1 : f <= 2 ? 2 : f <= 2.5 ? 2.5 : f <= 5 ? 5 : 10) * p;
  const t = [];
  for (let v = Math.floor(lo / pas) * pas; v <= hi + pas * 0.5; v += pas) t.push(+v.toFixed(10));
  if (t[t.length - 1] < hi) t.push(+(t[t.length - 1] + pas).toFixed(10));
  return t;
}

function graphe(ind) {
  const svg = document.getElementById("svg"), bulle = document.getElementById("bulle");
  svg.textContent = ""; bulle.hidden = true;
  const pts = filtres().filter(e => e.valeurs[ind.cle] != null);
  const W = Math.max(document.getElementById("graphe").clientWidth, 320), H = 380;
  svg.setAttribute("viewBox", "0 0 " + W + " " + H); svg.setAttribute("height", H);
  svg.setAttribute("aria-label", ind.titre + " : " + pts.length + " essais. Les valeurs sont dans le tableau sous la courbe.");
  if (!pts.length) {
    el("text", { x: W / 2, y: H / 2, "text-anchor": "middle" }, svg, "Pas de mesure de cette caractéristique dans ces essais.");
    return;
  }
  const m = { g: 56, d: 110, h: 30, b: 46 };
  const L = W - m.g - m.d, n = pts.length, w = L / n;
  const X = i => m.g + (i + 0.5) * w;
  // Valeur de chaque version (± 2 incertitudes) sur ses essais.
  const familles = etat.t === "tous" ? ["matchs", "cibles"] : [etat.t];
  const moyennes = [];
  for (const g of D.groupes) {
    if (!familles.includes(g.famille)) continue;
    const v = g.valeurs[ind.cle];
    if (!v || v[0] == null) continue;
    const idx = pts.map((e, i) => (e.famille === g.famille && e.v === g.v) ? i : -1).filter(i => i >= 0);
    if (!idx.length) continue;
    moyennes.push({ g, v: v[0], inc: v[1], i0: idx[0], i1: idx[idx.length - 1] });
  }
  let vals = pts.map(e => e.valeurs[ind.cle]);
  for (const mo of moyennes) { vals.push(mo.v); if (mo.inc != null) { vals.push(mo.v - 2 * mo.inc, mo.v + 2 * mo.inc); } }
  if (ind.objectif != null) vals.push(ind.objectif);
  let lo = Math.min(...vals), hi = Math.max(...vals);
  const positif = lo >= 0;
  if (positif && lo < 0.6 * hi) lo = 0;
  // Pas de loupe sur le bruit : l'axe couvre au moins 20 % de la valeur.
  const etendueMin = 0.2 * Math.max(Math.abs(lo), Math.abs(hi));
  if (hi - lo < etendueMin) { const c = (lo + hi) / 2; lo = c - etendueMin / 2; hi = c + etendueMin / 2; }
  if (positif && lo < 0) { hi -= lo; lo = 0; }
  if (ind.unite === "%" && hi > 90) hi = 100;
  const t = graduations(lo, hi), y0 = t[0], y1 = t[t.length - 1];
  const Y = v => m.h + (H - m.h - m.b) * (1 - (v - y0) / (y1 - y0));

  // Bandes des versions, numérotées.
  let debut = 0, bande = 0;
  for (let i = 1; i <= n; i++) {
    if (i < n && pts[i].v === pts[debut].v) continue;
    const xa = m.g + debut * w, xb = m.g + i * w, v = pts[debut].v;
    if (bande++ % 2 === 1) el("rect", { x: xa, y: m.h, width: xb - xa, height: H - m.h - m.b, fill: "var(--bande)" }, svg);
    if (xb - xa >= 24) el("text", { x: (xa + xb) / 2, y: m.h - 10, "text-anchor": "middle" }, svg, "V" + v);
    debut = i;
  }
  // Grille et graduations.
  for (const v of t) {
    el("line", { x1: m.g, x2: m.g + L, y1: Y(v), y2: Y(v), stroke: v === y0 ? "var(--axe)" : "var(--grille)", "stroke-width": 1 }, svg);
    el("text", { x: m.g - 8, y: Y(v) + 4, "text-anchor": "end", class: "chiffres" }, svg, nombre(v, 3));
  }
  if (ind.unite) el("text", { x: m.g - 8, y: m.h - 10, "text-anchor": "end" }, svg, ind.unite);
  // Jours sous l'axe, séparés par un trait.
  let jourPrec = null, xDernier = -1e9;
  pts.forEach((e, i) => {
    if (jour(e) === jourPrec) return;
    jourPrec = jour(e);
    if (i > 0) el("line", { x1: m.g + i * w, x2: m.g + i * w, y1: m.h, y2: H - m.b + 6, stroke: "var(--axe)", "stroke-dasharray": "2 3" }, svg);
    if (X(i) - xDernier < 44) return;
    xDernier = X(i);
    el("text", { x: X(i), y: H - m.b + 20, "text-anchor": "middle", class: "chiffres" }, svg, dateCourte(e).replace("~", "").slice(0, 5));
  });
  el("text", { x: m.g + L / 2, y: H - 6, "text-anchor": "middle" }, svg, "essais, dans l'ordre des dates");
  // Objectif.
  if (ind.objectif != null) {
    el("line", { x1: m.g, x2: m.g + L, y1: Y(ind.objectif), y2: Y(ind.objectif), stroke: "var(--texte-2)", "stroke-width": 1, "stroke-dasharray": "6 4" }, svg);
    el("text", { x: m.g + L + 6, y: Y(ind.objectif) + 4 }, svg, "objectif " + valeur(ind, ind.objectif));
  }
  // Valeur de chaque version ± 2 incertitudes.
  for (const mo of moyennes) {
    const xa = m.g + mo.i0 * w + 2, xb = m.g + (mo.i1 + 1) * w - 2, coul = "var(--" + mo.g.famille + ")";
    if (mo.inc != null) el("rect", { x: xa, y: Y(mo.v + 2 * mo.inc), width: Math.max(xb - xa, 2),
      height: Math.max(Y(mo.v - 2 * mo.inc) - Y(mo.v + 2 * mo.inc), 1), fill: coul, "fill-opacity": 0.12 }, svg);
    el("line", { x1: xa, x2: xb, y1: Y(mo.v), y2: Y(mo.v), stroke: coul, "stroke-width": 1.5, "stroke-dasharray": "5 3" }, svg);
  }
  // Courbes et points.
  const derniers = [];
  for (const fam of familles) {
    const idx = pts.map((e, i) => e.famille === fam ? i : -1).filter(i => i >= 0);
    if (!idx.length) continue;
    const coul = "var(--" + fam + ")";
    if (idx.length > 1) el("path", { d: idx.map((i, k) => (k ? "L" : "M") + X(i) + " " + Y(pts[i].valeurs[ind.cle])).join(" "),
      fill: "none", stroke: coul, "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" }, svg);
    for (const i of idx) {
      const dernier = i === idx[idx.length - 1];
      el("circle", { cx: X(i), cy: Y(pts[i].valeurs[ind.cle]), r: dernier ? 5.5 : 4, fill: coul, stroke: "var(--surface)", "stroke-width": 2 }, svg);
    }
    derniers.push({ fam, i: idx[idx.length - 1] });
  }
  // Étiquettes directes : nom de la série et dernière valeur, à droite.
  derniers.sort((a, b) => Y(pts[a.i].valeurs[ind.cle]) - Y(pts[b.i].valeurs[ind.cle]));
  let yPrec = -1e9;
  for (const d of derniers) {
    let y = Math.max(Y(pts[d.i].valeurs[ind.cle]) + 4, yPrec + 30);
    yPrec = y;
    el("text", { x: m.g + L + 8, y: y - 7, style: "fill: var(--texte); font-weight: 600" }, svg, NOMS[d.fam]);
    el("text", { x: m.g + L + 8, y: y + 8, class: "chiffres" }, svg, valeur(ind, pts[d.i].valeurs[ind.cle]));
  }
  // Survol : trait vertical sur l'essai le plus proche, bulle avec le détail.
  const trait = el("line", { y1: m.h, y2: H - m.b, stroke: "var(--texte-2)", "stroke-width": 1, visibility: "hidden" }, svg);
  const anneau = el("circle", { r: 8, fill: "none", stroke: "var(--texte)", "stroke-width": 2, visibility: "hidden" }, svg);
  const zone = el("rect", { x: m.g, y: m.h, width: L, height: H - m.h - m.b, fill: "transparent" }, svg);
  function montrer(i) {
    etat.survol = i;
    if (i == null) { trait.setAttribute("visibility", "hidden"); anneau.setAttribute("visibility", "hidden"); bulle.hidden = true; return; }
    const e = pts[i], x = X(i), y = Y(e.valeurs[ind.cle]);
    trait.setAttribute("x1", x); trait.setAttribute("x2", x); trait.setAttribute("visibility", "visible");
    anneau.setAttribute("cx", x); anneau.setAttribute("cy", y); anneau.setAttribute("visibility", "visible");
    bulle.textContent = "";
    html("div", bulle, valeur(ind, e.valeurs[ind.cle]), "valeur");
    const s = html("div", bulle, null, "serie");
    const k = html("i", s); k.style.borderColor = "var(--" + e.famille + ")";
    html("span", s, e.type + " · " + dateCourte(e));
    html("div", bulle, versionTexte(e.v), "petit");
    if (e.valeurs.vmax_reglee != null) html("div", bulle, "vitesse max réglée " + valeur(IND.vmax_reglee, e.valeurs.vmax_reglee), "petit");
    if (e.remarque) html("div", bulle, e.remarque.length > 160 ? e.remarque.slice(0, 157) + "…" : e.remarque, "petit");
    html("div", bulle, e.dossier || "", "petit");
    bulle.hidden = false;
    const larg = document.getElementById("graphe").clientWidth, echelle = larg / W;
    let bx = x * echelle + 14;
    if (bx + bulle.offsetWidth > larg) bx = x * echelle - bulle.offsetWidth - 14;
    bulle.style.left = Math.max(0, bx) + "px";
    bulle.style.top = Math.max(0, y * echelle - bulle.offsetHeight / 2) + "px";
  }
  zone.addEventListener("pointermove", ev => {
    const r = svg.getBoundingClientRect(), px = (ev.clientX - r.left) * W / r.width;
    montrer(Math.min(n - 1, Math.max(0, Math.floor((px - m.g) / w))));
  });
  zone.addEventListener("pointerleave", () => montrer(null));
  svg.onkeydown = ev => {
    if (ev.key !== "ArrowLeft" && ev.key !== "ArrowRight") return;
    ev.preventDefault();
    const i = etat.survol == null ? n - 1 : etat.survol + (ev.key === "ArrowRight" ? 1 : -1);
    montrer(Math.min(n - 1, Math.max(0, i)));
  };
  svg.onblur = () => montrer(null);
}

function legende(ind) {
  const boite = document.getElementById("legende");
  boite.textContent = "";
  const pts = filtres().filter(e => e.valeurs[ind.cle] != null);
  for (const fam of ["matchs", "cibles"]) {
    if (!pts.some(e => e.famille === fam)) continue;
    const s = html("span", boite); const k = html("i", s); k.style.borderColor = "var(--" + fam + ")";
    html("span", s, NOMS[fam]);
  }
  const s = html("span", boite); const k = html("i", s, null, "pointille"); k.style.borderColor = "var(--texte-2)";
  html("span", s, "valeur de la version, bande = ± 2 incertitudes");
}

function listeVersions(ind) {
  const ul = document.getElementById("versions");
  ul.textContent = "";
  const vus = new Set(filtres().filter(e => e.valeurs[ind.cle] != null).map(e => e.v));
  for (const x of D.versions) if (vus.has(x.v)) html("li", ul, versionTexte(x.v));
}

function tableau(ind) {
  const table = document.getElementById("table");
  table.textContent = "";
  const tr = html("tr", html("thead", table));
  for (const t of ["Date", "Essai", "Version", ind.court]) html("th", tr, t);
  const corps = html("tbody", table);
  for (const e of filtres()) {
    if (e.valeurs[ind.cle] == null) continue;
    const r = html("tr", corps);
    html("td", r, dateCourte(e)); html("td", r, e.type); html("td", r, "V" + e.v);
    html("td", r, valeur(ind, e.valeurs[ind.cle]), "nb");
  }
}

function tout() {
  const ind = IND[etat.i];
  enTete(); boutons();
  document.getElementById("titre").textContent = ind.titre.charAt(0).toUpperCase() + ind.titre.slice(1);
  document.getElementById("sens").textContent = ind.sens > 0 ? "plus haut = mieux" : ind.sens < 0 ? "plus bas = mieux" : "";
  document.getElementById("explication").textContent = ind.explication;
  verdicts(ind); legende(ind); graphe(ind); listeVersions(ind); tableau(ind);
}

lireAdresse();
tout();
let attente;
window.addEventListener("hashchange", () => { lireAdresse(); tout(); });
window.addEventListener("resize", () => { clearTimeout(attente); attente = setTimeout(() => graphe(IND[etat.i]), 150); });
setTimeout(() => location.reload(), D.recharge_s * 1000);
</script>
</body>
</html>
'''
