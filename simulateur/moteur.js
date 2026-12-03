/* Moteur du simulateur en ligne : traduction en JavaScript du dossier jeu/ (Python).
   Même table, mêmes hitbox, même planification, même stratégie, même garde.
   Vérifié contre le Python par simulateur/verifier.py. Repère et unités : mm, degrés. */
(function (racine) {
'use strict';
const rad = a => a * Math.PI / 180, deg = a => a * 180 / Math.PI;
const mod = (a, n) => ((a % n) + n) % n;
const ecartCap = (a, b) => mod(a - b + 180, 360) - 180;
const hyp = Math.hypot;
function arrondi(x) { const f = Math.floor(x), d = x - f; return d > 0.5 || (d === 0.5 && f % 2 !== 0) ? f + 1 : f; }

/* ------------------------------------------------ géométrie (jeu/geometrie.py) */
function versTable(p, dx, dy) {
  const c = Math.cos(rad(p[2])), s = Math.sin(rad(p[2]));
  return [p[0] + c * dx - s * dy, p[1] + s * dx + c * dy];
}
function versRobot(p, x, y) {
  const c = Math.cos(rad(p[2])), s = Math.sin(rad(p[2])), dx = x - p[0], dy = y - p[1];
  return [c * dx + s * dy, -s * dx + c * dy];
}
const rect = (cx, cy, long, larg, cap = 0) => ({ cx, cy, long, larg, cap });
const gonfle = (r, m) => rect(r.cx, r.cy, r.long + 2 * m, r.larg + 2 * m, r.cap);
function place(r, pose) { const [x, y] = versTable(pose, r.cx, r.cy); return rect(x, y, r.long, r.larg, pose[2] + r.cap); }
function coins(r) {
  const c = Math.cos(rad(r.cap)), s = Math.sin(rad(r.cap)), a = r.long / 2, b = r.larg / 2;
  return [[a, b], [-a, b], [-a, -b], [a, -b]].map(([u, v]) => [r.cx + c * u - s * v, r.cy + s * u + c * v]);
}
const rayon = r => hyp(r.long, r.larg) / 2;
const cle = r => [r.cx.toFixed(1), r.cy.toFixed(1), Math.round(r.long), Math.round(r.larg), mod(r.cap, 180).toFixed(1)].join('|');
/* Écarts des ombres sur les 4 axes : > 0 = recouvrement. Renvoie le plus petit recouvrement. */
function recouvrement(a, b) {
  const ca = Math.cos(rad(a.cap)), sa = Math.sin(rad(a.cap)), cb = Math.cos(rad(b.cap)), sb = Math.sin(rad(b.cap));
  const dx = b.cx - a.cx, dy = b.cy - a.cy, la = a.long / 2, lb = a.larg / 2, oa = b.long / 2, ob = b.larg / 2;
  const cr = Math.abs(ca * cb + sa * sb), sr = Math.abs(ca * sb - sa * cb);
  return Math.min(la + oa * cr + ob * sr - Math.abs(dx * ca + dy * sa), lb + oa * sr + ob * cr - Math.abs(dy * ca - dx * sa),
    oa + la * cr + lb * sr - Math.abs(dx * cb + dy * sb), ob + la * sr + lb * cr - Math.abs(dy * cb - dx * sb));
}
const chevauchent = (a, b, tol = 0.5) => recouvrement(a, b) > tol;
const distanceRects = (a, b) => Math.max(0, -recouvrement(a, b));
/* Vraie distance entre deux rectangles (coin à côté compris). */
function distanceVraie(a, b) {
  if (recouvrement(a, b) > 0) return 0;
  const A = coins(a), B = coins(b); let d = Infinity;
  for (const [P, Q] of [[A, B], [B, A]]) for (const p of P) for (let i = 0; i < 4; i++) d = Math.min(d, distSegment(p[0], p[1], Q[i], Q[(i + 1) % 4]));
  return d;
}
function distSegment(x, y, p0, p1) {
  const dx = p1[0] - p0[0], dy = p1[1] - p0[1], n = dx * dx + dy * dy;
  const k = n < 1e-9 ? 0 : Math.max(0, Math.min(1, ((x - p0[0]) * dx + (y - p0[1]) * dy) / n));
  return hyp(x - (p0[0] + k * dx), y - (p0[1] + k * dy));
}
function dansBoite(r, x0, y0, x1, y1) {
  return coins(r).every(([x, y]) => x >= x0 - 1e-6 && x <= x1 + 1e-6 && y >= y0 - 1e-6 && y <= y1 + 1e-6);
}

/* ------------------------------------------------ table (jeu/table2027.py) */
const TX = 3000, TY = 2000, PL = 320, PW = 110;
const CARRIERES = {
  bord_bas_750: [750, 55, 0], bord_bas_1250: [1250, 55, 0], bord_bas_1750: [1750, 55, 0], bord_bas_2250: [2250, 55, 0],
  bord_haut_750: [750, 1945, 0], bord_haut_1250: [1250, 1945, 0], bord_haut_1750: [1750, 1945, 0], bord_haut_2250: [2250, 1945, 0],
  centre_bas: [1500, 500, 90], centre_haut: [1500, 1500, 90] };
const MURS = { B1: [250, 400, 0], B2: [250, 1600, 0], D1: [679, 571, 45], D2: [679, 1429, 135], P: [850, 1000, 90] };
const TOURS = { T1: [500, 400], T2: [500, 1600], T3: [850, 750], T4: [850, 1250] };
const carte = (o, f) => Object.fromEntries(Object.entries(o).map(([k, v]) => [k, f(v)]));
const murs = c => carte(MURS, ([x, y, a]) => c === 'jaune' ? rect(x, y, 400, 200, a) : rect(TX - x, y, 400, 200, mod(180 - a, 360)));
const tours = c => carte(TOURS, ([x, y]) => [c === 'jaune' ? x : TX - x, y]);
/* Où poser la pierre d'une tour : décalée de quelques cm du centre de la zone (Ø 200), pour laisser
   2 cm entre la tour et le mur en diagonale voisin (au centre il n'en reste que 1). */
const DECAL_TOURS = { T1: [-15, -30], T2: [-15, 0], T3: [40, -10], T4: [30, 30] };
const posesTours = c => Object.fromEntries(Object.entries(TOURS).map(([n, [x, y]]) => [n, [c === 'jaune' ? x + DECAL_TOURS[n][0] : TX - x - DECAL_TOURS[n][0], y + DECAL_TOURS[n][1]]]));
const salle = c => c === 'jaune' ? [0, 750, 500, 1250] : [2500, 750, 3000, 1250];
const depart = c => [c === 'jaune' ? 250 : 2750, 1000, c === 'jaune' ? 0 : 180];

/* ------------------------------------------------ monde (jeu/monde.py, config/jeu.json) */
const CONFIG = { robot: [230, 340], adversaire: [300, 300],
  marges: { planification: 30, adversaire: 40, arret_adversaire: 30, approche: 100, approche_face: 200 } };
const EMPL = {
  avant: { x: 185, y: 0, cap: 90, n: 3, deg: [-1, 0] }, gauche_avant: { x: 170, y: 225, cap: 0, n: 3, deg: [0, -1] },
  gauche_arriere: { x: -170, y: 225, cap: 0, n: 3, deg: [0, -1] }, droite_avant: { x: 170, y: -225, cap: 0, n: 3, deg: [0, 1] },
  droite_arriere: { x: -170, y: -225, cap: 0, n: 3, deg: [0, 1] }, arriere: { x: -185, y: 0, cap: 90, n: 1, deg: [1, 0] } };
const rectPierre = p => rect(p.x, p.y, p.debout ? PW : PL, PW, p.cap);

class Monde {
  constructor(couleur) { this.couleur = couleur; this.adversaire = null; this.marges = CONFIG.marges; this.corps = rect(0, 0, ...CONFIG.robot); this.remettre(); }
  remettre() {
    this.pierres = [];
    for (const [nom, [x, y, cap]] of Object.entries(CARRIERES)) for (let n = 0; n < 3; n++)
      this.pierres.push({ id: this.pierres.length, x, y, cap, niveau: n, debout: false, etat: 'carriere', carriere: nom, empl: null, rel: null });
  }
  signature() {
    return this.couleur + this.pierres.map(p => p.etat === 'portee' ? `p${p.empl}${p.debout ? 1 : 0}${Math.round(p.rel[1])}`
      : p.etat === 'ailleurs' ? 'a' : `${p.etat[0]}${Math.round(p.x)},${Math.round(p.y)},${Math.round(p.cap)},${p.debout ? 1 : 0}`).join(';');
  }
  copie() { const m = Object.create(Monde.prototype); Object.assign(m, this); m.pierres = this.pierres.map(p => ({ ...p })); return m; }
  carriere(nom) { return this.pierres.filter(p => p.carriere === nom && p.etat === 'carriere').sort((a, b) => a.niveau - b.niveau); }
  portees(e) { return this.pierres.filter(p => p.etat === 'portee' && (e === undefined || p.empl === e)); }
  vide(e) { return this.portees(e).length === 0; }
  empreinteRobot() {
    const parts = [this.corps], vu = new Set();
    for (const p of this.portees()) {
      const r = rect(p.rel[0], p.rel[1], p.debout ? PW : PL, PW, p.rel[2]), k = cle(r);
      if (!vu.has(k)) { vu.add(k); parts.push(r); }
    }
    return parts;
  }
  empreinte(pose) { return this.empreinteRobot().map(r => place(r, pose)); }
  obstacles(exclure = []) {
    const ex = new Set(exclure), g = new Map();
    for (const p of this.pierres) {
      if (p.etat === 'portee' || p.etat === 'ailleurs' || ex.has(p.id)) continue;
      const r = rectPierre(p), k = cle(r);
      if (!g.has(k)) g.set(k, { r, ids: [] });
      g.get(k).ids.push(p.id);
    }
    return [...g.values()];
  }
  collisions(pose, marge = 0, exclure = [], margeAdv = null, bords = true) {
    const parts = this.empreinte(pose), t = [];
    for (const o of this.obstacles(exclure)) { const r = marge ? gonfle(o.r, marge) : o.r; if (parts.some(p => chevauchent(p, r))) t.push(o.ids.join()); }
    if (this.adversaire && margeAdv !== null) { const a = gonfle(this.adversaire, margeAdv); if (parts.some(p => chevauchent(p, a))) t.push('adversaire'); }
    if (bords && !parts.every(p => dansBoite(p, 0, 0, TX, TY))) t.push('bord');
    return t;
  }
  /* Le corps du robot (sans ce qu'il porte), tout le long de la ligne droite p0 -> p1 (même cap), reste-t-il
     à plus de `marge` des pierres de la table ? */
  corpsLibre(p0, p1, marge, exclure = []) {
    const obs = this.obstacles(exclure).map(o => gonfle(o.r, marge)), n = Math.max(1, Math.ceil(hyp(p1[0] - p0[0], p1[1] - p0[1]) / 10));
    for (let i = 0; i <= n; i++) {
      const k = i / n, c = place(this.corps, [p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]), p0[2]]);
      if (obs.some(o => chevauchent(c, o))) return false;
    }
    return true;
  }
  suivre(pose) { for (const p of this.portees()) { [p.x, p.y] = versTable(pose, p.rel[0], p.rel[1]); p.cap = pose[2] + p.rel[2]; } }
  prendre(e, ids, pose) {
    for (const i of ids) { const p = this.pierres[i]; p.etat = 'portee'; p.empl = e; p.carriere = null; p.rel = [EMPL[e].x, EMPL[e].y, EMPL[e].cap]; p.debout = false; }
    this.suivre(pose);
  }
  poser(e, pose, ids) {
    this.suivre(pose);
    const l = this.portees(e).filter(p => !ids || ids.includes(p.id));
    for (const p of l) { p.etat = 'posee'; p.empl = null; p.rel = null; }
    return l.map(p => p.id);
  }
  basculer(e) {
    this.portees(e).sort((a, b) => a.niveau - b.niveau).forEach((p, k) => { p.debout = true; p.rel = [EMPL[e].x, EMPL[e].y + (k - 1) * PW, 0]; p.niveau = 0; });
  }
  peutBasculer() { return this.vide('gauche_avant') && this.vide('droite_avant'); }
  score(pose) {
    const M = murs(this.couleur), Tt = tours(this.couleur), zones = {}, posees = this.pierres.filter(p => p.etat === 'posee');
    for (const p of posees) {
      // Une pierre compte pour la zone où se trouve son centre ; à défaut, pour la zone la plus proche qu'elle touche.
      const r = rectPierre(p), t = [];
      for (const [n, z] of Object.entries(M)) if (chevauchent(r, z, 0)) {
        const [u, v] = versRobot([z.cx, z.cy, z.cap], r.cx, r.cy);
        t.push([Math.abs(u) <= z.long / 2 && Math.abs(v) <= z.larg / 2 ? 0 : 1, hyp(z.cx - r.cx, z.cy - r.cy), n]);
      }
      for (const [n, [x, y]] of Object.entries(Tt)) {
        const [u, v] = versRobot([r.cx, r.cy, r.cap], x, y), d = hyp(x - r.cx, y - r.cy);
        if (hyp(Math.max(0, Math.abs(u) - r.long / 2), Math.max(0, Math.abs(v) - r.larg / 2)) < 100) t.push([d <= 100 ? 0 : 1, d, n]);
      }
      if (t.length) { t.sort((a, b) => a[0] - b[0] || a[1] - b[1]); (zones[t[0][2]] = zones[t[0][2]] || []).push(p); }
    }
    let pts = 0, porte = null; const detail = {}, zonesDe = new Map();
    for (const [n, l] of Object.entries(zones)) {
      for (const p of l) zonesDe.set(p.id, n);
      const couchees = l.filter(p => !p.debout).length, debout = l.length - couchees;
      let bonus = (n in M ? couchees >= 3 : debout > 0) ? 5 : 0;
      // Porte : 2 pierres debout et 1 couchée dessus, dans une zone de mur. Une seule par château.
      if (n in M && !porte && debout >= 2 && couchees >= 1) { bonus += 20; porte = n; }
      detail[n] = l.length + bonus; pts += l.length + bonus;
    }
    let retour = 0;
    if (pose) {
      const [x0, y0, x1, y1] = salle(this.couleur), c = place(this.corps, pose);
      if (dansBoite(c, x0, y0, x1, y1)) retour = 10;
      else if (chevauchent(c, rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0), 0)) retour = 5;
    }
    return { total: pts + retour, construction: pts, retour, zones: detail, occupees: new Set(Object.keys(zones)), porte, zonesDe };
  }
}

/* ------------------------------------------------ chemins (jeu/planificateur.py) */
const RES = 20, NK = 48, PAS = 7.5, NX = 151, NY = 101, NXY = NX * NY, N3 = NXY * NK, PROT = 200, SURCOUT = 1.5, BORD = 150;
/* Les coûts de la recherche de chemin sont des multiples de 1/1024 mm : leurs sommes sont exactes,
   quel que soit l’ordre des additions. Deux chemins de même longueur ont alors exactement le même
   coût, et le choix entre eux ne dépend plus du dernier chiffre d’un calcul (le simulateur, le PC
   et le Pi trouvent le même chemin). */
const q10 = x => Math.floor(x * 1024 + 0.5) / 1024;
const DIAG = q10(RES * Math.SQRT2), CRAN = q10(PROT * (PAS * Math.PI / 180));
/* OpenCV colorie aussi les cases du contour : une demi-case de plus donne presque la même carte (verifier.py). */
const CONTOUR = 0.5 * RES;
/* Au-delà de cette longueur (mm par radian), étaler une rotation ne fait plus gagner de vitesse : 600² / 250. */
const ETALE = 1440;
class Tas {
  constructor() { this.a = []; }
  get length() { return this.a.length; }
  inf(x, y) { return x[0] !== y[0] ? x[0] < y[0] : x[1] !== y[1] ? x[1] < y[1] : x[2] < y[2]; }
  push(x) { const a = this.a; a.push(x); let i = a.length - 1; while (i) { const p = (i - 1) >> 1; if (!this.inf(a[i], a[p])) break; [a[i], a[p]] = [a[p], a[i]]; i = p; } }
  pop() {
    const a = this.a, r = a[0], d = a.pop();
    if (a.length) { a[0] = d; let i = 0; for (;;) { let m = i; const g = 2 * i + 1; if (g < a.length && this.inf(a[g], a[m])) m = g; if (g + 1 < a.length && this.inf(a[g + 1], a[m])) m = g + 1; if (m === i) break; [a[i], a[m]] = [a[m], a[i]]; i = m; } }
    return r;
  }
}
const meme = (a, b) => Math.abs(a - b) < 1e-9;
const interpoler = (p, q, k) => [p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1]), p[2] + k * ecartCap(q[2], p[2])];
const longueur = c => { let l = 0; for (let i = 1; i < c.length; i++) l += hyp(c[i][0] - c[i - 1][0], c[i][1] - c[i - 1][1]); return l; };

const MARGE_ROTATION = 15;                            // mm : écart aux pierres pour tourner sur place au départ d'un chemin
class Planificateur {
  constructor() { this.cache = new Map(); this.chemins = new Map(); this.zonesDe = null; this.info = {}; }
  lire(monde) { this.monde = monde; this.vus = new Map(); this.parts = monde.empreinteRobot(); }
  /* L'adversaire : là où il est et, s'il roule, là où il sera dans 0,5 s. */
  advs() { const m = this.monde; return !m.adversaire ? [] : m.advPrevu ? [m.adversaire, m.advPrevu] : [m.adversaire]; }
  listeObs(marge, exclure, margeAdv) {
    const k = marge + '/' + exclure.join() + '/' + margeAdv;
    let l = this.vus.get(k);
    if (!l) {
      l = this.monde.obstacles(exclure).map(o => gonfle(o.r, marge));
      if (margeAdv !== null) for (const a of this.advs()) l.push(gonfle(a, margeAdv));
      this.vus.set(k, l);
    }
    return l;
  }
  /* De combien le robot, avec ce qu'il porte, dépasse de la table en cette pose (mm ; 0 : il est dedans). */
  hors(pose) {
    let h = 0;
    for (const p of this.parts) {
      const r = place(p, pose), c = Math.abs(Math.cos(rad(r.cap))), s = Math.abs(Math.sin(rad(r.cap)));
      const ex = c * r.long / 2 + s * r.larg / 2, ey = s * r.long / 2 + c * r.larg / 2;
      h = Math.max(h, ex - r.cx, r.cx + ex - TX, ey - r.cy, r.cy + ey - TY);
    }
    return h;
  }
  /* Au départ d'un chemin, le robot peut dépasser de la table d'un rien : une pile qu'il porte longe le
     bord, ou sa position mesurée a bougé. Il a le droit de repartir, sans en sortir davantage (0,5 mm). */
  bordDepart(pose) { const h = this.hors(pose); return h > 1e-6 ? h + 0.5 : 0; }
  libre(pose, marge, exclure, margeAdv, bord = 1e-6) {
    const obs = this.listeObs(marge, exclure, margeAdv);
    for (const p of this.parts) {
      const r = place(p, pose), c = Math.abs(Math.cos(rad(r.cap))), s = Math.abs(Math.sin(rad(r.cap)));
      const ex = c * r.long / 2 + s * r.larg / 2, ey = s * r.long / 2 + c * r.larg / 2;
      if (r.cx - ex < -bord || r.cx + ex > TX + bord || r.cy - ey < -bord || r.cy + ey > TY + bord) return false;
      const ra = rayon(r);
      for (const o of obs) if (hyp(o.cx - r.cx, o.cy - r.cy) < ra + rayon(o) && chevauchent(r, o)) return false;
    }
    return true;
  }
  troncon(p0, p1, marge, exclure, margeAdv, tol) {
    const d = hyp(p1[0] - p0[0], p1[1] - p0[1]), n = Math.max(1, Math.ceil(d / 10), Math.ceil(Math.abs(ecartCap(p1[2], p0[2])) / 2));
    // Au départ d'un chemin (tol), le robot a le droit d'être plus près des pierres que la marge : il vient d'y
    // poser ou d'y prendre quelque chose. Mais s'il tourne sur place, ses coins balaient : 15 mm au moins.
    const sur = tol && d < 1 ? Math.max(tol[0], Math.min(marge, MARGE_ROTATION)) : null;
    for (let i = 0; i <= n; i++) {
      const pres = tol && i / n * d <= tol[2];
      if (!this.libre(interpoler(p0, p1, i / n), sur !== null ? sur : pres ? tol[0] : marge, exclure, pres ? tol[1] : margeAdv, pres && tol[3] ? tol[3] : 1e-6)) return false;
    }
    return true;
  }
  cartes(marge, exclure, margeAdv) {
    const obs = this.monde.obstacles(exclure).map(o => o.r), kp = this.parts.map(cle).join(';');
    const prendre = (type, k, faire) => {             // les 6 dernières cartes de chaque sorte
      let l = this.cache.get(type); if (!l) this.cache.set(type, l = []);
      const e = l.find(x => x.k === k);
      if (e) return e.v;
      const v = faire(); l.unshift({ k, v }); l.length = Math.min(l.length, 6); return v;
    };
    const kf = kp + '#' + obs.map(cle).sort().join(';') + '#' + marge;
    const fixe = prendre('fixe', kf, () => this.colorier(obs.map(r => gonfle(r, marge + 0.75 * RES)), true));
    const advs = this.advs();
    if (!advs.length || margeAdv === null) return fixe;
    const ka = kp + '#' + advs.map(cle).join(';') + '#' + margeAdv;
    const a = prendre('adv', ka, () => this.colorier(advs.map(r => gonfle(r, margeAdv + 0.75 * RES)), false));
    return prendre('tout', kf + '##' + ka, () => { const v = new Uint8Array(N3); for (let i = 0; i < N3; i++) v[i] = fixe[i] & a[i]; return v; });
  }
  /* 1 = le centre du robot peut être là (case, cap). Chaque ligne de la grille est remplie
     d'un coup : les 4 axes séparateurs donnent chacun un intervalle de x. */
  colorier(obs, bords) {
    const v = new Uint8Array(N3).fill(1);
    for (let k = 0; k < NK; k++) {
      const formes = this.parts.map(p => place(p, [0, 0, k * PAS])), base = k * NXY;
      for (const o of obs) for (const f of formes) {
        const cf = Math.cos(rad(f.cap)), sf = Math.sin(rad(f.cap)), co = Math.cos(rad(o.cap)), so = Math.sin(rad(o.cap));
        const cr = Math.abs(cf * co + sf * so), sr = Math.abs(cf * so - sf * co), la = f.long / 2, lb = f.larg / 2, oa = o.long / 2, ob = o.larg / 2;
        const axes = [[cf, sf, la + oa * cr + ob * sr], [-sf, cf, lb + oa * sr + ob * cr], [co, so, oa + la * cr + lb * sr], [-so, co, ob + la * sr + lb * cr]];
        const x0 = o.cx - f.cx, y0 = o.cy - f.cy, R = hyp(la, lb) + hyp(oa, ob) + CONTOUR;
        for (let i = Math.max(0, Math.ceil((y0 - R) / RES)); i <= Math.min(NY - 1, Math.floor((y0 + R) / RES)); i++) {
          let xa = -1e9, xb = 1e9;
          for (const [ax, ay, r0] of axes) {
            const r = r0 + CONTOUR, b = (i * RES - y0) * ay;
            if (Math.abs(ax) < 1e-9) { if (Math.abs(b) > r) xb = -1e9; continue; }
            const u = (-r - b) / ax, w = (r - b) / ax;
            xa = Math.max(xa, Math.min(u, w)); xb = Math.min(xb, Math.max(u, w));
          }
          const j0 = Math.max(0, Math.ceil((x0 + xa) / RES)), j1 = Math.min(NX - 1, Math.floor((x0 + xb) / RES));
          for (let j = j0; j <= j1; j++) v[base + i * NX + j] = 0;
        }
      }
      if (bords) {
        let fx0 = 1e9, fx1 = -1e9, fy0 = 1e9, fy1 = -1e9;
        for (const f of formes) for (const [x, y] of coins(f)) { fx0 = Math.min(fx0, x); fx1 = Math.max(fx1, x); fy0 = Math.min(fy0, y); fy1 = Math.max(fy1, y); }
        for (let i = 0; i < NY; i++) for (let j = 0; j < NX; j++) {
          const x = j * RES, y = i * RES;
          if (x + fx0 < 0 || x + fx1 > TX || y + fy0 < 0 || y + fy1 > TY || x < BORD || x > TX - BORD || y < BORD || y > TY - BORD) v[base + i * NX + j] = 0;
        }
      }
    }
    return v;
  }
  etat(p) { return [arrondi(p[0] / RES), arrondi(p[1] / RES), mod(arrondi(mod(p[2], 360) / PAS), NK)]; }
  pose(j, i, k) { return [j * RES, i * RES, k * PAS]; }
  voisinage([j0, i0, k0], r = 2) {
    const l = [];
    for (const dk of [0, -1, 1]) for (let dj = -r; dj <= r; dj++) for (let di = -r; di <= r; di++) {
      const j = j0 + dj, i = i0 + di;
      if (j >= 0 && j < NX && i >= 0 && i < NY) l.push([j, i, mod(k0 + dk, NK)]);
    }
    return l;
  }
  coutRot(a, b) { return Math.abs(rad(ecartCap(b, a))) * PROT; }
  cout(c) { let s = 0; for (let i = 1; i < c.length; i++) s += hyp(c[i][0] - c[i - 1][0], c[i][1] - c[i - 1][1]) + this.coutRot(c[i - 1][2], c[i][2]); return s; }
  chaine(c, marge, ex, adv, tol) {
    const rot = c.length > 1 && meme(c[1][0], c[0][0]) && meme(c[1][1], c[0][1]);
    for (let n = 0; n + 1 < c.length; n++) if (!this.troncon(c[n], c[n + 1], marge, ex, adv, n === 0 || (n === 1 && rot) ? tol : null)) return false;
    return true;
  }
  directs(a, b) {
    return Math.abs(ecartCap(b[2], a[2])) < 0.5 ? [[a, [b[0], b[1], a[2]]]] : [[a, [a[0], a[1], b[2]], b], [a, [b[0], b[1], a[2]], b]];
  }
  raccord(p, q, marge, ex, adv, tol) {
    const m = [p[0], p[1], q[2]];
    return this.troncon(p, m, marge, ex, adv, tol) && this.troncon(m, q, marge, ex, adv, tol);
  }
  /* Zones d'espace libre reliées entre elles (0 = occupé). */
  zones(v) {
    if (!this.zonesDe) this.zonesDe = new WeakMap();
    if (this.zonesDe.has(v)) return this.zonesDe.get(v);
    const z = new Int32Array(N3), pile = new Int32Array(N3); let n = 0;
    for (let s0 = 0; s0 < N3; s0++) {
      if (!v[s0] || z[s0]) continue;
      let h = 0; z[s0] = ++n; pile[h++] = s0;
      while (h) {
        const s = pile[--h], c = s % NXY, j = c % NX, k = (s - c) / NXY;
        const voir = t => { if (v[t] && !z[t]) { z[t] = n; pile[h++] = t; } };
        if (j > 0) voir(s - 1); if (j < NX - 1) voir(s + 1); if (c >= NX) voir(s - NX); if (c < NXY - NX) voir(s + NX);
        voir(k ? s - NXY : s + N3 - NXY); voir(k < NK - 1 ? s + NXY : s - N3 + NXY);
      }
    }
    this.zonesDe.set(v, z);
    return z;
  }
  distances(v, buts) {
    const d = new Float64Array(NXY).fill(1e18), ok = new Uint8Array(NXY), t = new Tas(), diag = DIAG;
    for (let s = 0; s < N3; s++) if (v[s]) ok[s % NXY] = 1;
    for (const s of buts.keys()) { const c = s % NXY; if (d[c] > 0) { d[c] = 0; t.push([0, c, 0]); } }
    while (t.length) {
      const [x, c] = t.pop(); if (x > d[c]) continue;
      const j = c % NX, i = (c - j) / NX;
      for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        if (!dj && !di) continue;
        if (j + dj < 0 || j + dj >= NX || i + di < 0 || i + di >= NY) continue;
        const c2 = c + di * NX + dj, y = x + (dj && di ? diag : RES);
        if (ok[c2] && y < d[c2]) { d[c2] = y; t.push([y, c2, 0]); }
      }
    }
    return d;
  }
  /* La même recherche n'est faite qu'une fois : la réponse est gardée (chemins), et rendue telle quelle
     quand tout ce dont elle dépend est revenu au chiffre près (pierres au sol, robot et ce qu'il porte,
     adversaire s'il compte, départ, buts, marges). Le robot qui attend devant un adversaire garé repose
     les mêmes questions à chaque décision (« si je pose là, pourrai-je ressortir ? ») : 3 recherches sur 4
     étaient des répétitions (03/12/2026). */
  planifier(monde, dep, buts, { marge = null, exclure = [], margeAdv = null, maxNoeuds = 150000, fluide = false } = {}) {
    this.lire(monde);
    if (marge === null) marge = monde.marges.planification;
    dep = [dep[0], dep[1], mod(dep[2], 360)]; buts = buts.map(b => [b[0], b[1], mod(b[2], 360)]);
    const exact = r => r.cx + ',' + r.cy + ',' + r.long + ',' + r.larg + ',' + r.cap;
    const k = [this.parts.map(exact).join(';'), monde.obstacles(exclure).map(o => exact(o.r)).join(';'),
      margeAdv === null ? '' : this.advs().map(exact).join(';') + '/' + monde.marges.arret_adversaire,
      dep.join(), buts.map(b => b.join()).join(';'), marge, margeAdv, maxNoeuds, fluide].join('|');
    const copie = r => r && { chemin: r.chemin.map(p => p.slice()), indice: r.indice };
    const vu = this.chemins.get(k);
    if (vu) { this.info = { ...vu.info }; return copie(vu.r); }
    const r = this.chercher(monde, dep, buts, marge, exclure, margeAdv, maxNoeuds, fluide);
    if (this.chemins.size >= 4000) this.chemins.clear();
    this.chemins.set(k, { r: copie(r), info: { ...this.info } });
    return r;
  }
  /* La recherche elle-même (voir planifier). dep et buts : caps entre 0 et 360. */
  chercher(monde, dep, buts, marge, exclure, margeAdv, maxNoeuds, fluide) {
    const m = monde.marges, info = this.info = { noeuds: 0, methode: null };
    // Au départ, le robot peut être plus près des pierres que la marge (il vient d'en poser une, ou sa
    // position a sauté). Sur les 60 premiers mm, il garde l'écart qu'il a déjà (20, 10, 5 ou 0 mm) :
    // il peut longer une pierre, pas s'en approcher davantage.
    // De même s'il dépasse de la table d'un rien : sur ces 60 mm, il n'en sort pas davantage.
    const tb = this.bordDepart(dep);
    let t0 = 0; for (const x of [marge, 20, 10, 5]) if (x <= marge && this.libre(dep, x, exclure, null, tb || 1e-6)) { t0 = x; break; }
    const tol = [t0, margeAdv === null ? null : Math.min(margeAdv, m.arret_adversaire), 60, tb];
    let best = null;
    buts.forEach((b, n) => this.directs(dep, b).forEach(c => {
      const k = this.cout(c);
      if ((!best || k < best.k) && this.chaine(c, marge, exclure, margeAdv, tol)) best = { k, n, c };
    }));
    const rendre = (c, n) => ({ chemin: fluide ? this.fluide(c, marge, exclure, margeAdv, tol) : c, indice: n });
    if (best) { info.methode = 'direct'; return rendre(best.c, best.n); }
    const v = this.cartes(marge, exclure, margeAdv), idx = e => (e[2] * NY + e[1]) * NX + e[0];
    const ed = this.etat(dep), eb = buts.map(b => this.etat(b)), z = this.zones(v);
    const zd = new Set(this.voisinage(ed, 6).map(e => z[idx(e)])); zd.delete(0);
    if (!zd.size) { info.methode = 'départ bloqué'; return null; }
    const cases = new Map(); let butLibre = false;
    buts.forEach((b, n) => this.voisinage(eb[n]).forEach(e => {
      const s = idx(e); if (!v[s] || cases.has(s)) return;
      butLibre = true;
      if (zd.has(z[s]) && this.raccord(this.pose(...e), b, marge, exclure, margeAdv)) cases.set(s, n);
    }));
    if (!cases.size) { info.methode = butLibre ? 'aucun chemin' : 'arrivée bloquée'; return null; }
    const zb = new Set([...cases.keys()].map(s => z[s])), hd = this.distances(v, cases), un = CRAN;
    const hr = []; for (let k = 0; k < NK; k++) hr.push(Math.max(0, Math.min(...eb.map(e => { const q = Math.abs(k - e[2]); return Math.min(q, NK - q); })) * un - un));
    const h = (c, k) => hd[c] + hr[k];
    const g = new Map(), par = new Map(), t = new Tas();
    for (const [r, tl] of [[2, tol], [6, [tol[0], tol[1], 1e9, tol[3]]]]) {
      for (const e of this.voisinage(ed, r)) {
        const s = idx(e); if (!z[s] || !zb.has(z[s])) continue;
        const p = this.pose(...e);
        if (this.raccord(dep, p, marge, exclure, margeAdv, tl)) {
          const c = q10(hyp(p[0] - dep[0], p[1] - dep[1]) + this.coutRot(dep[2], p[2]));
          if (c < (g.has(s) ? g.get(s) : 1e18)) { g.set(s, c); par.set(s, -1); t.push([c + SURCOUT * h(s % NXY, e[2]), c, s]); }
        }
      }
      if (t.length) break;
    }
    if (!t.length) { info.methode = 'départ bloqué'; return null; }
    const ferme = new Set(), diag = DIAG; let fin = -1;
    const V = [[1, 0, RES], [-1, 0, RES], [0, 1, RES], [0, -1, RES], [1, 1, diag], [1, -1, diag], [-1, 1, diag], [-1, -1, diag]];
    while (t.length) {
      const [, c, s] = t.pop(); if (ferme.has(s)) continue;
      ferme.add(s);
      if (cases.has(s)) { fin = s; break; }
      if (ferme.size > maxNoeuds) break;
      const cc = s % NXY, k = (s - cc) / NXY, j = cc % NX, i = (cc - j) / NX;
      const essai = (s2, c2, k2) => { const a = g.get(s2); if (a === undefined || c2 < a) { g.set(s2, c2); par.set(s2, s); t.push([c2 + SURCOUT * h(s2 % NXY, k2), c2, s2]); } };
      for (const [dj, di, co] of V) {
        if (j + dj < 0 || j + dj >= NX || i + di < 0 || i + di >= NY) continue;
        const s2 = s + di * NX + dj;
        if (v[s2] && (!dj || !di || (v[s + dj] && v[s + di * NX]))) essai(s2, c + co, k);
      }
      for (const dk of [1, -1]) { const k2 = mod(k + dk, NK), s2 = k2 * NXY + cc; if (v[s2]) essai(s2, c + un, k2); }
    }
    info.noeuds = ferme.size;
    if (fin < 0) { info.methode = t.length ? 'recherche trop longue' : 'aucun chemin'; return null; }
    const et = [];
    for (let s = fin; s !== -1; s = par.get(s)) { const c = s % NXY, j = c % NX; et.push([j, (c - j) / NX, (s - c) / NXY]); }
    et.reverse();
    info.methode = 'A*';
    const n = cases.get(fin);
    return rendre(this.lisser([dep, ...this.raccourcir(et, v), buts[n]], marge, exclure, margeAdv, tol), n);
  }
  /* Rend le chemin fluide : chaque rotation sur place est étalée, quand rien ne gêne, sur les lignes
     droites voisines (le robot tourne en roulant, cap proportionnel à l'avancement). Une ligne droite
     partagée par deux rotations est coupée en deux. Les 50 premiers et les 50 derniers mm du chemin
     se font sans tourner : c'est là que le robot quitte ou rejoint une pile. */
  fluide(ch, marge, ex, adv, tol) {
    const n = ch.length - 1, O = 50; if (n < 2) return ch;
    const L = [], R = [], fen = new Array(n).fill(null);
    for (let i = 0; i < n; i++) { L.push(hyp(ch[i + 1][0] - ch[i][0], ch[i + 1][1] - ch[i][1])); R.push(L[i] < 1); }
    const sur = (i, x, cap) => [ch[i][0] + (ch[i + 1][0] - ch[i][0]) * x / L[i], ch[i][1] + (ch[i + 1][1] - ch[i][1]) * x / L[i], cap];
    const premier = R.indexOf(false), dernier = R.lastIndexOf(false);
    // Partie de la ligne droite i où le robot a le droit de tourner : [lo, hi].
    const lo = i => i === premier ? Math.min(O, L[i]) : 0, hi = i => i === dernier ? Math.max(L[i] - O, lo(i)) : L[i];
    for (let k = 0; k < n; k++) {
      if (!R[k]) continue;
      const c0 = ch[k][2], de = ecartCap(ch[k + 1][2], c0), d = Math.abs(rad(de)); if (d < 1e-4) continue;
      const av = k > 0 && !R[k - 1], ap = k < n - 1 && !R[k + 1];
      const Lb = av ? (hi(k - 1) - lo(k - 1)) * (k > 1 && R[k - 2] ? 0.5 : 1) : 0, La = ap ? (hi(k + 1) - lo(k + 1)) * (k < n - 2 && R[k + 2] ? 0.5 : 1) : 0;
      // Le bout de ligne entre la fenêtre et la rotation d'origine (0 ou 50 mm) se fait au nouveau cap, ou à l'ancien.
      const gb = av ? L[k - 1] - hi(k - 1) : 0, ga = ap ? lo(k + 1) : 0;
      const essais = [];
      for (const f of [1, 0.5, 0.25]) for (const [b, a] of gb > 0 || ga > 0 ? [[0, La * f], [Lb * f, 0]] : [[Lb * f, La * f], [0, La * f], [Lb * f, 0]]) if (a + b >= 100) essais.push([b, a]);
      essais.sort((p, q) => q[0] + q[1] - p[0] - p[1]);
      for (let [b, a] of essais) {
        const s = a + b; if (s > ETALE * d) { b *= ETALE * d / s; a *= ETALE * d / s; }
        const cm = c0 + de * b / (a + b), B = [ch[k][0], ch[k][1], cm];
        const X = b > 0 ? sur(k - 1, hi(k - 1) - b, c0) : null, Xf = b > 0 ? sur(k - 1, hi(k - 1), a > 0 ? cm : c0 + de) : null;
        const Yd = a > 0 ? sur(k + 1, lo(k + 1), b > 0 ? cm : c0) : null, Y = a > 0 ? sur(k + 1, lo(k + 1) + a, c0 + de) : null;
        const t0 = (i, x) => i === 0 && x < 1e-6 ? tol : null;       // départ du chemin : tolérance du départ
        if (b > 0 && !this.troncon(X, Xf, marge, ex, adv, t0(k - 1, hi(k - 1) - b))) continue;
        if (b > 0 && gb > 0 && !this.troncon(Xf, [ch[k][0], ch[k][1], Xf[2]], marge, ex, adv, null)) continue;
        if (a > 0 && ga > 0 && !this.troncon([ch[k][0], ch[k][1], Yd[2]], Yd, marge, ex, adv, k === 0 ? tol : null)) continue;
        if (a > 0 && !this.troncon(Yd, Y, marge, ex, adv, k === 0 && ga === 0 ? tol : null)) continue;
        fen[k] = { b, a, cm, X, Xf, Yd, Y }; break;
      }
    }
    const out = [ch[0]];
    const pousser = p => { const q = out[out.length - 1]; if (hyp(p[0] - q[0], p[1] - q[1]) > 0.5 || Math.abs(ecartCap(p[2], q[2])) > 0.01) out.push(p); };
    for (let i = 0; i < n; i++) {
      if (R[i]) { if (!fen[i]) pousser(ch[i + 1]); continue; }
      const fa = i > 0 && R[i - 1] ? fen[i - 1] : null, fb = i < n - 1 && R[i + 1] ? fen[i + 1] : null;
      if (fa && fa.a > 0) { pousser(fa.Yd); pousser(fa.Y); }
      if (fb && fb.b > 0) { pousser(fb.X); pousser(fb.Xf); pousser([ch[i + 1][0], ch[i + 1][1], fb.Xf[2]]); }
      else pousser(fb ? [ch[i + 1][0], ch[i + 1][1], ch[i + 1][2]] : ch[i + 1]);
    }
    return out;
  }
  /* Écart permis à chaque sommet du chemin (mm) : le robot arrondit le virage et ne s'arrête pas.
     Large (60 ou 30 mm) si la corde du virage est libre avec la marge du chemin ; 15 ou 6 mm si elle
     l'est à 8 mm près ; sinon 2 mm (quasi-arrêt). `adv` : marge avec l'adversaire (null : aucune). */
  virages(ch, marge, adv) {
    const n = ch.length - 1, e = new Array(n + 1).fill(0);
    for (let j = 1; j < n; j++) {
      const a = ch[j - 1], b = ch[j], c = ch[j + 1], La = hyp(b[0] - a[0], b[1] - a[1]), Lb = hyp(c[0] - b[0], c[1] - b[1]);
      if (La < 1 || Lb < 1) continue;
      const sh = Math.sqrt(Math.max(0, (1 - ((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])) / (La * Lb)) / 2));
      if (sh < 1e-3) { e[j] = 60; continue; }
      e[j] = 2;
      for (const x of [60, 30, 15, 6]) {
        const d = 2 * x / sh; if (d > Math.min(La, Lb) / 2) continue;
        if (this.troncon(interpoler(a, b, 1 - d / La), interpoler(b, c, d / Lb), x > 15 ? marge : 8, [], adv, null)) { e[j] = x; break; }
      }
    }
    return e;
  }
  raccourcir(et, v) {
    const l = [], n = et.length; let a = 0;
    while (a < n) {
      const [j, i, k] = et[a]; let b = a;
      while (b + 1 < n && et[b + 1][0] === j && et[b + 1][1] === i) b++;
      l.push(this.pose(j, i, k));
      if (b > a) { a = b; continue; }
      let m = a;
      for (let c = a + 1; c < n && et[c][2] === k; c++) if (this.ligne(v, et[a], et[c])) m = c;
      a = m > a ? m : a + 1;
    }
    return l.filter((p, x) => !x || p.some((q, y) => q !== l[x - 1][y]));
  }
  ligne(v, a, b) {
    const n = Math.max(Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1])) * 2;
    for (let t = 0; t <= n; t++) {
      const j = arrondi(a[0] + (b[0] - a[0]) * t / Math.max(n, 1)), i = arrondi(a[1] + (b[1] - a[1]) * t / Math.max(n, 1));
      if (!v[(a[2] * NY + i) * NX + j]) return false;
    }
    return true;
  }
  lisser(ch, marge, ex, adv, tol) {
    const s = [ch[0]], n = ch.length; let i = 0;
    while (i < n - 1) {
      let suiv = i + 1;
      for (let j = n - 1; j > i + 1 && suiv === i + 1; j--) {
        const a = ch[i], b = ch[j], t = i === 0 ? tol : null;
        for (const m of [[a[0], a[1], b[2]], [b[0], b[1], a[2]]]) {
          if (this.troncon(a, m, marge, ex, adv, t) && this.troncon(m, b, marge, ex, adv, t && m[0] === a[0] && m[1] === a[1] ? t : null)) {
            for (const q of [m, b]) if (q.some((x, y) => x !== s[s.length - 1][y])) s.push(q);
            suiv = j; break;
          }
        }
      }
      if (suiv === i + 1) s.push(ch[i + 1]);
      i = suiv;
    }
    const out = [s[0]];
    for (const p of s.slice(1)) {
      const q = out[out.length - 1], lieu = (a, b) => Math.abs(a[0] - b[0]) < 1e-6 && Math.abs(a[1] - b[1]) < 1e-6;
      if (lieu(p, q) && Math.abs(ecartCap(p[2], q[2])) < 1e-6) continue;
      if (out.length >= 2) {
        const r = out[out.length - 2], e1 = ecartCap(q[2], r[2]), e2 = ecartCap(p[2], q[2]);
        if (lieu(p, q) && lieu(r, q) && e1 * e2 > 0 && Math.abs(e1) + Math.abs(e2) < 180) { out[out.length - 1] = p; continue; }
        if (Math.abs(e2) < 1e-6 && Math.abs(e1) < 1e-6 && Math.abs((q[0] - r[0]) * (p[1] - q[1]) - (q[1] - r[1]) * (p[0] - q[0])) < 1e-3
            && (q[0] - r[0]) * (p[0] - q[0]) + (q[1] - r[1]) * (p[1] - q[1]) > 0) { out[out.length - 1] = p; continue; }
      }
      out.push(p);
    }
    return out;
  }
}

/* ------------------------------------------------ stratégie (jeu/strategie.py) */
/* L'ordre a été choisi par simulation (plusieurs centaines d'ordres essayés, château complet sans
   adversaire) : c'est celui qui pose la dernière pierre le plus tôt. */
const VOYAGE = [
  ['prendre', 'droite_arriere', 'bord_bas_750', null, 'Côté droit : 1re pile de mur'],
  ['prendre', 'avant', 'centre_bas', null, 'La came prend la carrière du centre'],
  ['prendre', 'droite_avant', 'bord_bas_1250', null, 'Côté droit : 2e pile de mur'],
  ['prendre', 'gauche_avant', 'bord_haut_1250', null, 'Côté gauche : 3e pile de mur'],
  ['prendre', 'gauche_arriere', 'bord_haut_750', null, 'Côté gauche : 4e pile (15 pierres à bord)'],
  ['poser', 'gauche_avant', 'B1', null, 'Mur du fond B1'], ['poser', 'droite_avant', 'B2', null, 'Mur du fond B2'],
  ['basculer', 'avant', null, null, 'Quart de tour de la came'],
  ['poser', 'avant', 'T1', 'gauche', 'Tour du fond T1'], ['poser', 'gauche_arriere', 'D1', null, 'Mur en diagonale D1'],
  ['poser', 'avant', 'T2', 'droite', 'Tour du fond T2'], ['poser', 'avant', 'T3', 'centre', 'Tour T3 avec la dernière pierre de la came'],
  ['poser', 'droite_arriere', 'D2', null, 'Mur en diagonale D2'],
  // Deuxième voyage : la porte (+20) et la quatrième tour.
  ['prendre', 'avant', 'centre_haut', null, 'La came prend la seconde carrière du centre'],
  ['prendre', 'arriere', 'bord_haut_1750', null, 'Face linteau : la pierre du haut de la carrière'],
  ['basculer', 'avant', null, null, 'Quart de tour de la came'],
  ['poser', 'avant', 'T4', 'centre', 'Tour T4'],
  ['poser', 'avant', 'P', 'piliers', 'Piliers de la porte (les 2 pierres des bouts)'],
  ['poser', 'arriere', 'P', 'linteau', 'Linteau : la porte est finie'],
  ['retour', null, null, null, 'Retour dans la salle du trône']];
function strategie(couleur, plan = VOYAGE) {
  const cote = n => !n ? n : n.includes('gauche') ? n.replace('gauche', 'droite') : n.replace('droite', 'gauche');
  return plan.map(([type, e, cible, pierre, titre]) => {
    if (couleur !== 'jaune') {
      e = cote(e); pierre = cote(pierre);
      if (type === 'prendre' && cible.startsWith('bord_')) { const k = cible.lastIndexOf('_'); cible = cible.slice(0, k + 1) + (TX - Number(cible.slice(k + 1))); }
    }
    return { type, e, cible, pierre, titre };
  });
}
const COTES = ['gauche_avant', 'droite_avant', 'gauche_arriere', 'droite_arriere'];
const NOM_EMPL = { arriere: 'face linteau', avant: 'came', gauche_avant: 'pile avant gauche', droite_avant: 'pile avant droite', gauche_arriere: 'pile arrière gauche', droite_arriere: 'pile arrière droite' };
/* Endroits de la cour où tourner la came (une pile qui bascule ne doit pas sortir du château). */
const lieuxBascule = c => [[1030, 1050], [420, 1175], [420, 825], [420, 1000], [600, 1000]].map(([x, y]) => [c === 'jaune' ? x : TX - x, y, c === 'jaune' ? 180 : 0]);
/* Pendant le quart de tour, la pile balaie 233 mm de chaque côté : rien de posé ne doit s'y trouver. */
function balayageLibre(m, pose) {
  const r = place(rect(EMPL.avant.x, 0, PW, 466, 0), pose);
  return !m.obstacles().some(o => chevauchent(r, gonfle(o.r, 5)));
}
const basculePossible = (m, pose) => dansCour(m.couleur, pose) && balayageLibre(m, pose);
function dansCour(c, pose) { const [x, y] = versTable(pose, EMPL.avant.x, EMPL.avant.y), u = c === 'jaune' ? x : TX - x; return u < 850 && y > 500 && y < 1500; }
/* Zones de mur et de tour où rien n'est encore posé. */
function zonesLibres(m) {
  const occ = m.score(null).occupees;
  return { murs: Object.keys(murs(m.couleur)).filter(z => !occ.has(z)), tours: Object.keys(tours(m.couleur)).filter(z => !occ.has(z)) };
}
/* La face linteau sort sa glissière de 12 cm pour poser la pierre sur les piliers. */
const SORTIE_LINTEAU = 120;
/* Pierres debout posées dans cette zone de mur (les piliers de la porte). */
function piliers(m, zone) { const de = m.score(null).zonesDe; return m.pierres.filter(p => p.etat === 'posee' && p.debout && de.get(p.id) === zone); }
/* La porte reste-t-elle à faire dans cette zone ? 'piliers' (zone vide), 'linteau' (2 piliers, rien dessus) ou null. */
function porteAFaire(m, zone) {
  const de = m.score(null).zonesDe, l = m.pierres.filter(p => p.etat === 'posee' && de.get(p.id) === zone);
  if (!l.length) return 'piliers';
  return l.length === 2 && l.every(p => p.debout) ? 'linteau' : null;
}
/* Centre de la porte : le milieu de sa zone, décalé (de 15 mm au plus, le long de la zone) vers le milieu
   exact du passage libre entre les pierres des tours T3 et T4 quand elles sont posées (une pierre posée
   en biais prend plus de place) : le robot passe entre les deux, 3 cm de chaque côté. */
function centrePorte(m, zo) {
  const de = m.score(null).zonesDe, ux = Math.cos(rad(zo.cap)), uy = Math.sin(rad(zo.cap)), bords = [];
  for (const n of ['T3', 'T4']) {
    const p = m.pierres.find(q => q.etat === 'posee' && de.get(q.id) === n); if (!p) return [zo.cx, zo.cy];
    const c = Math.abs(Math.cos(rad(p.cap - zo.cap))), si = Math.abs(Math.sin(rad(p.cap - zo.cap)));
    const x = (p.x - zo.cx) * ux + (p.y - zo.cy) * uy, demi = p.debout ? PW / 2 * (c + si) : PL / 2 * c + PW / 2 * si;
    bords.push(x - Math.sign(x) * demi);             // le bord de cette pierre, du côté de la porte
  }
  const d = Math.max(-15, Math.min(15, (bords[0] + bords[1]) / 2));
  return [zo.cx + d * ux, zo.cy + d * uy];
}
const PLACES_SALLE = [0, 50, -50, 105, -105];        // mm : écarts au centre de la salle du trône, le centre d'abord
const unitaire = ([x, y]) => { const n = hyp(x, y); return n < 1e-6 ? null : [x / n, y / n]; };
function posePour(cx, cy, cap, dx, dy) { cap = mod(cap, 360); const [x, y] = versTable([0, 0, cap], dx, dy); return [cx - x, cy - y, cap]; }
function pierreCame(portees, cote) { const s = { droite: -1, centre: 0, gauche: 1 }[cote]; return portees.find(p => p.debout && Math.round(p.rel[1] / PW) === s) || null; }
function posesAction(m, a) {
  if (a.type === 'prendre') {
    let l = m.carriere(a.cible); if (!l.length) return [];
    l = l.slice(-EMPL[a.e].n); const c = l[0], e = EMPL[a.e], ids = l.map(p => p.id);
    return [0, 180].map(d => [posePour(c.x, c.y, c.cap - e.cap + d, e.x, e.y), ids]);
  }
  if (a.type === 'poser') {
    const l = m.portees(a.e); if (!l.length) return [];
    let dx, dy, ids;
    if (a.pierre === 'piliers') {                    // les 2 pierres des bouts, lâchées ensemble : 110 mm de vide entre elles
      const g = pierreCame(l, 'gauche'), d = pierreCame(l, 'droite'), zo = murs(m.couleur)[a.cible];
      if (!g || !d || !zo) return [];
      const [px, py] = centrePorte(m, zo);
      return [0, 180].map(k => [posePour(px, py, zo.cap - 90 + k, EMPL.avant.x, 0), [g.id, d.id]]);
    }
    if (a.pierre === 'linteau') {                    // posé en travers des 2 piliers, là où ils sont vraiment
      const pl = piliers(m, a.cible); if (pl.length !== 2 || l[0].debout) return [];
      const cap = deg(Math.atan2(pl[1].y - pl[0].y, pl[1].x - pl[0].x));
      return [0, 180].map(k => [posePour((pl[0].x + pl[1].x) / 2, (pl[0].y + pl[1].y) / 2, cap - l[0].rel[2] + k, EMPL[a.e].x - SORTIE_LINTEAU, 0), l.map(p => p.id)]);
    }
    if (a.pierre) { const p = pierreCame(l, a.pierre); if (!p) return []; [dx, dy] = p.rel; ids = [p.id]; }
    else { dx = EMPL[a.e].x; dy = EMPL[a.e].y; ids = l.map(p => p.id); }
    const M = murs(m.couleur);
    if (a.cible in M) { const zo = M[a.cible]; return [0, 180].map(d => [posePour(zo.cx, zo.cy, zo.cap - l[0].rel[2] + d, dx, dy), ids]); }
    const [x, y] = posesTours(m.couleur)[a.cible];
    return [0, 1, 2, 3, 4, 5, 6, 7].map(k => [posePour(x, y, k * 45, dx, dy), ids]);
  }
  if (a.type === 'basculer') return lieuxBascule(m.couleur).map(p => [p, []]);
  // Retour : le centre de la salle du trône d'abord, puis des places décalées. Chargé, le robot ne tient pas
  // toujours au centre (une pile dépasserait de la table, ou frôlerait l'adversaire garé devant la porte) ;
  // ailleurs dans la salle, son corps reste à 30 mm au moins à l'intérieur et les 10 points sont les mêmes.
  const [x0, y0, x1, y1] = salle(m.couleur), l = [];
  for (const dx of PLACES_SALLE) for (const dy of PLACES_SALLE) for (let k = 0; k < 8; k++) {
    const q = [(x0 + x1) / 2 + dx, (y0 + y1) / 2 + dy, k * 45];
    if ((dx || dy) && !dansBoite(place(m.corps, q), x0 + 30, y0 + 30, x1 - 30, y1 - 30)) continue;
    l.push([q, []]);
  }
  return l;
}

/* ------------------------------------------------ déroulement (jeu/partie.py) */
const TOL_PASSAGE = [15, 3], TOL_ARRIVEE = [8, 2], TOL_ACTION = [5, 2];
const RETOUR = { type: 'retour', e: null, cible: null, pierre: null, titre: 'Retour dans la salle du trône' };
const MARGE_POSE = 8;                                 // mm
/* Piliers de la porte : le robot peut arriver de dehors, en marche arrière, par une ligne droite de 540 mm
   dans l'axe de la porte (vérifiée au millimètre : 8 mm au moins de chaque côté, 30 en temps normal), et s'arrêter pile à sa
   place. Il recule ensuite vers l'intérieur de la cour. */
const ENTREE_PORTE = 540, MARGE_PORTE = 8;
const MARGE_ETROITE = 10;                             // mm : écart aux pierres dans un passage étroit (porte du château)
const T_GESTE = 3, T_POSE = 6.5;                      // s : approche + prendre ou poser + recul ; une pose trajet compris (mesurés avec le pilote fluide)
const T_PORTE = 10;                                   // s : une fois devant la porte, poser les piliers, se retourner, poser le linteau
const T_RISQUE = 3, D_RISQUE = 1200;                  // s, mm : marge de plus pour la tour avant la porte quand l'adversaire roule à moins de 1,2 m de sa place
const T_PORTE_LOIN = 13;                              // s : la même chose, comptée large, avant de partir chercher au loin la pierre du linteau
const T_LINTEAU = 6;                                  // s : des piliers posés au linteau posé
const T_ACTION = 0.6, T_BASCULE = 1, AVANCE = 0.3;
/* Le geste (pompes, bras) commence dès que le robot est à 15 mm du but et roule à moins de 60 mm/s ;
   la prise ou le lâcher lui-même se fait robot arrêté, et prend au moins 0,2 s. */
const GESTE_A = 15, GESTE_V = 60, GESTE_ARRET = 20, T_CONTACT = 0.2;    // s : prendre ou poser ; quart de tour ; la suite se décide avant la fin du geste
/* Patience, quand le plan ne passe pas : 5 s avant une action qui coûte des points, 12 s avant une
   pose qui en coûte plus qu'elle n'en rapporte (le plan a une dizaine de secondes d'avance sur les 100 s). */
const PATIENCE = 5, PATIENCE_PERTE = 12;
/* Règle de Jean : après 7 s sans rien pouvoir faire, le robot a le droit de poser par terre ce qui l'empêche
   d'avancer (une pile de mur qui le rend trop large pour passer, une pierre restée sur la came qui empêche
   de la recharger). Jusqu'à 2 actions sans point (prendre, tourner la came) avant la pose que cela permet.
   Il lâche sur place, ou après une glissade en ligne droite de 10 à 30 cm s'il n'a pas la place là où il est. */
const T_BLOQUE = 7, SUITE_BLOQUE = 2;
const LACHERS = [['gauche_avant'], ['gauche_arriere'], ['droite_avant'], ['droite_arriere'], ['avant'], ['arriere']];   // pour avancer : un emplacement à la fois
const GLISSADES = [[0, 0]]; for (const d of [100, 200, 300]) for (const [x, y] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]) GLISSADES.push([x * d, y * d]);
const ECARTS = [160, 110, 70, 40];                     // mm : pas essayés pour s'écarter d'un adversaire collé
const FIN_PROCHE = 25;                                 // s : en dessous, le robot qui n'a rien à faire rentre sans attendre
const FENETRE_DELESTER = 20, MARGE_DELESTER = 3, T_LACHER = 2.5;   // s : quand le robot chargé cherche quoi poser par terre pour rentrer ; avance gardée ; durée d'un lâcher et de son écart
const GROUPES = [['gauche_avant', 'gauche_arriere'], ['droite_avant', 'droite_arriere'], ['avant'], ['arriere']];   // ce qui se lâche ensemble
/* Durées comptées quand le robot déroule la suite du plan dans sa tête (s) : prendre, poser, quart de
   tour sur place ou ailleurs, et ce qu'il garde pour rentrer. */
const D_PRENDRE = 4, D_POSER = 5.5, D_BASCULE = 0.5, D_BASCULE_AILLEURS = 5, D_RETOUR = 3;
const memeAction = (a, b) => a.type === b.type && a.e === b.e && a.cible === b.cible && a.pierre === b.pierre;
/* Le plan sans l'action qui vient d'être faite. Une prise remplace aussi ce que le plan prévoyait encore,
   avant elle, pour cet emplacement (les poses et le quart de tour du chargement précédent). */
function planApres(plan, a) {
  let i = plan.findIndex(b => memeAction(b, a));
  if (i < 0 && a.type === 'prendre') i = plan.findIndex(b => b.type === 'prendre' && b.e === a.e);
  if (i < 0) return plan;
  return plan.filter((b, j) => j !== i && !(a.type === 'prendre' && j < i && b.e === a.e && b.type !== 'prendre'));
}
/* Le robot (son centre) est-il dans la cour du château ? */
const interieur = (c, p) => (c === 'jaune' ? p[0] : TX - p[0]) < 850 && p[1] > 500 && p[1] < 1500;
class Partie {
  constructor(cond, couleur, duree = 100, plan = VOYAGE) {
    this.cond = cond; this.monde = new Monde(couleur); this.planif = new Planificateur(); this.duree = duree;
    Object.assign(this, { etat: 'pret', nominal: strategie(couleur, plan).filter(a => a.type !== 'retour'), a: null, devie: false, dejaDevie: false, phase: null, plan: null, cible: null, trajet: null, recul: null, libreA: 0, bloqueA: Infinity, excl: [], t0: 0,
      memo: new Map(), memoSuite: new Map(), aPlan: null, advRef: null, advFixe: false, advHist: [], advVit: [0, 0], tVerif: -9, tAction: 0, tRetour: -9, tChemin: -9, detour: 0, tRien: null, attente: false, evenements: [], statut: 'prêt', garde: null, scoreFinal: null, echec: null,
      margePlan: null, tGarde: null, tCoupe: -9, calculMs: 0, calculMax: 0, basculeFin: 0, bascule: null, tGeste: null, tRapproche: -9, tRevue: -9, tRepli: -9, tRevueRetour: -9, ose: false, maison: null, tPile: null, tRet: 0, tDeleste: -9, deleste: false, delesteA: null, delesteVu: null, lacheVu: null, blanc: false });
  }
  note(x, t) { this.evenements.push([Math.round((t - this.t0) * 100) / 100, x]); }
  demarrer(t) { this.etat = 'en_cours'; this.phase = 'calcul'; this.t0 = t; this.note('début de la partie', t); }
  action() { return this.a; }
  reste(t) { return this.duree - (t - this.t0); }
  /* Ce que la hitbox touche à cette pose : pierres (au contact près) et adversaire (gonflé de la
     marge d'arrêt, là où il est et là où il sera dans `dt` secondes s'il continue). */
  heurts(pose, dt) {
    const m = this.monde, t = m.collisions(pose, 0, this.excl, null, false), adv = m.adversaire;
    if (adv) {
      const parts = m.empreinte(pose), ma = m.marges.arret_adversaire, [vx, vy] = this.advVit;
      const l = [gonfle(adv, ma)]; if (dt > 0 && hyp(vx, vy) > 40) l.push(gonfle(rect(adv.cx + vx * dt, adv.cy + vy * dt, adv.long, adv.larg, adv.cap), ma));
      if (l.some(a => parts.some(p => chevauchent(p, a)))) t.push('adversaire');
    }
    return t;
  }
  /* La garde : appelée avant chaque commande. Refuse le mouvement si, en freinant maintenant, la
     hitbox toucherait une pierre ou s'approcherait trop de l'adversaire (son déplacement est prévu). */
  autorise(pose, cmd, t) {
    if (this.etat === 'en_cours' && t - this.t0 >= this.duree) return [false, 'fin du match'];
    const v = hyp(cmd[0], cmd[1]); if (v < 1 && Math.abs(cmd[2]) < 0.01) return [true, null];
    const H = 0.15 + v / 450, preds = this.cond.previsions(pose, cmd, v * 0.15 + v * v / 900 + 10);
    let ap = [], q = pose;
    for (let k = 0; k < preds.length && !ap.length; k++) { q = preds[k]; ap = this.heurts(q, H * (k + 1) / preds.length); }
    if (!ap.length) { this.garde = null; return [true, null]; }
    const av = this.heurts(pose, 0), neuf = ap.filter(x => !av.includes(x)), adv = this.monde.adversaire;
    if (!neuf.length && adv && av.includes('adversaire')) {          // déjà trop près : seulement s'en éloigner
      const ecart = p => Math.min(...this.monde.empreinte(p).map(r => distanceRects(r, adv)));
      if (ecart(q) < ecart(pose) - 0.5) { this.garde = 'adversaire trop près'; return [false, this.garde]; }
    }
    if (!neuf.length) return [true, null];
    this.garde = neuf.includes('adversaire') ? 'adversaire trop près' : 'une pierre est sur le chemin';
    return [false, this.garde];
  }
  /* Suit l'adversaire : garé (immobile depuis 2 s) ? sa vitesse ? où sera-t-il dans 0,5 s ? */
  voirAdversaire(t) {
    const m = this.monde, adv = m.adversaire, r = this.advRef;
    if (!adv) { this.advRef = null; this.advFixe = false; this.advHist = []; this.advVit = [0, 0]; m.advPrevu = null; return; }
    if (!r || hyp(adv.cx - r.x, adv.cy - r.y) > 40 || Math.abs(ecartCap(adv.cap, r.cap)) > 8) this.advRef = { x: adv.cx, y: adv.cy, cap: adv.cap, t };
    this.advFixe = t - this.advRef.t >= 2;
    const h = this.advHist; h.push([t, adv.cx, adv.cy]); while (h.length > 1 && h[1][0] <= t - 0.3) h.shift();
    const dt = t - h[0][0]; let vx = 0, vy = 0;
    if (dt > 0.1) { vx = (adv.cx - h[0][1]) / dt; vy = (adv.cy - h[0][2]) / dt; const n = hyp(vx, vy); if (n > 700) { vx *= 700 / n; vy *= 700 / n; } }
    this.advVit = [vx, vy];
    m.advPrevu = hyp(vx, vy) > 80 ? rect(adv.cx + 0.5 * vx, adv.cy + 0.5 * vy, adv.long, adv.larg, adv.cap) : null;
  }
  tick(t) {
    const pose = this.cond.pose;
    this.monde.suivre(pose);
    if (this.etat !== 'en_cours') return;
    if (this.reste(t) <= 0) return this.finir(t, pose, `fin des ${this.duree} s`);
    this.voirAdversaire(t);
    if (this.phase === 'trajet' && this.cible) {
      this.majExcl();
      // Il faut rentrer : on change de route, sauf dans la dernière ligne droite d'une prise ou d'une pose.
      if (this.a.type !== 'retour' && !this.enApproche() && !this.finirPorte(t, pose) && t - this.tRetour > 1 && t - this.tRevueRetour > 1 && this.reste(t) <= this.tempsRetour(pose, t)) { this.tRevueRetour = t; this.phase = 'calcul'; }
    }
    if (this.phase === 'calcul') { const a = performance.now(); this.decider(t, pose); const d = performance.now() - a; this.calculMs = d; this.calculMax = Math.max(this.calculMax, d); }
    else if (this.phase === 'trajet') this.suivre(t, pose);
    else if (this.phase === 'action' && t >= this.tAction - AVANCE) this.finie(t, pose);
    else if (this.phase === 'attente' && t >= this.tAction) this.phase = 'calcul';
    else if (this.phase === 'freinage' && this.cond.vitesse() < 30) this.phase = 'calcul';
  }
  enApproche() { const tr = this.trajet; return !!tr && tr.approche && this.cond.segment() >= tr.n - 1; }
  /* La porte en cours (les piliers avec la pierre du linteau à bord, ou le linteau) vaut plus que le retour
     (21 points contre 10) : le robot ne l'abandonne pas pour rentrer tant qu'il lui reste le temps de la finir. */
  finirPorte(t, pose) {
    const a = this.a; if (!a || a.type !== 'poser' || a.cible !== 'P' || !a.pierre || this.monde.vide('arriere') || this.garde) return false;
    const d = this.cible ? longueur(this.cond.resteChemin(pose)) / (0.55 * this.cond.v) : 0;
    return this.reste(t) > d + T_GESTE + (a.pierre === 'piliers' ? T_LINTEAU : 0);
  }
  /* À l'heure de rentrer : la porte d'abord, s'il reste le temps de la finir (même raison). */
  porteAvantRetour(t, pose) {
    const m = this.monde; if (m.vide('arriere') || this.deleste) return null;
    const x = porteAFaire(m, 'P') === 'linteau' ? 'linteau' : 'piliers', a = this.nominal.find(b => b.type === 'poser' && b.cible === 'P' && b.pierre === x && this.faisable(b));
    const l = a ? this.poses(m, a) : []; if (!l.length) return null;
    const v = 0.55 * this.cond.v, T = Math.min(...l.map(o => hyp(o.P[0] - pose[0], o.P[1] - pose[1]) / v));
    return this.reste(t) > T + (x === 'piliers' ? T_PORTE : T_LINTEAU) ? a : null;
  }
  /* Pierres que la garde ignore : celles qu'on vient de poser (pendant le recul), la pile qu'on va prendre (dernière ligne droite). */
  majExcl() { const tr = this.trajet, i = this.cond.segment(); this.excl = i < tr.nRecul ? tr.exclR : tr.approche && i >= tr.n - 1 ? tr.exclA : []; }
/* Temps qu'il faut pour rentrer dans la salle du trône. Dans les 30 dernières secondes,
     le vrai chemin est recalculé toutes les 3 s (un détour peut être long) ; sinon, la ligne droite. */
  tempsRetour(p, t) {
    const m = this.monde, [x0, y0, x1, y1] = salle(m.couleur), v = Math.max(50, 0.5 * this.cond.v);
    const droit = hyp((x0 + x1) / 2 - p[0], (y0 + y1) / 2 - p[1]) / v + 3;
    if (this.reste(t) < 30 && t - this.tChemin >= 3) {
      this.tChemin = t;
      const buts = this.poses(m, RETOUR).map(o => o.Q);
      const r = buts.length ? this.planif.planifier(m, p, buts, { margeAdv: m.adversaire ? m.marges.arret_adversaire + 2 : null }) : null;
      if (r) {
        let d = 3;
        for (let i = 1; i < r.chemin.length; i++) { const a = r.chemin[i - 1], b = r.chemin[i]; d += hyp(b[0] - a[0], b[1] - a[1]) / v + Math.abs(rad(ecartCap(b[2], a[2]))) + 0.5; }
        this.detour = Math.max(0, d - droit);
      }
    }
    return droit + this.detour;
  }
  chezSoi(pose) { const [x0, y0, x1, y1] = salle(this.monde.couleur); return dansBoite(place(this.monde.corps, pose), x0, y0, x1, y1); }
  /* ---------------- d'où partira le prochain chemin ?
     - un geste vient de finir : du point de recul (le recul est le début du chemin suivant) ;
     - le robot roule : du point où il peut s'arrêter sur son chemin actuel (il ne s'arrête que si
       le nouveau chemin repart dans une autre direction) ;
     - sinon : de là où il est.
     Renvoie { pose, prefixe (poses d'ici au point de départ), recul, excl, debut }, ou null s'il doit d'abord freiner. */
  depart(t, pose) {
    const c = this.cond, tr = this.trajet, debut = this.libreA;
    if (this.recul) {
      // Le recul part de la position mesurée maintenant, dans l'axe du robot (u), sur la longueur qui
      // reste : une ligne tirée vers un point calculé plus tôt serait de travers de quelques mm, et la
      // pierre encore à bord frotterait celle qui vient d'être posée juste à côté.
      let Q = this.recul.Q; const r = this.recul;
      if (r.u) { const [dx, dy] = versRobot(pose, Q[0], Q[1]), L = Math.max(0, dx * r.u[0] + dy * r.u[1]), [qx, qy] = versTable(pose, r.u[0] * L, r.u[1] * L); Q = [qx, qy, pose[2]]; }
      // Pile entière prise : rien ne reste derrière, le robot peut partir dans n'importe quelle direction.
      return { pose: Q, prefixe: [pose, Q], recul: true, u: r.u, excl: r.excl, debut, libre: !!r.libre, direct: r.libre ? { pose, prefixe: [pose], excl: [], debut } : null };
    }
    if (this.cible && tr && c.etat(this.cible.n) === 'en_route') {
      const i = c.segment(), v = c.vitesse();
      if (i < tr.nRecul) {
        // Le reste du recul se fait parallèle à son axe, depuis la position mesurée maintenant : une ligne
        // tirée vers le point calculé plus tôt serait de travers de quelques mm, et la pierre encore à
        // bord frotterait celle qui vient d'être posée juste à côté.
        const l = c.resteChemin(pose).slice(0, tr.nRecul - i + 1), s = c.sv.S[i];
        if (l.length === 2 && s && !s.rot) { const r = Math.max(0, s.L - ((pose[0] - s.p[0]) * s.ux + (pose[1] - s.p[1]) * s.uy)); l[1] = [pose[0] + r * s.ux, pose[1] + r * s.uy, pose[2]]; }
        return { pose: l[l.length - 1], prefixe: l, recul: true, u: tr.uRecul, excl: tr.exclR, debut, libre: !!tr.libreR };
      }
      if (v > 30 && !this.enApproche()) {
        const d = v * 0.25 + v * v / (2 * DYN.frein) + 20;
        if (this.bloqueA > d + 60) { const l = c.devant(pose, d, tr.approche ? tr.n - 1 : tr.n); return { pose: l[l.length - 1], prefixe: l, excl: [], debut }; }
        c.arreter(); this.cible = null; this.bloqueA = Infinity; this.phase = 'freinage'; return null;
      }
      c.arreter();
    }
    this.cible = null;
    return { pose, prefixe: [pose], excl: [], debut };
  }
  /* ---------------- quelle action faire maintenant ? */
  decider(t, pose) {
    const m = this.monde, adv = m.adversaire;
    this.planif.lire(m);
    const dep = this.depart(t, pose); if (!dep) return;
    const D = dep.pose, immobile = dep.prefixe.length === 1;
    const sig = [adv ? cle(adv) : '', m.pierres.map(p => p.etat[2]).join(''), arrondi(D[0] / 20), arrondi(D[1] / 20), arrondi(D[2] / 5)].join('/');
    if ((immobile || (dep.recul && !this.cible)) && this.echec && this.echec[0] === sig && t < this.echec[1]) { this.phase = 'attente'; this.tAction = t + 0.5; return; }
    const chezSoi = immobile && this.chezSoi(pose);
    if (adv && immobile && this.degager(t, pose)) return;
    const tR = this.tRet = this.tempsRetour(D, t);
    if (this.reste(t) <= tR || this.deleste) {             // il est temps de rentrer (10 points)
      const porte = this.porteAvantRetour(t, D);
      if (porte) { this.aPlan = porte; if (this.essayer(t, dep, porte)) { this.tRien = null; return; } }
      if (chezSoi && this.reste(t) <= 12) return this.finir(t, pose, 'de retour dans la salle du trône');
      if (!chezSoi && t - this.tRetour > 1) { this.tRetour = t; if (this.essayer(t, dep, RETOUR)) return; }
    }
    // Bientôt l'heure, et le robot chargé ne passerait pas : il pose par terre ce qui l'empêche de rentrer
    // (ces pierres ne rapporteraient plus rien d'ici la fin ; le retour vaut 10 points).
    if (!chezSoi && (immobile || dep.recul) && m.portees().length && (this.deleste || this.reste(t) <= tR + FENETRE_DELESTER) && t - this.tDeleste > 1) {
      this.tDeleste = t;
      if (this.delester(t, dep, sig)) return;
    }
    if (chezSoi && this.deleste) {                         // rentré après avoir posé par terre : il ne ressort plus
      this.statut = "Rentré : j'attends la fin du match"; this.phase = 'attente'; this.tAction = t + 0.5; return;
    }
    // Le plan prévu d'abord, sauf s'il fait perdre des points (une pile posée peut condamner
    // une zone) ; sinon la meilleure autre action. Celles qui coûtent : après 5 s sans rien d'autre.
    // Le plan reste entier : on y prend la première action faisable maintenant. Une action pas encore
    // possible (le quart de tour tant qu'une pile avant est à bord) attend son tour, elle n'est pas oubliée.
    let ia = this.nominal.findIndex(b => this.faisable(b)), a = ia < 0 ? undefined : this.nominal[ia];
    const prio = this.porteDabord(t, D); if (prio) { a = prio; ia = this.nominal.indexOf(prio); }
    this.aPlan = a;
    if (a && a.type === 'basculer' && this.basculerEnRoulant(t, dep, ia)) { this.tRien = null; this.devie = false; return; }
    const bloque = !!adv && this.tRien !== null && t - this.tRien > T_BLOQUE;
    const tous = this.choix(t, D), att = this.attendu(t), patient = att > PATIENCE, tresPatient = att > PATIENCE_PERTE;
    const meme = c => a && c.a.type === a.type && c.a.e === a.e && c.a.cible === a.cible && c.a.pierre === a.pierre;
    // Les actions du plan passent avant les autres, dans l'ordre du plan : chaque pile garde la zone prévue pour elle
    // (les piles avant des côtés d'abord, sans quoi la came ne pourrait plus faire son quart de tour).
    // (La pierre du linteau prise dans une autre carrière que celle du plan garde le rang de la prise prévue :
    // elle passe avant le quart de tour et les poses qui la suivent. Seulement quand la came porte déjà les
    // piliers : avant, le robot a mieux à faire que ce détour.)
    const cameP = m.portees('avant'), piliersABord = cameP.length === 3 && (!cameP[0].debout || (!!pierreCame(cameP, 'gauche') && !!pierreCame(cameP, 'droite')));
    const rang = c => {
      const i = this.nominal.findIndex(b => b.type === c.a.type && b.e === c.a.e && b.cible === c.a.cible && b.pierre === c.a.pierre); if (i >= 0) return i;
      const j = piliersABord && c.a.type === 'prendre' && c.a.e === 'arriere' ? this.nominal.findIndex(b => b.type === 'prendre' && b.e === 'arriere') : -1;
      return j < 0 ? 1e9 : j + 0.5;
    };
    const l = tous.filter(c => c.gain > c.perte).map((c, i) => [rang(c), i, c]).sort((x, y) => x[0] - y[0] || x[1] - y[1]).map(x => x[2]).slice(0, 12);
    // Tant que le robot n'a jamais quitté le plan prévu, son ordre est le bon : inutile de le vérifier.
    // (Les piliers sans la pierre du linteau à bord : toujours vérifié, ils ferment la porte pour 2 points.)
    // (De même une pierre des bouts de la came sur une tour, la pierre du linteau étant à bord : elle est pour la porte.)
    const bout = a && a.type === 'poser' && a.e === 'avant' && a.cible !== 'P' && (a.pierre === 'gauche' || a.pierre === 'droite') && !m.vide('arriere');
    const verifier = a && a.type === 'poser' && a !== prio && (this.dejaDevie || bout || (a.pierre === 'piliers' && m.vide('arriere'))), nom = verifier ? tous.find(meme) : null;
    const temps = !a || a.type !== 'prendre' || this.reste(t) > T_GESTE + T_POSE * (m.portees().length / 3 + 1);
    // Ce qu'une pose coûterait : ce que choix a vu (une zone condamnée pour ce qui est à bord), et ce
    // que la suite du plan y perdrait (pl : calculé seulement pour les poses que le robot veut essayer).
    const pl = c => { if (c.pl === undefined) c.pl = c.a.type === 'poser' ? this.pertePlan(c, D, t) : 0; return c.pl; };
    const pp = c => Math.max(c.perte, pl(c));
    const prevu = sansPerte => a && temps && (!verifier || (nom && (sansPerte ? pp(nom) === 0 : nom.gain > pp(nom)))) && this.essayer(t, dep, a);
    // Avant de repartir chercher des pierres : poser la pile de côté que le plan ne prévoit plus nulle
    // part (sa zone est prise). Chargé d'elle, le robot ne passerait plus la porte du château.
    if (a && a.type === 'prendre') {
      const orph = this.orphelines(m, this.nominal);
      for (const c of l) if (c.a.type === 'poser' && orph.includes(c.a.e) && pp(c) === 0 && this.essayer(t, dep, c.a)) { this.tRien = null; this.devie = true; this.dejaDevie = true; return; }
    }
    if (prevu(true)) { this.tRien = null; this.devie = false; return; }
    for (const c of l) if (pp(c) === 0 && this.essayer(t, dep, c.a)) {
      if (a && !this.devie) this.note(`« ${a.titre} » ne passe pas maintenant : je fais autre chose`, t);
      this.tRien = null; this.devie = true; this.dejaDevie = true; return;
    }
    if (patient) {
      if (prevu(false)) { this.tRien = null; this.devie = false; return; }
      for (const c of l) if (pp(c) > 0 && c.gain > pp(c) && this.essayer(t, dep, c.a)) { this.tRien = null; this.devie = true; this.dejaDevie = true; return; }
      // Toujours rien : poser quand même ce qui peut l'être, même si cela condamne une autre zone ou si
      // l'adversaire, garé devant notre porte, empêcherait ensuite de rentrer. Des points sûrs valent mieux
      // que rester figé à l'attendre.
      this.ose = true;
      try {
        const reste = tous.filter(c => c.gain > 0 && !l.includes(c)).sort((x, y) => (y.gain - y.perte) - (x.gain - x.perte));
        // Une pose qui ferait perdre à la suite du plan plus qu'elle ne rapporte (une tour du fond
        // condamnée, c'est aussi la porte perdue) : seulement après 12 s, la moins chère d'abord.
        let liste = [...l, ...reste.slice(0, 6)].filter(c => c.a.type === 'poser');
        const toutes = liste, dure = () => toutes.map((c, i) => [c.gain - pl(c), i, c]).sort((x, y) => y[0] - x[0] || x[1] - y[1]).map(x => x[2]);
        liste = tresPatient ? dure() : liste.filter(c => c.gain >= pl(c));
        // Bloqué depuis 7 s : avant de poser « quand même », voir si poser une pile par terre laisserait plus de
        // points à marquer (une pose qui enferme le robot dans la cour avec ses autres piles vaut moins).
        // La pose comparée est la première possible, y compris celle qui coûte au plan et que le robot ne
        // ferait qu'après 12 s : vu au banc, une pile de mur lâchée à 7 s alors qu'elle se posait à 12 s.
        if (bloque && immobile && this.advFixe && !this.deleste && this.lacheVu !== sig) {
          let vP = -1;
          this.blanc = true;
          try { const c = (tresPatient ? liste : [...liste, ...dure().filter(c => !liste.includes(c))]).find(c => this.essayer(t, dep, c.a)); if (c) vP = c.gain + (c.apres || 0); } finally { this.blanc = false; }
          if (this.lacherPourAvancer(t, dep, sig, vP)) return;
        }
        for (const c of liste) if (this.essayer(t, dep, c.a)) {
          this.note("rien d'autre à faire : je pose quand même ce que je peux", t);
          this.tRien = null; this.devie = true; this.dejaDevie = true; return;
        }
      } finally { this.ose = false; }
    }
    if (!a && !m.portees().length && (!tous.length || !this.duree)) {    // plus rien à faire : rentrer et finir
      if (chezSoi) return this.finir(t, pose, 'de retour dans la salle du trône');
      if (this.essayer(t, dep, RETOUR)) return;
    }
    // Rien n'est possible pour l'instant : aller se placer au plus près de la prochaine action (l'adversaire
    // finira par bouger). Sur place seulement s'il n'y a nulle part où avancer ; à la maison après 8 s.
    if (this.tRien === null) this.tRien = t;
    if (this.a && this.a.rapproche && this.cible && this.cond.etat(this.cible.n) === 'en_route') { this.phase = 'trajet'; return; }
    // Une fois rentré attendre, le robot ne repart se rapprocher que si l'adversaire a bougé depuis
    // (sinon il ferait la navette entre la maison et l'adversaire jusqu'à la fin).
    const rentre = !!adv && !!this.advRef && this.maison === this.advRef.t;
    // Dans les dernières secondes, il ne reste plus le temps d'attendre dehors que l'adversaire bouge : à la maison tout de suite.
    const presse = this.reste(t) < FIN_PROCHE;
    if (adv && !rentre && !presse && this.seRapprocher(t, dep, [a, ...l.map(c => c.a)].filter(Boolean))) return;
    if (!chezSoi && (presse || t - this.tRien > 8) && t - this.tRetour > 1) {
      this.tRetour = t;
      if (this.essayer(t, dep, { ...RETOUR, titre: "Rien de possible : j'attends dans la salle du trône" })) { this.maison = this.advRef ? this.advRef.t : null; return; }
    }
    if (!immobile) {                               // finir le recul, ou s'arrêter au point prévu
      // L'adversaire barre ce bout de chemin : le robot s'arrête où il est, et ne recalcule rien tant que rien ne change.
      if (adv && this.barre(dep.prefixe)) {
        if (dep.recul && !this.recul) this.recul = { Q: D, u: dep.u, excl: dep.excl || [], libre: !!dep.libre };
        this.cond.arreter(); this.cible = null;
        if (this.cond.vitesse() >= 30) { this.phase = 'freinage'; return; }
        // Pile entière prise : rien n'oblige à finir ce recul. On y repense tout de suite, d'ici, dans une autre direction.
        if (dep.libre && !dep.direct) return;
        // Il est collé au robot (venu contre lui pendant un geste) : s'écarter, sans rien toucher, plutôt que
        // d'attendre qu'il parte. Vu au banc : un adversaire resté là 89 s, et 0 point.
        if (this.degager(t, pose, m.marges.arret_adversaire + 3)) return;
        if (!this.attente) { this.attente = true; this.note("l'adversaire barre mon recul : j'attends qu'il bouge", t); }
        this.statut = "L'adversaire barre mon recul : j'attends qu'il bouge";
        this.echec = [sig, this.revoir(t)]; this.phase = 'attente'; this.tAction = t + 0.5; return;
      }
      this.tRepli = t;
      this.lancer(t, { type: 'attendre', e: null, cible: null, pierre: null, titre: dep.recul ? 'Recul' : "Rien de possible d'ici : je m'arrête" });
      this.plan = { type: 'attendre' }; this.margePlan = null; this.partir(t, dep, [D], null, []); return;
    }
    if (!this.attente) { this.attente = true; this.note("aucune action possible : j'attends que l'adversaire bouge", t); }
    this.statut = "Aucune action possible : j'attends que l'adversaire bouge";
    this.echec = [sig, this.revoir(t)]; this.phase = 'attente'; this.tAction = t + 0.5;
  }
  /* Rien n'est possible : quand y repenser si rien ne change ? Dans 5 s, ou dès que la patience permet autre chose. */
  revoir(t) {
    // Aussi à l'heure de rentrer, un peu avant (le robot chargé cherche alors quoi poser par terre pour pouvoir
    // passer), et à l'instant où il devra lâcher s'il a trouvé quoi.
    const t0 = t - this.attendu(t), fin = t + this.reste(t) - this.tRet;
    const l = [t0 + PATIENCE, t0 + PATIENCE_PERTE, fin - FENETRE_DELESTER, fin].map(x => x + 0.1).filter(x => x > t + 0.4);
    if (this.delesteA !== null && this.delesteA > t) l.push(Math.max(this.delesteA, t + 0.4) + 0.1);
    if (this.tRien !== null && this.tRien + T_BLOQUE + 0.1 > t + 0.4) l.push(this.tRien + T_BLOQUE + 0.1);
    return Math.min(t + 5, ...l);
  }
  /* Depuis combien de temps rien ne bouge : depuis que le robot n'a plus rien à faire, ou depuis que
     l'adversaire est immobile si c'est plus ancien. Un adversaire arrêté depuis longtemps (en panne,
     garé) ne repartira sans doute pas : inutile de l'attendre encore. Sans adversaire : 0 tant que le
     robot a quelque chose à faire. */
  attendu(t) {
    const r = this.monde.adversaire ? this.advRef : null;
    if (this.tRien === null) return r ? t - r.t : 0;
    return t - (r ? Math.min(this.tRien, r.t) : this.tRien);
  }
  /* L'adversaire (là où il est, ou là où il sera dans 0,5 s) touche-t-il ce bout de chemin ?
     S'il est déjà plus près que la marge (immobile, venu se coller au robot), seul un mouvement qui en
     rapproche est barré : s'en éloigner, ou longer son côté à 1 cm au moins, libère le robot. La garde suit
     la même règle. Sans cela le robot attendait qu'il parte : jusqu'à 40 s perdues dans un match du banc. */
  barre(l) {
    const m = this.monde, mg = m.marges.arret_adversaire + 3, bruts = this.planif.advs(), advs = bruts.map(r => gonfle(r, mg)), parts = m.empreinteRobot();
    const ecart = q => Math.min(...bruts.map(a => Math.min(...parts.map(r => distanceRects(place(r, q), a)))));
    const d0 = bruts.length ? ecart(l[0]) : Infinity, colle = d0 < mg && !m.advPrevu;
    for (let i = 0; i + 1 < l.length; i++) {
      const L = hyp(l[i + 1][0] - l[i][0], l[i + 1][1] - l[i][1]), n = Math.max(1, Math.ceil(L / 25), Math.ceil(Math.abs(ecartCap(l[i + 1][2], l[i][2])) / 3));
      for (let k = 0; k <= n; k++) {
        const q = interpoler(l[i], l[i + 1], k / n);
        if (!advs.some(z => parts.some(r => chevauchent(place(r, q), z)))) continue;
        if (!colle) return true;
        if (i + k > 0 && ecart(q) < (d0 >= 10 ? d0 - 0.5 : d0 + 0.5)) return true;
      }
    }
    return false;
  }
  /* L'adversaire est à moins de la marge d'arrêt : s'en écarter sans rien toucher, de 16 cm si possible,
     sinon de 11, 7 ou 4 cm (coincé entre lui et des pierres, un petit pas de côté suffit souvent), dans la
     direction qui s'en éloigne le mieux. Sans cela, aucun chemin ne peut partir d'ici. */
  degager(t, pose, seuil = this.monde.marges.arret_adversaire) {
    const m = this.monde, adv = m.adversaire, ecart = q => Math.min(...m.empreinte(q).map(r => distanceRects(r, adv)));
    const d = ecart(pose);
    if (d >= seuil) return false;
    const base = deg(Math.atan2(pose[1] - adv.cy, pose[0] - adv.cx));
    this.planif.lire(m);
    for (const L of ECARTS) for (const da of [0, 30, -30, 60, -60, 90, -90, 15, -15, 45, -45, 75, -75]) {
      if (L === ECARTS[0] && Math.abs(da) % 30) continue;                  // à 16 cm, les 7 directions d'origine
      const q = [pose[0] + L * Math.cos(rad(base + da)), pose[1] + L * Math.sin(rad(base + da)), pose[2]];
      if (q[0] < BORD || q[0] > TX - BORD || q[1] < BORD || q[1] > TY - BORD || ecart(q) < d + 30) continue;
      if (!this.planif.troncon(pose, q, MARGE_ETROITE, [], null, [0, null, 30, this.planif.bordDepart(pose)])) continue;
      this.lancer(t, { type: 'degager', e: null, cible: null, pierre: null, titre: "Je m'écarte de l'adversaire" });
      this.plan = { P: q, Q: q, ids: [], type: 'degager' }; this.margePlan = null;
      this.note("l'adversaire est collé à moi : je m'écarte", t);
      this.partir(t, { pose, prefixe: [pose], excl: [], debut: this.libreA }, [pose, q], null, []); return true;
    }
    return false;
  }
  /* Actions possibles, la plus rentable d'abord : points gagnés par seconde, moins les
     points qu'elle ferait perdre (une pile posée peut fermer l'accès à une autre zone). */
  /* Chargé, le robot ne peut pas rentrer dans la salle du trône (l'adversaire tient la porte, ou ses piles ne
     passent plus entre les murs) : que poser par terre, là où il est, pour que le reste passe ? Le moins
     possible : d'abord ce qui fait lâcher le moins de pierres (un côté, la came ou la face linteau), puis
     deux choses, trois, tout. Chaque chose est lâchée robot arrêté, puis le robot s'en écarte comme après
     une pose. Il ne le fait qu'au dernier moment : quand il reste juste le temps de lâcher puis de rentrer
     (durée comptée comme tempsRetour, plus MARGE_DELESTER). D'ici là, l'adversaire peut encore bouger.
     Faux s'il peut déjà rentrer tel quel, si même vide il ne passerait pas, ou s'il est trop tôt (delesteA :
     l'instant où il faudra lâcher). Rien de possible : on ne recalcule pas tant que rien n'a changé (sig). */
  delester(t, dep, sig) {
    const m = this.monde, D = dep.pose, fin = r => { this.planif.lire(m); return r; };
    this.delesteA = null;
    if (this.delesteVu === sig) return false;
    if (this.rentrerait(m, D)) return fin(false);
    const vide = m.copie(); for (const q of vide.pierres) if (q.etat === 'portee') q.etat = 'ailleurs';
    if (!this.rentrerait(vide, D)) { this.delesteVu = sig; return fin(false); }
    const G = GROUPES.map(g => g.filter(e => !m.vide(e))).filter(g => g.length), suites = [];
    const combien = s => s.reduce((n, g) => n + g.reduce((k, e) => k + m.portees(e).length, 0), 0);
    const ajouter = (s, reste) => { if (s.length) suites.push(s); for (const g of reste) ajouter([...s, g], reste.filter(x => x !== g)); };
    ajouter([], G);
    const ordre = suites.map((s, i) => [combien(s), s.length, i, s]).sort((x, y) => x[0] - y[0] || x[1] - y[1] || x[2] - y[2]).map(x => x[3]);
    for (const s of ordre) {
      let w = m, pos = D, premier = null;
      for (const g of s) { const r = this.ouLacher(w, pos, g, false); if (!r) { premier = null; break; } if (!premier) premier = r; w = r.w; pos = r.Q; }
      const r = premier && this.rentrerait(w, pos); if (!r) continue;
      const v = Math.max(50, 0.5 * this.cond.v); let duree = 3 + T_LACHER * s.length;
      for (let i = 1; i < r.chemin.length; i++) { const a = r.chemin[i - 1], b = r.chemin[i]; duree += hyp(b[0] - a[0], b[1] - a[1]) / v + Math.abs(rad(ecartCap(b[2], a[2]))) + 0.5; }
      if (!this.deleste && this.reste(t) > duree + MARGE_DELESTER) {                        // pas encore : on y revient à cet instant
        this.delesteA = t + this.reste(t) - duree - MARGE_DELESTER; return fin(false);
      }
      const quoi = s[0].map(e => NOM_EMPL[e]).join(' et '), n = premier.ids.length;
      this.planif.lire(m);
      this.lancer(t, { type: 'delester', e: null, cible: null, pierre: null, empls: s[0], u: premier.u, d: premier.d, titre: `Par terre : ${quoi}` });
      this.plan = { type: 'delester' }; this.margePlan = null; this.tRetour = -9;
      this.note(`chargé, je ne peux pas rentrer : je pose par terre ${quoi} (${n} pierre${n > 1 ? 's' : ''})`, t);
      this.partir(t, dep, [D], premier.P === D ? null : premier.P, []);
      return true;
    }
    this.delesteVu = sig;
    return fin(false);
  }
  /* Bloqué depuis 7 s : le plus petit lot de pierres à poser par terre pour qu'une pose redevienne possible
     (tout de suite, ou après une prise ou un quart de tour). Le robot ne lâche rien si cela ne débloque rien.
     Un groupe à la fois : après le premier, la question est reposée. */
  lacherPourAvancer(t, dep, sig, mieuxQue = -1) {
    const m = this.monde, D = dep.pose;
    if (this.lacheVu === sig) return false;
    const G = LACHERS.filter(g => !m.vide(g[0])), lots = [], ose = !this.rentreVide(m, D);
    const combien = s => s.reduce((n, g) => n + g.reduce((k, e) => k + m.portees(e).length, 0), 0);
    const ajouter = (s, reste) => { if (s.length) lots.push(s); reste.forEach((g, i) => ajouter([...s, g], reste.slice(i + 1))); };
    ajouter([], G);
    const ordre = lots.map((s, i) => [combien(s), s.length, i, s]).sort((x, y) => x[0] - y[0] || x[1] - y[1] || x[2] - y[2]).map(x => x[3]);
    for (const s of ordre) {
      let w = m, pos = D, premier = null;
      for (const g of s) { const r = this.ouLacher(w, pos, g); if (!r) { premier = null; break; } if (!premier) premier = r; w = r.w; pos = r.Q; }
      // Ce lâcher doit laisser plus à marquer que la pose encore possible, et permettre vraiment une pose ensuite.
      if (!premier || (mieuxQue >= 0 && this.potentiel(w) <= mieuxQue) || !this.avancerait(t + T_LACHER * s.length, w, pos, SUITE_BLOQUE, ose)) continue;
      const quoi = s[0].map(e => NOM_EMPL[e]).join(' et '), n = premier.ids.length;
      this.planif.lire(m);
      this.lancer(t, { type: 'delester', e: null, cible: null, pierre: null, empls: s[0], u: premier.u, d: premier.d, avance: true, titre: `Bloqué : je pose par terre ${quoi}` });
      this.plan = { type: 'delester' }; this.margePlan = null;
      this.note(`bloqué depuis ${T_BLOQUE} s : je pose par terre ${quoi} (${n} pierre${n > 1 ? 's' : ''}) pour pouvoir avancer`, t);
      this.partir(t, dep, [D], premier.P === D ? null : premier.P, []);
      return true;
    }
    this.planif.lire(m); this.lacheVu = sig;
    return false;
  }
  /* Vide, le robot pourrait-il rentrer d'ici ? Comme pourraRentrer : la question ne se pose que quand
     l'adversaire est garé à moins de 900 mm de notre porte. Si oui, il ne lâche rien pour une pose qui
     l'enfermerait dehors (vu au banc : 8 points de mur gagnés, les 10 du retour perdus). Si non, il n'a
     plus rien à perdre de ce côté. */
  rentreVide(m, pos) {
    const adv = m.adversaire, porte = murs(m.couleur).P;
    if (!adv || !this.advFixe || hyp(adv.cx - porte.cx, adv.cy - porte.cy) > 900 || this.chezSoi(pos)) return true;
    const m2 = m.copie(); for (const q of m2.portees()) q.etat = 'ailleurs';
    const buts = this.poses(m2, RETOUR).map(x => x.Q);
    return buts.length > 0 && !!this.planif.planifier(m2, pos, buts, { margeAdv: m.marges.arret_adversaire + 2 });
  }
  /* Où lâcher ce groupe pour avancer : sur place, sinon après une glissade en ligne droite de 10 à 30 cm, sans
     tourner. Renvoie { w, P, u, d, Q, ids } : le monde après le lâcher, l'endroit du lâcher, l'écart ensuite. */
  ouLacher(m, pos, g, avance = true) {
    const arret = m.adversaire ? m.marges.arret_adversaire : null;
    for (const [dx, dy] of GLISSADES) {
      const [x, y] = versTable(pos, dx, dy), P = dx || dy ? [x, y, pos[2]] : pos;
      if (P !== pos) { this.planif.lire(m); if (m.collisions(P, MARGE_ETROITE, [], null).length || !this.planif.troncon(pos, P, MARGE_ETROITE, [], arret, null)) continue; }
      const w = m.copie(), r = this.lacher(w, P, g, avance);
      if (r) return { ...r, w, P };
    }
    return null;
  }
  /* Dans ce monde imaginé, de là, le robot pourrait-il poser quelque chose (l'adversaire restant où il est) ?
     Tout de suite, ou après au plus `n` actions sans point (une prise, un quart de tour de la came).
     C'est la vraie décision qui est rejouée à blanc : mêmes places, mêmes marges, mêmes vérifications. */
  avancerait(t, w, pos, n, ose) {
    const m0 = this.monde, garde = [this.aPlan, this.ose, this.blanc];
    this.monde = w; this.aPlan = null; this.ose = ose; this.blanc = true;
    try {
      if (!this.poses(w, RETOUR).length) return false;          // des pierres lâchées qui boucheraient la salle du trône
      const dep = { pose: pos, prefixe: [pos], excl: [] }, tous = this.choix(t, pos).filter(c => c.gain > 0);
      for (const c of tous) if (c.a.type === 'poser' && this.essayer(t, dep, c.a)) return true;
      if (n <= 0) return false;
      let k = 0;
      for (const c of tous) {
        if (c.a.type === 'poser') continue;
        if (++k > 3) break;
        const o = this.essayer(t, dep, c.a); if (!o) continue;
        const w2 = w.copie(), ici = o.R || o.Q;
        if (c.a.type === 'basculer') w2.basculer(c.a.e); else w2.prendre(c.a.e, o.ids, o.P);
        const d = hyp(ici[0] - pos[0], ici[1] - pos[1]) / (0.55 * this.cond.v) + (c.a.type === 'basculer' ? T_BASCULE : T_GESTE);
        if (this.avancerait(t + d, w2, ici, n - 1, ose)) return true;
      }
      return false;
    } finally { this.monde = m0; [this.aPlan, this.ose, this.blanc] = garde; this.planif.lire(m0); }
  }
  /* Dans ce monde, le robot en `pos` lâche ces emplacements puis s'en écarte (de côté pour une pile de mur, en
     arrière pour la came) : { u, d, Q, ids }. Null si une pierre lâchée ferait baisser le score (tombée dans
     une zone déjà construite, elle peut défaire une porte), ou s'il ne peut pas s'écarter. */
  lacher(w, pos, g, avance = false) {
    const s0 = w.score(null), ids = [];
    for (const e of g) ids.push(...w.poser(e, pos));
    const s1 = w.score(null);
    if (s1.construction < s0.construction) return null;
    // Pour avancer : les pierres lâchées ne doivent prendre aucune zone encore libre (la porte, une tour).
    if (avance && [...s1.occupees].some(z => !s0.occupees.has(z))) return null;
    // Ni tomber dans la salle du trône : le robot ne pourrait plus y rentrer en entier.
    if (avance) { const [x0, y0, x1, y1] = salle(w.couleur), sa = rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0); if (w.pierres.some(p => ids.includes(p.id) && chevauchent(rectPierre(p), sa, 0))) return null; }
    const [ux, uy] = EMPL[g[0]].deg, d0 = ux !== 0 ? w.marges.approche_face : w.marges.approche, arret = w.adversaire ? w.marges.arret_adversaire : null;
    this.planif.lire(w);
    for (const f of ux !== 0 || avance ? [1, 0.75, 0.5, 0.25] : [1, 0.75, 0.5]) {
      const [x, y] = versTable(pos, ux * d0 * f, uy * d0 * f), Q = [x, y, pos[2]];
      if (!w.collisions(Q, MARGE_ETROITE, [], null).length && this.planif.troncon(pos, Q, 0, ids, arret, null)) return { u: [ux, uy], d: d0 * f, Q, ids };
    }
    return null;
  }
  /* De là, chargé comme il l'est dans ce monde, le robot peut-il rejoindre la salle du trône ? */
  rentrerait(w, pos) {
    const buts = this.poses(w, RETOUR).map(o => o.Q); if (!buts.length) return null;
    const margeAdv = w.adversaire ? w.marges.arret_adversaire + 2 : null;
    return this.planif.planifier(w, pos, buts, { margeAdv }) || this.planif.planifier(w, pos, buts, { marge: MARGE_ETROITE, margeAdv });
  }
  choix(t, pose) {
    const m = this.monde, reste = this.reste(t), zl = zonesLibres(m), out = [], v = 0.55 * this.cond.v;
    const trajet = l => Math.min(...l.map(o => hyp(o.P[0] - pose[0], o.P[1] - pose[1]) / v + Math.abs(rad(ecartCap(o.P[2], pose[2])))));
    const plafond = x => 8 * Math.max(0, Math.floor(x / T_POSE)), avant = this.potentiel(m);
    const poser = (a, points) => {
      const l = this.poses(m, a); if (!l.length) return;
      const T = trajet(l) + T_GESTE; if (T > reste + 2) return;
      const m2 = m.copie(); m2.poser(a.e, l[0].P, l[0].ids); m2.suivre(pose);
      // Après cette pose : si plus rien de ce qui reste à bord ne peut être posé, c'est une impasse.
      const apres = this.impasse(m2) ? 0 : this.potentiel(m2);
      const perte = Math.max(0, Math.min(avant, plafond(reste)) - points - Math.min(apres, plafond(reste - T)));
      out.push({ a, gain: points, perte, taux: (points - perte) / T, T, apres: Math.min(apres, plafond(reste - T)) });
    };
    for (const e of ['avant', ...COTES]) {
      const l = m.portees(e); if (!l.length) continue;
      if (!l[0].debout) for (const z of zl.murs) poser({ type: 'poser', e, cible: z, pierre: null, titre: `Mur ${z} (${NOM_EMPL[e]})` }, l.length + 5);
      else for (const c of ['gauche', 'centre', 'droite']) if (pierreCame(l, c)) for (const z of zl.tours) poser({ type: 'poser', e, cible: z, pierre: c, titre: `Tour ${z}` }, 6);
    }
    // La porte : les 2 pierres des bouts de la came sur la zone de la porte, puis la pierre de la face linteau dessus (+20).
    const porte = porteAFaire(m, 'P'), linteauABord = !m.vide('arriere');
    if (porte === 'piliers') poser({ type: 'poser', e: 'avant', cible: 'P', pierre: 'piliers', titre: 'Piliers de la porte (les 2 pierres des bouts)' }, linteauABord ? 23 : 2);
    if (porte === 'linteau' && linteauABord) poser({ type: 'poser', e: 'arriere', cible: 'P', pierre: 'linteau', titre: 'Linteau : la porte est finie' }, 21);
    // Avec la pierre du linteau à bord, les 2 pierres des bouts de la came sont les piliers : en poser une sur une
    // tour (6 points), c'est perdre la porte (23). Vu chez Jean : le linteau pris, puis 2 tours, et plus de porte.
    if (porte === 'piliers' && linteauABord && pierreCame(m.portees('avant'), 'gauche') && pierreCame(m.portees('avant'), 'droite'))
      for (const c of out) if (c.a.type === 'poser' && c.a.e === 'avant' && c.a.cible !== 'P' && (c.a.pierre === 'gauche' || c.a.pierre === 'droite') && c.perte < 21) { c.taux -= (21 - c.perte) / c.T; c.perte = 21; }
    const came = m.portees('avant'), couchee = came.length > 0 && !came[0].debout, piles = COTES.filter(e => !m.vide(e)).length;
    const debout = came.filter(p => p.debout).length, tPoses = T_POSE * (piles + (couchee ? 3 : debout));
    if (couchee && m.peutBasculer() && zl.tours.length) {
      const a = { type: 'basculer', e: 'avant', cible: null, pierre: null, titre: 'Quart de tour de la came' }, l = this.poses(m, a);
      const T = (basculePossible(m, pose) ? 0 : l.length ? trajet(l) : 1e9) + 1;
      if (T + T_POSE < reste) out.push({ a, gain: 6, perte: 0, taux: 6 / (T + T_GESTE) });
    }
    const M = murs(m.couleur), Tt = tours(m.couleur), loin = (c, l) => Math.min(...l.map(([x, y]) => hyp(x - CARRIERES[c][0], y - CARRIERES[c][1]))) / v;
    const prendre = (e, gain, tApres, lieux, tAutres = tPoses) => {
      for (const c of Object.keys(CARRIERES)) {
        const a = { type: 'prendre', e, cible: c, pierre: null, titre: `Prendre ${c.replace(/_/g, ' ')} (${NOM_EMPL[e]})` }, l = this.poses(m, a);
        if (!l.length) continue;
        const T = trajet(l) + T_GESTE + loin(c, lieux) + tApres;
        if (T + tAutres < reste) out.push({ a, gain, perte: 0, taux: gain / T });
      }
    };
    const mursLibres = zl.murs.filter(z => z !== 'P');
    if (mursLibres.length > piles) for (const e of COTES) if (m.vide(e)) prendre(e, 8, T_GESTE, mursLibres.map(z => [M[z].cx, M[z].cy]));
    // Carrières que le plan prévu compte encore prendre : on n'y touche pas pour autre chose.
    const reservees = new Set(this.nominal.filter(a => a.type === 'prendre').map(a => a.cible));
    // (La prise que le plan prévoit lui-même, au même emplacement, reste proposée : quand le robot est bloqué
    // avant la fin du 1er voyage, il peut commencer le 2e par là.)
    const prevue = x => this.nominal.some(b => b.type === 'prendre' && b.e === x.e && b.cible === x.cible);
    const reservee = x => reservees.has(x.cible) && !prevue(x);
    const sauf = (f) => { const avant = out.length; f(); for (let i = out.length - 1; i >= avant; i--) if (reservee(out[i].a)) out.splice(i, 1); };
    // Came vide : une pile pour les tours libres, et pour les piliers si la porte reste à faire.
    const n = Math.min(porte === 'piliers' ? 1 : 3, zl.tours.length), pPorte = porte === 'piliers' ? 23 : 0;
    if (!came.length && (n || pPorte)) sauf(() => prendre('avant', 6 * n + pPorte, 1 + (n + (pPorte ? 2 : 0)) * T_POSE, [...zl.tours.map(z => Tt[z]), [M.P.cx, M.P.cy]]));
    // Face linteau vide : la pierre du haut d'une carrière, si la porte reste à faire.
    // Temps compté : aller la prendre, revenir à la porte, piliers puis linteau (T_PORTE_LOIN), rentrer (D_RETOUR) ;
    // avant les piliers, les piles de côté doivent être parties (une pose chacune ; la pierre du milieu de la
    // came peut rester à bord) ; came vide, il faut encore la charger. Si la came n'a plus ses 2 pierres des bouts, la porte
    // demandera un autre chargement : ancien compte, large.
    if (!linteauABord && porte) {
      const bouts = !came.length || (couchee ? came.length === 3 : !!pierreCame(came, 'gauche') && !!pierreCame(came, 'droite'));
      const tAv = T_POSE * piles + (couchee ? 1 : 0) + (came.length ? 0 : T_GESTE + 2) + D_RETOUR;
      const n0 = out.length;
      if (bouts) prendre('arriere', 10, T_PORTE_LOIN, [[M.P.cx, M.P.cy]], tAv); else prendre('arriere', 10, 2 * T_POSE, [[M.P.cx, M.P.cy]]);
      // Les piliers sans cette pierre ferment le château pour 2 points : tant qu'il reste le temps d'aller la
      // chercher (dans n'importe quelle carrière, celle du plan comprise), ils coûtent les 21 points du linteau.
      if (out.length > n0) for (const c of out) if (c.a.pierre === 'piliers' && c.perte < 21) { c.taux -= (21 - c.perte) / c.T; c.perte = 21; }
      for (let i = out.length - 1; i >= n0; i--) if (reservee(out[i].a)) out.splice(i, 1);
    }
    return out.sort((p, q) => q.taux - p.taux);
  }
  /* L'adversaire, garé (immobile depuis 2 s), empêche-t-il ce geste ? `parts` : la hitbox du robot. */
  empeche(parts, o) {
    const m = this.monde;
    if (!this.advFixe || !m.adversaire) return false;
    const adv = gonfle(m.adversaire, m.marges.arret_adversaire), n = Math.max(1, Math.ceil(hyp(o.P[0] - o.Q[0], o.P[1] - o.Q[1]) / 20));
    for (let i = 0; i <= n; i++) { const q = interpoler(o.Q, o.P, i / n); if (parts.some(r => chevauchent(place(r, q), adv))) return true; }
    return false;
  }
  /* Vrai si le robot porte encore quelque chose et ne peut rien en poser tout de suite, tel
     qu'il est chargé (la came couchée compte si elle peut tourner). */
  impasse(m) {
    const zl = zonesLibres(m), parts = m.empreinteRobot(), came = m.portees('avant');
    // 8 mm de jeu exigés ici : une pierre posée à 5 mm près ne doit pas suffire à tout bloquer.
    const tout = a => this.poses(m, a).some(o => !this.empeche(parts, o) && !m.collisions(o.P, MARGE_POSE, [], null).length);
    let charge = false;
    for (const e of COTES) if (!m.vide(e)) { charge = true; if (zl.murs.some(z => tout({ type: 'poser', e, cible: z, pierre: null }))) return false; }
    if (came.length) {
      charge = true;
      if (!came[0].debout) { if (m.peutBasculer() || zl.murs.some(z => tout({ type: 'poser', e: 'avant', cible: z, pierre: null }))) return false; }
      else for (const c of ['gauche', 'centre', 'droite']) if (pierreCame(came, c) && zl.tours.some(z => tout({ type: 'poser', e: 'avant', cible: z, pierre: c }))) return false;
    }
    return charge;
  }
  /* Points que le robot peut encore marquer avec ce qu'il porte, une seule chose par zone :
     chaque pile de côté dans une zone de mur (pas la porte, réservée à la fin), chaque pierre
     de la came sur une tour, à condition que les piles avant puissent partir (sinon la came
     ne peut pas tourner). Chaque chose est regardée seule : c'est un maximum. */
  potentiel(m, came = true, adv = true) {
    const zl = zonesLibres(m), piles = [], devant = [], pierres = [];
    const ok = (seul, a) => { const parts = seul.empreinteRobot(); return this.poses(seul, a).some(o => !adv || !this.empeche(parts, o)); };
    for (const e of COTES) {
      if (m.vide(e)) continue;
      const seul = this.seul(m, e), z = zl.murs.filter(z => z !== 'P' && ok(seul, { type: 'poser', e, cible: z, pierre: null }));
      piles.push(z); if (e.endsWith('avant')) devant.push(z);
    }
    if (came && m.portees('avant').length && couplage(devant) === devant.length) {
      const seul = this.seul(m, 'avant');
      for (const c of ['gauche', 'centre', 'droite']) if (pierreCame(seul.portees('avant'), c)) pierres.push(zl.tours.filter(z => ok(seul, { type: 'poser', e: 'avant', cible: z, pierre: c })));
    }
    return 8 * couplage(piles) + 6 * couplage(pierres);
  }
  /* Piles de côté à bord que le plan ne prévoit plus de poser nulle part (leur zone est prise). */
  orphelines(m, plan) {
    const libres = zonesLibres(m).murs;
    return COTES.filter(e => !m.vide(e) && !plan.some(b => b.type === 'poser' && b.e === e && libres.includes(b.cible)));
  }
  /* Où tourner la came, vu de là : sur place si le robot est dans la cour ; sinon à l'un des endroits
     prévus, ceux de l'intérieur seulement s'il y est déjà (chargé, il ne passe pas la porte du château). */
  lieuBascule(w, pos) {
    if (basculePossible(w, pos)) return pos;
    const dedans = interieur(w.couleur, pos), o = this.poses(w, { type: 'basculer', e: 'avant', cible: null, pierre: null }).find(o => dedans || !interieur(w.couleur, o.P));
    return o ? o.P : null;
  }
  /* Parmi ces poses, celle dont le point d'approche est le plus près de là (celle que le planificateur
     choisit le plus souvent) ; la première en cas d'égalité. */
  proche(l, pos) {
    let o = null, d = Infinity;
    for (const x of l) { const dx = hyp(x.Q[0] - pos[0], x.Q[1] - pos[1]); if (dx < d - 1e-6) { o = x; d = dx; } }
    return o;
  }
  /* Pose dans ce monde (la pierre du linteau sort d'abord de sa glissière). */
  deposer(w, a, o) {
    if (a.pierre === 'linteau') for (const p of w.portees(a.e)) p.rel = [p.rel[0] - SORTIE_LINTEAU, p.rel[1], p.rel[2]];
    w.poser(a.e, o.P, o.ids);
  }
  /* Le robot déroule dans sa tête la suite du plan, sans adversaire, comme le fait decider : à chaque
     fois la première action du plan faisable ; une pile que le plan ne prévoit plus nulle part est
     posée avant de repartir chercher des pierres ; une pierre restée sur la came va, en dernier
     recours, sur une tour libre. Renvoie [temps écoulé, points gagnés] après chaque action.
     C'est ce qui montre qu'un changement d'ordre coûte plus tard : une tour du fond ne se pose plus
     quand ses deux murs voisins sont là, et la came qui garde une pierre ne se recharge pas (plus de porte). */
  suite(m, plan, pose) {
    const k = m.signature() + '|' + (interieur(m.couleur, pose) ? 1 : 0) + '|' + plan.map(a => [a.type, a.e, a.cible, a.pierre].join()).join(';');
    let f = this.memoSuite.get(k); if (f) return f;
    const w = m.copie(), s0 = m.score(null).construction; let L = plan, pos = pose, T = 0; f = [];
    const fait = (a, d) => { T += d; f.push([T, w.score(null).construction - s0]); L = planApres(L, a); };
    const poser = (a, o) => { this.deposer(w, a, o); pos = o.R || o.Q; fait(a, D_POSER); };
    const pose1 = a => this.proche(this.poses(w, a), pos);
    for (let n = 0; n < 60; n++) {
      let i = -1, o = null, lieu = null;
      for (let j = 0; j < L.length && i < 0; j++) {
        const a = L[j]; if (!this.faisable(a, w)) continue;
        if (a.type === 'basculer') { lieu = this.lieuBascule(w, pos); if (lieu) i = j; }
        else { o = pose1(a); if (o) i = j; }
      }
      if (i < 0 || L[i].type === 'prendre') {         // une pile que le plan ne prévoit plus : d'abord
        const libres = zonesLibres(w).murs.filter(z => z !== 'P'); let x = null;
        for (const e of this.orphelines(w, L)) {
          for (const z of libres) { const b = { type: 'poser', e, cible: z, pierre: null }, y = pose1(b); if (y) { x = [b, y]; break; } }
          if (x) break;
        }
        if (x) { poser(x[0], x[1]); continue; }
      }
      if (i < 0) {                                    // dernier recours : une pierre restée debout sur la came
        const came = w.portees('avant'), libres = zonesLibres(w).tours; let x = null;
        if (came.length && came[0].debout) for (const c of ['gauche', 'centre', 'droite']) {
          if (!pierreCame(came, c)) continue;
          for (const z of libres) { const b = { type: 'poser', e: 'avant', cible: z, pierre: c }, y = pose1(b); if (y) { x = [b, y]; break; } }
          if (x) break;
        }
        if (!x) break;
        poser(x[0], x[1]); continue;
      }
      const a = L[i];
      if (a.type === 'basculer') { const d = lieu === pos ? D_BASCULE : D_BASCULE_AILLEURS; w.basculer(a.e); pos = lieu; fait(a, d); }
      else if (a.type === 'prendre') { w.prendre(a.e, o.ids, o.P); pos = o.Q; fait(a, D_PRENDRE); }
      else poser(a, o);
    }
    // Les piles de côté encore à bord : une par mur libre où elle peut aller.
    const n = this.potentiel(w, false, false) / 8, pts = w.score(null).construction - s0;
    for (let j = 1; j <= n; j++) f.push([T + j * D_POSER, pts + 8 * j]);
    if (this.memoSuite.size > 3000) this.memoSuite.clear();
    this.memoSuite.set(k, f);
    return f;
  }
  /* Points que cette pose ferait perdre à la suite du plan : ce que la suite rapporterait d'ici, moins
     ce que rapportent cette pose puis la suite déroulée après elle. Seul compte ce qui tient dans le temps restant. */
  pertePlan(c, pose, t) {
    const m = this.monde, o = this.proche(this.poses(m, c.a), pose); if (!o) return 0;
    const budget = this.reste(t) - D_RETOUR, m2 = m.copie(); this.deposer(m2, c.a, o);
    const v = (f, b) => { let x = 0; for (const [T, p] of f) { if (T > b) break; x = p; } return x; };
    const g = m2.score(null).construction - m.score(null).construction;
    return Math.max(0, v(this.suite(m, this.nominal, pose), budget) - g - v(this.suite(m2, planApres(this.nominal, c.a), o.R || o.Q), budget - D_POSER));
  }
  /* Le même monde où le robot ne porterait que cet emplacement (came : pierres debout). */
  seul(m, e) {
    const s = m.copie(); for (const p of s.pierres) if (p.etat === 'portee' && p.empl !== e) p.etat = 'ailleurs';
    if (e === 'avant' && !s.portees(e)[0].debout) s.basculer(e);
    return s;
  }
  /* Poses possibles pour cette action dans ce monde, sans compter l'adversaire : {P, Q, ids}.
     Ne dépend pas de l'endroit où est le robot : gardé en mémoire. */
  poses(m, a) {
    const k = m.signature() + '|' + [a.type, a.e, a.cible, a.pierre].join();
    let l = this.memo.get(k);
    if (!l) {
      l = [];
      for (const [P, ids] of posesAction(m, a)) {
        const ex = this.ignorees(m, a, ids), Q = this.valable(m, a, P, ids, ex); if (!Q) continue;
        l.push({ P, Q, ids, ex });
        if (a.pierre === 'piliers') {                  // la même pose, abordée de dehors (R : où reculer ensuite)
          const [x, y] = versTable(P, ENTREE_PORTE, 0), E = [x, y, P[2]];
          if (!m.collisions(E, m.marges.planification, [], null).length && this.planif.troncon(E, P, MARGE_PORTE, ex, null, null)) l.push({ P, Q: E, R: Q, ids, ex });
        }
      }
      if (this.memo.size > 5000) this.memo.clear();
      this.memo.set(k, l);
    }
    return l;
  }
  /* Cette pose est-elle possible (sans compter l'adversaire) ? Renvoie son point d'approche. */
  /* Pierres que le robot a le droit de frôler dans la dernière ligne droite : la pile qu'il prend ;
     pour le linteau, les piliers (la pierre passe au-dessus). */
  ignorees(m, a, ids) { return a.type === 'prendre' ? ids : a.pierre === 'linteau' ? piliers(m, a.cible).map(p => p.id) : []; }
  valable(m, a, P, ids, ex) {
    if (P[0] < BORD || P[0] > TX - BORD || P[1] < BORD || P[1] > TY - BORD) return null;
    // La zone de la porte ferme le château : on n'y pose que de l'intérieur, pour pouvoir rentrer,
    // et seulement en dernier : une fois la porte fermée, le robot ne sort plus avec une pile.
    // (La pierre du linteau, à l'arrière, peut rester à bord pendant qu'on pose les piliers.)
    // Pour les piliers et le linteau, la pierre du milieu de la came peut rester à bord aussi : quand le temps
    // manque, la porte (23 points) passe avant la tour (6), et cette pierre ira sur sa tour ensuite s'il en reste.
    if (a.type === 'poser' && a.cible === 'P' && ((m.couleur === 'jaune' ? P[0] : TX - P[0]) > 850
      || m.portees().some(p => !ids.includes(p.id) && !(p.empl === 'arriere' && a.e !== 'arriere') && !(a.pierre && p.empl === 'avant' && p.debout)))) return null;
    this.planif.lire(m);
    if (m.collisions(P, 0, ex, null).length) return null;
    if (a.type === 'basculer' && !balayageLibre(m, P)) return null;
    return this.approche(m, a, P, ex);
  }
  /* Se placer au plus près d'une action que l'adversaire empêche pour l'instant : le chemin est calculé
     sans lui, et suivi jusqu'à 250 mm de l'endroit où il gêne. Faux s'il n'y a pas au moins 200 mm à gagner. */
  seRapprocher(t, dep, actions) {
    const m = this.monde, ma = m.marges, parts = m.empreinteRobot();
    if (t - this.tRapproche < 1.5) return false;
    const advs = [gonfle(m.adversaire, ma.adversaire + 20)]; if (m.advPrevu) advs.push(gonfle(m.advPrevu, ma.adversaire + 20));
    for (const a of actions.slice(0, 4)) {
      const l = a.type === 'basculer' ? [] : this.poses(m, a); if (!l.length) continue;
      const r = this.planif.planifier(m, dep.pose, l.map(o => o.Q), { margeAdv: null });
      if (!r) continue;
      // Distance, le long du chemin, du premier endroit où l'adversaire gêne.
      const ch = r.chemin; let d = 0, bloc = Infinity;
      for (let i = 0; i + 1 < ch.length && bloc === Infinity; i++) {
        const L = hyp(ch[i + 1][0] - ch[i][0], ch[i + 1][1] - ch[i][1]), n = Math.max(1, Math.ceil(L / 25), Math.ceil(Math.abs(ecartCap(ch[i + 1][2], ch[i][2])) / 5));
        for (let k = 0; k <= n; k++) { const q = interpoler(ch[i], ch[i + 1], k / n); if (advs.some(z => parts.some(r => chevauchent(place(r, q), z)))) { bloc = d + L * k / n; break; } }
        d += L;
      }
      const arret = Math.min(bloc, d) - 250;
      if (bloc === Infinity || arret < 200) continue;
      // Le chemin, coupé à cette distance.
      const coupe = [ch[0]]; let fait = 0;
      for (let i = 0; i + 1 < ch.length; i++) {
        const L = hyp(ch[i + 1][0] - ch[i][0], ch[i + 1][1] - ch[i][1]);
        if (fait + L >= arret && L > 1e-6) { coupe.push(interpoler(ch[i], ch[i + 1], (arret - fait) / L)); break; }
        coupe.push(ch[i + 1]); fait += L;
      }
      this.lancer(t, { type: 'attendre', e: null, cible: null, pierre: null, rapproche: true, titre: `Je me rapproche (${a.titre})` });
      this.plan = { type: 'attendre' }; this.margePlan = ma.adversaire; this.tRapproche = t;
      this.note(`l'adversaire gêne « ${a.titre} » : je me rapproche en attendant`, t);
      this.partir(t, dep, coupe, null, []);
      return true;
    }
    return false;
  }
  /* La porte avant la tour ? Avec la pierre du linteau à bord, renvoie l'action du plan à faire d'abord :
     le linteau dès que ses piliers sont posés ; les piliers quand il ne reste pas le temps de poser avant
     eux la pierre du milieu de la came sur sa tour (avec 3 s de marge de plus si l'adversaire roule tout
     près), ou quand cette tour n'a plus de place. Sinon rien : l'ordre du plan (la tour, les piliers, le
     linteau). */
  porteDabord(t, pose) {
    const m = this.monde; if (m.vide('arriere')) return null;
    const etat = porteAFaire(m, 'P'), plan = x => this.nominal.find(b => b.type === 'poser' && b.cible === 'P' && b.pierre === x && this.faisable(b)) || null;
    if (etat === 'linteau') return plan('linteau');
    const pil = etat === 'piliers' ? plan('piliers') : null;
    if (!pil || m.portees('avant').length < 3 || COTES.some(e => !m.vide(e))) return null;
    const tour = this.nominal.find(b => b.type === 'poser' && b.e === 'avant' && b.cible !== 'P' && b.pierre === 'centre' && this.faisable(b)), l = tour ? this.poses(m, tour) : [];
    if (!l.length) return pil;
    const v = 0.55 * this.cond.v, tps = o => hyp(o.P[0] - pose[0], o.P[1] - pose[1]) / v + Math.abs(rad(ecartCap(o.P[2], pose[2])));
    const o = l.reduce((x, y) => tps(y) < tps(x) ? y : x), T = tps(o), adv = m.adversaire;
    // La tour se pose de dehors, à découvert : si l'adversaire roule à moins de 1,2 m de cette place, il peut
    // venir gêner (vu au banc : la porte perdue). Le robot garde alors 3 s de marge de plus.
    const risque = !!adv && !this.advFixe && hyp(adv.cx - o.P[0], adv.cy - o.P[1]) < D_RISQUE;
    return this.reste(t) < T + T_POSE + 1.5 + T_PORTE + D_RETOUR + (risque ? T_RISQUE : 0) ? pil : null;
  }
  /* Quart de tour de la came sans s'arrêter : le robot part tout de suite vers l'action suivante et la
     came tourne en route, à partir du premier endroit du chemin (à 200 mm d'ici au plus : après le
     recul, par exemple) d'où la pile reste au-dessus de la cour, sans rien toucher, pendant toute la
     seconde que dure le quart de tour. Sinon le robot fera le quart de tour à l'arrêt. */
  basculerEnRoulant(t, dep, ia) {
    const m = this.monde, came = m.portees('avant');
    const avant = came.map(p => [p, p.debout, p.rel, p.niveau]), v0 = this.cond.vitesse();
    let d0 = null;
    const verif = ch => {
      const pts = [];                                // un point tous les 20 mm (ou 5°) : [distance, pose]
      let d = 0;
      for (let i = 0; i + 1 < ch.length && d < 1000; i++) {
        const L = hyp(ch[i + 1][0] - ch[i][0], ch[i + 1][1] - ch[i][1]), n = Math.max(1, Math.ceil(L / 20), Math.ceil(Math.abs(ecartCap(ch[i + 1][2], ch[i][2])) / 5));
        for (let k = i ? 1 : 0; k <= n; k++) pts.push([d + L * k / n, basculePossible(m, interpoler(ch[i], ch[i + 1], k / n))]);
        d += L;
      }
      for (const debut of [0, 25, 50, 75, 100, 125, 150, 175, 200]) {
        // En 1 s, le robot fait au plus (sa vitesse à cet endroit) + 200 mm, et 50 mm de sécurité.
        const fin = debut + v0 + Math.sqrt(2 * DYN.a * debut) + 250;
        if (debut <= d && pts.every(([x, ok]) => x < debut - 1 || x > fin || ok)) { d0 = debut; return true; }
      }
      return false;
    };
    m.basculer('avant');
    // L'action suivante du plan, une fois la came tournée : une pierre de la came à poser.
    const suivante = this.porteDabord(t, dep.pose) || this.nominal.slice(ia + 1).find(b => this.faisable(b));
    const prevue = this.aPlan; this.aPlan = suivante || prevue;
    if (suivante && suivante.type === 'poser' && suivante.e === 'avant' && this.essayer(t, dep, suivante, verif)) {
      this.nominal.splice(ia, 1); this.bascule = { d0, L: longueur(this.cond.resteChemin(this.cond.pose)) }; this.basculeFin = Infinity;
      this.note('Quart de tour de la came, en roulant', t);
      return true;
    }
    for (const [p, debout, rel, niveau] of avant) { p.debout = debout; p.rel = rel; p.niveau = niveau; }
    this.aPlan = prevue;
    return false;
  }
  /* Cherche un chemin vers cette action et la lance. Faux si c'est impossible maintenant. */
  essayer(t, dep, a, verif = null) {
    const m = this.monde, adv = m.adversaire, ma = m.marges, pose = dep.pose;
    // Quart de tour de la came : sur place si le robot est (ou sera, après son recul) dans la cour.
    const ok = a.type === 'basculer' && basculePossible(m, pose) ? [{ P: pose, Q: pose, ids: [], ex: [] }] : this.poses(m, a);
    if (!ok.length) return false;
    // Écart à l'adversaire sur le chemin : la marge prévue si ça passe, sinon la marge d'arrêt + 2 mm.
    const ici = adv ? Math.min(...m.empreinte(pose).map(r => distanceRects(r, adv))) : 0;
    // Tant que le robot suit le plan prévu, ses poses sont les bonnes : inutile de vérifier qu'il en ressort.
    const sortie = a.type === 'poser' && (this.dejaDevie || this.aPlan !== a), refus = [];
    // Le point d'approche a été choisi sans regarder l'adversaire. S'il passe trop près de lui, la même
    // place s'aborde peut-être d'un peu plus près ou d'un peu plus loin (vu chez Jean : un recul de 10 cm
    // qui passait à 2 cm de l'adversaire garé, et le mur jamais posé ; à 7,5 cm il passait).
    // (Seulement quand il est garé : s'il roule encore, s'approcher de lui par un autre côté finit en contact.)
    let okAdv = ok;
    if (adv) {
      this.planif.lire(m);
      okAdv = ok.map(o => this.planif.troncon(o.Q, o.P, 0, o.ex || [], ma.arret_adversaire, null) ? o : this.advFixe ? this.autreApproche(m, a, o) : null).filter(Boolean);
    }
    for (const g of adv ? [ma.adversaire, ma.arret_adversaire + 2] : [null]) {
      const marge = g === null ? null : Math.min(g, Math.max(ma.arret_adversaire, ici - 10));
      this.planif.lire(m);
      // Le geste lui-même (dernière ligne droite) ne doit pas frôler l'adversaire.
      let bons = (marge === null ? ok : okAdv.filter(o => !(a.type === 'prendre' && this.pileGenee(m, o.ids)))).filter(o => !refus.includes(o));
      while (bons.length && refus.length < 3) {
        let r = null, etroit = false, d = dep;
        if (dep.direct) {                            // d'abord sans reculer
          r = this.planif.planifier(m, dep.direct.pose, bons.map(o => o.Q), { margeAdv: marge, fluide: true });
          if (r) d = dep.direct;
        }
        if (!r) {
          r = this.planif.planifier(m, pose, bons.map(o => o.Q), { margeAdv: marge, fluide: true });
          if (!r) { r = this.planif.planifier(m, pose, bons.map(o => o.Q), { marge: MARGE_ETROITE, margeAdv: marge, fluide: true }); etroit = !!r; }
        }
        if (!r) break;
        const methode = this.planif.info.methode, o = bons[r.indice];
        if (a.type === 'prendre' && !this.pourraDeposer(a, o, this.aPlan !== a || (this.dejaDevie && !COTES.includes(a.e)))) return false;
        // Une pose où le robot s'enfermerait : la même zone se pose peut-être par un autre côté.
        if (a.type === 'poser' && ((sortie && !this.pourraSortir(a, o)) || (!this.ose && !this.pourraRentrer(a, o)))) {
          refus.push(o); bons = bons.filter(x => x !== o); this.planif.lire(m); continue;
        }
        if (verif && !verif([...d.prefixe, ...r.chemin, o.P])) return false;
        if (this.blanc) return o;                    // décision rejouée à blanc : rien n'est lancé
        this.lancer(t, a); this.margePlan = marge; this.margePierres = etroit ? MARGE_ETROITE : ma.planification;
        this.plan = { ...o, type: a.type };
        this.partir(t, d, r.chemin, o.P === o.Q ? null : o.P, o.ex || []);
        this.note(`${a.titre} (${methode}${etroit ? ', passage étroit' : ''}, ${Math.round(longueur(r.chemin))} mm)`, t);
        return true;
      }
    }
    return false;
  }
  /* Envoie au pilote le chemin entier : le début déjà engagé (recul, ou reste du chemin actuel
     jusqu'au point de départ), le chemin trouvé, puis la dernière ligne droite jusqu'à P. */
  partir(t, dep, chemin, P, exclA) {
    if (this.bascule) { this.bascule = null; this.basculeFin = t + T_BASCULE; }
    const tout = [];
    const pousser = p => { const q = tout[tout.length - 1]; if (!q || hyp(p[0] - q[0], p[1] - q[1]) > 0.5 || Math.abs(ecartCap(p[2], q[2])) > 0.01) tout.push(p); };
    dep.prefixe.forEach(pousser);
    const nRecul = dep.recul ? tout.length - 1 : 0;
    chemin.forEach(pousser);
    const n0 = tout.length; if (P) pousser(P);
    this.trajet = { n: tout.length - 1, nRecul, uRecul: dep.recul ? dep.u : null, approche: tout.length > n0 && tout.length > 1, exclR: dep.excl || [], exclA: exclA || [], libreR: !!(dep.recul && dep.libre) };
    const tol = P ? TOL_ACTION : this.a && (this.a.type === 'attendre' || this.a.type === 'degager') ? TOL_PASSAGE : TOL_ARRIVEE;
    const m = this.monde; this.planif.lire(m);
    const ecarts = this.planif.virages(tout, this.margePierres === undefined ? m.marges.planification : this.margePierres, m.adversaire ? m.marges.arret_adversaire : null);
    if (this.trajet.approche && ((this.plan && this.plan.R) || !this.planif.troncon(tout[tout.length - 2], P, 15, exclA || [], null, null))) ecarts[tout.length - 2] = Math.min(ecarts[tout.length - 2], 2);
    // Le recul se fait tout droit, sans correction en travers : les pierres encore à bord glissent le long de celle qu'on vient de lâcher.
    this.cible = { n: this.cond.suivre(tout, tol, dep.debut || 0, ecarts, nRecul), p: tout[tout.length - 1] };
    this.recul = null; this.bloqueA = Infinity; this.phase = 'trajet'; this.majExcl();
  }
/* Avant de prendre une pile : le robot, plus encombrant ensuite, pourra-t-il encore aller
     poser quelque chose ? Pour une pile du plan prévu, seulement si l'adversaire est garé ;
     toujours pour une pile que le robot choisit lui-même (château déjà fermé, par exemple), et pour
     la came et la face linteau dès que le robot a quitté l'ordre prévu (une came qu'il ne pourrait
     plus tourner, le château étant fermé, le laisserait dehors avec ses pierres). */
  advChezNous() { const adv = this.monde.adversaire, porte = murs(this.monde.couleur).P; return !!adv && hyp(adv.cx - porte.cx, adv.cy - porte.cy) < 900; }
  pourraDeposer(a, o, toujours = false) {
    const m = this.monde, arret = m.marges.arret_adversaire;
    if (!toujours && (!m.adversaire || !(this.advFixe || this.advChezNous()))) return true;
    const m2 = m.copie(); m2.prendre(a.e, o.ids, o.P);
    const zl = zonesLibres(m2), buts = [];
    const quoi = [];
    const ajouter = b => { for (const o of this.poses(m2, b)) { this.planif.lire(m2); if (this.planif.troncon(o.Q, o.P, 0, o.ex || [], arret, null)) { buts.push(o.Q); quoi.push([b, o]); } } };
    for (const e of COTES) if (!m2.vide(e)) for (const z of zl.murs) ajouter({ type: 'poser', e, cible: z, pierre: null });
    const came = m2.portees('avant');
    if (came.length && !came[0].debout) {
      if (m2.peutBasculer()) ajouter({ type: 'basculer', e: 'avant', cible: null, pierre: null });
      for (const z of zl.murs) ajouter({ type: 'poser', e: 'avant', cible: z, pierre: null });
    }
    for (const c of ['gauche', 'centre', 'droite']) if (pierreCame(came, c)) for (const z of zl.tours) ajouter({ type: 'poser', e: 'avant', cible: z, pierre: c });
    // La porte aussi : les 2 pierres des bouts de la came en font les piliers (avant, seules les tours comptaient,
    // et la pierre du linteau n'était jamais prise une fois la dernière tour posée).
    if (porteAFaire(m2, 'P') === 'piliers' && pierreCame(came, 'gauche') && pierreCame(came, 'droite')) ajouter({ type: 'poser', e: 'avant', cible: 'P', pierre: 'piliers' });
    for (let essai = 0; essai < 4 && buts.length; essai++) {
      this.planif.lire(m2);
      const r = this.planif.planifier(m2, o.Q, buts, { margeAdv: m2.adversaire ? arret + 2 : null });
      if (!r) return false;
      const [b, x] = quoi[r.indice];
      if (b.type !== 'poser' || this.pourraRentrer(b, x, m2)) return true;
      buts.splice(r.indice, 1); quoi.splice(r.indice, 1);
    }
    return false;
  }
/* Avant de poser : une fois cette pile posée, le robot pourra-t-il encore rentrer dans la
     salle du trône ? (Seulement quand l'adversaire est garé à moins de 900 mm de notre porte :
     c'est là qu'il peut nous enfermer dehors.) */
  pourraRentrer(a, o, m = this.monde) {
    const adv = m.adversaire, porte = murs(m.couleur).P;
    if (!adv || !this.advFixe || hyp(adv.cx - porte.cx, adv.cy - porte.cy) > 900) return true;
    // Le robot rentrera vide (ou peu importe ce qu'il porte encore) : on regarde si son corps seul passe.
    const R = o.R || o.Q, m2 = m.copie(); m2.poser(a.e, o.P, o.ids);
    for (const q of m2.portees()) q.etat = 'ailleurs';
    if (this.chezSoi(R)) return true;
    const buts = this.poses(m2, RETOUR).map(x => x.Q);
    return buts.length > 0 && !!this.planif.planifier(m2, R, buts, { margeAdv: m.marges.arret_adversaire + 2 });
  }
  /* Après cette pose, le robot ne doit pas s'être enfermé lui-même : de son point de recul, avec ce
     qui lui reste à bord, il doit pouvoir rejoindre la salle du trône, ou l'endroit d'une des poses
     qui restent au plan. L'adversaire ne compte pas ici : lui finira par bouger, nos pierres non.
     (Vu en simulation : une tour du fond posée depuis le coin de la table, et la pierre encore sur
     la came ne passait plus à côté d'elle. Le robot restait là jusqu'à la fin.) */
  pourraSortir(a, o) {
    const m = this.monde, R = o.R || o.Q, m2 = m.copie(); this.deposer(m2, a, o);
    if (this.chezSoi(R)) return true;
    const buts = this.poses(m2, RETOUR).map(x => x.Q);
    for (const b of planApres(this.nominal, a)) if (b.type === 'poser' && this.faisable(b, m2)) for (const x of this.poses(m2, b)) buts.push(x.Q);
    if (!buts.length) return true;
    return !!(this.planif.planifier(m2, R, buts) || this.planif.planifier(m2, R, buts, { marge: MARGE_ETROITE }));
  }
  lancer(t, a) { this.a = a; this.statut = a.titre; this.echec = null; this.attente = false; this.excl = []; this.tGarde = null; this.garde = null; this.margePierres = undefined; this.tGeste = null; this.tPile = null; }
  /* L'adversaire est-il à moins de la marge d'arrêt des pierres de cette pile ? Y mettre la pince, ce
     serait le toucher : la pile, une fois prise, fait partie du robot. */
  pileGenee(m, ids) {
    const adv = m.adversaire; if (!adv) return false;
    return m.obstacles().some(o => o.ids.some(i => ids.includes(i)) && distanceRects(o.r, adv) < m.marges.arret_adversaire);
  }
  /* La même place, abordée d'un autre point d'approche dont la dernière ligne droite ne frôle pas l'adversaire.
     Null s'il n'y en a pas. (Pas pour les piliers abordés de dehors : leur entrée est fixe.) */
  autreApproche(m, a, o) {
    if ((a.type !== 'prendre' && a.type !== 'poser') || o.R || o.Q === o.P) return null;
    const Q = this.approche(m, a, o.P, o.ex || [], m.marges.arret_adversaire);
    return Q ? { ...o, Q } : null;
  }
  approche(m, a, P, ex, arret = null) {
    if (a.type !== 'prendre' && a.type !== 'poser') return P;
    // De côté (piles de mur) : 100 mm suffisent. De face (came, linteau) : 200 mm, car les pierres
    // voisines de la came glissent le long de celle qu'on pose (110 mm de profondeur).
    const [ux, uy] = EMPL[a.e].deg, face = ux !== 0 && !(a.type === 'prendre' && a.e === 'avant'), d = face ? m.marges.approche_face : m.marges.approche;
    for (const f of a.pierre === 'linteau' ? [0.4, 0.5, 0.75, 1] : face ? [1, 0.75, 0.65] : [1, 1.5, 2, 0.75, 0.5]) {
      const [x, y] = versTable(P, ux * d * f, uy * d * f), Q = [x, y, P[2]];
      if (m.collisions(Q, m.marges.planification, [], null).length) continue;
      // Pour poser : la pile qu'il pose peut toucher ses voisines (les zones se touchent), mais le corps du robot
      // garde 10 mm avec les pierres déjà sur la table : sa position n'est connue qu'à 5 ou 10 mm près.
      if (arret !== null && !this.planif.troncon(Q, P, 0, ex, arret, null)) continue;
      if (this.planif.troncon(Q, P, 0, ex, null, null) && (a.type !== 'poser' || m.corpsLibre(Q, P, MARGE_ETROITE, ex))) return Q;
    }
    return null;
  }
  faisable(a, m = this.monde) {
    if (a.type === 'prendre') return m.carriere(a.cible).length > 0 && m.vide(a.e);
    if (a.type === 'poser') {
      const l = m.portees(a.e), zl = zonesLibres(m);
      if (a.pierre === 'linteau') return l.length > 0 && porteAFaire(m, a.cible) === 'linteau';
      if (![...zl.murs, ...zl.tours].includes(a.cible)) return false;
      if (a.pierre === 'piliers') return !!pierreCame(l, 'gauche') && !!pierreCame(l, 'droite');
      return a.pierre ? !!pierreCame(l, a.pierre) : l.length > 0 && !l.some(p => p.debout);
    }
    if (a.type === 'basculer') return m.peutBasculer() && m.portees(a.e).some(p => !p.debout);
    return true;
  }
  /* Le robot suit son chemin : faut-il en changer ? est-il arrivé ? */
  suivre(t, pose) {
    if (!this.cible) { this.phase = 'calcul'; return; }
    if (this.bascule && this.bascule.L - longueur(this.cond.resteChemin(pose)) >= this.bascule.d0 - 1) { this.basculeFin = t + T_BASCULE; this.bascule = null; }
    const e = this.cond.etat(this.cible.n), a = this.a, approche = this.enApproche(), adv = this.monde.adversaire;
    if (e === 'en_route' && adv && a.type !== 'degager' && !approche) {
      const d = this.cheminBloque(pose);
      if (d < Infinity && t - this.tCoupe >= 0.15 && !(a.type === 'attendre' && !a.rapproche && t - this.tRepli < 0.3)) {
        if (t - this.tCoupe > 2) this.note("l'adversaire coupe mon chemin : je cherche un autre passage", t);
        this.tCoupe = t; this.bloqueA = d; this.phase = 'calcul'; return;
      }
      if (a.type === 'prendre' && this.advFixe && t - this.tVerif >= 1) {
        this.tVerif = t;                           // l'adversaire s'est garé : prendre cette pile est-il toujours une bonne idée ?
        if (!this.pourraDeposer(a, this.plan)) { this.note(`je renonce à « ${a.titre} » : je ne pourrais plus rien poser ensuite`, t); this.phase = 'calcul'; return; }
      }
    }
    if (a.rapproche && e === 'en_route' && t - this.tRapproche > 1 && t - this.tRevue > 1) { this.tRevue = t; this.phase = 'calcul'; return; }
    if (this.garde && e === 'en_route') {
      this.statut = `${a.titre} : évitement (${this.garde})`;
      if (this.tGarde === null) this.tGarde = t;
      if (t - this.tGarde > 1) {                   // arrêté par la garde depuis 1 s : faire autre chose (en reculant d'abord si le geste était commencé)
        const tr = this.trajet, i = this.cond.segment(), l = this.cond.resteChemin(pose);
        if (approche) this.recul = { Q: this.plan.Q, u: unitaire(versRobot(this.plan.P, this.plan.Q[0], this.plan.Q[1])), excl: tr.exclA };
        else if (i < tr.nRecul) this.recul = { Q: l[tr.nRecul - i], u: tr.uRecul, excl: tr.exclR, libre: tr.libreR };
        this.cond.arreter(); this.cible = null; this.tGarde = null; this.garde = null; this.phase = 'freinage'; return;
      }
    } else { this.tGarde = null; if (e === 'en_route' && a) this.statut = a.titre; }
    if (e === 'en_route' && approche && this.tGeste === null && (a.type === 'prendre' || a.type === 'poser') && t >= this.basculeFin
      && hyp(pose[0] - this.cible.p[0], pose[1] - this.cible.p[1]) < GESTE_A && this.cond.vitesse() < GESTE_V) this.tGeste = t;
    if (e !== 'arrive') return;
    if (t < this.basculeFin) return;                 // le quart de tour de la came n'est pas fini
    if (a.type === 'basculer') { this.monde.basculer(a.e); this.note(a.titre, t); this.phase = 'action'; this.tAction = t + T_BASCULE; this.plan = { type: 'basculer' }; return; }
    if (a.type === 'delester') {                     // posé par terre, là où il est ; puis il s'en écarte
      if (this.cond.vitesse() > GESTE_ARRET) return;
      const vraie = this.poseVraie ? this.poseVraie() : pose; this.excl = [];
      for (const e of a.empls) this.excl.push(...this.monde.poser(e, vraie));
      const [qx, qy] = versTable(pose, a.u[0] * a.d, a.u[1] * a.d);
      this.recul = { Q: [qx, qy, pose[2]], u: a.u, excl: this.excl };
      if (a.avance) this.lacheVu = null; else this.deleste = true;
      this.phase = 'action'; this.tAction = t + T_ACTION;
      return;
    }
    // Arrivé à sa place mais pas encore arrêté (position vue en avance sur la vraie : il freine encore) :
    // les pierres ne sont prises ou lâchées que robot arrêté, sinon il pousserait celles qu'il vient de lâcher.
    if ((a.type === 'prendre' || a.type === 'poser') && this.cond.vitesse() > GESTE_ARRET) return;
    if (a.type === 'prendre' && this.pileGenee(this.monde, this.plan.ids)) {
      // L'adversaire est venu contre la pile pendant l'approche : pas de geste tant qu'il est là ; après 1 s, autre chose.
      this.statut = `${a.titre} : l'adversaire est contre cette pile`; this.tGeste = null;
      if (this.tPile === null) this.tPile = t;
      if (t - this.tPile > 1) {
        this.note(`l'adversaire est contre la pile de « ${a.titre} » : je fais autre chose`, t);
        if (this.plan.Q !== this.plan.P) this.recul = { Q: this.plan.Q, u: unitaire(versRobot(this.plan.P, this.plan.Q[0], this.plan.Q[1])), excl: this.trajet.exclA };
        this.cible = null; this.tPile = null; this.phase = 'calcul';
      }
      return;
    }
    if (a.type === 'prendre' || a.type === 'poser') {
      this.tPile = null;
      this.phase = 'action'; this.tAction = Math.max(t + T_CONTACT, (this.tGeste === null ? t : this.tGeste) + T_ACTION);
      if (a.type === 'prendre') {
        this.monde.prendre(a.e, this.plan.ids, pose);
        // Pierre du haut prise par la face linteau : elle est encore au-dessus du reste de la pile pendant le recul.
        this.excl = a.e === 'arriere' ? this.monde.carriere(a.cible).map(p => p.id) : [];
      } else if (a.pierre === 'linteau') {
        for (const p of this.monde.portees(a.e)) p.rel = [p.rel[0] - SORTIE_LINTEAU, p.rel[1], p.rel[2]];
        this.excl = this.monde.poser(a.e, this.poseVraie ? this.poseVraie() : pose, this.plan.ids);
      }
      else this.excl = this.monde.poser(a.e, this.poseVraie ? this.poseVraie() : pose, this.plan.ids);
      if (this.plan.Q !== this.plan.P) {             // recul dans l'axe du robot, d'où il est vraiment arrivé (pas vers le point prévu)
        const R = this.plan.R || this.plan.Q, [rx, ry] = versRobot(this.plan.P, R[0], R[1]), [qx, qy] = versTable(pose, rx, ry);
        this.recul = { Q: [qx, qy, pose[2]], u: unitaire([rx, ry]), excl: this.excl, libre: a.type === 'prendre' && !this.excl.length };
      }
      const n = this.plan.ids.length;
      this.note(`${a.titre} : ${a.type === 'prendre' ? 'pris' : 'posé'} (${n} pierre${n > 1 ? 's' : ''})`, t);
      return;
    }
    this.finie(t, pose);
  }
  /* L'action est finie (pour un geste : 0,3 s avant sa fin, le temps de préparer la suite). */
  finie(t, pose) {
    const a = this.action();
    // Rentré : c'est fini s'il reste peu de temps ou plus rien à faire ; sinon il attend là une occasion.
    if (a && a.type === 'retour' && (this.reste(t) <= 12 || (!this.monde.portees().length && (!this.duree || !this.choix(t, pose).some(c => c.gain > c.perte))))) return this.finir(t, pose, 'de retour dans la salle du trône');
    // L'action faite quitte le plan, qu'elle ait été lancée par le plan ou choisie à sa place.
    if (a && (a.type === 'prendre' || a.type === 'poser' || a.type === 'basculer')) this.nominal = planApres(this.nominal, a);
    this.libreA = this.phase === 'action' ? this.tAction : 0;         // le robot ne repart pas avant la fin du geste
    this.plan = null; this.cible = null; this.a = null; this.phase = 'calcul';
  }
  finir(t, pose, raison) {
    this.cond.arreter(); this.etat = 'finie'; this.phase = null; this.cible = null;
    this.scoreFinal = this.monde.score(pose); this.statut = `fini : ${raison}`; this.raisonFin = raison;
    this.note(`partie finie (${raison}) : ${this.scoreFinal.total} points`, t);
  }
  /* Distance, le long du chemin qui reste, du premier endroit où l'adversaire gêne (Infinity : nulle
     part). Là où il est, et à moins de 900 mm d'ici, là où il sera dans 0,5 s. */
  cheminBloque(pose) {
    const m = this.monde, adv = m.adversaire; if (!adv) return Infinity;
    let mg = m.marges.arret_adversaire + 3; if (this.margePlan !== null) mg = Math.min(mg, this.margePlan - 2);
    const a0 = gonfle(adv, mg), a1 = m.advPrevu ? gonfle(m.advPrevu, mg) : null, reste = this.cond.resteChemin(pose), parts = m.empreinteRobot();
    const R = Math.max(...parts.map(r => rayon(r) + hyp(r.cx, r.cy)));
    let d = 0;
    for (let x = 0; x + 1 < reste.length; x++) {
      const p = reste[x], q = reste[x + 1], L = hyp(q[0] - p[0], q[1] - p[1]);
      const advs = a1 && d < 900 ? [a0, a1] : [a0];
      if (advs.some(a => distSegment(a.cx, a.cy, p, q) <= R + rayon(a))) {
        const n = Math.max(1, Math.floor(L / 25), Math.floor(Math.abs(ecartCap(q[2], p[2])) / 3));
        for (let k = 0; k <= n; k++) {
          const po = interpoler(p, q, k / n), ici = d + L * k / n;
          if ((ici < 900 ? advs : [a0]).some(a => parts.some(r => chevauchent(place(r, po), a)))) return ici;
        }
      }
      d += L;
    }
    return Infinity;
  }
}

/* Plus grand nombre de choses qu'on peut placer, une par zone. */
function couplage(lignes) {
  const pris = new Map();
  const placer = (i, vus) => lignes[i].some(z => { if (vus.has(z)) return false; vus.add(z); if (!pris.has(z) || placer(pris.get(z), vus)) { pris.set(z, i); return true; } return false; });
  return lignes.filter((_, i) => placer(i, new Set())).length;
}

/* ------------------------------------------------ robot (tapis/pilotage.py) */
function integrer(p, vx, vy, w, dt) {
  const m = rad(p[2]) + w * dt / 2, c = Math.cos(m), s = Math.sin(m);
  return [p[0] + (c * vx - s * vy) * dt, p[1] + (s * vx + c * vy) * dt, mod(p[2] + deg(w * dt) + 180, 360) - 180];
}
class Regulateur {                                   // AllerAuPoint
  constructor(v) { this.v = v; this.tol = [5, 2]; this.zero(); }
  zero() { this.vt = [0, 0]; this.w = 0; this.dep = null; }
  consigne(p, c, dt) {
    const d = hyp(c[0] - p[0], c[1] - p[1]), ec = ecartCap(c[2], p[2]), arrive = d < this.tol[0] && Math.abs(ec) < this.tol[1];
    let vx = 0, vy = 0, w = 0;
    if (!arrive) {
      const v = Math.min(this.v, 2.5 * d, Math.sqrt(600 * Math.max(d - this.tol[0] / 2, 0)));
      if (!this.dep) this.dep = [p[0], p[1]];
      let [ax, ay] = this.vise(p, c); ax -= p[0]; ay -= p[1]; const n = hyp(ax, ay);
      if (n > 1e-6) { vx = v * ax / n; vy = v * ay / n; }
      const e = rad(ec), va = hyp(...this.vt); let wm = 1.5;
      if (va > 1) wm = Math.min(wm, Math.max(0.2, 250 / va));
      w = Math.sign(e) * Math.min(wm, 2.5 * Math.abs(e), Math.sqrt(6 * Math.abs(e)));
    }
    let dx = vx - this.vt[0], dy = vy - this.vt[1]; const n = hyp(dx, dy), pas = 400 * dt;
    if (n > pas) { dx *= pas / n; dy *= pas / n; }
    this.vt = [this.vt[0] + dx, this.vt[1] + dy];
    this.w += Math.max(-3 * dt, Math.min(3 * dt, w - this.w));
    const co = Math.cos(rad(p[2])), s = Math.sin(rad(p[2]));
    return [[co * this.vt[0] + s * this.vt[1], -s * this.vt[0] + co * this.vt[1], this.w], arrive];
  }
  vise(p, c) {
    const [x0, y0] = this.dep, dx = c[0] - x0, dy = c[1] - y0, L = hyp(dx, dy);
    if (L < 1) return [c[0], c[1]];
    const ux = dx / L, uy = dy / L, s = Math.min(L, Math.max(0, (p[0] - x0) * ux + (p[1] - y0) * uy) + 150);
    return [x0 + s * ux, y0 + s * uy];
  }
}
/* Suivi d'un chemin entier, sans arrêt aux points de passage (tapis/pilotage.py : SuiveurDeChemin).
   chemin : poses [x, y, cap]. Un tronçon avance en ligne droite, et le cap y varie en proportion
   de l'avancement (rotation en roulant) ; deux poses au même endroit = rotation sur place.
   - vitesse : la plus grande qui permet encore de freiner (à `frein`) pour le virage suivant et pour
     l'arrêt final ; un virage se prend à la vitesse qui écarte le robot de `ecart` mm du sommet ;
   - direction : vers un point de la ligne situé `avance` mm devant le robot (comme AllerAuPoint) ;
   - en roulant, |v| x |w| <= aRot (la rampe de l'Arduino ne suit pas au-delà) ;
   - rotations arrondies : à un sommet, le chemin fait changer la vitesse de rotation d'un coup, ce
     que le robot ne sait pas faire (alpha). Le cap visé est donc la moyenne du cap prévu sur ce que
     le robot parcourt en `lissage` secondes, moitié avant, moitié après (capLisse) : il commence à
     tourner un peu avant le sommet et finit un peu après. Sans cela, son cap s'écartait du cap prévu
     de 17° (retard au début d'une rotation, dépassement à la fin) ; avec, de 5° au plus. */
const DYN = { a: 400, frein: 300, w: 1.5, alpha: 3, aRot: 250, gain: 2.5, gainCap: 2.5, avance: 150, ecart: 15, ecartFin: 10, anticipation: 0.05, lissage: 0.5 };
class Suiveur {
  constructor(v) { this.v = v; this.vt = [0, 0]; this.w = 0; this.S = []; this.vv = [0]; this.i = 0; this.tol = [8, 2]; this.virage = null; }
  zero() { this.vt = [0, 0]; this.w = 0; this.virage = null; }
  suivre(ch, tol, ecarts, nDroit = 0) {
    const n = ch.length - 1, S = [], vv = new Array(n + 1).fill(0); this.nDroit = nDroit;
    for (let i = 0; i < n; i++) {
      const p = ch[i], q = ch[i + 1], L = hyp(q[0] - p[0], q[1] - p[1]), dth = rad(ecartCap(q[2], p[2])), ad = Math.abs(dth), rot = L < 1;
      const vs = rot ? 0 : Math.min(this.v, ad > 1e-4 ? Math.min(DYN.w * L / ad, Math.sqrt(DYN.aRot * L / ad)) : 1e9);
      S.push({ p, q, L, dth, rot, ux: rot ? 0 : (q[0] - p[0]) / L, uy: rot ? 0 : (q[1] - p[1]) / L, vs, sh: 0 });
    }
    for (let j = 1; j < n; j++) {
      const a = S[j - 1], b = S[j];
      if (a.rot || b.rot) continue;
      a.sh = Math.sqrt(Math.max(0, (1 - (a.ux * b.ux + a.uy * b.uy)) / 2));          // sin(demi-angle du virage)
      vv[j] = Math.min(a.vs, b.vs);
      // Virage : écart au sommet limité, et arrondi tenu dans la moitié de chaque tronçon.
      if (a.sh > 1e-3) vv[j] = Math.min(vv[j], Math.sqrt(2 * DYN.a * (ecarts ? ecarts[j] : j === n - 1 ? DYN.ecartFin : DYN.ecart)) / a.sh, Math.sqrt(DYN.a * Math.min(a.L, b.L) / (2 * a.sh)));
    }
    // Freinage : pendant qu'il arrondit un virage (v² sh / a mm après le sommet), le robot ne freine pas.
    const f2 = 2 * DYN.frein;
    for (let j = n - 1; j >= 1; j--) vv[j] = Math.min(vv[j], Math.sqrt((S[j].L + vv[j + 1] ** 2 / f2) / (S[j - 1].sh / DYN.a + 1 / f2)));
    this.S = S; this.vv = vv; this.i = 0; this.tol = tol; this.virage = null;
  }
  /* Avancement sur le tronçon en cours (mm depuis son début, borné). */
  av(p) { const s = this.S[this.i]; return s.rot ? 0 : Math.max(0, Math.min(s.L, (p[0] - s.p[0]) * s.ux + (p[1] - s.p[1]) * s.uy)); }
  /* Pose du chemin à d mm devant le robot (au plus au début du tronçon iMax, ou à la fin) et sommets franchis. */
  poseA(p, d, iMax = 1e9) {
    const S = this.S, passes = []; let i = this.i;
    if (!S.length) return { pose: p, passes };
    let x = this.av(p);
    for (;;) {
      const s = S[i];
      if (!s.rot && x + d <= s.L) return { pose: interpoler(s.p, s.q, (x + d) / s.L), passes };
      if (i === S.length - 1 || i + 1 >= iMax) return { pose: s.q, passes };
      if (!s.rot) d -= s.L - x;
      passes.push(s.q); i++; x = 0;
    }
  }
  /* Cap de référence à x mm du début du tronçon i (peut déborder sur les suivants) et sa variation
     (rad/mm). Le cap est la moyenne du cap prévu de h mm avant à h mm après cet endroit du chemin. La
     moyenne ne traverse ni une rotation sur place, ni la fin du recul tout droit (nDroit) : au-delà,
     le cap compté est celui de la limite. */
  capLisse(i, x, h) {
    const S = this.S, n = S.length;
    while (i < n - 1 && !S[i].rot && x > S[i].L && !S[i + 1].rot) { x -= S[i].L; i++; }
    const s = S[i]; if (s.rot) return [s.p[2], 0];
    x = Math.max(0, Math.min(s.L, x));
    const cap = s.p[2] + deg(s.dth) * x / s.L;
    if (h < 1) return [cap, x > 0 && x < s.L ? s.dth / s.L : 0];
    // phi : cap prévu à d mm d'ici moins le cap prévu ici (rad) ; A : son intégrale de -h à +h.
    let A = 0; const bouts = [];
    for (const sens of [1, -1]) {
      let phi = 0, reste = h, k = i, pos = x;
      for (;;) {
        const t = S[k], l = Math.min(reste, sens > 0 ? t.L - pos : pos);
        if (l > 0) { const r = sens * t.dth / t.L; A += (phi + r * l / 2) * l; phi += r * l; reste -= l; }
        const suivant = k + sens;
        if (reste <= 1e-9 || suivant < 0 || suivant >= n || S[suivant].rot || (k < this.nDroit) !== (suivant < this.nDroit)) break;
        k = suivant; pos = sens > 0 ? 0 : S[k].L;
      }
      A += phi * reste; bouts.push(phi);
    }
    return [cap + deg(A / (2 * h)), (bouts[0] - bouts[1]) / (2 * h)];
  }
  /* Rotation sur place : ce qui reste à tourner (degrés), dans le sens prévu par le chemin. Pour un
     demi-tour, le plus court depuis le cap mesuré peut être l'autre sens, que personne n'a vérifié. */
  resteRot(s, cap) { let e = ecartCap(s.q[2], cap); if (e * s.dth < 0 && Math.abs(e) > 90) e += 360 * Math.sign(s.dth); return e; }
  /* Vitesse à d mm du but pour s'y arrêter : freinage constant, puis proportionnelle à la distance (sans à-coup entre les deux). */
  arret(d) { const f = DYN.frein, g = DYN.gain; return d <= f / (g * g) ? g * d : Math.sqrt(2 * f * d - f * f / (g * g)); }
  consigne(p, dt) {
    const S = this.S, n = S.length; let vx = 0, vy = 0, w = 0, arrive = false;
    if (!n) return [[0, 0, 0], true];
    const va = hyp(...this.vt);
    for (; this.i < n - 1;) {                        // passer au tronçon suivant ?
      const s = S[this.i], suiv = S[this.i + 1];
      if (s.rot) { if (Math.abs(ecartCap(s.q[2], p[2])) < 3) { this.i++; continue; } break; }
      const r = s.L - ((p[0] - s.p[0]) * s.ux + (p[1] - s.p[1]) * s.uy), vc = Math.min(va, this.vv[this.i + 1]);
      // Avant une rotation sur place : arrivé à 15 mm, ou bout de la ligne dépassé (la rotation ramène le robot
      // sur son point). Sans le second cas, un robot passé à plus de 15 mm à côté du bout restait arrêté (03/12).
      if (suiv.rot) { if (hyp(s.q[0] - p[0], s.q[1] - p[1]) < 15 || r < 2) { this.i++; continue; } break; }
      if (r > Math.max(2, vc * vc * s.sh / DYN.a)) break;
      // Virage : la consigne garde sa vitesse et prend la nouvelle direction ; la rampe (a) fait l'arrondi.
      const T = 2 * vc * s.sh / DYN.a;
      this.virage = T > dt ? { T, reste: T, vc, d: vc * vc * s.sh / DYN.a } : null; this.i++;
    }
    const s = S[this.i], dernier = this.i === n - 1, d = hyp(s.q[0] - p[0], s.q[1] - p[1]);
    if (dernier && d < this.tol[0] && Math.abs(ecartCap(s.q[2], p[2])) < this.tol[1]) arrive = true;
    else if (s.rot) {
      const e = rad(this.resteRot(s, p[2])), v = Math.min(this.v, DYN.gain * d);
      if (d > 1e-6) { vx = v * (s.q[0] - p[0]) / d; vy = v * (s.q[1] - p[1]) / d; }
      w = Math.sign(e) * Math.min(DYN.w, DYN.gainCap * Math.abs(e), Math.sqrt(2 * DYN.alpha * Math.abs(e)));
    } else {
      const x = (p[0] - s.p[0]) * s.ux + (p[1] - s.p[1]) * s.uy, r = s.L - x, lat = (p[1] - s.p[1]) * s.ux - (p[0] - s.p[0]) * s.uy;
      const vg = this.virage && this.virage.reste > 0 ? this.virage : null;
      if (vg) { vx = vg.vc * s.ux; vy = vg.vc * s.uy; vg.reste -= dt; }
      else {
        // Le long de la ligne : la plus grande vitesse qui permet de freiner pour le virage suivant ou pour le but.
        const vs = this.vv[this.i + 1];
        const v = dernier ? Math.sign(r) * Math.min(s.vs, this.arret(Math.abs(r))) : Math.min(s.vs, Math.sqrt(vs * vs + 2 * DYN.frein * Math.max(r - vs * vs * s.sh / DYN.a, 0)));
        // En travers : retour sur la ligne (aussi vif que la « carotte » d'AllerAuPoint à grande vitesse).
        const lim = Math.max(0.5 * Math.abs(v), 40), vl = this.i < this.nDroit ? 0 : Math.max(-lim, Math.min(lim, -Math.max(DYN.gain, va / DYN.avance) * lat));
        vx = v * s.ux - vl * s.uy; vy = v * s.uy + vl * s.ux;
      }
      // Cap prévu à cet endroit du chemin (un peu plus loin : la rotation met du temps à démarrer). Pendant
      // un virage, l'endroit avance régulièrement de d avant le sommet à d après.
      const sg = vg ? vg.d * (1 - 2 * Math.max(0, vg.reste) / vg.T) + va * DYN.anticipation : 0, h = 0.5 * va * DYN.lissage;
      const [cap, taux] = !vg ? this.capLisse(this.i, Math.max(0, Math.min(s.L, x)) + va * DYN.anticipation, h) : sg < 0 ? this.capLisse(this.i - 1, S[this.i - 1].L + sg, h) : this.capLisse(this.i, sg, h);
      const e = rad(ecartCap(cap, p[2]));
      let wm = DYN.w; if (va > 1) wm = Math.min(wm, Math.max(0.2, DYN.aRot / va));
      const corr = Math.sign(e) * Math.min(DYN.gainCap * Math.abs(e), Math.sqrt(2 * DYN.alpha * Math.abs(e)));
      w = Math.max(-wm, Math.min(wm, va * taux + corr));
    }
    let dx = vx - this.vt[0], dy = vy - this.vt[1]; const m = hyp(dx, dy), pas = DYN.a * dt;
    if (m > pas) { dx *= pas / m; dy *= pas / m; }
    this.vt = [this.vt[0] + dx, this.vt[1] + dy];
    this.w += Math.max(-DYN.alpha * dt, Math.min(DYN.alpha * dt, w - this.w));
    if (arrive) return [[0, 0, 0], true];
    const co = Math.cos(rad(p[2])), si = Math.sin(rad(p[2]));
    return [[co * this.vt[0] + si * this.vt[1], -si * this.vt[0] + co * this.vt[1], this.w], false];
  }
}
class Base {                                         // rampes de l'Arduino (RobotSimule)
  constructor(pose, vmax = 600) { this.pose = pose; this.vit = [0, 0, 0]; this.cons = [0, 0, 0]; this.vmax = vmax; }
  envoyer(c) { const n = hyp(c[0], c[1]), k = n > this.vmax ? this.vmax / n : 1; this.cons = [c[0] * k, c[1] * k, c[2]]; }
  prochaine(dt) {
    let dx = this.cons[0] - this.vit[0], dy = this.cons[1] - this.vit[1]; const n = hyp(dx, dy), pas = 500 * dt;
    if (n > pas) { dx *= pas / n; dy *= pas / n; }
    const dw = Math.max(-4 * dt, Math.min(4 * dt, this.cons[2] - this.vit[2]));
    this.vit = [this.vit[0] + dx, this.vit[1] + dy, this.vit[2] + dw];
    return integrer(this.pose, ...this.vit, dt);
  }
}
class Conducteur {
  constructor(pose, v) { this.base = new Base(pose, 600); this.pose = pose; this.v = v; this.reg = new Regulateur(v); this.sv = new Suiveur(v); this.mode = 'point'; this.n = 0; this.arrive = 0; this.annule = 0; this.cible = null; this.debut = 0; this.evitements = 0; }
  aller(p, tol) { this.mode = 'point'; this.reg.tol = tol; this.reg.zero(); this.cible = p; this.debut = 0; return ++this.n; }
  /* Suivre ce chemin (pas avant l'instant `debut` : un geste est en cours). Le robot garde son élan. */
  suivre(ch, tol, debut = 0, ecarts = null, nDroit = 0) { this.mode = 'chemin'; this.sv.suivre(ch, tol, ecarts, nDroit); this.cible = ch[ch.length - 1]; this.debut = debut; return ++this.n; }
  etat(n) { return this.annule >= n ? 'annule' : this.arrive >= n ? 'arrive' : 'en_route'; }
  arreter() { this.cible = null; this.annule = this.n; this.reg.zero(); this.sv.zero(); this.sv.S = []; this.base.envoyer([0, 0, 0]); }
  vitesse() { return hyp(this.base.vit[0], this.base.vit[1]); }
  segment() { return this.sv.i; }
  /* Ce qui reste du chemin : la pose du robot puis les sommets à venir. */
  resteChemin(pose) { return this.mode === 'chemin' && this.cible ? [pose, ...this.sv.S.slice(this.sv.i).map(s => s.q)] : this.cible ? [pose, this.cible] : [pose]; }
  /* Les poses du chemin d'ici au point situé d mm plus loin (sans dépasser le début du tronçon iMax). */
  devant(pose, d, iMax) { const r = this.sv.poseA(pose, d, iMax); return [pose, ...r.passes, r.pose]; }
  /* Où sera le robot s'il freine maintenant : 3 poses, jusqu'à d mm plus loin sur son chemin. */
  previsions(pose, [vx, vy, w], d) {
    const sv = this.sv, K = [0.34, 0.67, 1];
    if (this.mode !== 'chemin' || !sv.S.length) { const H = Math.max(0.25, hyp(vx, vy) / 800 + 0.15); return K.map(k => integrer(pose, vx, vy, w, H * k)); }
    const s = sv.S[sv.i];
    if (s.rot) { const e = sv.resteRot(s, pose[2]), a = deg(Math.abs(w) * 0.15 + w * w / 8) + 2; return K.map(k => [pose[0], pose[1], pose[2] + Math.sign(e) * Math.min(Math.abs(e), a * k)]); }
    const vg = sv.virage && sv.virage.reste > 0 ? sv.virage : null;
    if (vg) {                                        // en plein virage : la vitesse tourne peu à peu vers la nouvelle direction
      let [x, y] = pose, [ux, uy] = sv.vt, l = 0, t = 0; const out = [], h = 0.02;
      const ax = (vg.vc * s.ux - ux) / vg.reste, ay = (vg.vc * s.uy - uy) / vg.reste;
      while (out.length < 3 && t < 3) {
        if (t < vg.reste) { ux += ax * h; uy += ay * h; }
        x += ux * h; y += uy * h; l += hyp(ux, uy) * h; t += h;
        if (l >= d * K[out.length] || hyp(ux, uy) < 1) out.push([x, y, pose[2]]);
      }
      return out;
    }
    const o = sv.poseA(pose, 0).pose;                // le robot n'est pas pile sur son chemin : même écart plus loin
    return K.map(k => { const q = sv.poseA(pose, d * k).pose; return [q[0] + pose[0] - o[0], q[1] + pose[1] - o[1], q[2] + ecartCap(pose[2], o[2])]; });
  }
  commander(dt, garde, t) {
    if (!this.cible) return;
    if (t < this.debut) { this.base.envoyer([0, 0, 0]); return; }
    let [c, ar] = this.mode === 'chemin' ? this.sv.consigne(this.pose, dt) : this.reg.consigne(this.pose, this.cible, dt);
    if (ar) { this.arrive = this.n; this.cible = null; this.reg.zero(); this.sv.zero(); this.base.envoyer([0, 0, 0]); return; }
    if (garde && !garde(this.pose, c, t)[0]) { this.evitements++; this.reg.zero(); this.sv.zero(); c = [0, 0, 0]; }
    this.base.envoyer(c);
  }
}

/* ------------------------------------------------ match contre l'adversaire */
function hasard(graine) { let s = graine % 2147483647 || 1; return () => (s = s * 16807 % 2147483647) / 2147483647; }
class Match {
  /* options : couleur, vitesse, vitesseAdv, bruit (mm), graine, duree, adversaire (pose ou null) */
  constructor(o = {}) {
    this.o = { couleur: 'jaune', vitesse: 600, vitesseAdv: 600, bruit: 0, graine: 1, duree: 100, ...o };
    const autre = this.o.couleur === 'jaune' ? 'bleu' : 'jaune';
    this.cond = new Conducteur(depart(this.o.couleur), this.o.vitesse);
    this.partie = new Partie(this.cond, this.o.couleur, this.o.duree, this.o.plan || VOYAGE);
    const pa = this.o.adversaire === undefined ? depart(autre) : this.o.adversaire;
    this.adv = pa && new Conducteur(pa, this.o.vitesseAdv);
    if (this.adv) this.adv.base.vmax = 600;
    this.t = 0; this.k = 0; this.dt = 0.02; this.ordres = []; this.contacts = []; this.distMin = Infinity; this.dernierContact = new Map();
    this.alea = hasard(this.o.graine); this.err = [0, 0, 0]; this.vueAdv(); this.partie.poseVraie = () => this.cond.base.pose; this.partie.demarrer(0);
  }
  vueAdv() { this.partie.monde.adversaire = this.adv ? rect(this.adv.base.pose[0], this.adv.base.pose[1], ...CONFIG.adversaire, this.adv.base.pose[2]) : null; }
  ordre(x, y, cap) {
    if (!this.adv) return;
    x = Math.max(150, Math.min(TX - 150, x)); y = Math.max(150, Math.min(TY - 150, y));
    if (cap === null || cap === undefined) cap = this.adv.base.pose[2];
    x = Math.round(x); y = Math.round(y); cap = Math.round(cap);   // arrondi avant d'agir : le match rejoué est identique
    this.ordres.push([this.k, x, y, cap]);                         // k = numéro du pas de 20 ms
    this.adv.aller([x, y, cap], [5, 2]);
  }
  contact(type) {
    const av = this.dernierContact.get(type);
    this.dernierContact.set(type, this.t);
    if (av === undefined || this.t - av > 1) { this.contacts.push({ t: this.t, type }); this.partie.note('CONTACT : ' + type, this.t); }
  }
  gauss() { return Math.sqrt(-2 * Math.log(1 - this.alea())) * Math.cos(2 * Math.PI * this.alea()); }
  pas() {
    const p = this.partie, c = this.cond, dt = this.dt;
    if (p.etat === 'finie') return false;
    if (this.o.bruit) {                              // erreur de localisation qui évolue lentement (~0,5 s)
      const k = Math.exp(-dt / 0.5), q = Math.sqrt(1 - k * k);
      this.err = [this.err[0] * k + q * this.o.bruit * this.gauss(), this.err[1] * k + q * this.o.bruit * this.gauss(), this.err[2] * k + q * this.o.bruit * 0.06 * this.gauss()];
    }
    const b = c.base.pose;
    c.pose = this.o.bruit ? [b[0] + this.err[0], b[1] + this.err[1], b[2] + this.err[2]] : b;
    p.tick(this.t);
    this.t += dt; this.k++;
    c.commander(dt, (po, cm, t) => p.autorise(po, cm, t), this.t);
    this.bouger();
    if (!this.o.bruit) c.pose = c.base.pose;
    p.monde.suivre(c.pose);
    this.vueAdv();
    return true;
  }
  /* Déplacements physiques : on ne traverse ni pierre, ni robot, ni bord. Compté SANS les
     tolérances de la garde : c'est le juge, pas le pilote. */
  bouger() {
    const m = this.partie.monde, c = this.cond.base, parts = m.empreinteRobot();
    const roulait = hyp(c.vit[0], c.vit[1]) > 20 || Math.abs(c.vit[2]) > 0.1;
    let suivante = c.prochaine(this.dt), nous = parts.map(r => place(r, suivante));
    const rAdv = q => rect(q[0], q[1], ...CONFIG.adversaire, q[2]);
    const pa = this.partie, visee = new Set(pa.phase === 'trajet' && pa.a && pa.a.type === 'prendre' && pa.plan && pa.plan.ids ? pa.plan.ids : []);
    const obs = m.obstacles(), pierres = obs.map(o => o.r), tolDe = new Map(obs.map(o => [o.r, o.ids.every(i => visee.has(i)) ? 10 : 3]));
    let stop = false;
    if (this.adv && nous.some(r => chevauchent(r, rAdv(this.adv.base.pose), 0))) { const avant = parts.map(r => place(r, c.pose)); if (Math.min(...avant.map(r => distanceVraie(r, rAdv(this.adv.base.pose)))) >= Math.min(...nous.map(r => distanceVraie(r, rAdv(this.adv.base.pose))))) { this.contact('notre robot touche l\'adversaire'); stop = true; } }
    if (pierres.some(o => nous.some(r => recouvrement(r, o) > tolDe.get(o))) && !pierres.some(o => parts.some(r => recouvrement(place(r, c.pose), o) > tolDe.get(o)))) { this.contact('notre robot touche une pierre'); }
    if (!nous.every(r => dansBoite(r, -20, -20, TX + 20, TY + 20))) { this.contact('notre robot touche le bord'); stop = true; }
    if (stop) { c.vit = [0, 0, 0]; suivante = c.pose; nous = parts.map(r => place(r, suivante)); }
    c.pose = suivante;
    if (this.adv) {
      const a = this.adv.base; this.adv.pose = a.pose; this.adv.commander(this.dt, null, this.t);
      const q = a.prochaine(this.dt), ra = rAdv(q);
      const touche = nous.some(r => chevauchent(r, ra, 0));
      if (touche && !nous.some(r => chevauchent(r, rAdv(a.pose), 0))) this.contact(roulait ? 'choc pendant que notre robot roulait' : "l'adversaire nous rentre dedans (notre robot à l'arrêt)");
      const carton = pierres.some(o => chevauchent(ra, o) && recouvrement(ra, o) > recouvrement(rAdv(a.pose), o));
      if (touche || carton || !dansBoite(ra, 0, 0, TX, TY)) { a.vit = [0, 0, 0]; this.adv.reg.vt = [0, 0]; this.advBloque = carton ? 'pierre' : touche ? 'robot' : 'bord'; }
      else { a.pose = q; this.advBloque = null; }
      this.adv.pose = a.pose;
      const d = Math.min(...nous.map(r => distanceVraie(r, rAdv(a.pose))));
      if (d < this.distMin) { this.distMin = d; this.tDistMin = this.t; }
      this.dist = d;
    }
  }
  image() {
    const p = this.partie, m = p.monde;
    return { t: this.t, pose: this.cond.base.pose, adv: this.adv ? this.adv.base.pose : null,
      pierres: m.pierres.map(q => [q.x, q.y, q.cap, q.debout ? 1 : 0, q.etat === 'carriere' ? 0 : q.etat === 'portee' ? 1 : 2, q.niveau]),
      hitbox: m.empreinte(this.cond.base.pose), chemin: p.etat === 'en_cours' ? this.cond.resteChemin(this.cond.base.pose) : [],
      but: p.plan && p.plan.P ? p.plan.P : null, statut: p.statut, score: p.scoreFinal || m.score(null), dist: this.dist };
  }
  rapport() {
    const p = this.partie, s = p.scoreFinal || p.monde.score(null);
    return { options: this.o, ordres: this.ordres, pas: this.k, duree: Math.round(this.t * 10) / 10, points: s.total, zones: s.zones, fin: p.raisonFin || null,
      distMin: isFinite(this.distMin) ? Math.round(this.distMin) : null, contacts: this.contacts.map(c => [Math.round(c.t * 10) / 10, c.type]), evenements: p.evenements };
  }
  /* Rejoue exactement un rapport copié depuis la page. */
  static rejouer(r) {
    const m = new Match(r.options), o = r.ordres.slice();
    while (m.partie.etat !== 'finie' && m.k < r.pas) { while (o.length && o[0][0] <= m.k) { const x = o.shift(); m.ordre(x[1], x[2], x[3]); } m.pas(); }
    return m;
  }
}
const API = { DYN, VOYAGE, Suiveur, recouvrement, zonesLibres, posesAction, pierreCame, Match, Partie, Planificateur, Monde, Conducteur, murs, tours, salle, depart, coins, place, rect, versRobot, CONFIG, TX, TY, N3, NX, NY, NK, hasard };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else racine.Moteur = API;
})(typeof self !== 'undefined' ? self : this);
