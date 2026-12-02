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
const salle = c => c === 'jaune' ? [0, 750, 500, 1250] : [2500, 750, 3000, 1250];
const depart = c => [c === 'jaune' ? 250 : 2750, 1000, c === 'jaune' ? 0 : 180];

/* ------------------------------------------------ monde (jeu/monde.py, config/jeu.json) */
const CONFIG = { robot: [230, 340], adversaire: [300, 300],
  marges: { planification: 30, adversaire: 70, arret_adversaire: 50, approche: 200 } };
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
      if (p.etat === 'portee' || ex.has(p.id)) continue;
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
      const r = rectPierre(p), t = [];
      for (const [n, z] of Object.entries(M)) if (chevauchent(r, z, 0)) t.push([hyp(z.cx - r.cx, z.cy - r.cy), n]);
      for (const [n, [x, y]] of Object.entries(Tt)) {
        const [u, v] = versRobot([r.cx, r.cy, r.cap], x, y);
        if (hyp(Math.max(0, Math.abs(u) - r.long / 2), Math.max(0, Math.abs(v) - r.larg / 2)) < 100) t.push([hyp(x - r.cx, y - r.cy), n]);
      }
      if (t.length) { t.sort((a, b) => a[0] - b[0]); (zones[t[0][1]] = zones[t[0][1]] || []).push(p); }
    }
    let pts = 0; const detail = {};
    for (const [n, l] of Object.entries(zones)) {
      const bonus = (n in M ? l.filter(p => !p.debout).length >= 3 : l.some(p => p.debout)) ? 5 : 0;
      detail[n] = l.length + bonus; pts += l.length + bonus;
    }
    let retour = 0;
    if (pose) {
      const [x0, y0, x1, y1] = salle(this.couleur), c = place(this.corps, pose);
      if (dansBoite(c, x0, y0, x1, y1)) retour = 10;
      else if (chevauchent(c, rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0), 0)) retour = 5;
    }
    return { total: pts + retour, construction: pts, retour, zones: detail };
  }
}

/* ------------------------------------------------ chemins (jeu/planificateur.py) */
const RES = 20, NK = 48, PAS = 7.5, NX = 151, NY = 101, NXY = NX * NY, N3 = NXY * NK, PROT = 200, SURCOUT = 1.5, BORD = 150;
/* OpenCV colorie aussi les cases du contour : une demi-case de plus donne presque la même carte (verifier.py). */
const CONTOUR = 0.5 * RES;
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

class Planificateur {
  constructor() { this.cache = new Map(); this.zonesDe = null; this.info = {}; }
  lire(monde) { this.monde = monde; this.vus = new Map(); this.parts = monde.empreinteRobot(); }
  listeObs(marge, exclure, margeAdv) {
    const k = marge + '/' + exclure.join() + '/' + margeAdv;
    let l = this.vus.get(k);
    if (!l) {
      l = this.monde.obstacles(exclure).map(o => gonfle(o.r, marge));
      if (this.monde.adversaire && margeAdv !== null) l.push(gonfle(this.monde.adversaire, margeAdv));
      this.vus.set(k, l);
    }
    return l;
  }
  libre(pose, marge, exclure, margeAdv) {
    const obs = this.listeObs(marge, exclure, margeAdv);
    for (const p of this.parts) {
      const r = place(p, pose), c = Math.abs(Math.cos(rad(r.cap))), s = Math.abs(Math.sin(rad(r.cap)));
      const ex = c * r.long / 2 + s * r.larg / 2, ey = s * r.long / 2 + c * r.larg / 2;
      if (r.cx - ex < -1e-6 || r.cx + ex > TX + 1e-6 || r.cy - ey < -1e-6 || r.cy + ey > TY + 1e-6) return false;
      const ra = rayon(r);
      for (const o of obs) if (hyp(o.cx - r.cx, o.cy - r.cy) < ra + rayon(o) && chevauchent(r, o)) return false;
    }
    return true;
  }
  troncon(p0, p1, marge, exclure, margeAdv, tol) {
    const d = hyp(p1[0] - p0[0], p1[1] - p0[1]), n = Math.max(1, Math.ceil(d / 10), Math.ceil(Math.abs(ecartCap(p1[2], p0[2])) / 2));
    for (let i = 0; i <= n; i++) {
      const pres = tol && i / n * d <= tol[2];
      if (!this.libre(interpoler(p0, p1, i / n), pres ? tol[0] : marge, exclure, pres ? tol[1] : margeAdv)) return false;
    }
    return true;
  }
  cartes(marge, exclure, margeAdv) {
    const obs = this.monde.obstacles(exclure).map(o => o.r), kp = this.parts.map(cle).join(';');
    const prendre = (type, k, faire) => {
      const e = this.cache.get(type);
      if (e && e.k === k) return e.v;
      const v = faire(); this.cache.set(type, { k, v }); return v;
    };
    const kf = kp + '#' + obs.map(cle).sort().join(';') + '#' + marge;
    const fixe = prendre('fixe', kf, () => this.colorier(obs.map(r => gonfle(r, marge + 0.75 * RES)), true));
    const adv = this.monde.adversaire;
    if (!adv || margeAdv === null) return fixe;
    const ka = kp + '#' + cle(adv) + '#' + margeAdv;
    const a = prendre('adv', ka, () => this.colorier([gonfle(adv, margeAdv + 0.75 * RES)], false));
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
    if (this.zonesDe && this.zonesDe.v === v) return this.zonesDe.z;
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
    this.zonesDe = { v, z };
    return z;
  }
  distances(v, buts) {
    const d = new Float64Array(NXY).fill(1e18), ok = new Uint8Array(NXY), t = new Tas(), diag = RES * Math.SQRT2;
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
  planifier(monde, dep, buts, { marge = null, exclure = [], margeAdv = null, maxNoeuds = 150000 } = {}) {
    this.lire(monde);
    const m = monde.marges, info = this.info = { noeuds: 0, methode: null };
    if (marge === null) marge = m.planification;
    dep = [dep[0], dep[1], mod(dep[2], 360)]; buts = buts.map(b => [b[0], b[1], mod(b[2], 360)]);
    const tol = [0, margeAdv === null ? null : Math.min(margeAdv, m.arret_adversaire), 60];
    let best = null;
    buts.forEach((b, n) => this.directs(dep, b).forEach(c => {
      const k = this.cout(c);
      if ((!best || k < best.k) && this.chaine(c, marge, exclure, margeAdv, tol)) best = { k, n, c };
    }));
    if (best) { info.methode = 'direct'; return { chemin: best.c, indice: best.n }; }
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
    const zb = new Set([...cases.keys()].map(s => z[s])), hd = this.distances(v, cases), un = PROT * rad(PAS);
    const hr = []; for (let k = 0; k < NK; k++) hr.push(Math.max(0, Math.min(...eb.map(e => { const q = Math.abs(k - e[2]); return Math.min(q, NK - q); })) * un - un));
    const h = (c, k) => hd[c] + hr[k];
    const g = new Map(), par = new Map(), t = new Tas();
    for (const [r, tl] of [[2, tol], [6, [tol[0], tol[1], 1e9]]]) {
      for (const e of this.voisinage(ed, r)) {
        const s = idx(e); if (!z[s] || !zb.has(z[s])) continue;
        const p = this.pose(...e);
        if (this.raccord(dep, p, marge, exclure, margeAdv, tl)) {
          const c = hyp(p[0] - dep[0], p[1] - dep[1]) + this.coutRot(dep[2], p[2]);
          if (c < (g.has(s) ? g.get(s) : 1e18)) { g.set(s, c); par.set(s, -1); t.push([c + SURCOUT * h(s % NXY, e[2]), c, s]); }
        }
      }
      if (t.length) break;
    }
    if (!t.length) { info.methode = 'départ bloqué'; return null; }
    const ferme = new Set(), diag = RES * Math.SQRT2; let fin = -1;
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
    return { chemin: this.lisser([dep, ...this.raccourcir(et, v), buts[n]], marge, exclure, margeAdv, tol), indice: n };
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
const VOYAGE = [
  ['prendre', 'avant', 'centre_bas', null, 'La came prend la carrière du centre'],
  ['prendre', 'droite_avant', 'bord_bas_1250', null, 'Côté droit : 1re pile de mur'],
  ['prendre', 'droite_arriere', 'bord_bas_750', null, 'Côté droit : 2e pile de mur'],
  ['prendre', 'gauche_avant', 'bord_haut_1250', null, 'Côté gauche : 3e pile de mur'],
  ['prendre', 'gauche_arriere', 'bord_haut_750', null, 'Côté gauche : 4e pile (15 pierres à bord)'],
  ['poser', 'gauche_avant', 'B1', null, 'Mur du fond B1'], ['poser', 'droite_avant', 'B2', null, 'Mur du fond B2'],
  ['basculer', 'avant', null, null, 'Quart de tour de la came'],
  ['poser', 'avant', 'T1', 'gauche', 'Tour du fond T1'], ['poser', 'avant', 'T2', 'droite', 'Tour du fond T2'],
  ['poser', 'gauche_arriere', 'D1', null, 'Mur en diagonale D1'], ['poser', 'droite_arriere', 'D2', null, 'Mur en diagonale D2'],
  ['poser', 'avant', 'T3', 'centre', 'Tour T3 avec la dernière pierre de la came'], ['retour', null, null, null, 'Retour dans la salle du trône']];
function strategie(couleur) {
  const cote = n => !n ? n : n.includes('gauche') ? n.replace('gauche', 'droite') : n.replace('droite', 'gauche');
  return VOYAGE.map(([type, e, cible, pierre, titre]) => {
    if (couleur !== 'jaune') {
      e = cote(e); pierre = cote(pierre);
      if (type === 'prendre' && cible.startsWith('bord_')) { const k = cible.lastIndexOf('_'); cible = cible.slice(0, k + 1) + (TX - Number(cible.slice(k + 1))); }
    }
    return { type, e, cible, pierre, titre, reports: 0 };
  });
}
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
    if (a.pierre) { const p = pierreCame(l, a.pierre); if (!p) return []; [dx, dy] = p.rel; ids = [p.id]; }
    else { dx = EMPL[a.e].x; dy = EMPL[a.e].y; ids = l.map(p => p.id); }
    const M = murs(m.couleur);
    if (a.cible in M) { const zo = M[a.cible]; return [0, 180].map(d => [posePour(zo.cx, zo.cy, zo.cap - l[0].rel[2] + d, dx, dy), ids]); }
    const [x, y] = tours(m.couleur)[a.cible];
    return [0, 1, 2, 3, 4, 5, 6, 7].map(k => [posePour(x, y, k * 45, dx, dy), ids]);
  }
  const [x0, y0, x1, y1] = salle(m.couleur);
  return [0, 1, 2, 3, 4, 5, 6, 7].map(k => [[(x0 + x1) / 2, (y0 + y1) / 2, k * 45], []]);
}

/* ------------------------------------------------ déroulement (jeu/partie.py) */
const TOL_PASSAGE = [15, 3], TOL_ARRIVEE = [8, 2], TOL_ACTION = [5, 2];
class Partie {
  constructor(cond, couleur, duree = 100) {
    this.cond = cond; this.monde = new Monde(couleur); this.planif = new Planificateur(); this.duree = duree;
    Object.assign(this, { etat: 'pret', actions: strategie(couleur), i: 0, phase: null, plan: null, way: [], cible: null, excl: [], t0: 0,
      tAction: 0, tBloque: null, retourForce: false, evenements: [], statut: 'prêt', garde: null, scoreFinal: null, echec: null,
      bloquees: new Map(), margePlan: null, tGarde: null, calculMs: 0, calculMax: 0 });
  }
  note(x, t) { this.evenements.push([Math.round((t - this.t0) * 100) / 100, x]); }
  demarrer(t) { this.etat = 'en_cours'; this.phase = 'calcul'; this.t0 = t; this.note('début de la partie', t); }
  action() { return this.actions[this.i] || null; }
  autorise(pose, [vx, vy, w], t) {
    if (this.etat === 'en_cours' && t - this.t0 >= this.duree) return [false, 'fin du match'];
    const v = hyp(vx, vy); if (v < 1 && Math.abs(w) < 0.01) return [true, null];
    let H = Math.max(0.25, v / 800 + 0.15); const c = this.cible && this.etat === 'en_cours' ? this.cible.p : null;
    if (c) {
      if (v > 1) H = Math.min(H, (hyp(pose[0] - c[0], pose[1] - c[1]) + 10) / v);
      if (Math.abs(w) > 0.01 && v <= 1) H = Math.min(H, rad(Math.abs(ecartCap(c[2], pose[2])) + 2) / Math.abs(w));
    }
    const m = this.monde, ma = m.marges.arret_adversaire; let ap = [];
    for (const k of [0.34, 0.67, 1]) { ap = m.collisions(integrer(pose, vx, vy, w, H * k), 0, this.excl, ma, false); if (ap.length) break; }
    if (!ap.length) { this.garde = null; return [true, null]; }
    const av = m.collisions(pose, 0, this.excl, ma, false), neuf = ap.filter(x => !av.includes(x));
    if (!neuf.length) return [true, null];
    this.garde = neuf.includes('adversaire') ? 'adversaire trop près' : 'une pierre est sur le chemin';
    return [false, this.garde];
  }
  tick(t) {
    const pose = this.cond.pose;
    this.monde.suivre(pose);
    if (this.etat !== 'en_cours') return;
    if (t - this.t0 >= this.duree) return this.finir(t, pose, `fin des ${this.duree} s`);
    if (!this.retourForce && t - this.t0 >= this.duree - this.tempsRetour(pose)) {
      this.retourForce = true; this.cond.arreter();
      this.actions = [...this.actions.slice(0, this.i), { type: 'retour', titre: 'Retour dans la salle du trône', reports: 0 }];
      this.plan = null; this.cible = null; this.phase = 'calcul';
      this.note('plus beaucoup de temps : retour dans la salle du trône', t);
    }
    if (this.phase === 'calcul') { const a = performance.now(); this.preparer(t, pose); const d = performance.now() - a; this.calculMs = d; this.calculMax = Math.max(this.calculMax, d); }
    else if (['trajet', 'approche', 'recul'].includes(this.phase)) this.suivre(t, pose);
    else if (this.phase === 'action' && t >= this.tAction) {
      if (this.plan && this.plan.type === 'basculer') this.finie(t, pose);
      else { this.phase = 'recul'; this.envoyer(this.plan.Q, TOL_ARRIVEE); }
    } else if (this.phase === 'attente' && t >= this.tAction) this.phase = 'calcul';
  }
  tempsRetour(p) { const [x0, y0, x1, y1] = salle(this.monde.couleur); return hyp((x0 + x1) / 2 - p[0], (y0 + y1) / 2 - p[1]) / Math.max(50, 0.5 * this.cond.v) + 5; }
  preparer(t, pose) {
    const a = this.action();
    if (!a) return this.finir(t, pose, 'stratégie terminée');
    if (a.type === 'basculer') {
      if (!this.monde.peutBasculer()) return this.reporter(t, a, 'quart de tour impossible : une pile avant de côté est encore là');
      this.monde.basculer(a.e); this.statut = a.titre; this.note(a.titre, t);
      this.phase = 'action'; this.tAction = t + 1; this.plan = { type: 'basculer' }; return;
    }
    const m = this.monde, adv = m.adversaire, ma = m.marges;
    const sig = [this.actions.indexOf(a), a.titre, adv ? cle(adv) : '', arrondi(pose[0] / 20), arrondi(pose[1] / 20), arrondi(pose[2] / 5)].join('/');
    if (this.echec && this.echec[0] === sig && t < this.echec[1]) { this.phase = 'attente'; this.tAction = t + 0.5; return; }
    const cands = posesAction(m, a).map(([P, ids]) => [hyp(pose[0] - P[0], pose[1] - P[1]) + Math.abs(rad(ecartCap(P[2], pose[2]))) * 200, P, ids]);
    if (!cands.length) return this.reporter(t, a, a.titre + " : rien à prendre ou à poser pour l'instant");
    this.planif.lire(m);
    const ok = [];
    for (const [, P, ids] of cands.sort((x, y) => x[0] - y[0])) {
      const ex = a.type === 'prendre' ? ids : [];
      if (m.collisions(P, 0, ex, null).length) continue;
      const Q = this.approche(m, a, P, ex);
      if (Q) ok.push({ P, Q, ids });
    }
    if (!ok.length) return this.abandonner(t, a.titre + ' : impossible, la place est prise');
    let marge = ma.adversaire;
    if (adv) marge = Math.min(marge, Math.max(ma.arret_adversaire, Math.min(...m.empreinte(pose).map(r => distanceRects(r, adv))) - 10));
    const buts = ok.map(o => o.Q), r = this.planif.planifier(m, pose, buts, { margeAdv: marge }), meth = this.planif.info.methode;
    if (!r) {
      if (adv && this.planif.planifier(m, pose, buts)) { this.echec = [sig, t + 5]; return this.bloque(t, a); }
      return this.abandonner(t, `${a.titre} : aucun chemin possible (${meth})`);
    }
    const o = ok[r.indice];
    this.tBloque = null; this.echec = null; this.margePlan = marge; this.bloquees.delete(a);
    this.plan = { ...o, type: a.type, chemin: r.chemin }; this.way = r.chemin.slice(1);
    this.phase = 'trajet'; this.statut = a.titre; this.note(`${a.titre} (${meth}, ${Math.round(longueur(r.chemin))} mm)`, t);
    this.suivant();
  }
  approche(m, a, P, ex) {
    if (a.type !== 'prendre' && a.type !== 'poser') return P;
    const [ux, uy] = EMPL[a.e].deg;
    for (const f of [1, 0.75, 0.5]) {
      const [x, y] = versTable(P, ux * m.marges.approche * f, uy * m.marges.approche * f), Q = [x, y, P[2]];
      if (m.collisions(Q, m.marges.planification, [], null).length) continue;
      if (this.planif.troncon(Q, P, 0, ex, null, null)) return Q;
    }
    return null;
  }
  faisable(a) {
    const m = this.monde;
    if (a.type === 'prendre') return m.carriere(a.cible).length > 0 && m.vide(a.e);
    if (a.type === 'poser') { const l = m.portees(a.e); return a.pierre ? !!pierreCame(l, a.pierre) : l.length > 0 && !l.some(p => p.debout); }
    if (a.type === 'basculer') return m.peutBasculer() && m.portees(a.e).some(p => !p.debout);
    return false;
  }
  bloque(t, a) {
    const k = this.monde.adversaire ? cle(this.monde.adversaire) : null;
    this.bloquees.set(a, k);
    for (let j = this.i + 1; j < this.actions.length; j++) {
      const b = this.actions[j], came = a.type === 'prendre' && a.e === 'avant' && b.type === 'prendre';
      if (this.faisable(b) && a.reports < 3 && !came && this.bloquees.get(b) !== k) {
        a.reports++; this.actions.splice(this.i, 1); this.actions.splice(j, 0, a);
        this.note(`l'adversaire bloque « ${a.titre} » : je fais d'abord « ${b.titre} »`, t);
        this.phase = 'calcul'; this.echec = null; return;
      }
    }
    const raison = `${a.titre} : l'adversaire bloque le passage, j'attends qu'il bouge`;
    if (this.tBloque === null) { this.tBloque = t; this.note(raison, t); }
    if (t - this.tBloque > 30) return this.abandonner(t, 'bloqué depuis 30 s');
    this.statut = raison; this.phase = 'attente'; this.tAction = t + 0.5;
  }
  reporter(t, a, raison) {
    const dep = [];
    for (let j = this.i + 1; j < this.actions.length; j++) {
      const b = this.actions[j];
      if (a.type === 'poser' && b.type === 'prendre' && b.e === a.e) dep.push(j);
      if (a.type === 'poser' && a.pierre && b.type === 'basculer') dep.push(j);
      if (a.type === 'basculer' && b.type === 'poser' && ['gauche_avant', 'droite_avant'].includes(b.e)) dep.push(j);
    }
    if (dep.length && a.reports < 6) {
      a.reports++; const j = Math.max(...dep);
      this.actions.splice(this.i, 1); this.actions.splice(j, 0, a);
      this.note(`« ${a.titre} » attendra « ${this.actions[j - 1].titre} »`, t); this.phase = 'calcul'; return;
    }
    this.abandonner(t, raison);
  }
  abandonner(t, raison) { this.note('abandon : ' + raison, t); this.i++; this.plan = null; this.cible = null; this.phase = 'calcul'; this.tBloque = null; }
  envoyer(p, tol) { this.cible = { n: this.cond.aller(p, tol), p }; }
  suivant() { const p = this.way.shift(); this.envoyer(p, this.way.length ? TOL_PASSAGE : TOL_ARRIVEE); }
  suivre(t, pose) {
    if (!this.cible) { this.phase = 'calcul'; return; }
    const e = this.cond.etat(this.cible.n), a = this.action();
    if (this.phase === 'trajet' && this.cheminBloque(pose)) {
      this.cond.arreter(); this.note("l'adversaire coupe mon chemin : je cherche un autre passage", t); this.phase = 'calcul'; return;
    }
    if (this.garde && e === 'en_route') {
      this.statut = `${a.titre} : évitement (${this.garde})`;
      if (this.tGarde === null) this.tGarde = t;
      if (this.phase === 'trajet' && t - this.tGarde > 1.5) { this.cond.arreter(); this.tGarde = null; this.garde = null; this.phase = 'calcul'; return; }
    } else { this.tGarde = null; if (e === 'en_route' && a) this.statut = a.titre; }
    if (e !== 'arrive') return;
    if (this.phase === 'trajet') {
      if (this.way.length) return this.suivant();
      if (this.plan.Q === this.plan.P) return this.finie(t, pose);
      this.phase = 'approche'; this.excl = this.plan.type === 'prendre' ? this.plan.ids : []; this.envoyer(this.plan.P, TOL_ACTION);
    } else if (this.phase === 'approche') {
      this.phase = 'action'; this.tAction = t + 0.6;
      if (a.type === 'prendre') { this.monde.prendre(a.e, this.plan.ids, pose); this.excl = []; }
      else this.excl = this.monde.poser(a.e, pose, this.plan.ids);
      const n = this.plan.ids.length;
      this.note(`${a.titre} : ${a.type === 'prendre' ? 'pris' : 'posé'} (${n} pierre${n > 1 ? 's' : ''})`, t);
    } else { this.excl = []; this.finie(t, pose); }
  }
  finie(t, pose) {
    const a = this.action();
    if (a && a.type === 'retour') return this.finir(t, pose, 'de retour dans la salle du trône');
    this.i++; this.plan = null; this.cible = null; this.phase = 'calcul';
  }
  finir(t, pose, raison) {
    this.cond.arreter(); this.etat = 'finie'; this.phase = null; this.cible = null;
    this.scoreFinal = this.monde.score(pose); this.statut = `fini : ${raison}`; this.raisonFin = raison;
    this.note(`partie finie (${raison}) : ${this.scoreFinal.total} points`, t);
  }
  cheminBloque(pose) {
    const adv = this.monde.adversaire; if (!adv) return false;
    let mg = (this.monde.marges.adversaire + this.monde.marges.arret_adversaire) / 2;
    if (this.margePlan !== null) mg = Math.min(mg, this.margePlan - 15);
    const a = gonfle(adv, mg), reste = [pose, this.cible.p, ...this.way], parts = this.monde.empreinteRobot();
    const R = Math.max(...parts.map(r => rayon(r) + hyp(r.cx, r.cy)));
    for (let x = 0; x + 1 < reste.length; x++) {
      const p = reste[x], q = reste[x + 1];
      if (distSegment(adv.cx, adv.cy, p, q) > R + rayon(a)) continue;
      const n = Math.max(1, Math.floor(hyp(q[0] - p[0], q[1] - p[1]) / 25), Math.floor(Math.abs(ecartCap(q[2], p[2])) / 3));
      for (let k = 0; k <= n; k++) { const po = interpoler(p, q, k / n); if (parts.some(r => chevauchent(place(r, po), a))) return true; }
    }
    return false;
  }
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
  constructor(pose, v) { this.base = new Base(pose, 600); this.pose = pose; this.v = v; this.reg = new Regulateur(v); this.n = 0; this.arrive = 0; this.annule = 0; this.cible = null; this.evitements = 0; }
  aller(p, tol) { this.reg.tol = tol; this.reg.zero(); this.cible = p; return ++this.n; }
  etat(n) { return this.annule >= n ? 'annule' : this.arrive >= n ? 'arrive' : 'en_route'; }
  arreter() { this.cible = null; this.annule = this.n; this.reg.zero(); this.base.envoyer([0, 0, 0]); }
  commander(dt, garde, t) {
    if (!this.cible) return;
    let [c, ar] = this.reg.consigne(this.pose, this.cible, dt);
    if (ar) { this.arrive = this.n; this.cible = null; this.reg.zero(); this.base.envoyer([0, 0, 0]); return; }
    if (garde && !garde(this.pose, c, t)[0]) { this.evitements++; this.reg.zero(); c = [0, 0, 0]; }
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
    this.partie = new Partie(this.cond, this.o.couleur, this.o.duree);
    const pa = this.o.adversaire === undefined ? depart(autre) : this.o.adversaire;
    this.adv = pa && new Conducteur(pa, this.o.vitesseAdv);
    if (this.adv) this.adv.base.vmax = 600;
    this.t = 0; this.k = 0; this.dt = 0.02; this.ordres = []; this.contacts = []; this.distMin = Infinity; this.dernierContact = new Map();
    this.alea = hasard(this.o.graine); this.err = [0, 0, 0]; this.vueAdv(); this.partie.demarrer(0);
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
    const pierres = m.obstacles().map(o => o.r), tolP = 3;
    let stop = false;
    if (this.adv && nous.some(r => chevauchent(r, rAdv(this.adv.base.pose), 0))) { const avant = parts.map(r => place(r, c.pose)); if (Math.min(...avant.map(r => distanceVraie(r, rAdv(this.adv.base.pose)))) >= Math.min(...nous.map(r => distanceVraie(r, rAdv(this.adv.base.pose))))) { this.contact('notre robot touche l\'adversaire'); stop = true; } }
    if (pierres.some(o => nous.some(r => recouvrement(r, o) > tolP)) && !pierres.some(o => parts.some(r => recouvrement(place(r, c.pose), o) > tolP))) { this.contact('notre robot touche une pierre'); }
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
      hitbox: m.empreinte(this.cond.base.pose), chemin: p.etat === 'en_cours' ? [this.cond.base.pose, ...(p.cible ? [p.cible.p] : []), ...p.way] : [],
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
const API = { Match, Partie, Planificateur, Monde, Conducteur, murs, tours, salle, depart, coins, place, rect, versRobot, CONFIG, TX, TY, N3, NX, NY, NK, hasard };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else racine.Moteur = API;
})(typeof self !== 'undefined' ? self : this);
