/* Banc gradué : 100 matchs en 5 niveaux de 20, du plus facile (l'adversaire reste chez lui) au plus
   dur (il vient se garer dans notre zone), puis les matchs de Jean (simulateur/retours), hors total.
   Les adversaires sont tirés ici, pas dans le moteur : ils sont les mêmes pour toutes les versions.

   node simulateur/banc_niveaux.cjs --nom etape9                     joue, affiche, enregistre simulateur/bancs/etape9.json
   node simulateur/banc_niveaux.cjs --nom etape8 --moteur vieux.js   pareil avec un autre moteur.js
   node simulateur/banc_niveaux.cjs --comparer etape8 etape9         tableau avant / après, sans rejouer
   node simulateur/banc_niveaux.cjs --voir etape9                    réaffiche un banc déjà joué
   node simulateur/banc_niveaux.cjs --niveaux                        décrit les 5 niveaux
   Ajouter -v pour le détail match par match. Jouer les 100 matchs prend une dizaine de minutes.
   --graine 1000 change le tirage de l'erreur de position (pas les adversaires) : rejouer ainsi la même
   version montre de combien les moyennes bougent toutes seules. */
const path = require('path'), fs = require('fs');
const arg = n => { const i = process.argv.indexOf(n); return i < 0 ? null : process.argv[i + 1]; };
const DOSSIER = path.join(__dirname, 'bancs'), detail = process.argv.includes('-v');
const PAR_NIVEAU = 20, PAS = 0.02;
const ARRET_COMPTE = 3;     // un arrêt de plus de 3 s est une attente (prendre ou poser dure moins de 1 s)
const ARRET_LONG = 10;      // au-delà de 10 s hors de sa salle du trône, le robot est vraiment coincé

/* Tirage au sort reproductible (mulberry32), indépendant du moteur. */
function alea(graine) {
  let a = graine >>> 0;
  return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}
const entre = (a, x0, x1) => Math.round(x0 + (x1 - x0) * a());
/* Va et vient : un nouvel endroit toutes les d0 à d1 secondes, à partir de t0. */
function vaEtVient(a, t0, d0, d1, x0, x1, y0, y1) {
  const l = [];
  for (let t = t0; t < 98; t += d0 + (d1 - d0) * a()) l.push([t, entre(a, x0, x1), entre(a, y0, y1), entre(a, 0, 359)]);
  return l;
}

/* Les ordres donnés à l'adversaire pendant un match : [instant (s), x, y, cap]. Notre château est du
   côté x = 0, le sien du côté x = 3000 ; il part de sa salle du trône, en (2750, 1000). Il roule tout
   droit à 600 mm/s, sans regarder : une pile de pierres ou notre robot sur sa route l'arrête. */
const NIVEAUX = [
  { nom: '1. reste chez lui',
    quoi: 'il va et vient dans son tiers de la table (x de 2100 à 2700), un nouvel endroit toutes les 4 à 8 s',
    ordres: a => vaEtVient(a, 2, 4, 8, 2100, 2700, 250, 1750) },
  { nom: "2. s'avance jusqu'au milieu",
    quoi: "il va et vient dans sa moitié, jusqu'aux carrières du centre (x de 1700 à 2700)",
    ordres: a => vaEtVient(a, 2, 4, 8, 1700, 2700, 250, 1750) },
  { nom: '3. traverse toute la table',
    quoi: 'il va partout, chez nous comme chez lui (x de 300 à 2700), un nouvel endroit toutes les 4 à 8 s',
    ordres: a => vaEtVient(a, 2, 4, 8, 300, 2700, 200, 1800) },
  { nom: '4. vient nous gêner',
    quoi: 'après 8 à 28 s, il va et vient devant notre château (x de 800 à 1500) et reste 8 à 22 s à chaque endroit',
    ordres: a => vaEtVient(a, 8 + 20 * a(), 8, 22, 800, 1500, 300, 1700) },
  { nom: '5. se gare dans notre zone',
    quoi: 'après 5 à 45 s, il vient se garer devant notre porte ou dans notre château (x de 780 à 1050, y de 600 à 1400) ; une fois sur deux, il change de place 20 à 40 s plus tard',
    ordres: a => {
      const t = 5 + 40 * a(), ici = () => [entre(a, 780, 1050), entre(a, 600, 1400), entre(a, 0, 359)];
      // Il arrive par le milieu de la table et passe entre les deux carrières du centre sans tourner
      // (sinon un de ses coins accroche une pile et il reste là), puis il va se garer.
      const l = [[t, 1150, 1000, 180], [t + 4, ...ici()]];
      if (a() < 0.5) l.push([t + 20 + 20 * a(), ...ici()]);
      return l;
    } },
];

/* Joue un match et mesure : points, retour, temps passé arrêté, contacts, présence de l'adversaire.
   ordres : [numéro du pas de 20 ms, x, y, cap]. */
function jouer(M, options, ordres) {
  const m = new M.Match(options), o = ordres.slice();
  let avant = m.cond.base.pose.slice(), debut = null, maison = false, attente = 0, aLaMaison = 0, plusLong = 0, chezNous = 0, n = 0;
  // Un arrêt dans la salle du trône (le robot est rentré, il attend la fin) est compté à part : il ne coûte rien.
  const clore = t => {
    if (debut === null) return;
    const d = t - debut;
    if (maison) { if (d > ARRET_COMPTE) aLaMaison += d; } else { if (d > ARRET_COMPTE) attente += d; plusLong = Math.max(plusLong, d); }
    debut = null;
  };
  while (m.partie.etat !== 'finie') {
    while (o.length && o[0][0] <= m.k) { const x = o.shift(); m.ordre(x[1], x[2], x[3]); }
    m.pas();
    const p = m.cond.base.pose;
    // Il roule s'il fait plus de 5 mm/s ou plus de 1 degré/s.
    if (Math.hypot(p[0] - avant[0], p[1] - avant[1]) > 0.1 || Math.abs(p[2] - avant[2]) > 0.02) clore(m.t);
    else if (debut === null) { debut = m.t; maison = m.partie.chezSoi(p); }
    avant = p.slice(); n++;
    if (m.adv && (m.o.couleur === 'jaune' ? m.adv.base.pose[0] < M.TX / 2 : m.adv.base.pose[0] > M.TX / 2)) chezNous++;
  }
  clore(m.t);
  const r = m.rapport(), s = m.partie.scoreFinal || m.partie.monde.score(null), types = r.contacts.map(c => c[1]);
  const c = re => types.filter(x => re.test(x)).length, d1 = x => Math.round(x * 10) / 10;
  return { p: r.points, t: r.duree, ret: s.retour, att: d1(attente), mais: d1(aLaMaison), max: d1(plusLong), moitie: Math.round(100 * chezNous / Math.max(1, n)),
    adv: c(/notre robot touche l.adversaire/), pierre: c(/notre robot touche une pierre/), bord: c(/notre robot touche le bord/),
    roulait: c(/choc pendant/), arrete: c(/rentre dedans/) };
}

const moy = (l, f) => l.length ? l.reduce((s, x) => s + f(x), 0) / l.length : 0;
const som = (l, f) => l.reduce((s, x) => s + f(x), 0);
function resume(l) {
  return { n: l.length, points: moy(l, x => x.p), mini: Math.min(...l.map(x => x.p)), maxi: Math.max(...l.map(x => x.p)), attente: moy(l, x => x.att), maison: moy(l, x => x.mais || 0),
    longs: l.filter(x => x.max > ARRET_LONG).length, rentres: l.filter(x => x.ret >= 10).length, moitie: moy(l, x => x.moitie),
    adv: som(l, x => x.adv), pierres: som(l, x => x.pierre + x.bord), roulait: som(l, x => x.roulait), arrete: som(l, x => x.arrete) };
}
const f1 = x => x.toFixed(1).replace('.', ',');
const tous = b => b.niveaux.flatMap(nv => nv.matchs);

function afficher(b) {
  console.log(`Banc gradué « ${b.nom} » (${b.date}) : 600 mm/s, 100 s, position mesurée à 5 mm près`);
  console.log('niveau'.padEnd(30) + 'adv. chez nous'.padStart(15) + 'points'.padStart(8) + 'de - à'.padStart(10) + "à l'arrêt".padStart(11) + 'à la maison'.padStart(13) + 'coincé'.padStart(9) + 'rentré'.padStart(9)
    + 'touche adv.'.padStart(13) + 'pierre'.padStart(8) + 'choc en roulant'.padStart(17) + 'il nous percute'.padStart(17));
  const ligne = (nom, l) => {
    const r = resume(l);
    console.log(nom.padEnd(30) + `${Math.round(r.moitie)} %`.padStart(15) + f1(r.points).padStart(8) + `${r.mini} - ${r.maxi}`.padStart(10) + `${f1(r.attente)} s`.padStart(11) + `${f1(r.maison)} s`.padStart(13) + `${r.longs} / ${r.n}`.padStart(9)
      + `${r.rentres} / ${r.n}`.padStart(9) + String(r.adv).padStart(13) + String(r.pierres).padStart(8) + String(r.roulait).padStart(17) + String(r.arrete).padStart(17));
    if (detail) l.forEach((x, i) => console.log(`     no ${String(i + 1).padStart(2)} : ${String(x.p).padStart(2)} points, fini à ${f1(x.t)} s, arrêté ${f1(x.att)} s (plus long arrêt ${f1(x.max)} s) et ${f1(x.mais || 0)} s à la maison, ${x.ret >= 10 ? 'rentré' : x.ret ? 'à moitié rentré' : 'pas rentré'}, `
      + `adversaire chez nous ${x.moitie} % du temps, touche l'adversaire ${x.adv}, une pierre ${x.pierre + x.bord}, chocs en roulant ${x.roulait}, il nous percute ${x.arrete}`));
  };
  b.niveaux.forEach(nv => ligne(nv.nom, nv.matchs));
  if (b.niveaux.length > 1) ligne(`Les ${tous(b).length} matchs`, tous(b));
  if (b.jean.length) ligne('Matchs de Jean (hors total)', b.jean);
  console.log('adv. chez nous : part du match que l\'adversaire passe dans notre moitié de table.');
  console.log(`à l'arrêt : temps moyen par match où notre robot ne bouge pas hors de sa salle du trône, en ne comptant que les arrêts de plus de ${ARRET_COMPTE} s. à la maison : pareil, une fois rentré.`);
  console.log(`coincé : matchs avec un arrêt de plus de ${ARRET_LONG} s hors de la salle du trône.`);
  console.log("touche adv. : notre robot touche l'adversaire par son propre mouvement. pierre : il touche une pierre ou le bord. choc en roulant : choc alors que les deux roulent. il nous percute : notre robot était arrêté.");
}

function comparer(a, b) {
  console.log(`« ${a.nom} » puis « ${b.nom} », mêmes adversaires`);
  console.log('niveau'.padEnd(30) + 'points'.padStart(17) + "à l'arrêt (s)".padStart(18) + 'à la maison (s)'.padStart(18) + 'coincé'.padStart(11) + 'rentré'.padStart(11) + 'touche adv.'.padStart(13) + 'choc en roulant'.padStart(17) + '   matchs : mieux / pareil / moins bien');
  const ligne = (nom, la, lb) => {
    const ra = resume(la), rb = resume(lb), n = Math.min(la.length, lb.length), puis = (x, y) => `${x} puis ${y}`;
    let mieux = 0, pareil = 0, moins = 0;
    for (let i = 0; i < n; i++) { if (lb[i].p > la[i].p) mieux++; else if (lb[i].p < la[i].p) moins++; else pareil++; }
    console.log(nom.padEnd(30) + puis(f1(ra.points), f1(rb.points)).padStart(17) + puis(f1(ra.attente), f1(rb.attente)).padStart(18) + puis(f1(ra.maison), f1(rb.maison)).padStart(18) + puis(ra.longs, rb.longs).padStart(11)
      + puis(ra.rentres, rb.rentres).padStart(11) + puis(ra.adv, rb.adv).padStart(13) + puis(ra.roulait, rb.roulait).padStart(17) + `   ${mieux} / ${pareil} / ${moins}`);
  };
  a.niveaux.forEach((nv, i) => ligne(nv.nom, nv.matchs, b.niveaux[i].matchs));
  ligne(`Les ${tous(a).length} matchs`, tous(a), tous(b));
  if (a.jean.length && b.jean.length) ligne('Matchs de Jean (hors total)', a.jean, b.jean);
}

const lire = nom => JSON.parse(fs.readFileSync(path.join(DOSSIER, nom + '.json'), 'utf8'));
const ecrire = b => {
  const liste = l => '[\n' + l.map(x => '   ' + JSON.stringify(x)).join(',\n') + '\n  ]';
  const texte = `{\n "nom": ${JSON.stringify(b.nom)},\n "date": ${JSON.stringify(b.date)},\n "niveaux": [\n`
    + b.niveaux.map(nv => `  {"nom": ${JSON.stringify(nv.nom)}, "quoi": ${JSON.stringify(nv.quoi)}, "matchs": ${liste(nv.matchs)}}`).join(',\n') + `\n ],\n "jean": ${liste(b.jean)}\n}\n`;
  fs.mkdirSync(DOSSIER, { recursive: true });
  fs.writeFileSync(path.join(DOSSIER, b.nom + '.json'), texte);
};

/* Le match numéro k (à partir de 0) du niveau i (à partir de 0) : options du match et ordres de l'adversaire. */
const match = (i, k, graine = 0) => ({ options: { bruit: 5, graine: graine + 100 * (i + 1) + k },
  ordres: NIVEAUX[i].ordres(alea(1000 * (i + 1) + k)).map(x => [Math.round(x[0] / PAS), x[1], x[2], x[3]]) });

const ic = process.argv.indexOf('--comparer');
if (require.main !== module) module.exports = { NIVEAUX, PAR_NIVEAU, match, jouer };   // pour un outil de diagnostic
else if (ic >= 0) comparer(lire(process.argv[ic + 1]), lire(process.argv[ic + 2]));
else if (arg('--voir')) afficher(lire(arg('--voir')));
else if (process.argv.includes('--niveaux')) NIVEAUX.forEach(nv => console.log(`${nv.nom} : ${nv.quoi}`));
else {
  const M = require(path.resolve(arg('--moteur') || path.join(__dirname, 'moteur.js')));
  const b = { nom: arg('--nom') || 'essai', date: new Date().toISOString().slice(0, 10), niveaux: [], jean: [] };
  const seul = arg('--niveau') ? Number(arg('--niveau')) : 0, combien = arg('--matchs') ? Number(arg('--matchs')) : PAR_NIVEAU;   // pour un essai rapide
  const graine = Number(arg('--graine') || 0);
  NIVEAUX.forEach((nv, i) => {
    if (seul && seul !== i + 1) return;
    const matchs = [];
    for (let k = 0; k < combien; k++) { const x = match(i, k, graine); matchs.push(jouer(M, x.options, x.ordres)); }
    b.niveaux.push({ nom: nv.nom, quoi: nv.quoi, matchs });
    console.error(`${nv.nom} : joué`);
  });
  if (!seul) {
    const retours = path.join(__dirname, 'retours');
    for (const f of fs.readdirSync(retours).filter(f => f.endsWith('.json')).sort()) {
      const r = JSON.parse(fs.readFileSync(path.join(retours, f), 'utf8'));
      b.jean.push(jouer(M, r.options, r.ordres));          // ses ordres, puis le match va au bout des 100 s
    }
    ecrire(b);
  }
  afficher(b);
}
