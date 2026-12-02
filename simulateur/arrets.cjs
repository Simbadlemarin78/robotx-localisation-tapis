/* Pourquoi notre robot est-il arrêté ? Rejoue les matchs du banc gradué et classe chaque arrêt de plus
   de 3 s d'après ce que le robot disait à ce moment-là (son statut).

   node simulateur/arrets.cjs                 les niveaux 3 à 5 : temps arrêté par cause
   node simulateur/arrets.cjs --niveau 5 -v   un niveau, avec la liste des arrêts de chaque match
   node simulateur/arrets.cjs --match 5 7     un seul match (niveau 5, no 7), avec le journal du robot
   --moteur fichier.js pour une autre version du moteur. */
const path = require('path');
const arg = n => { const i = process.argv.indexOf(n); return i < 0 ? null : process.argv[i + 1]; };
const B = require('./banc_niveaux.cjs');
const M = require(path.resolve(arg('--moteur') || path.join(__dirname, 'moteur.js')));
const detail = process.argv.includes('-v'), SEUIL = 3;
const f0 = x => x.toFixed(0), f1 = x => x.toFixed(1).replace('.', ',');

/* Le statut sans ce qui change d'un match à l'autre (nom de la zone, de la carrière...). */
function cause(p) {
  const s = p.statut || '';
  if (p.etat === 'finie') return 'match fini';
  if (/barre mon recul/.test(s)) return "l'adversaire barre mon recul";
  if (/Aucune action possible/.test(s)) return 'aucune action possible';
  if (/évitement/.test(s)) return 'évitement : ' + (p.garde || '?');
  if (/contre cette pile/.test(s)) return "l'adversaire est contre la pile à prendre";
  const a = p.a ? p.a.type : '?';
  return `en route (${a}), phase ${p.phase}`;
}

function jouer(i, k, journal) {
  const x = B.match(i, k), m = new M.Match(x.options), o = x.ordres.slice(), arrets = [];
  let avant = m.cond.base.pose.slice(), debut = null, vu = null;
  const clore = t => {
    if (debut !== null && t - debut > SEUIL) arrets.push({ t0: debut, d: t - debut, ...vu });
    debut = null; vu = null;
  };
  while (m.partie.etat !== 'finie') {
    while (o.length && o[0][0] <= m.k) { const y = o.shift(); m.ordre(y[1], y[2], y[3]); }
    m.pas();
    const p = m.cond.base.pose;
    if (Math.hypot(p[0] - avant[0], p[1] - avant[1]) > 0.1 || Math.abs(p[2] - avant[2]) > 0.02) clore(m.t);
    else {
      if (debut === null) debut = m.t;
      // Ce que le robot dit 1,5 s après le début de l'arrêt : avant, il finit souvent un geste.
      if (vu === null && m.t - debut >= 1.5) {
        const a = m.adv.base.pose, pa = m.partie;
        vu = { cause: cause(pa), statut: pa.statut, robot: p.map(Math.round), adv: a.map(Math.round), ecart: Math.round(Math.hypot(p[0] - a[0], p[1] - a[1])),
          portees: pa.monde.portees().length };
      }
    }
    avant = p.slice();
  }
  clore(m.t);
  const r = m.rapport();
  if (journal) for (const e of r.evenements) console.log('   ', typeof e === 'string' ? e : JSON.stringify(e));
  return { points: r.points, arrets, zones: Object.keys(r.zones || {}) };
}

const un = process.argv.indexOf('--match');
if (un >= 0) {
  const i = Number(process.argv[un + 1]) - 1, k = Number(process.argv[un + 2]) - 1, r = jouer(i, k, true);
  console.log(`${B.NIVEAUX[i].nom}, no ${k + 1} : ${r.points} points`);
  for (const a of r.arrets) console.log(`  de ${f1(a.t0)} à ${f1(a.t0 + a.d)} s (${f1(a.d)} s) : ${a.statut} | robot en (${a.robot}), ${a.portees} pierres portées | adversaire en (${a.adv}), à ${a.ecart} mm`);
} else {
  const niveaux = arg('--niveau') ? [Number(arg('--niveau')) - 1] : [2, 3, 4], total = new Map();
  for (const i of niveaux) {
    const parCause = new Map();
    let somme = 0;
    for (let k = 0; k < B.PAR_NIVEAU; k++) {
      const r = jouer(i, k, false);
      if (detail) {
        console.log(`  no ${String(k + 1).padStart(2)} : ${String(r.points).padStart(2)} points (${r.zones.join(' ') || 'rien'})` + (r.arrets.length ? '' : ' ; aucun arrêt'));
        for (const a of r.arrets) console.log(`        ${f0(a.t0).padStart(3)} à ${f0(a.t0 + a.d).padStart(3)} s : ${a.cause} | robot (${a.robot}), ${a.portees} pierres | adversaire (${a.adv}), à ${a.ecart} mm`);
      }
      for (const a of r.arrets) {
        for (const c of [parCause, total]) { const x = c.get(a.cause) || { s: 0, n: 0 }; x.s += a.d; x.n++; c.set(a.cause, x); }
        somme += a.d;
      }
    }
    console.log(`${B.NIVEAUX[i].nom} : ${f1(somme / B.PAR_NIVEAU)} s à l'arrêt par match`);
    for (const [c, x] of [...parCause].sort((a, b) => b[1].s - a[1].s)) console.log(`   ${f0(x.s).padStart(5)} s en ${String(x.n).padStart(3)} arrêts : ${c}`);
  }
  if (niveaux.length > 1) {
    console.log('Ensemble :');
    for (const [c, x] of [...total].sort((a, b) => b[1].s - a[1].s)) console.log(`   ${f0(x.s).padStart(5)} s en ${String(x.n).padStart(3)} arrêts : ${c}`);
  }
}
