/* Banc d'essai de la stratégie : mêmes adversaires pour toutes les versions.
   node simulateur/banc.cjs [moteur.js]     -> moyenne des points par famille de matchs */
const path = require('path'), fs = require('fs');
const M = require(path.resolve(process.argv[2] || path.join(__dirname, 'moteur.js')));
const detail = process.argv.includes('-v');
function jouer(o, ordres) {
  const m = new M.Match(o); let k = 0;
  while (m.pas()) while (ordres && k < ordres.length && ordres[k][0] <= m.t) { const x = ordres[k++]; m.ordre(x[1], x[2], x[3]); }
  return m;
}
const familles = {};
const ajouter = (f, nom, m) => { const r = m.rapport(); (familles[f] = familles[f] || []).push({ nom, p: r.points, c: r.contacts, ms: m.partie.calculMax, d: r.duree }); };
ajouter('sans adversaire', 'jaune', jouer({ adversaire: null })); ajouter('sans adversaire', 'bleu', jouer({ adversaire: null, couleur: 'bleu' }));
for (let g = 1; g <= 4; g++) ajouter('sans adversaire, erreur 5 mm', 'graine ' + g, jouer({ adversaire: null, bruit: 5, graine: g }));
for (const f of fs.readdirSync(path.join(__dirname, 'retours')).filter(f => f.endsWith('.json'))) {
  const r = JSON.parse(fs.readFileSync(path.join(__dirname, 'retours', f), 'utf8'));
  ajouter('matchs de Jean', f, jouer({ ...r.options }, r.ordres.map(x => [x[0] * 0.02, x[1], x[2], x[3]])));
}
for (const x of [900, 1200, 1500]) for (const y of [400, 700, 1000, 1300, 1600]) {
  if (x === 1500 && (y === 400 || y === 1600)) continue;           // sur une carrière
  ajouter('garé de notre côté', `(${x}, ${y})`, jouer({ adversaire: [x, y, 0], bruit: 5 }));
}
const a = M.hasard(77);
for (let k = 0; k < 40; k++) { const l = []; for (let t = 2; t < 98; t += 4 + 4 * a()) l.push([t, 300 + 2400 * a(), 200 + 1600 * a(), 360 * a()]); ajouter('au hasard partout', 'no ' + k, jouer({ bruit: 5, graine: k + 1 }, l)); }
for (let k = 0; k < 40; k++) { const l = []; for (let t = 8 + 20 * a(); t < 98; t += 8 + 14 * a()) l.push([t, 800 + 700 * a(), 300 + 1400 * a(), 360 * a()]); ajouter('vient nous gêner', 'no ' + k, jouer({ bruit: 5, graine: k + 50 }, l)); }
for (const [f, l] of Object.entries(familles)) {
  const c = {}; l.forEach(r => r.c.forEach(x => c[x[1]] = (c[x[1]] || 0) + 1));
  console.log(`${f.padEnd(30)} moyenne ${(l.reduce((s, r) => s + r.p, 0) / l.length).toFixed(1)} pts (${l.map(r => r.p).join(' ')}) calcul max ${Math.round(Math.max(...l.map(r => r.ms)))} ms`);
  if (Object.keys(c).length) console.log('    contacts :', Object.entries(c).map(([k, n]) => `${k} ${n}`).join(' ; '));
  if (detail) l.forEach(r => console.log('   ', r.nom, r.p, r.d));
}
