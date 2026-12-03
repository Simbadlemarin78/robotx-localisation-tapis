/* Le banc gradué joué sur plusieurs tirages de l'erreur de position, en parallèle (étape 12).

   Un match dépend du tirage : sur un seul tirage (100 matchs), la moyenne bouge toute seule d'un demi-point
   et un seul match peut passer de 50 à 89 points. Ici chaque version joue les mêmes 100 adversaires avec
   6 tirages (600 matchs), et les deux versions sont comparées match par match : un écart de 0,4 point se voit.

   node simulateur/banc_tirages.cjs --nom etape12                 joue les 6 tirages (7 minutes), garde bancs/tirages/etape12_gN.json
   node simulateur/banc_tirages.cjs --nom essai --moteur f.js     pareil avec une autre version de moteur.js
   node simulateur/banc_tirages.cjs --comparer etape11 etape12    avant / après, avec l'écart et son incertitude
   Options : --tirages 0,1000,2000 (par défaut 0,1000,2000,3000,4000,5000) ; -v : les matchs qui changent.
   Les matchs sont ceux de banc_niveaux.cjs (le tirage 0 donne exactement son résultat). */
const path = require('path'), fs = require('fs'), cp = require('child_process');
const B = require(path.join(__dirname, 'banc_niveaux.cjs'));
const DOSSIER = path.join(__dirname, 'bancs', 'tirages');
const arg = n => { const i = process.argv.indexOf(n); return i < 0 ? null : process.argv[i + 1]; };
const TIRAGES = (arg('--tirages') || '0,1000,2000,3000,4000,5000').split(',').map(Number);
const fichier = (nom, g) => path.join(DOSSIER, `${nom}_g${g}.json`);
const f1 = x => (x < 0 ? '-' : '') + Math.abs(x).toFixed(1).replace('.', ',');
const moy = l => l.reduce((s, x) => s + x, 0) / Math.max(1, l.length);
/* Erreur type d'une moyenne : l'écart mesuré est sûr quand il vaut au moins 2 fois ce nombre. */
const incertitude = l => { const m = moy(l); return Math.sqrt(l.reduce((s, x) => s + (x - m) ** 2, 0) / Math.max(1, l.length - 1) / Math.max(1, l.length)); };

/* Un ouvrier : une part des matchs d'un tirage. */
const io = process.argv.indexOf('--ouvrier');
if (io >= 0) {
  const [moteur, niveau, k0, k1, graine] = process.argv.slice(io + 1), M = require(path.resolve(moteur)), out = [];
  if (niveau === 'jean') {
    const d = path.join(__dirname, 'retours');
    for (const f of fs.readdirSync(d).filter(f => f.endsWith('.json')).sort()) { const r = JSON.parse(fs.readFileSync(path.join(d, f), 'utf8')); out.push(B.jouer(M, r.options, r.ordres)); }
  } else for (let k = Number(k0); k < Number(k1); k++) { const x = B.match(Number(niveau), k, Number(graine)); out.push(B.jouer(M, x.options, x.ordres)); }
  process.stdout.write(JSON.stringify(out));
  return;
}

/* Joue un tirage : 16 ouvriers à la fois (chaque niveau en 3 parts, et les matchs de Jean). */
function jouer(nom, moteur, graine) {
  return new Promise(fin => {
    const lots = []; for (let i = 0; i < B.NIVEAUX.length; i++) for (const [a, b] of [[0, 7], [7, 14], [14, B.PAR_NIVEAU]]) lots.push([String(i), a, b]);
    lots.push(['jean', 0, 0]);
    const t0 = Date.now(), res = new Array(lots.length); let reste = lots.length;
    lots.forEach(([niveau, a, b], j) => cp.execFile(process.execPath, [__filename, '--ouvrier', moteur, niveau, String(a), String(b), String(graine)], { maxBuffer: 1 << 26 }, (err, out, e2) => {
      if (err) { console.error('ERREUR', niveau, a, b, String(e2).slice(0, 2000)); process.exitCode = 1; res[j] = []; } else res[j] = JSON.parse(out);
      if (--reste) return;
      const b = { nom, graine, date: new Date().toISOString().slice(0, 10), jean: res[lots.length - 1],
        niveaux: B.NIVEAUX.map((nv, i) => ({ nom: nv.nom, matchs: lots.map((l, j) => l[0] === String(i) ? res[j] : []).flat() })) };
      fs.mkdirSync(DOSSIER, { recursive: true });
      fs.writeFileSync(fichier(nom, graine), JSON.stringify(b) + '\n');
      const l = b.niveaux.flatMap(n => n.matchs);
      console.log(`${nom}, tirage ${graine} : ${f1(moy(l.map(x => x.p)))} points, ${f1(moy(l.map(x => x.att)))} s à l'arrêt dehors, ${l.filter(x => x.ret >= 10).length} matchs rentrés (${Math.round((Date.now() - t0) / 1000)} s de calcul)`);
      fin();
    }));
  });
}

/* Avant / après sur les tirages que les deux versions ont joués. */
function comparer(A, Bn, detail) {
  const lire = (n, g) => fs.existsSync(fichier(n, g)) ? JSON.parse(fs.readFileSync(fichier(n, g), 'utf8')) : null;
  const ok = TIRAGES.filter(g => lire(A, g) && lire(Bn, g));
  if (!ok.length) { console.log(`Aucun tirage commun à « ${A} » et « ${Bn} » dans ${DOSSIER}`); return; }
  const a = ok.map(g => lire(A, g)), b = ok.map(g => lire(Bn, g)), n = a[0].niveaux.length;
  const matchs = (l, i) => l.flatMap(x => i < n ? x.niveaux[i].matchs : x.niveaux.flatMap(nv => nv.matchs));
  console.log(`« ${A} » puis « ${Bn} », mêmes adversaires, ${ok.length} tirage(s) (${ok.join(', ')}) : ${matchs(a, n).length} matchs`);
  const colonnes = [['points', x => x.p, 1], ["à l'arrêt dehors (s)", x => x.att, 1], ['à la maison (s)', x => x.mais || 0, 1], ['coincé (%)', x => x.max > 10 ? 100 : 0, 0], ['rentré (%)', x => x.ret >= 10 ? 100 : 0, 0]];
  console.log('niveau'.padEnd(30) + colonnes.map(c => c[0].padStart(24)).join('') + '   mieux / pareil / moins bien');
  for (let i = 0; i <= n; i++) {
    const la = matchs(a, i), lb = matchs(b, i);
    let s = (i < n ? a[0].niveaux[i].nom : `Les ${la.length} matchs`).padEnd(30);
    for (const [, f, d] of colonnes) s += `${moy(la.map(f)).toFixed(d).replace('.', ',')} puis ${moy(lb.map(f)).toFixed(d).replace('.', ',')}`.padStart(24);
    console.log(s + `   ${la.filter((x, k) => lb[k].p > x.p).length} / ${la.filter((x, k) => lb[k].p === x.p).length} / ${la.filter((x, k) => lb[k].p < x.p).length}`);
    if (detail && i < n) ok.forEach((g, q) => { const d = a[q].niveaux[i].matchs.map((x, k) => [k + 1, x.p, b[q].niveaux[i].matchs[k].p]).filter(x => x[1] !== x[2]); if (d.length) console.log(`      tirage ${g} : ` + d.map(x => `no ${x[0]} ${x[1]} puis ${x[2]}`).join(', ')); });
  }
  const la = matchs(a, n), lb = matchs(b, n);
  console.log('Écart sur tous les matchs, comparés un à un (sûr quand il vaut au moins 2 fois son incertitude) :');
  for (const [nom, f] of colonnes) { const d = la.map((x, k) => f(lb[k]) - f(x)); console.log(`  ${nom.padEnd(22)} ${moy(d) >= 0 ? '+' : ''}${f1(moy(d))} ± ${f1(incertitude(d))}`); }
  console.log('Tirage par tirage (points) : ' + ok.map((g, q) => `${f1(moy(a[q].niveaux.flatMap(nv => nv.matchs).map(x => x.p)))} puis ${f1(moy(b[q].niveaux.flatMap(nv => nv.matchs).map(x => x.p)))}`).join(' | '));
  if (a[0].jean.length && b[0].jean.length) console.log('Matchs de Jean (hors total, tirage ' + ok[0] + ') : ' + a[0].jean.map(x => x.p).join(', ') + ' points puis ' + b[0].jean.map(x => x.p).join(', '));
}

const ic = process.argv.indexOf('--comparer');
if (ic >= 0) comparer(process.argv[ic + 1], process.argv[ic + 2], process.argv.includes('-v'));
else (async () => {
  const nom = arg('--nom') || 'essai', moteur = path.resolve(arg('--moteur') || path.join(__dirname, 'moteur.js'));
  for (const g of TIRAGES) await jouer(nom, moteur, g);
})();
