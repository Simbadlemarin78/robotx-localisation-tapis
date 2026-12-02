/* Joue des matchs avec moteur.js, sans page. Sert à verifier.py et à rejouer un retour de Jean.
   node simulateur/jouer.cjs '{"couleur":"jaune","adversaire":[1500,1000,0]}'   -> rapport JSON
   node simulateur/jouer.cjs rejouer rapport.json                              -> rejoue un rapport copié
   node simulateur/jouer.cjs carte '{"adversaire":[..]}'                       -> cases libres par cap */
const fs = require('fs'), path = require('path');
const M = require(path.join(__dirname, 'moteur.js'));
const [a, b] = process.argv.slice(2);
if (a === 'rejouer') {
  const r = JSON.parse(fs.readFileSync(b, 'utf8')), m = M.Match.rejouer(r), n = m.rapport();
  console.log(JSON.stringify(n, null, 1));
  console.error(n.points === r.points && n.contacts.length === r.contacts.length ? 'rejoué à l\'identique' : 'DIFFÉRENT du rapport');
} else if (a === 'carte') {
  const o = JSON.parse(b), m = new M.Monde('jaune'), p = new M.Planificateur();
  for (const [e, c] of o.piles || []) m.prendre(e, m.carriere(c).map(q => q.id), [1000, 1000, 0]);
  if (o.adversaire) m.adversaire = M.rect(o.adversaire[0], o.adversaire[1], 300, 300, o.adversaire[2]);
  p.lire(m);
  process.stdout.write(Buffer.from(p.cartes(30, [], o.adversaire ? 70 : null)).toString('base64'));
} else {
  const o = JSON.parse(a), m = new M.Match(o), t0 = Date.now(), traj = [];
  const note = () => { if (o.trajectoire) traj.push(m.adv.base.pose); };
  note();
  while (m.pas()) { note(); if (o.ordres) while (o.ordres.length && o.ordres[0][0] <= m.t) { const x = o.ordres.shift(); m.ordre(x[1], x[2], x[3]); } }
  console.log(JSON.stringify({ ...m.rapport(), calculMax: Math.round(m.partie.calculMax), tempsReel: Date.now() - t0, evitements: m.cond.evitements, trajectoire: o.trajectoire ? traj : undefined }));
}
