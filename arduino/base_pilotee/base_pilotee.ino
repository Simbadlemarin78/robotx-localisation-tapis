/*
  base_pilotee.ino — Base mecanum pilotée par le Raspberry Pi (Robot'X, Eurobot 2027)

  Matériel : Arduino Uno + CNC Shield V3 + 4 TMC2209 (1/8 de pas, sans cavaliers)
             + 4 NEMA 17 + 4 roues mecanum. Mêmes branchements que test_base_mecanum.ino.

  Le Pi envoie des consignes de vitesse dans le repère du robot (X vers l'avant,
  Y vers la gauche, rotation positive vers la gauche), en texte, une par ligne :
      V <vx mm/s> <vy mm/s> <w mrad/s>     ex. « V 200 0 0 » = avancer à 0,2 m/s
      S                                     arrêt (avec la rampe)
      O                                     moteurs coupés (roues libres)
  L'Arduino répond 50 fois par seconde avec la vitesse réellement appliquée
  (après les rampes), que le Pi utilise pour estimer la pose entre deux images :
      Q <vx> <vy> <w> <millis>

  Sécurité : sans consigne valide pendant 200 ms (Pi planté, câble arraché,
  programme arrêté), le robot freine jusqu'à l'arrêt ; 2 s à l'arrêt sans
  consigne, les moteurs sont coupés. Le BAU coupe la puissance de toute façon.

  Les impulsions STEP sont fabriquées par une interruption à 10 kHz (Timer1),
  ce qui permet 4 vitesses de roue différentes (indispensable en mecanum :
  avancer en tournant, glisser en diagonale...). Une roue peut recevoir au
  plus 10 000 pas/s, soit 1,27 m/s avec des roues de 65 mm en 1/8 de pas.
*/

// ---------- Réglages : À VÉRIFIER AVEC TON test_base_mecanum.ino ----------
const float MICROPAS      = 8.0;    // TMC2209 sans cavaliers = 1/8 de pas
const float DIAMETRE_MM   = 64.26;   // diamètre des roues mecanum
const float L_MM          = 219.25; // demi-empattement avant-arrière + demi-voie gauche-droite : base d'essai
                                    // du 14/12/2026, roues à 218 mm (avant-arrière), 226 mm de voie à
                                    // l'avant et 215 mm à l'arrière, de centre à centre -> 109 + 110,25
                                    // (moyenne des deux voies). Deux voies différentes avec un seul L_MM :
                                    // pas de glissement en plus, le robot tourne juste autour d'un point
                                    // 2,75 mm devant le milieu des roues, que la calibration retrouve.
                                    // Avant : 226 (202 × 250, suspension arrière provisoire du 08/12).
const float V_MAX_MM_S    = 1000.0; // plafond de sécurité, quelle que soit la consigne (600 avant le 08/12/2026 ;
                                    // la vraie limite est maintenant le plafond par roue, ROUE_MAX_PAS_S)
const float W_MAX_RAD_S   = 3.0;
const float ACCEL_MM_S2   = 2000.0; // rampe d'accélération en translation (500 avant le 08/12/2026). C'est le Pi
                                    // qui règle l'accélération (piloter --accel, curseur de la page) ; cette
                                    // rampe ne sert plus qu'à adoucir un ordre brusque (STOP, plus de consigne).
const float ROUE_MAX_PAS_S = 6500.0; // plafond par roue ≈ 820 mm/s (9 500 avant le 08/12/2026) : au-delà de
                                    // ~800 mm/s les moteurs décrochent (essai du 08/12 14h16). Le Pi plafonne
                                    // déjà à --roue-max (700 mm/s) ; ceci n'est qu'une sécurité.
const float ACCEL_RAD_S2  = 4.0;    // rampe en rotation
const unsigned long CHIEN_DE_GARDE_MS = 200;
const unsigned long COUPURE_APRES_MS  = 2000;

// Roues : 0 = arrière droite (X), 1 = arrière gauche (Y), 2 = avant gauche (Z), 3 = avant droite (A).
// Sur la base d'essai du 14/12/2026, les deux moteurs avant sont branchés à l'envers de la base d'avant
// (où Z = avant droite et A = avant gauche) : les trois tableaux INVERSE, GAUCHE et PIVOT_G suivent ce
// branchement. Pour revenir à l'ancien, échanger les deux dernières valeurs de chacun. Broches inchangées.
const uint8_t STEP_PIN[4] = {2, 3, 4, 12};
const uint8_t DIR_PIN[4]  = {5, 6, 7, 13};
const uint8_t EN_PIN      = 8;            // commun, actif à 0

// Recopier ici les valeurs CORRIGÉES de test_base_mecanum.ino :
bool INVERSE[4] = {false, true, true, false};
//                          ARD ARG AVG AVD   (+1 = la roue pousse le robot vers l'avant)
const int8_t AVANCER[4] = { 1,  1,  1,  1};
const int8_t GAUCHE[4]  = {-1,  1, -1,  1};
const int8_t PIVOT_G[4] = { 1, -1, -1,  1};

// ---------- Interruption à 10 kHz : impulsions STEP ----------
const float F_ISR = 10000.0;
// Sur l'Uno : broches 2, 3, 4 = PORTD bits 2, 3, 4 ; broche 12 = PORTB bit 4.
const uint8_t MASQUE_D = (1 << 2) | (1 << 3) | (1 << 4);
const uint8_t MASQUE_B = (1 << 4);

volatile uint32_t increment[4] = {0, 0, 0, 0};   // fraction de pas ajoutée à chaque interruption (×2^32)
volatile uint32_t phase[4]     = {0, 0, 0, 0};
volatile int32_t  pas[4]       = {0, 0, 0, 0};   // compteurs de pas (odométrie future)
volatile int8_t   sensPas[4]   = {0, 0, 0, 0};

ISR(TIMER1_COMPA_vect) {
  // Fin des impulsions précédentes (elles ont duré 100 µs, le TMC2209 en demande 0,1 µs)
  PORTD &= ~MASQUE_D;
  PORTB &= ~MASQUE_B;
  uint8_t d = 0, b = 0;
  uint32_t avant;
  avant = phase[0]; phase[0] += increment[0]; if (phase[0] < avant) { d |= (1 << 2); pas[0] += sensPas[0]; }
  avant = phase[1]; phase[1] += increment[1]; if (phase[1] < avant) { d |= (1 << 3); pas[1] += sensPas[1]; }
  avant = phase[2]; phase[2] += increment[2]; if (phase[2] < avant) { d |= (1 << 4); pas[2] += sensPas[2]; }
  avant = phase[3]; phase[3] += increment[3]; if (phase[3] < avant) { b |= (1 << 4); pas[3] += sensPas[3]; }
  PORTD |= d;
  PORTB |= b;
}

void demarrerInterruption() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);        // mode CTC, prédiviseur 8 -> 2 MHz
  OCR1A  = (uint16_t)(16000000UL / 8 / 10000 - 1);  // 10 kHz
  TIMSK1 = (1 << OCIE1A);
  interrupts();
}

// ---------- État ----------
float vxCible = 0, vyCible = 0, wCible = 0;   // consigne reçue (mm/s, mm/s, rad/s)
float vx = 0, vy = 0, w = 0;                  // vitesse appliquée (après rampes)
float echelleRoues = 1.0;                     // < 1 si une roue a atteint ROUE_MAX_PAS_S
unsigned long tConsigne = 0;                  // dernière consigne valide (ms)
unsigned long tArret = 0;                     // début de l'immobilité (ms)
bool actifs = false;                          // drivers alimentés
bool alerteEnvoyee = false;
unsigned long tPrec = 0, tEnvoi = 0;
char ligne[48];
uint8_t nLigne = 0;

float pasParMm() { return 200.0 * MICROPAS / (PI * DIAMETRE_MM); }

float bornerf(float v, float m) { return v > m ? m : (v < -m ? -m : v); }

float rampe(float actuel, float cible, float pasMax) {
  if (cible > actuel + pasMax) return actuel + pasMax;
  if (cible < actuel - pasMax) return actuel - pasMax;
  return cible;
}

void activer(bool oui) {
  actifs = oui;
  digitalWrite(EN_PIN, oui ? LOW : HIGH);
}

// Vitesse du robot -> vitesse de chaque roue -> incréments de l'interruption
void appliquerVitesses() {
  float roue[4];
  float maxPas = 0;
  for (int i = 0; i < 4; i++) {
    float mm_s = AVANCER[i] * vx + GAUCHE[i] * vy + PIVOT_G[i] * L_MM * w;
    roue[i] = mm_s * pasParMm();
    if (fabs(roue[i]) > maxPas) maxPas = fabs(roue[i]);
  }
  // Une roue ne dépasse jamais ROUE_MAX_PAS_S. Si l'une d'elles y arrive, on
  // ralentit les QUATRE roues dans la même proportion : le robot garde sa
  // direction (en diagonale, deux roues tournent à √2 fois la vitesse du robot).
  float echelle = maxPas > ROUE_MAX_PAS_S ? ROUE_MAX_PAS_S / maxPas : 1.0;
  echelleRoues = echelle;
  for (int i = 0; i < 4; i++) {
    float p = roue[i] * echelle;
    int8_t s = p > 0.5 ? 1 : (p < -0.5 ? -1 : 0);
    if (s != 0) {
      bool niveau = (s > 0);
      if (INVERSE[i]) niveau = !niveau;
      digitalWrite(DIR_PIN[i], niveau ? HIGH : LOW);   // sens posé avant les pas
    }
    uint32_t inc = (uint32_t)(fabs(p) * (4294967296.0 / F_ISR));
    noInterrupts();
    increment[i] = inc;
    sensPas[i] = s;
    interrupts();
  }
}

void traiterLigne() {
  ligne[nLigne] = 0;
  if (ligne[0] == 'V') {
    char *p = ligne + 1, *fin;
    long a = strtol(p, &fin, 10); if (fin == p) return; p = fin;
    long b = strtol(p, &fin, 10); if (fin == p) return; p = fin;
    long c = strtol(p, &fin, 10); if (fin == p) return;
    // Plafond sur la NORME de la vitesse : en diagonale, (600, 600) ferait 849 mm/s.
    float n = sqrt((float)a * a + (float)b * b);
    float k = n > V_MAX_MM_S ? V_MAX_MM_S / n : 1.0;
    vxCible = a * k;
    vyCible = b * k;
    wCible  = bornerf(c / 1000.0, W_MAX_RAD_S);
    tConsigne = millis();
    alerteEnvoyee = false;
    if (!actifs) activer(true);
  } else if (ligne[0] == 'S') {
    vxCible = vyCible = wCible = 0;
    tConsigne = millis();
  } else if (ligne[0] == 'O') {
    vxCible = vyCible = wCible = 0;
    vx = vy = w = 0;
    appliquerVitesses();
    activer(false);
  }
}

void lireSerie() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (nLigne > 0) traiterLigne();
      nLigne = 0;
    } else if (nLigne < sizeof(ligne) - 1) {
      ligne[nLigne++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT);
  activer(false);                       // moteurs coupés au démarrage
  for (int i = 0; i < 4; i++) {
    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(STEP_PIN[i], LOW);
  }
  demarrerInterruption();
  tPrec = micros();
  // Réglages annoncés au Pi (depuis le 08/12/2026) : piloter ne demande jamais
  // une accélération ou un freinage plus forts que la rampe d'ici. Un programme
  // qui n'annonce rien est un ancien programme (rampe de 500 mm/s²).
  Serial.print("PRET base_pilotee accel=");
  Serial.print((long)ACCEL_MM_S2);
  Serial.print(" vmax=");
  Serial.print((long)V_MAX_MM_S);
  Serial.print(" roue_pas_s=");
  Serial.println((long)ROUE_MAX_PAS_S);
}

void loop() {
  lireSerie();
  unsigned long maintenant = millis();

  // Chien de garde : plus de consigne -> on freine jusqu'à l'arrêt
  if (maintenant - tConsigne > CHIEN_DE_GARDE_MS) {
    vxCible = vyCible = wCible = 0;
    if (actifs && !alerteEnvoyee && (vx != 0 || vy != 0 || w != 0)) {
      Serial.println("! arret : plus de consigne depuis 200 ms");
      alerteEnvoyee = true;
    }
  }

  // Rampes, environ 1 000 fois par seconde
  unsigned long t = micros();
  if (t - tPrec >= 1000) {
    float dt = (t - tPrec) * 1e-6;
    tPrec = t;
    // Rampe sur le VECTEUR vitesse (et pas axe par axe) : en diagonale, le
    // robot accélère et freine en restant sur sa ligne. Axe par axe, un
    // freinage depuis (300, 100) mm/s finirait ~2 cm à côté de la ligne.
    float dvx = vxCible - vx, dvy = vyCible - vy;
    float n = sqrt(dvx * dvx + dvy * dvy);
    float pasMax = ACCEL_MM_S2 * dt;
    if (n <= pasMax) { vx = vxCible; vy = vyCible; }
    else { vx += dvx * pasMax / n; vy += dvy * pasMax / n; }
    w  = rampe(w,  wCible,  ACCEL_RAD_S2 * dt);
    appliquerVitesses();
  }

  // Coupure des moteurs après 2 s d'immobilité sans consigne
  bool immobile = (vx == 0 && vy == 0 && w == 0);
  if (!immobile) tArret = maintenant;
  if (actifs && immobile && maintenant - tConsigne > COUPURE_APRES_MS && maintenant - tArret > COUPURE_APRES_MS) {
    activer(false);
  }

  // Vitesse réellement appliquée, 50 fois par seconde
  if (maintenant - tEnvoi >= 20) {
    tEnvoi = maintenant;
    Serial.print("Q ");
    // Vitesse réellement envoyée aux roues (après rampes et plafond des roues)
    Serial.print((long)(vx * echelleRoues)); Serial.print(' ');
    Serial.print((long)(vy * echelleRoues)); Serial.print(' ');
    Serial.print((long)(w * echelleRoues * 1000)); Serial.print(' ');
    Serial.println(maintenant);
  }
}
