/*
  came.ino — Came à ventouses (« retournator » de la Team Pickup), Robot'X, Eurobot 2027

  Carte À PART de la base (Arduino Uno ou Nano), branchée en USB sur le Raspberry Pi.
  La base (base_pilotee.ino) n'est pas touchée : son interruption de pas utilise le
  Timer1, celui qui fabrique ici les impulsions du servo, d'où cette carte séparée.
  Aucune bibliothèque à installer : l'impulsion du servo est faite par le Timer1
  lui-même (sortie matérielle de la broche 9), sans tremblement.

  Elle commande :
    - le servo qui tourne la came, un DS3240MG (signal sur SERVO_PIN, alimentation 6 V À PART,
      6,8 V au plus :
      jamais par le 5 V de l'Arduino, ce servo tire 3 à 4 A en forçant) ;
    - les pompes à vide, par un module MOSFET (ou relais) sur POMPES_PIN ;
    - une électrovanne de mise à l'air pour lâcher plus vite (facultative, VANNE_PIN).
  Toutes les masses (GND) sont reliées : Arduino, module des pompes, alimentation du servo.

  Le Pi envoie une commande par ligne (115200 bauds, fin de ligne « \n ») :
      P 1 / P 0     pompes allumées / éteintes
      A <angle>     la came va à cette place sur la course du servo : 0 = impulsion la plus
                    courte, 180 = la plus longue (décimales permises), à la vitesse réglée par M.
                    Ce ne sont de vrais degrés que pour un servo de 180° : pour un 270°, le Pi
                    fait la conversion (course_servo_deg dans config/came.json, tapis/came.py)
      M <unités/s>  vitesse du servo, dans la même unité que A (0 = d'un coup)
      L             lâcher : pompes éteintes et vanne ouverte DUREE_VANNE_MS
      O             tout couper : pompes éteintes, servo relâché (plus de couple)
      ?             demande d'état (sert aussi de signe de vie)
  La carte répond :
      PRET came servo=9 pompes=5 vanne=-1     au démarrage
      E <pompes 0/1> <angle actuel> <angle visé> <vanne 0/1> <millis>   10 fois par seconde
      ! ...                                    alerte

  Sécurité : sans aucune ligne du Pi pendant 1 s (programme arrêté ou planté,
  câble arraché), les pompes s'éteignent et le servo est relâché. Le Pi envoie un
  signe de vie toutes les 0,25 s. Le BAU coupe de toute façon l'alimentation des
  pompes et du servo.

  Au démarrage le servo n'est PAS alimenté en signal : il ne bouge qu'à la
  première commande A (il y va alors d'un coup : la carte ne sait pas où il est).
*/

// ---------- Branchements : À CONFIRMER avec le matériel ----------
const int SERVO_PIN = 9;                 // fil signal du servo (orange, jaune ou blanc). NE PAS CHANGER : seule
                                         // la broche 9 (sortie OC1A du Timer1) sait faire l'impulsion seule
const int POMPES_PIN[] = {5};            // entrée de commande du module des pompes (une broche par module)
const int VANNE_PIN = -1;                // électrovanne de mise à l'air ; -1 = pas de vanne
const bool POMPES_ACTIF_HAUT = true;     // module MOSFET : HIGH = pompe allumée (certains relais : false)
const bool VANNE_ACTIF_HAUT = true;

// ---------- Réglages ----------
const unsigned long DUREE_VANNE_MS = 300;     // vanne ouverte après un lâcher
const unsigned long CHIEN_DE_GARDE_MS = 1000; // plus rien du Pi : tout s'arrête
const float ANGLE_MIN = 0.0, ANGLE_MAX = 180.0;
const int IMPULSION_MIN_US = 500, IMPULSION_MAX_US = 2500;   // A 0 et A 180 : toute la course du DS3240MG (500 à 2500 µs)

const int NB_POMPES = sizeof(POMPES_PIN) / sizeof(POMPES_PIN[0]);

bool servoActif = false;
float angle = 90.0, angleVise = 90.0;   // degrés
float vitesseServo = 120.0;              // deg/s ; 0 = d'un coup
bool pompes = false, vanne = false;
unsigned long tVanne = 0, tVie = 0, tServo = 0, tEtat = 0;
bool alerteGarde = false;

char ligne[32];
uint8_t nLigne = 0;

void ecrirePompes(bool oui) {
  pompes = oui;
  for (int i = 0; i < NB_POMPES; i++) digitalWrite(POMPES_PIN[i], (oui == POMPES_ACTIF_HAUT) ? HIGH : LOW);
}

void ecrireVanne(bool ouverte) {
  vanne = ouverte;
  if (VANNE_PIN >= 0) digitalWrite(VANNE_PIN, (ouverte == VANNE_ACTIF_HAUT) ? HIGH : LOW);
}

void ecrireServo(float a) {
  long us = IMPULSION_MIN_US + (long)((a - ANGLE_MIN) * (IMPULSION_MAX_US - IMPULSION_MIN_US) / (ANGLE_MAX - ANGLE_MIN));
  OCR1A = (uint16_t)(us * 2);            // le Timer1 compte par 0,5 µs
}

// Impulsion du servo par le Timer1 : mode 14 (PWM rapide, sommet ICR1), prédiviseur 8,
// période 20 ms (50 Hz), sortie sur la broche 9 (OC1A).
void servoDemarrer(float a) {
  ecrireServo(a);                        // largeur posée avant la première impulsion
  pinMode(SERVO_PIN, OUTPUT);
  ICR1 = 39999;
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  servoActif = true;
}

void servoRelacher() {                   // plus d'impulsion : le servo n'a plus de couple
  TCCR1A = 0;
  TCCR1B = 0;
  digitalWrite(SERVO_PIN, LOW);
  servoActif = false;
}

void toutCouper() {
  ecrirePompes(false);
  ecrireVanne(false);
  if (servoActif) servoRelacher();
}

void executer(char *l) {
  char c = l[0];
  float v = atof(l + 1);
  if (c == 'P') {
    ecrirePompes(v > 0.5);
    if (v > 0.5) ecrireVanne(false);
  } else if (c == 'A') {
    if (v < ANGLE_MIN) v = ANGLE_MIN;
    if (v > ANGLE_MAX) v = ANGLE_MAX;
    angleVise = v;
    if (!servoActif) {                   // première commande : on ne sait pas où est le servo
      angle = v;
      servoDemarrer(angle);
    }
  } else if (c == 'M') {
    vitesseServo = v < 0 ? 0 : v;
  } else if (c == 'L') {
    ecrirePompes(false);
    if (VANNE_PIN >= 0) { ecrireVanne(true); tVanne = millis(); }
  } else if (c == 'O') {
    toutCouper();
  } else if (c != '?') {
    Serial.print("! commande inconnue : ");
    Serial.println(l);
    return;
  }
  tVie = millis();
  alerteGarde = false;
}

void lireSerie() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      ligne[nLigne] = 0;
      if (nLigne > 0) executer(ligne);
      nLigne = 0;
    } else if (nLigne < sizeof(ligne) - 1) {
      ligne[nLigne++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NB_POMPES; i++) pinMode(POMPES_PIN[i], OUTPUT);
  ecrirePompes(false);
  if (VANNE_PIN >= 0) pinMode(VANNE_PIN, OUTPUT);
  ecrireVanne(false);
  tVie = tServo = tEtat = millis();
  Serial.print("PRET came servo=");
  Serial.print(SERVO_PIN);
  Serial.print(" pompes=");
  for (int i = 0; i < NB_POMPES; i++) { if (i) Serial.print(','); Serial.print(POMPES_PIN[i]); }
  Serial.print(" vanne=");
  Serial.println(VANNE_PIN);
}

void loop() {
  lireSerie();
  unsigned long maintenant = millis();

  // Chien de garde : le Pi ne dit plus rien -> pompes éteintes, servo relâché
  if (maintenant - tVie > CHIEN_DE_GARDE_MS && (pompes || servoActif)) {
    toutCouper();
    if (!alerteGarde) { Serial.println("! chien de garde : plus rien du Pi depuis 1 s, tout est coupe"); alerteGarde = true; }
  }

  // Fin de la mise à l'air
  if (vanne && maintenant - tVanne > DUREE_VANNE_MS) ecrireVanne(false);

  // Servo : avance vers l'angle visé à la vitesse réglée, 50 fois par seconde
  if (maintenant - tServo >= 20) {
    float dt = (maintenant - tServo) * 1e-3;
    tServo = maintenant;
    if (servoActif && angle != angleVise) {
      float pas = vitesseServo <= 0 ? 1000.0 : vitesseServo * dt;
      if (fabs(angleVise - angle) <= pas) angle = angleVise;
      else angle += (angleVise > angle) ? pas : -pas;
      ecrireServo(angle);
    }
  }

  // État, 10 fois par seconde
  if (maintenant - tEtat >= 100) {
    tEtat = maintenant;
    Serial.print("E ");
    Serial.print(pompes ? 1 : 0); Serial.print(' ');
    Serial.print(servoActif ? angle : -1.0, 1); Serial.print(' ');
    Serial.print(angleVise, 1); Serial.print(' ');
    Serial.print(vanne ? 1 : 0); Serial.print(' ');
    Serial.println(maintenant);
  }
}
