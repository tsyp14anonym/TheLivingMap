// =====================================================================
//  WRITER - suivi du mur GAUCHE avec le LiDAR TG30 (via le Raspberry Pi 5)
//  Arduino Mega + driver L298N + 2 encodeurs + 1 ultrason AVANT (arret de secours, ENABLE_US)
//  + liaison LoRa (Seeeduino sur Serial1 : TX1=18, RX1=19) vers la page du PC
//  Cablage Seeeduino du Writer (code seeeduino_EXECUTOR.ino, BRIDGE_MODE 1) :
//     Mega TX1 (18) -> Seeeduino D11     Mega RX1 (19) <- Seeeduino D10     GND <-> GND
//  Encodeurs : gauche A=3 B=4, droit A=2 B=5 (comme l'Executor)
// ---------------------------------------------------------------------
//  Le Pi lit le LiDAR et envoie ~10 fois/s sur le port USB (115200 bauds) :
//     D,<gauche>,<avant_gauche>,<avant>,<droite>,<mur_mm>,<mur_angle>
//     (mm ; 9999 = rien vu ; mur_mm = distance perpendiculaire au mur gauche,
//      mur_angle en dixiemes de degre : <0 = le robot va vers le mur,
//      >0 = le robot s'eloigne du mur)
//     G = demarrer   X = arreter   M,<pwm_g>,<pwm_d> = conduite manuelle
//     (le mode manuel s'arrete seul si plus de commande M pendant 400 ms)
//     V,<pwm> = vitesse du suivi de mur (reglable depuis la page web)
//     H,<TYPE>,<conf> = detection vision envoyee par le Pi (HUMAN | ANIMAL | FIRE | GAS)
//                       -> balise  $B,id,TYPE,x_cm,y_cm,conf_pct,t_s  envoyee par LoRa au PC
//                          (quoi = TYPE, ou aller = x,y en cm, quand = t_s secondes depuis le depart)
//     + la TRAJECTOIRE memorisee par les encodeurs, de la porte jusqu'a la balise, simplifiee
//       (<= 24 points) et envoyee en paquets : $P,id,seq,nseq,x1,y1,x2,y2,... (8 points par paquet, cm)
//       Les paquets sont envoyes 2 fois (pas de retour radio vers le Writer) ; le PC recompose et verifie.
//     K,<ticks_par_m>,<voie_mm> = calibration odometrie (gardee en EEPROM) ; Z = position = (0,0)
//  Par LoRa, toutes les secondes :  $T,etat,L_cm,F_cm,corr,v_pct,x_cm,y_cm,cap_deg
//  La Mega renvoie toutes les 200 ms :  S,<etat>,<ultrason_cm>,<pwm_g>,<pwm_d>,<vitesse>
//
//  Securites :
//   - plus de donnees du Pi pendant 400 ms  -> arret (etat NO_LIDAR)
//   - ultrason avant < US_STOP_CM            -> arret (etat US_STOP)
//   - au demarrage le robot attend G (bouton web) ou le bouton START
//
//  IMPORTANT : le port USB de la Mega sert maintenant au Pi.
//  Ferme le Moniteur serie de l'IDE avant de rebrancher la Mega sur le Pi.
// =====================================================================

// ---------- BROCHES (memes que l'Executor) ----------
// L298N : moteur A = GAUCHE, moteur B = DROIT  (retire les cavaliers ENA / ENB)
const uint8_t PIN_PWMA = 9;    // ENA (PWM)
const uint8_t PIN_AIN1 = 22;   // IN1
const uint8_t PIN_AIN2 = 23;   // IN2
const uint8_t PIN_PWMB = 10;   // ENB (PWM)
const uint8_t PIN_BIN1 = 24;   // IN3
const uint8_t PIN_BIN2 = 25;   // IN4
// Encodeurs (A = interruption, B = sens)
// Encodeurs regroupes sur 2-3-4-5 (comme l'Executor) : gauche A=3 B=4, droit A=2 B=5
const uint8_t ENC_L_A = 3, ENC_L_B = 4;
const uint8_t ENC_R_A = 2, ENC_R_B = 5;
// Ultrason AVANT (arret de secours) : Trig 13, Echo A5, VCC 5V, GND.  ENABLE_US 0 si tu le retires.
#define ENABLE_US 1
const uint8_t PIN_US_TRIG = 13;
const uint8_t PIN_US_ECHO = A5;
// Bouton START : desactive (la broche 2 sert maintenant a l'encodeur) -> demarrage depuis la page web
const uint8_t PIN_START = 255;

// Si un moteur tourne a l'envers, passe sa ligne a true
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = false;

// ---------- REGLAGES (a ajuster sur le terrain) ----------
const int   TARGET_MM      = 250;   // distance voulue au mur gauche
const int   BASE_PWM       = 130;   // vitesse en ligne droite (0..255)
const int   MAX_PWM        = 210;
const float KP             = 0.35;  // PWM par mm d'ecart
const float KA             = 3.0;   // PWM par degre d'angle
const int   STEER_MAX      = 90;
const int   FRONT_SLOW_MM  = 700;   // ralentir quand l'avant se rapproche
const int   FRONT_TURN_MM  = 320;   // mur devant -> tourner a droite
const int   FRONT_CLEAR_MM = 500;   // fin du virage a droite
const int   OPEN_MM        = 600;   // plus de mur a gauche -> porte / coin a gauche
const unsigned long PASS_MS    = 350;   // avancer tout droit avant de virer a gauche
const int   TURN_PWM       = 110;   // pivot sur place (virage a droite)
const int   ARC_OUTER_PWM  = 150;   // virage a gauche : roue droite
const int   ARC_INNER_PWM  = 35;    // virage a gauche : roue gauche
const unsigned long TURN_TIMEOUT_MS = 3000;
const unsigned long ARC_TIMEOUT_MS  = 4000;
const int   US_STOP_CM     = 12;    // ultrason : arret de secours
const int   US_RELEASE_CM  = 18;    // ultrason : reprise
const unsigned long LINK_TIMEOUT_MS = 400;
const unsigned long MANUAL_TIMEOUT_MS = 400;   // conduite manuelle : arret si plus d'ordre

// ---------------------------------------------------------------------
enum State { WAIT, FOLLOW, PASS_OPENING, ARC_LEFT, TURN_RIGHT, US_STOP, NO_LIDAR, MANUAL };
const char* const STATE_NAME[] = { "WAIT", "FOLLOW", "PASS_OPENING", "ARC_LEFT",
                                   "TURN_RIGHT", "US_STOP", "NO_LIDAR", "MANUAL" };

State state = WAIT;
State motionState = FOLLOW;      // etat de conduite a reprendre apres un arret de secours
bool running = false;
int baseSpeed = BASE_PWM;        // vitesse du suivi de mur (commande V)
bool manual = false;             // conduite manuelle depuis la page web
int manL = 0, manR = 0;
unsigned long lastManual = 0;
unsigned long stateT0 = 0;

int dLeft = 9999, dFrontLeft = 9999, dFront = 9999, dRight = 9999;
int wallMm = 9999, wallDdeg = 0;
unsigned long lastData = 0;
bool haveData = false;

int usCm = 0;                    // 0 = rien detecte
unsigned long lastUs = 0;
uint8_t usCloseCount = 0;
unsigned long usClearSince = 0;

int pwmL = 0, pwmR = 0;
unsigned long lastStatus = 0;

char lineBuf[64];
uint8_t lineLen = 0;

#include <EEPROM.h>
#include <math.h>

// ---------------- odometrie + LoRa (Serial1) ----------------
const long LORA_BAUD = 9600;
float ticksPerM = 1000.0, trackM = 0.20;          // memes valeurs que l'Executor (memes roues/encodeurs)
const uint16_t EE_MAGIC = 0x4C4D;
volatile long cL = 0, cR = 0;
void isrLeft()  { if (digitalRead(ENC_L_B)) cL--; else cL++; }
void isrRight() { if (digitalRead(ENC_R_B)) cR--; else cR++; }
long readL() { noInterrupts(); long v = cL; interrupts(); return v; }
long readR() { noInterrupts(); long v = cR; interrupts(); return v; }
float X = 0, Y = 0, TH = 0;                        // m, m, rad (x avant, y gauche, origine = la porte)
long lastL = 0, lastR = 0;
unsigned long lastCtl = 0, lastTele = 0;
unsigned int beaconId = 0;
unsigned long departMs = 0;                        // instant du depart (G) : sert a dater les balises
bool departSent = false;
int lastSteer = 0;

float wrapPi(float a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
void loadCal() {
  uint16_t m; EEPROM.get(0, m);
  if (m == EE_MAGIC) {
    float t, w; EEPROM.get(2, t); EEPROM.get(6, w);
    if (t > 10 && t < 100000 && w > 0.05 && w < 1.0) { ticksPerM = t; trackM = w; }
  }
}
void odometry() {
  long l = readL(), r = readR();
  float dl = (l - lastL) / ticksPerM, dr = (r - lastR) / ticksPerM;
  lastL = l; lastR = r;
  float dc = (dl + dr) / 2, dth = (dr - dl) / trackM;
  X += dc * cos(TH + dth / 2); Y += dc * sin(TH + dth / 2); TH = wrapPi(TH + dth);
}

// ---------------- recalage du cap sur les murs (LiDAR) ----------------
// Les encodeurs derivent surtout dans les virages. Quand le robot longe un mur droit, l'angle du mur mesure par le
// LiDAR (wallDdeg) donne la direction du mur ; dans un batiment les murs sont a 0/90/180/270 degres du repere de
// la porte. On tire donc doucement le cap odometrique vers l'axe le plus proche. Ne touche PAS a la conduite
// (qui utilise wallDdeg directement) : seulement a la position X,Y,cap envoyee et a la trajectoire memorisee.
// Mettre HEADING_SNAP a 0 pour un batiment dont les murs ne sont pas orthogonaux.
#define HEADING_SNAP 1
const float SNAP_GAIN = 0.05;        // par mesure LiDAR (~10 Hz) : correction douce
const float SNAP_MAX_RAD = 0.26;     // 15 deg : au-dela le mur n'est pas aligne sur un axe -> pas de correction
int prevWallDdeg = 0;
void headingSnap() {
#if HEADING_SNAP
  bool ok = (state == FOLLOW) && wallMm < OPEN_MM - 100 && abs(wallDdeg) < 200 && abs(wallDdeg - prevWallDdeg) < 30;
  prevWallDdeg = wallDdeg;
  if (!ok || !departSent) return;
  float wd = wrapPi(TH + (wallDdeg / 10.0) * M_PI / 180.0);      // direction du mur dans le repere de la porte
  float snap = round(wd / (M_PI / 2)) * (M_PI / 2);
  float err = wrapPi(snap - wd);
  if (fabs(err) < SNAP_MAX_RAD) TH = wrapPi(TH + SNAP_GAIN * err);
#endif
}
void loraLine(const String &s) { Serial1.println(s); }

// ---------------- trajectoire memorisee (odometrie des encodeurs) ----------------
const int PATH_MAX = 200;            // points gardes en RAM (cm)
const int PATH_OUT = 24;             // points envoyes (= MAX_WP de l'Executor)
const int PTS_PER_PKT = 8;
int16_t pathX[PATH_MAX + 1], pathY[PATH_MAX + 1];
uint8_t pathKeep[PATH_MAX + 1];
int pathN = 0, pathStep = 10;        // pathStep : distance mini (cm) entre deux points memorises
int16_t outX[PATH_OUT], outY[PATH_OUT]; int outN = 0;
unsigned int pathId = 0; byte pathSeq = 0, pathSeqN = 0, pathRound = 0;
unsigned long lastPathTx = 0;

void pathReset() { pathN = 1; pathX[0] = 0; pathY[0] = 0; pathStep = 10; }
void pathRecord() {
  if (pathN == 0) pathReset();
  int x = (int)round(X * 100), y = (int)round(Y * 100);
  long dx = x - pathX[pathN - 1], dy = y - pathY[pathN - 1];
  if (dx * dx + dy * dy < (long)pathStep * pathStep) return;
  if (pathN >= PATH_MAX) {                     // plein : un point sur deux, et on espace davantage
    int m = 0;
    for (int i = 0; i < pathN; i += 2) { pathX[m] = pathX[i]; pathY[m] = pathY[i]; m++; }
    pathN = m; pathStep *= 2;
  }
  pathX[pathN] = x; pathY[pathN] = y; pathN++;
}
// Douglas-Peucker iteratif : garde les points ou la trajectoire tourne vraiment
int simplifyPath(int n, float tol) {
  for (int i = 0; i < n; i++) pathKeep[i] = 0;
  pathKeep[0] = pathKeep[n - 1] = 1;
  int sa[40], sb[40], sp = 0, kept = 2;
  sa[0] = 0; sb[0] = n - 1; sp = 1;
  while (sp > 0) {
    sp--; int a = sa[sp], b = sb[sp];
    if (b - a < 2) continue;
    float ax = pathX[a], ay = pathY[a], bx = pathX[b], by = pathY[b];
    float vx = bx - ax, vy = by - ay, len = sqrt(vx * vx + vy * vy);
    float dmax = 0; int im = -1;
    for (int i = a + 1; i < b; i++) {
      float d = (len < 1) ? sqrt((pathX[i] - ax) * (pathX[i] - ax) + (pathY[i] - ay) * (pathY[i] - ay))
                          : fabs(vx * (ay - pathY[i]) - (ax - pathX[i]) * vy) / len;
      if (d > dmax) { dmax = d; im = i; }
    }
    if (im >= 0 && dmax > tol) {
      pathKeep[im] = 1; kept++;
      if (sp < 38) { sa[sp] = a; sb[sp] = im; sp++; sa[sp] = im; sb[sp] = b; sp++; }
    }
  }
  return kept;
}
void startPathSend(unsigned int id) {
  if (pathSeqN != 0 || !departSent) return;     // un envoi deja en cours : le PC se rabattra sur la trace $T
  int n = pathN;
  pathX[n] = (int)round(X * 100); pathY[n] = (int)round(Y * 100); n++;   // on finit sur la position de la balise
  float tol = 8;
  int kept = simplifyPath(n, tol);
  while (kept > PATH_OUT) { tol = tol * 1.5 + 4; kept = simplifyPath(n, tol); }
  outN = 0;
  for (int i = 0; i < n && outN < PATH_OUT; i++) if (pathKeep[i]) { outX[outN] = pathX[i]; outY[outN] = pathY[i]; outN++; }
  pathId = id; pathSeq = 0; pathRound = 0;
  pathSeqN = (outN + PTS_PER_PKT - 1) / PTS_PER_PKT;
  lastPathTx = millis();
  Serial.print(F("A,PATH,")); Serial.print(id); Serial.print(','); Serial.println(outN);
}
void pathTx() {                                 // un paquet toutes les 700 ms : laisse la place a la telemetrie
  if (pathSeqN == 0 || millis() - lastPathTx < 700) return;
  lastPathTx = millis();
  int from = pathSeq * PTS_PER_PKT, to = min(outN, from + PTS_PER_PKT);
  String s = "$P,"; s += pathId; s += ','; s += (pathSeq + 1); s += ','; s += pathSeqN;
  for (int i = from; i < to; i++) { s += ','; s += outX[i]; s += ','; s += outY[i]; }
  loraLine(s);
  if (++pathSeq >= pathSeqN) { pathSeq = 0; if (++pathRound >= 2) pathSeqN = 0; }   // 2 passages
}
void sendBeacon(const char* type, int conf) {
  String s = "$B,"; s += ++beaconId; s += ','; s += type; s += ',';
  s += (int)round(X * 100); s += ','; s += (int)round(Y * 100); s += ','; s += conf; s += ',';
  s += (departSent ? (millis() - departMs) / 1000UL : 0UL);          // QUAND : secondes depuis le depart
  loraLine(s);
  Serial.print(F("A,BEACON,")); Serial.print(beaconId); Serial.print(','); Serial.println(type);   // trace pour le Pi
  startPathSend(beaconId);
}

// ---------------- moteurs ----------------
void driveOne(int pwm, bool invert, uint8_t in1, uint8_t in2, uint8_t pwmPin) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (pwm < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }
  analogWrite(pwmPin, abs(pwm));
}

void drive(int left, int right) {
  pwmL = constrain(left, -MAX_PWM, MAX_PWM);
  pwmR = constrain(right, -MAX_PWM, MAX_PWM);
  driveOne(pwmL, INVERT_LEFT,  PIN_AIN1, PIN_AIN2, PIN_PWMA);
  driveOne(pwmR, INVERT_RIGHT, PIN_BIN1, PIN_BIN2, PIN_PWMB);
}

void stopMotors() { drive(0, 0); }

// Les vitesses de virage suivent la vitesse choisie (proportionnelles a BASE_PWM)
int scaled(int pwm) { return (int)((long)pwm * baseSpeed / BASE_PWM); }

void setState(State s) {
  if (s != state) {
    state = s;
    stateT0 = millis();
  }
}

void setMotion(State s) {        // change d'etat de conduite
  motionState = s;
  setState(s);
}

// ---------------- liaison avec le Pi ----------------
void handleLine(char* l) {
  if (l[0] == 'D') {
    int v[6];
    if (sscanf(l, "D,%d,%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
      dLeft = v[0]; dFrontLeft = v[1]; dFront = v[2]; dRight = v[3];
      wallMm = v[4]; wallDdeg = v[5];
      headingSnap();
      lastData = millis();
      haveData = true;
    }
  } else if (l[0] == 'M') {
    int a, b;
    if (sscanf(l, "M,%d,%d", &a, &b) == 2) {
      manL = constrain(a, -MAX_PWM, MAX_PWM);
      manR = constrain(b, -MAX_PWM, MAX_PWM);
      manual = true;
      running = false;           // le manuel coupe le suivi de mur
      lastManual = millis();
    }
  } else if (l[0] == 'V') {
    int v;
    if (sscanf(l, "V,%d", &v) == 1) baseSpeed = constrain(v, 60, MAX_PWM);
  } else if (l[0] == 'H') {              // detection vision : H,TYPE,conf
    char type[10]; int conf = 0;
    char* c1 = strchr(l, ',');
    if (c1) {
      char* c2 = strchr(c1 + 1, ',');
      size_t n = c2 ? (size_t)(c2 - c1 - 1) : strlen(c1 + 1);
      if (n > 0 && n < sizeof(type)) {
        memcpy(type, c1 + 1, n); type[n] = 0;
        if (c2) conf = atoi(c2 + 1);
        sendBeacon(type, conf);
      }
    }
  } else if (l[0] == 'K') {
    float t, w;
    char* c1 = strchr(l, ',');
    if (c1 && sscanf(c1, ",%f,%f", &t, &w) == 2 && t > 10 && w > 50) {
      ticksPerM = t; trackM = w / 1000.0;
      EEPROM.put(0, EE_MAGIC); EEPROM.put(2, ticksPerM); EEPROM.put(6, trackM);
    }
  } else if (l[0] == 'Z') {
    X = Y = TH = 0; pathReset();
  } else if (l[0] == 'G') {
    if (!departSent) {                   // premier depart : position = la porte (0,0)
      X = Y = TH = 0; departSent = true; departMs = millis(); pathReset();
      loraLine("$E,DEPART");
    }
    manual = false;
    running = true;
    setMotion(FOLLOW);
  } else if (l[0] == 'X') {
    running = false;
    manual = false;
  }
}

void readPi() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen) { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;               // ligne trop longue : on jette
    }
  }
}

// ---------------- ultrason avant ----------------
void readUltrasonic() {
  if (!ENABLE_US) { usCm = 0; usCloseCount = 0; return; }   // pas de capteur : pas d'attente de 25 ms a chaque boucle
  if (millis() - lastUs < 50) return;
  lastUs = millis();
  digitalWrite(PIN_US_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  unsigned long us = pulseIn(PIN_US_ECHO, HIGH, 25000UL);   // ~4 m max
  usCm = us ? (int)(us / 58UL) : 0;
  if (usCm > 0 && usCm < US_STOP_CM) {
    if (usCloseCount < 255) usCloseCount++;
    usClearSince = 0;
  } else {
    usCloseCount = 0;
    if (usClearSince == 0) usClearSince = millis();
  }
}

// ---------------- conduite ----------------
void follow() {
  if (dFront < FRONT_TURN_MM) { setMotion(TURN_RIGHT); return; }
  if (wallMm >= OPEN_MM && dLeft >= OPEN_MM) { setMotion(PASS_OPENING); return; }

  int base = baseSpeed;
  if (dFront < FRONT_SLOW_MM)    // ralentit progressivement devant un mur
    base = map(dFront, FRONT_TURN_MM, FRONT_SLOW_MM, baseSpeed / 2, baseSpeed);

  int dist = min(wallMm, dLeft);   // un petit objet a gauche (plus pres que le mur) compte aussi
  float steer = KP * (dist - TARGET_MM) + KA * (wallDdeg / 10.0);   // >0 = tourner a gauche
  steer = constrain(steer, -STEER_MAX, STEER_MAX);
  lastSteer = (int)steer;
  drive(base - (int)steer, base + (int)steer);
}

void passOpening() {             // avance tout droit pour degager le bord de la porte
  if (dFront < FRONT_TURN_MM)               { setMotion(TURN_RIGHT); return; }
  if (wallMm < OPEN_MM - 100)               { setMotion(FOLLOW); return; }  // simple trou
  if (millis() - stateT0 > PASS_MS)         { setMotion(ARC_LEFT); return; }
  drive(baseSpeed, baseSpeed);
}

void arcLeft() {                 // tourne a gauche jusqu'a retrouver un mur a gauche
  if (dFront < FRONT_TURN_MM)               { setMotion(TURN_RIGHT); return; }
  if (wallMm < OPEN_MM && abs(wallDdeg) < 250) { setMotion(FOLLOW); return; }
  if (millis() - stateT0 > ARC_TIMEOUT_MS)  { setMotion(FOLLOW); return; }
  drive(scaled(ARC_INNER_PWM), scaled(ARC_OUTER_PWM));
}

void turnRight() {               // pivot sur place vers la droite
  bool clear = dFront > FRONT_CLEAR_MM && wallMm < OPEN_MM && abs(wallDdeg) < 150;
  if (clear || millis() - stateT0 > TURN_TIMEOUT_MS) { setMotion(FOLLOW); return; }
  int t = scaled(TURN_PWM);
  drive(t, -t);
}

// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial1.begin(LORA_BAUD);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_US_TRIG, OUTPUT); pinMode(PIN_US_ECHO, INPUT);
  if (PIN_START != 255) pinMode(PIN_START, INPUT_PULLUP);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, RISING);
  loadCal();
  stopMotors();
  Serial.println(F("Writer LiDAR pret : attente de G (web) ou du bouton START"));
}

void loop() {
  readPi();
  if (millis() - lastCtl >= 20) { lastCtl = millis(); odometry(); if (departSent) pathRecord(); }
  pathTx();
  readUltrasonic();

  if (PIN_START != 255 && !running && digitalRead(PIN_START) == LOW) {
    running = true;
    setMotion(FOLLOW);
  }

  if (manual) {
    if (millis() - lastManual > MANUAL_TIMEOUT_MS) {
      manual = false;            // plus d'ordre : on s'arrete
      stopMotors();
      setState(WAIT);
    } else {
      drive(manL, manR);
      setState(MANUAL);
    }
  } else if (!running) {
    stopMotors();
    setState(WAIT);
  } else if (!haveData || millis() - lastData > LINK_TIMEOUT_MS) {
    stopMotors();                // plus de LiDAR : on s'arrete
    setState(NO_LIDAR);
  } else if (usCloseCount >= 2 ||
             (state == US_STOP && !(usClearSince && millis() - usClearSince > 300 &&
                                    (usCm == 0 || usCm > US_RELEASE_CM)))) {
    stopMotors();                // arret de secours ultrason
    setState(US_STOP);
  } else {
    if (state == WAIT || state == NO_LIDAR || state == US_STOP) setState(motionState);
    switch (state) {
      case FOLLOW:       follow();      break;
      case PASS_OPENING: passOpening(); break;
      case ARC_LEFT:     arcLeft();     break;
      case TURN_RIGHT:   turnRight();   break;
      default:           setMotion(FOLLOW); break;
    }
  }

  if (millis() - lastTele >= 1500) {       // telemetrie LoRa vers la page du PC (1,5 s : laisse de la place au statut de l'Executor)
    lastTele = millis();
    String t = "$T,"; t += STATE_NAME[state]; t += ','; t += (dLeft >= 9999 ? 999 : dLeft / 10);
    t += ','; t += (dFront >= 9999 ? 999 : dFront / 10); t += ','; t += lastSteer;
    t += ','; t += (int)((long)baseSpeed * 100 / MAX_PWM);
    t += ','; t += (int)round(X * 100); t += ','; t += (int)round(Y * 100); t += ','; t += (int)round(TH * 180.0 / M_PI);
    loraLine(t);
  }
  if (millis() - lastStatus >= 200) {
    lastStatus = millis();
    Serial.print(F("S,")); Serial.print(STATE_NAME[state]);
    Serial.print(','); Serial.print(usCm);
    Serial.print(','); Serial.print(pwmL);
    Serial.print(','); Serial.print(pwmR);
    Serial.print(','); Serial.println(baseSpeed);
  }
}
