// =====================================================================
//  EXECUTOR - mission par points de passage (odometrie encodeurs)
//  The Living Map / TSYP14 - Arduino Mega + L298N + 2 encodeurs
//
//  Le robot recoit une mission (liste de points x,y en cm) puis s'y rend
//  en utilisant seulement ses encodeurs. Repere : origine = position de
//  depart (l'entree), x = vers l'avant au depart, y = vers la GAUCHE.
//
//  Les commandes arrivent par l'USB (Serial, 115200) OU par la carte LoRa
//  (Serial1 = broches 18 TX1 / 19 RX1, LORA_BAUD). Une commande = une ligne.
//
//    M,n,x1,y1,x2,y2,...  mission complete (n points, cm) - remplace l'ancienne
//    W,x,y                ajoute un point (cm)
//    C                    efface la mission
//    G                    demarre la mission        X  ARRET immediat
//    Z                    position actuelle = (0,0), cap 0
//    F,cm                 avance tout droit de cm (negatif = recule)
//    T,deg                tourne sur place de deg (positif = a gauche)
//    K,ticks_par_m,voie_mm  calibration (gardee en memoire EEPROM)
//    V,pwm                vitesse de croisiere (110..230)
//    R                    remet les compteurs a zero (pour calibrer)
//    P                    affiche position + compteurs
//
//  Le robot renvoie toutes les 300 ms (USB et LoRa) :
//    S,etat,x_cm,y_cm,cap_deg,point,nb_points
//    etat : IDLE GO TURN DONE BLOCKED
//
//  LIEN LoRa avec la page du PC (Outside Network Area / Command Post) :
//    recoit  #C,<id>,GOTO,x,y | CLEAR | WP,x1,y1,... (ajoute, 8 points max par paquet) | GO | HOME | STOP | ZERO | FOLLOW | FWD,cm | TURN,deg | SPEED,pwm | OBST,cm   (cm)
//    repond  #A,<id>                         (accuse de reception, renvoye si l'ordre est repete)
//    emet    #S,etat,x,y,cap,n,tx,ty         toutes les 1,5 s  (etat : ARRET ROUTE ARRIVE BLOQUE SUIT ATTEND)
//    ecoute  $T,...,x,y,cap du Writer pour le mode FOLLOW (suivi en direct)
// =====================================================================
#include <EEPROM.h>
#include <math.h>

void handleLora(String cmd);
void onWriterPos(const String &ln);

// ---- Moteurs (L298N) ----
const uint8_t PIN_ENA = 9,  PIN_IN1 = 22, PIN_IN2 = 23;   // GAUCHE
const uint8_t PIN_ENB = 10, PIN_IN3 = 24, PIN_IN4 = 25;   // DROIT
// ---- Encodeurs (A = interruption, B = sens) ----
const uint8_t ENC_L_A = 3, ENC_L_B = 4;
const uint8_t ENC_R_A = 2, ENC_R_B = 5;

// ---- Ultrason AVANT (arret de securite, seul capteur garde sur l'Executor) ----
const uint8_t US_TRIG = 13, US_ECHO = A5;

const long LORA_BAUD = 9600;          // vitesse du lien Mega <-> carte LoRa

// ---- Reglages ----
int   cruisePwm  = 150;               // vitesse en ligne droite
const int MIN_MOVE_PWM = 110;         // en dessous, les moteurs ne tournent pas (L298N)
const int MAX_PWM      = 230;
const int TURN_MIN_PWM = 125, TURN_MAX_PWM = 180;
const float KT   = 2.0;               // tour sur place : pwm par degre d'erreur
const float KH   = 3.0;               // ligne droite : correction pwm par degre de cap
const float ARRIVE_M     = 0.05;      // point atteint a 5 cm
const float SLOW_M       = 0.25;      // ralentit dans les 25 derniers cm
const float TURN_OK_DEG  = 4.0;       // cap bon a 4 degres pres
const float RETURN_TURN_DEG = 30.0;   // si le cap derive de plus de 30 deg en route -> retourne sur place
const unsigned long WP_TIMEOUT_MS = 45000UL;
int  obstCm = 20;                     // arret si un obstacle est a moins de 20 cm devant (reglable : O,cm)

// ---- Calibration (valeurs par defaut a remplacer avec K) ----
float ticksPerM = 1000.0;             // impulsions par metre parcouru
float trackM    = 0.20;               // ecart entre les deux roues (m)
const uint16_t EE_MAGIC = 0x4C4D;     // "LM"

volatile long cL = 0, cR = 0;
void isrLeft()  { if (digitalRead(ENC_L_B)) cL--; else cL++; }
void isrRight() { if (digitalRead(ENC_R_B)) cR--; else cR++; }
long readL() { noInterrupts(); long v = cL; interrupts(); return v; }
long readR() { noInterrupts(); long v = cR; interrupts(); return v; }

// ---- Etat ----
float X = 0, Y = 0, TH = 0;           // m, m, rad
long lastL = 0, lastR = 0;
struct Pt { float x, y; };
const int MAX_WP = 24;
Pt wp[MAX_WP]; int nWp = 0, iWp = 0;
enum State { IDLE, GO, TURN, DONE, BLOCKED };
State state = IDLE;
bool singleMove = false;              // F ou T : un seul mouvement puis IDLE
bool headingOnly = false;             // T : on ne fait que tourner
float targetHeading = 0;
unsigned long wpStart = 0, lastCtl = 0, lastStatus = 0;

// ---------------------------------------------------------------------
void motor(uint8_t en, uint8_t a, uint8_t b, int pwm) {
  pwm = constrain(pwm, -255, 255);
  digitalWrite(a, pwm > 0 ? HIGH : LOW);
  digitalWrite(b, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}
void drive(int l, int r) { motor(PIN_ENA, PIN_IN1, PIN_IN2, l); motor(PIN_ENB, PIN_IN3, PIN_IN4, r); }
void stopAll() { drive(0, 0); }

float wrapPi(float a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
float deg(float r) { return r * 180.0 / M_PI; }

void loadCal() {
  uint16_t m; EEPROM.get(0, m);
  if (m == EE_MAGIC) {
    float t, w; EEPROM.get(2, t); EEPROM.get(6, w);
    if (t > 10 && t < 100000 && w > 0.05 && w < 1.0) { ticksPerM = t; trackM = w; }
  }
}
void saveCal() { EEPROM.put(0, EE_MAGIC); EEPROM.put(2, ticksPerM); EEPROM.put(6, trackM); }

// ---- Odometrie ----
void odometry() {
  long l = readL(), r = readR();
  float dl = (l - lastL) / ticksPerM, dr = (r - lastR) / ticksPerM;
  lastL = l; lastR = r;
  float dc = (dl + dr) / 2, dth = (dr - dl) / trackM;
  X += dc * cos(TH + dth / 2);
  Y += dc * sin(TH + dth / 2);
  TH = wrapPi(TH + dth);
}

// ---- Sortie (USB + LoRa) ----
void out(const String &s) { Serial.println(s); }          // USB seulement (le LoRa est reserve a #A / #S)
bool followMode = false;
int lastCmdId = -1;
unsigned long lastLoraStatus = 0;
unsigned long lastCmdRx = 0;                       // dernier ordre recu (le statut laisse la voie libre juste apres)
const char *stateName() {
  switch (state) { case GO: return "GO"; case TURN: return "TURN"; case DONE: return "DONE"; case BLOCKED: return "BLOCKED"; default: return "IDLE"; }
}
// ---- Ultrason avant ----
int  usCm = 999;                      // derniere distance mesuree (999 = rien)
bool obstacle = false;
int  usBad = 0;
unsigned long lastUs = 0;
void updateUltrasonic() {
  digitalWrite(US_TRIG, LOW); delayMicroseconds(3);
  digitalWrite(US_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);
  unsigned long d = pulseIn(US_ECHO, HIGH, 12000UL);       // 12 ms = environ 2 m
  usCm = d ? (int)(d / 58UL) : 999;
  bool near = (usCm < obstCm);
  usBad = near ? min(usBad + 1, 3) : 0;                    // 2 mesures de suite pour valider
  bool now = usBad >= 2;
  if (now && !obstacle) { out(String("EVT,OBSTACLE,") + usCm); }
  if (!now && obstacle) { out(F("EVT,OBSTACLE_CLEAR")); }
  obstacle = now;
}

void status() {
  String s = "S,"; s += stateName(); s += ','; s += (int)round(X * 100); s += ','; s += (int)round(Y * 100);
  s += ','; s += (int)round(deg(TH)); s += ','; s += iWp; s += ','; s += nWp; s += ",us="; s += usCm;
  out(s);
}

const char *loraState() {
  if (obstacle && state == GO) return "BLOQUE";           // arrete devant un obstacle (repart tout seul quand c'est libre)
  if (followMode && (state == IDLE || state == DONE)) return "ATTEND";
  if (followMode && (state == GO || state == TURN)) return "SUIT";
  switch (state) { case GO: case TURN: return "ROUTE"; case DONE: return "ARRIVE"; case BLOCKED: return "BLOQUE"; default: return "ARRET"; }
}
void loraStatus() {
  bool run = (state == GO || state == TURN);
  int n = run ? nWp - iWp : 0;
  String s = "#S,"; s += loraState(); s += ','; s += (int)round(X * 100); s += ','; s += (int)round(Y * 100);
  s += ','; s += (int)round(deg(TH)); s += ','; s += n;
  s += ','; s += (n > 0 ? (int)round(wp[iWp].x * 100) : 0); s += ','; s += (n > 0 ? (int)round(wp[iWp].y * 100) : 0);
  Serial1.println(s);
}

void startWp() { wpStart = millis(); state = TURN; }
void nextWp() {
  iWp++;
  if (iWp >= nWp) { stopAll(); state = singleMove ? IDLE : DONE; singleMove = false; out(F("EVT,MISSION_DONE")); status(); }
  else { out(String("EVT,REACHED,") + (iWp - 1)); startWp(); }
}
void startMission() {
  if (nWp == 0) { out(F("ERR,NO_MISSION")); return; }
  iWp = 0; singleMove = false; headingOnly = false; startWp(); out(F("EVT,MISSION_START"));
}

const char *srcTag = "USB";          // d'ou vient la ligne en cours de traitement (USB ou LORA)

// ---- Affichage clair des encodeurs ----
bool encStream = false;
unsigned long lastEncPrint = 0;
long prevPrintL = 0, prevPrintR = 0;
void printEnc() {
  long l = readL(), r = readR();
  String s = "ENC | GAUCHE=";
  s += l; s += " (";  s += (l - prevPrintL >= 0 ? "+" : ""); s += (l - prevPrintL); s += ")";
  s += " | DROIT=";
  s += r; s += " (";  s += (r - prevPrintR >= 0 ? "+" : ""); s += (r - prevPrintR); s += ")";
  s += " | x="; s += (int)round(X * 100); s += "cm y="; s += (int)round(Y * 100); s += "cm cap="; s += (int)round(deg(TH)); s += "deg";
  out(s);
  prevPrintL = l; prevPrintR = r;
}

// ---- Commande ----
void handle(String ln) {
  ln.trim(); if (ln.length() == 0) return;
  if (ln.startsWith("#C,")) {                       // ordre venant de la page du PC par LoRa
    int p2 = ln.indexOf(',', 3);
    if (p2 < 0) return;
    int id = ln.substring(3, p2).toInt();
    lastCmdRx = millis();
    Serial1.print("#A,"); Serial1.println(id);      // accuse de reception (toujours, meme si repete)
    if (id == lastCmdId) return;                    // deja execute : on ne le refait pas
    lastCmdId = id;
    handleLora(ln.substring(p2 + 1));
    return;
  }
  if (ln.startsWith("$T,")) { onWriterPos(ln); return; }   // telemetrie du Writer (mode FOLLOW)
  if (ln.charAt(0) == '$' || ln.charAt(0) == '#' || ln.charAt(0) == '/') return;  // autres balises : ignorees
  char c = toupper(ln[0]);
  // decoupe les nombres apres la lettre
  float v[2 * MAX_WP + 2]; int nv = 0;
  int p = ln.indexOf(',');
  while (p >= 0 && nv < (int)(sizeof(v) / sizeof(v[0]))) {
    int q = ln.indexOf(',', p + 1);
    v[nv++] = ln.substring(p + 1, q < 0 ? ln.length() : q).toFloat();
    p = q;
  }
  switch (c) {
    case 'X': stopAll(); state = IDLE; singleMove = false; out(F("EVT,STOPPED")); break;
    case 'C': stopAll(); state = IDLE; nWp = iWp = 0; out(F("OK,CLEARED")); break;
    case 'W':
      if (nv >= 2 && nWp < MAX_WP) { wp[nWp++] = { v[0] / 100, v[1] / 100 }; out(String("OK,WP,") + nWp); }
      else out(F("ERR,W"));
      break;
    case 'M': {
      int n = nv >= 1 ? (int)v[0] : 0;
      if (n < 1 || n > MAX_WP || nv < 1 + 2 * n) { out(F("ERR,M")); break; }
      stopAll(); state = IDLE; nWp = 0; iWp = 0;
      for (int i = 0; i < n; i++) wp[nWp++] = { v[1 + 2 * i] / 100, v[2 + 2 * i] / 100 };
      out(String("OK,MISSION,") + nWp);
      break; }
    case 'G': startMission(); break;
    case 'Z': X = Y = TH = 0; out(F("OK,ZERO")); break;
    case 'R': noInterrupts(); cL = cR = 0; interrupts(); lastL = lastR = 0; out(F("OK,COUNTERS_ZERO")); break;
    case 'F':
      if (nv >= 1) { nWp = 1; iWp = 0; wp[0] = { X + v[0] / 100 * cos(TH), Y + v[0] / 100 * sin(TH) };
        singleMove = true; headingOnly = false; wpStart = millis(); state = GO; }
      break;
    case 'T':
      if (nv >= 1) { targetHeading = wrapPi(TH + v[0] * M_PI / 180); singleMove = true; headingOnly = true;
        wpStart = millis(); state = TURN; }
      break;
    case 'K':
      if (nv >= 2 && v[0] > 10 && v[1] > 50) { ticksPerM = v[0]; trackM = v[1] / 1000; saveCal(); }
      out(String("CAL,") + ticksPerM + ',' + (int)(trackM * 1000));
      break;
    case 'V': if (nv >= 1) cruisePwm = constrain((int)v[0], MIN_MOVE_PWM, MAX_PWM); out(String("OK,V,") + cruisePwm); break;
    case 'P': {
      String s = "POS,"; s += X * 100; s += ','; s += Y * 100; s += ','; s += deg(TH);
      s += ",ticksL="; s += readL(); s += ",ticksR="; s += readR(); out(s); break; }
    case 'O': if (nv >= 1) obstCm = constrain((int)v[0], 5, 150); out(String("OK,OBST,") + obstCm + ",us=" + usCm); break;
    case 'E': printEnc(); break;                       // encodeurs : affichage clair, une fois
    case 'N': encStream = !encStream; out(encStream ? F("OK,ENC_STREAM_ON (envoyer N pour arreter)") : F("OK,ENC_STREAM_OFF")); break;
    case '?': out(F("Commandes : M W C G X Z F T K V R P E N"));
              break;
    default: out(String("ERR,UNKNOWN,src=") + srcTag + ",ligne=[" + ln + "]");
  }
}

// Commandes de la page du PC (cm) -> memes actions que M / W / G / X / Z
void handleLora(String cmd) {
  cmd.trim();
  int p = cmd.indexOf(',');
  String name = p < 0 ? cmd : cmd.substring(0, p);
  String args = p < 0 ? "" : cmd.substring(p + 1);
  name.toUpperCase();
  float v[2 * MAX_WP + 2]; int nv = 0; int q = 0;
  while (args.length() && nv < (int)(sizeof(v) / sizeof(v[0]))) {
    int e = args.indexOf(',', q);
    v[nv++] = args.substring(q, e < 0 ? args.length() : e).toFloat();
    if (e < 0) break;
    q = e + 1;
  }
  if (name == "STOP") { followMode = false; handle("X"); }
  else if (name == "ZERO") { handle("Z"); }
  else if (name == "GOTO" || name == "HOME") {
    float gx = 0, gy = 0;
    if (name == "GOTO") { if (nv < 2) return; gx = v[0]; gy = v[1]; }
    followMode = false; stopAll();
    nWp = 1; iWp = 0; wp[0] = { gx / 100, gy / 100 };
    singleMove = false; headingOnly = false; startWp(); out(F("EVT,MISSION_START"));
  }
  else if (name == "CLEAR") { followMode = false; handle("C"); }           // briefing : efface la route
  else if (name == "GO")    { followMode = false; startMission(); }        // briefing : demarre la route recue (WP...)
  else if (name == "WP") {
    for (int i = 0; i + 1 < nv && nWp < MAX_WP; i += 2) wp[nWp++] = { v[i] / 100, v[i + 1] / 100 };
    if (state == DONE && iWp < nWp) startWp();      // deja arrive au premier point : on repart vers la suite
  }
  else if (name == "FOLLOW") { followMode = true; }
  else if (name == "FWD")   { if (nv >= 1) { followMode = false; handle(String("F,") + (int)v[0]); } }   // avance/recule de N cm (negatif = recule)
  else if (name == "TURN")  { if (nv >= 1) { followMode = false; handle(String("T,") + (int)v[0]); } }   // tourne de N degres (+ = gauche)
  else if (name == "PING")  { out(F("EVT,PING")); }                                                        // test de liaison : l'accuse #A suffit
  else if (name == "OBST")  { if (nv >= 1) handle(String("O,") + (int)v[0]); }                           // distance d'arret ultrason (cm)
  else if (name == "SPEED") { if (nv >= 1) handle(String("V,") + (int)v[0]); }                           // vitesse de croisiere (PWM)
}

// $T,etat,L,F,corr,v,x,y,cap : le Writer annonce sa position ; en mode FOLLOW on va vers lui
void onWriterPos(const String &ln) {
  if (!followMode) return;
  float f[8]; int n = 0, q = ln.indexOf(',');
  while (q >= 0 && n < 8) {
    int e = ln.indexOf(',', q + 1);
    f[n++] = ln.substring(q + 1, e < 0 ? ln.length() : e).toFloat();   // f[0]=etat (0), f[5]=x, f[6]=y
    q = e;
  }
  if (n < 7) return;
  float tx = f[5] / 100, ty = f[6] / 100;
  if (state == DONE || state == IDLE) {
    float d = sqrt((tx - X) * (tx - X) + (ty - Y) * (ty - Y));
    if (d > 0.30) { nWp = 1; iWp = 0; wp[0] = { tx, ty }; singleMove = false; headingOnly = false; startWp(); }
  }
}

String bufU, bufL;
void readLines(Stream &s, String &buf) {
  while (s.available()) {
    char ch = s.read();
    if (ch == '\n' || ch == '\r') { if (buf.length()) { srcTag = (&s == &Serial) ? "USB" : "LORA"; handle(buf); buf = ""; } }
    else if (buf.length() < 200) buf += ch;
  }
}

// ---- Asservissement (toutes les 20 ms) ----
void control() {
  if (state != GO && state != TURN) return;
  if (millis() - wpStart > WP_TIMEOUT_MS) { stopAll(); state = BLOCKED; out(String("EVT,BLOCKED,") + iWp); return; }
  float dx = 0, dy = 0, dist = 0, want = targetHeading;
  if (!headingOnly) { dx = wp[iWp].x - X; dy = wp[iWp].y - Y; dist = sqrt(dx * dx + dy * dy); want = atan2(dy, dx); }

  if (state == TURN) {
    if (!headingOnly && dist < ARRIVE_M) { stopAll(); nextWp(); return; }
    float e = deg(wrapPi(want - TH));
    if (fabs(e) < TURN_OK_DEG) {
      stopAll();
      if (headingOnly) { state = IDLE; singleMove = false; headingOnly = false; out(F("EVT,TURN_DONE")); }
      else { state = GO; }
      return;
    }
    int pwm = constrain((int)(KT * fabs(e)), TURN_MIN_PWM, TURN_MAX_PWM);
    if (e > 0) drive(-pwm, pwm); else drive(pwm, -pwm);   // e>0 : tourner a gauche
    return;
  }

  // GO : ligne droite vers le point
  bool backward = singleMove && (dx * cos(TH) + dy * sin(TH) < 0);   // F negatif : on recule
  float headTo = backward ? wrapPi(want + M_PI) : want;
  float e = deg(wrapPi(headTo - TH));
  if (!backward && obstacle) { stopAll(); wpStart = millis(); return; }                      // obstacle devant : on attend
  if (dist < ARRIVE_M || (dist < 0.15 && fabs(e) > 90)) { stopAll(); nextWp(); return; }   // atteint ou depasse
  if (fabs(e) > RETURN_TURN_DEG && !singleMove) { stopAll(); state = TURN; return; }
  int base = dist < SLOW_M ? max(MIN_MOVE_PWM, cruisePwm * 3 / 4) : cruisePwm;
  int corr = constrain((int)(KH * e), -60, 60);
  if (backward) drive(-(base + corr), -(base - corr));
  else drive(constrain(base - corr, 0, MAX_PWM), constrain(base + corr, 0, MAX_PWM));
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(LORA_BAUD);
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT); pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT); pinMode(PIN_ENB, OUTPUT);
  stopAll();
  pinMode(US_TRIG, OUTPUT); pinMode(US_ECHO, INPUT);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, RISING);
  loadCal();
  out(F("EXECUTOR_MISSION pret. Commandes : M W C G X Z F T K V R P E N O ?"));
  out(String("CAL,") + ticksPerM + ',' + (int)(trackM * 1000));
}

void loop() {
  readLines(Serial, bufU);
  readLines(Serial1, bufL);
  unsigned long now = millis();
  if (now - lastUs >= 100) { lastUs = now; updateUltrasonic(); }
  if (now - lastCtl >= 20) { lastCtl = now; odometry(); control(); }
  if (encStream && now - lastEncPrint >= 500) { lastEncPrint = now; printEnc(); }
  if (!encStream && now - lastStatus >= 300) { lastStatus = now; status(); }
  // statut : 1 s en mouvement, 2 s a l'arret ; pas juste apres un ordre (laisse passer l'accuse et l'ordre suivant)
  unsigned long statPeriod = (state == GO || state == TURN) ? 1000 : 2000;
  if (now - lastLoraStatus >= statPeriod && now - lastCmdRx > 1200) { lastLoraStatus = now; loraStatus(); }
}
