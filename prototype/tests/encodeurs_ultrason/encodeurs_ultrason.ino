// =====================================================================
//  TEST : 2 encodeurs + ultrason avant   (Arduino Mega 2560)
//  Moniteur serie : 115200, "Nouvelle ligne".   Les moteurs ne sont PAS utilises.
//
//  Broches (celles du Writer et de l'Executor) :
//    Encodeur GAUCHE : A = 3, B = 4        Encodeur DROIT : A = 2, B = 5
//    Ultrason AVANT  : Trig = 13, Echo = A5   (VCC 5V, GND)
//
//  Affichage toutes les 300 ms :
//    ENC_G= 120   ENC_D= -45   US= 23 cm
//  Tourne la roue gauche a la main : ENC_G change.  Tourne la droite : ENC_D change.
//  Mets la main devant le capteur : US donne la distance (0 = rien vu).
//  Touche  z  = remet les deux compteurs a 0.
// =====================================================================
const uint8_t ENC_L_A = 3, ENC_L_B = 4;
const uint8_t ENC_R_A = 2, ENC_R_B = 5;
const uint8_t US_TRIG = 13, US_ECHO = A5;

volatile long cL = 0, cR = 0;
void isrLeft()  { if (digitalRead(ENC_L_B)) cL--; else cL++; }
void isrRight() { if (digitalRead(ENC_R_B)) cR--; else cR++; }

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, RISING);
  pinMode(US_TRIG, OUTPUT); pinMode(US_ECHO, INPUT);
  Serial.println(F("Test encodeurs + ultrason. Touche z = remise a zero."));
}

int readUs() {                                   // distance en cm, 0 = pas d'echo
  digitalWrite(US_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(US_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);
  unsigned long d = pulseIn(US_ECHO, HIGH, 25000UL);
  return d ? (int)(d / 58UL) : 0;
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') { noInterrupts(); cL = 0; cR = 0; interrupts(); Serial.println(F("compteurs remis a 0")); }
  }
  if (millis() - lastPrint >= 300) {
    lastPrint = millis();
    noInterrupts(); long l = cL, r = cR; interrupts();
    int us = readUs();
    Serial.print(F("ENC_G=")); Serial.print(l);
    Serial.print(F("   ENC_D=")); Serial.print(r);
    Serial.print(F("   US="));
    if (us > 0) { Serial.print(us); Serial.println(F(" cm")); }
    else Serial.println(F("0 (rien vu)"));
  }
}
