/*
  THE LIVING MAP - pont radio Seeeduino LoRaWAN (meme firmware pour les 3 cartes)
  ------------------------------------------------------------------
  Lignes commencant par '$' ou '#'  ->  envoyees par radio LoRa (point a point, mode TEST du RHF76).
  Paquets recus                     ->  renvoyes tels quels.

  BRIDGE_MODE 0 : carte du PC (Outside Network Area). Branchee en USB, utilisee par la page du PC
                  (Web Serial, 115200). Les paquets recus sont imprimes avec le RSSI :  $B,...,R-47
                  Les ordres de la page  #C,id,GOTO,...  sont envoyes par radio.
  BRIDGE_MODE 1 : carte d'un robot (Writer ou Executor), liee a la Mega par une 2e liaison serie :
                  D10 (TX) -> Mega RX1 (19)      D12 (RX) <- Mega TX1 (18) (3,3 V : diviseur 1k/2k obligatoire)
                  GND <-> GND.   (USB = traces de debug seulement)

  *** LES CARTES : meme RFCFG = 869.525 MHz, SF7, 500 kHz (comme le Writer) ***
  *** Visser l'antenne AVANT d'emettre. ***
*/
#include <Arduino.h>
#include "wiring_private.h"

#define LORA_FREQ  "869.525"   // = reglage du Writer qui marchait
#define LORA_SF    "SF7"
#define LORA_POWER "14"
#define BRIDGE_MODE 0      // <<< CARTE DU PC (USB) : ne pas changer

#if BRIDGE_MODE == 1
// La carte declare deja une UART sur SERCOM1 (SerialDBG) : on la reutilise et on deplace ses broches
// sur D10 (TX) et D12 (RX). Ne PAS redefinir Serial2 ni SERCOM1_Handler (erreur "multiple definition").
#define BRIDGE SerialDBG
#endif
#define MODULE Serial1          // the RHF76 radio module (AT commands)
#define DBG    SerialUSB

String brLine, usbLine;
int lastRssi = 0;
unsigned long txCount = 0, rxCount = 0, txFail = 0;

String toHex(const String& s) { String h; const char* d = "0123456789ABCDEF"; for (unsigned i = 0; i < s.length(); i++) { h += d[(uint8_t)s[i] >> 4]; h += d[s[i] & 15]; } return h; }
String fromHex(const String& h) { String s; for (unsigned i = 0; i + 1 < h.length(); i += 2) s += (char)strtol(h.substring(i, i + 2).c_str(), NULL, 16); return s; }

void onModuleLine(const String& l);
void readInto(Stream& s, String& buf, void (*cb)(const String&));
String modLine;
unsigned long listenAt = 0;
String lastAcc;                                           // dernier texte recu du module radio (pour le diagnostic)
bool waitFor(const char* token, unsigned long ms) {      // read module output until it contains `token`
  unsigned long t = millis(); String acc;
  while (millis() - t < ms) {
    while (MODULE.available()) { acc += (char)MODULE.read(); if (acc.indexOf(token) >= 0) { lastAcc = acc; return true; } }
  }
  lastAcc = acc; acc.replace("\r", " "); acc.replace("\n", " "); lastAcc = acc;
  return false;
}
void at(const String& cmd, const char* ok, unsigned long ms = 1000) {
  MODULE.println(cmd);
  bool r = waitFor(ok, ms);
  DBG.print("// "); DBG.print(cmd); DBG.println(r ? "   OK" : "   (no answer)");
}
void listen() {                                           // passe en ecoute SANS attendre (le robot reste a l'ecoute le plus tot possible)
  MODULE.println("AT+TEST=RXLRPKT");
  listenAt = millis();
}

void transmit(const String& line) {
  #if BRIDGE_MODE != 0
  DBG.print("# TX "); DBG.println(line);
#endif
  while (millis() - listenAt < 40) {}                      // laisse le module finir de passer en ecoute
  String m = line; m.replace("\"", "'");
  bool ok = false;
  for (int essai = 0; essai < 3 && !ok; essai++) {         // TXLRSTR = comme le Writer (texte, pas hex)
    readInto(MODULE, modLine, onModuleLine);             // ne perd pas un paquet recu juste avant
    if (essai > 0) { MODULE.println("AT"); waitFor("+AT: OK", 400); }   // resynchronise le module
    MODULE.println("AT+TEST=TXLRSTR,\"" + m + "\"");
    ok = waitFor("TX DONE", 600);
  }
  txCount++;
  if (!ok) {
    txFail++;
    DBG.print("// no TX DONE - le module radio a repondu : ["); DBG.print(lastAcc); DBG.println("]");
  }
  listen();
}

void onModuleLine(const String& l) {
  int i = l.indexOf("RSSI:");
  if (i >= 0) lastRssi = l.substring(i + 5).toInt();
  int a = l.indexOf("+TEST: RX \"");
  if (a >= 0) {
    int b = l.indexOf('"', a + 11);
    String msg = fromHex(l.substring(a + 11, b));
    rxCount++;
#if BRIDGE_MODE == 0
    DBG.print(msg); DBG.print(",R"); DBG.println(lastRssi);        // la page du PC lit  ...,R-47
#else
    DBG.print("# RX "); DBG.print(msg); DBG.print("  rssi "); DBG.println(lastRssi);
    BRIDGE.println(msg);
#endif
  }
}

void setup() {
  DBG.begin(115200);
  unsigned long t = millis(); while (!DBG && millis() - t < 2000) {}
  pinMode(LED_BUILTIN, OUTPUT);
  MODULE.begin(9600);
#if BRIDGE_MODE != 0
  BRIDGE.begin(9600);
#endif
#if BRIDGE_MODE == 1
  pinPeripheral(10, PIO_SERCOM); pinPeripheral(12, PIO_SERCOM);   // D10 = TX (PAD2), D12 = RX (PAD3)
#endif
  delay(300);
  DBG.println("// Living Map LoRa bridge");
  bool found = false; long bauds[2] = {9600, 115200};          // le module radio peut etre regle sur l'une ou l'autre vitesse
  for (int i = 0; i < 2 && !found; i++) {
    MODULE.end(); MODULE.begin(bauds[i]); delay(150);
    while (MODULE.available()) MODULE.read();
    MODULE.println("AT");
    found = waitFor("+AT: OK", 900);
    if (found) { DBG.print("// LORA OK baud="); DBG.println(bauds[i]); }
  }
  if (!found) DBG.println("// LORA ABSENT : le module radio ne repond pas (brancher une batterie LiPo 3,7 V, verifier l'antenne)");
  at("AT", "+AT: OK");
  at("AT+MODE=TEST", "+MODE: TEST");
  at(String("AT+TEST=RFCFG,") + LORA_FREQ + "," + LORA_SF + ",500,8,8," + LORA_POWER + ",ON,OFF,OFF", "+TEST: RFCFG");
  listen();
  DBG.println("// ready");
}

void readInto(Stream& s, String& buf, void (*cb)(const String&)) {
  while (s.available()) {
    char c = s.read();
    if (c == '\n') { buf.trim(); if (buf.length()) cb(buf); buf = ""; }
    else if (c != '\r' && buf.length() < 200) buf += c;
  }
}
bool radioLine(const String& l) { return l[0] == '$' || l[0] == '#'; }
void onBridgeLine(const String& l) { if (radioLine(l)) transmit(l); }
void onUsbLine(const String& l)    { if (radioLine(l)) transmit(l); }

void loop() {
  readInto(MODULE, modLine, onModuleLine);
#if BRIDGE_MODE != 0
  readInto(BRIDGE, brLine, onBridgeLine);
#endif
  readInto(DBG, usbLine, onUsbLine);
  digitalWrite(LED_BUILTIN, (millis() / 500) % 2);
  static unsigned long hb = 0;                                  // signe de vie toutes les 5 s (lu par la page du PC)
  if (millis() - hb >= 5000) {
    hb = millis();
    DBG.print("// HB tx="); DBG.print(txCount); DBG.print(" fail="); DBG.print(txFail); DBG.print(" rx="); DBG.println(rxCount);
  }
}
