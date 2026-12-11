#include <Wire.h>
#include <LiquidCrystal.h>
#include <Servo.h>

// =====================================================================
//  AquaAdapt - programme complet (Arduino UNO R3) - version Grove 8 Channel I2C Hub
//  Ecran LCD 16x2, 3 capteurs de niveau Grove via le hub I2C (TCA9548A, A4/A5),
//  capteur d'humidite du sol (A3), 3 boutons (D2, D3, D4), pompe DFR0523 (D6)
//
//  Bouton 1 (jaune) : mode automatique ON / OFF
//  Bouton 2 (blanc) : arroser une dose (ou arreter la pompe)
//  Bouton 3 (rouge) : pompe en marche tant qu'on appuie (amorcer le tuyau)
//  Moniteur serie   : a = arroser, s = stop, m = mode auto, p = pompe continue,
//                     h = rechercher les capteurs sur le hub
// =====================================================================

// ---------- Broches ----------
LiquidCrystal lcd(12, 11, 10, 9, 8, 7);   // RS, E, D4, D5, D6, D7
const byte BOUTON[3] = {2, 3, 4};
const byte PIN_POMPE = 6;
const byte PIN_SOL   = A3;

// ---------- Hub I2C Grove 8 canaux (TCA9548A) ----------
// Le hub se branche sur A4 (SDA, blanc) / A5 (SCL, jaune) ; les capteurs sur ses sorties.
const byte ADR_HUB = 0x70;                // adresse du hub
const byte CANAL[3] = {0, 1, 2};          // sortie du hub de chaque capteur de niveau
const byte CAPTEUR_CUVE = 0;              // capteur de la cuve ou aspire la pompe (0 = capteur 1)

// ---------- Capteurs de niveau Grove ----------
const byte ADR_BAS   = 0x77;   // puce des 8 zones du bas
const byte ADR_HAUT  = 0x78;   // puce des 12 zones du haut
const byte SEUIL_EAU = 100;    // une zone est mouillee au-dessus de 100

// ---------- Pompe DFR0523 ----------
Servo pompe;
const int   POMPE_STOP_US   = 1500;
const int   POMPE_MARCHE_US = 500;    // 2500 si l'eau part dans le mauvais sens
const float DEBIT_ML_MIN    = 85.0;   // a remplacer par ton debit mesure

// ---------- Reglages (A ADAPTER) ----------
const int DOSE_ML      = 50;          // volume d'un arrosage
const int NIVEAU_MINI  = 15;          // % : en dessous, la pompe ne tourne pas
const int NIVEAU_BAS   = 30;          // % : message "reserve basse"
const int SOL_AIR      = 770;         // valeur du capteur de sol dans l'air (sec)
const int SOL_EAU      = 350;         // valeur du capteur de sol dans l'eau (humide)
const int SOL_SEC_PCT  = 30;          // humidite en dessous de laquelle le sol est "sec"
const unsigned long DUREE_MAX_MS  = 120000UL;   // securite : 2 min maxi d'affilee
const unsigned long PAUSE_AUTO_MS = 30000UL;    // TEST : 30 s entre deux arrosages auto (600000UL = 10 min)

// ---------- Etat ----------
enum Etat { ARRET, ARROSAGE, MANUEL };
Etat etat = ARRET;
unsigned long debutPompe = 0, dureePompe = 0, finDernierArrosage = 0;
bool dejaArrose = false, modeAuto = false, pompeContinue = false;
int  niveau[3] = {-1, -1, -1};   // % ; -1 = capteur en erreur
byte erreursNiveau[3] = {0, 0, 0};
int  humidite = 0;               // % d'humidite du sol
long volumeTotal = 0;            // mL distribues depuis l'allumage
bool etatPrec[3] = {LOW, LOW, LOW};
unsigned long derniereMesure = 0;
char message[17] = "";           // message temporaire sur l'ecran
unsigned long finMessage = 0;

#define NIV_CUVE niveau[CAPTEUR_CUVE]

// =====================================================================
//  HUB I2C
// =====================================================================
// ouvre une seule sortie du hub (0 a 7) ; false si le hub ne repond pas
bool choisirCanal(byte c) {
  Wire.beginTransmission(ADR_HUB);
  Wire.write(1 << c);
  return Wire.endTransmission() == 0;
}

void fermerCanaux() {
  Wire.beginTransmission(ADR_HUB);
  Wire.write(0);
  Wire.endTransmission();
}

// recherche du hub et des capteurs de niveau sur ses 8 sorties
void scannerHub() {
  Wire.beginTransmission(ADR_HUB);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("! HUB NON TROUVE -> verifier le cable entre le hub et A4/A5, 5V, GND"));
    return;
  }
  Serial.println(F("Hub I2C trouve (0x70). Recherche des capteurs :"));
  byte trouves = 0;
  for (byte c = 0; c < 8; c++) {
    choisirCanal(c);
    Wire.beginTransmission(ADR_BAS);
    bool ok = (Wire.endTransmission() == 0);
    if (ok) {
      trouves++;
      Serial.print(F("  sortie ")); Serial.print(c); Serial.print(F(" : capteur de niveau"));
      for (byte k = 0; k < 3; k++) if (CANAL[k] == c) { Serial.print(F("  = capteur ")); Serial.print(k + 1); }
      Serial.println();
    }
  }
  fermerCanaux();
  if (trouves == 0) Serial.println(F("  aucun capteur -> verifier les cables Grove sur les sorties 0, 1, 2"));
}

// =====================================================================
//  CAPTEURS
// =====================================================================
// lecture d'une puce du capteur de niveau (methode de Clement)
byte lireBloc(byte adr, byte* dest, byte n) {
  byte recus = Wire.requestFrom(adr, n);
  for (byte i = 0; i < recus && i < n; i++) dest[i] = Wire.read();
  while (Wire.available()) Wire.read();
  return recus;
}

// niveau du capteur k (0, 1 ou 2) en %, ou -1 si la lecture est mauvaise
int lireNiveau(byte k) {
  if (!choisirCanal(CANAL[k])) return -1;     // le hub ne repond pas
  byte bas8[8], haut12[12];
  if (lireBloc(ADR_BAS, bas8, 8) != 8) return -1;
  delay(10);
  if (lireBloc(ADR_HAUT, haut12, 12) != 12) return -1;
  byte nbFF = 0, n = 0;
  for (byte i = 0; i < 20; i++) {
    byte v = (i < 8) ? bas8[i] : haut12[i - 8];
    if (v == 255) nbFF++;
    if (v > SEUIL_EAU) n = i + 1;
  }
  if (nbFF >= 18) return -1;     // donnees parasitees
  return n * 5;
}

// humidite du sol en % (0 = sec comme l'air, 100 = dans l'eau)
int lireHumidite() {
  long somme = 0;
  for (byte i = 0; i < 10; i++) somme += analogRead(PIN_SOL);
  int val = somme / 10;
  long pct = (long)(SOL_AIR - val) * 100 / (SOL_AIR - SOL_EAU);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

// =====================================================================
//  POMPE
// =====================================================================
void afficherMessage(const char* txt) {
  strncpy(message, txt, 16); message[16] = '\0';
  finMessage = millis() + 2500;
}

void demarrerArrosage(const char* origine) {
  if (etat != ARRET) return;
  if (NIV_CUVE < 0)           { afficherMessage("Capteur cuve ?"); Serial.println(F("! Arrosage refuse : capteur de la cuve en erreur")); return; }
  if (NIV_CUVE < NIVEAU_MINI) { afficherMessage("Reserve vide !"); Serial.println(F("! Arrosage refuse : reserve trop basse")); return; }
  dureePompe = (unsigned long)(DOSE_ML * 60000.0 / DEBIT_ML_MIN);
  if (dureePompe > DUREE_MAX_MS) dureePompe = DUREE_MAX_MS;
  debutPompe = millis();
  etat = ARROSAGE;
  pompe.writeMicroseconds(POMPE_MARCHE_US);
  Serial.print(F(">>> ARROSAGE (")); Serial.print(origine); Serial.print(F(") : "));
  Serial.print(DOSE_ML); Serial.println(F(" mL"));
}

void demarrerManuel() {
  if (etat != ARRET) return;
  debutPompe = millis();
  dureePompe = DUREE_MAX_MS;
  etat = MANUEL;
  pompe.writeMicroseconds(POMPE_MARCHE_US);
  Serial.println(F(">>> POMPE MANUELLE"));
}

void arreterPompe(const char* raison) {
  if (etat == ARRET) return;
  pompe.writeMicroseconds(POMPE_STOP_US);
  long ml = (long)((millis() - debutPompe) * DEBIT_ML_MIN / 60000.0);
  volumeTotal += ml;
  if (etat == ARROSAGE) { finDernierArrosage = millis(); dejaArrose = true; }
  etat = ARRET;
  Serial.print(F(">>> POMPE ARRETEE : ")); Serial.print(raison);
  Serial.print(F("  (")); Serial.print(ml); Serial.print(F(" mL, total "));
  Serial.print(volumeTotal); Serial.println(F(" mL)"));
}

void basculerAuto() {
  modeAuto = !modeAuto;
  afficherMessage(modeAuto ? "Mode auto : ON" : "Mode auto : OFF");
  Serial.println(modeAuto ? F(">>> MODE AUTO : ON") : F(">>> MODE AUTO : OFF"));
}

// =====================================================================
//  ECRAN
// =====================================================================
void ligne(byte n, const char* txt) {       // ecrit une ligne complete (16 caracteres)
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", txt);
  lcd.setCursor(0, n);
  lcd.print(buf);
}

void texteNiveau(char* out, int v) {        // " 45" ou " --" (3 caracteres)
  if (v < 0) strcpy(out, " --");
  else snprintf(out, 4, "%3d", v);
}

void majEcran() {
  char l1[17], l2[17], a[4], b[4], c[4];
  texteNiveau(a, niveau[0]); texteNiveau(b, niveau[1]); texteNiveau(c, niveau[2]);
  snprintf(l1, sizeof(l1), "Eau %s %s %s%%", a, b, c);      // ex. "Eau  45  30  10%"

  if (millis() < finMessage)  snprintf(l2, sizeof(l2), "%s", message);
  else if (etat == ARROSAGE)  snprintf(l2, sizeof(l2), "Arrosage %lu/%lus",
                                       (millis() - debutPompe) / 1000, dureePompe / 1000);
  else if (etat == MANUEL)    snprintf(l2, sizeof(l2), "Pompe manuelle");
  else if (NIV_CUVE < 0)      snprintf(l2, sizeof(l2), "Capteur cuve ?");
  else if (NIV_CUVE < NIVEAU_BAS) snprintf(l2, sizeof(l2), "Reserve basse !");
  else snprintf(l2, sizeof(l2), "Sol%3d%% Auto:%s", humidite, modeAuto ? "ON" : "OFF");
  ligne(0, l1);
  ligne(1, l2);
}

// =====================================================================
void setup() {
  Serial.begin(9600);
  Wire.begin();
  Wire.setWireTimeout(3000, true);          // le bus ne peut plus bloquer le programme
  for (byte k = 0; k < 3; k++) pinMode(BOUTON[k], INPUT);
  pompe.attach(PIN_POMPE, 500, 2500);
  pompe.writeMicroseconds(POMPE_STOP_US);   // pompe arretee au demarrage

  lcd.begin(16, 2);
  ligne(0, "AquaAdapt");
  ligne(1, "Demarrage...");
  Serial.println(F("=== AquaAdapt (hub I2C) ==="));
  Serial.println(F("Bouton 1 = auto ON/OFF | Bouton 2 = arroser | Bouton 3 = pompe manuelle"));
  Serial.println(F("Moniteur : a = arroser, s = stop, m = mode auto, p = pompe continue, h = scan hub"));
  scannerHub();
  delay(1500);
  for (byte k = 0; k < 3; k++) niveau[k] = lireNiveau(k);
  fermerCanaux();
  humidite = lireHumidite();
  majEcran();
}

void loop() {
  // --- boutons ---
  for (byte k = 0; k < 3; k++) {
    bool e = digitalRead(BOUTON[k]);
    if (e == HIGH && etatPrec[k] == LOW) {               // appui
      if (k == 0) basculerAuto();
      if (k == 1) { if (etat == ARRET) demarrerArrosage("bouton"); else arreterPompe("bouton 2"); }
      if (k == 2) demarrerManuel();
      delay(30);
    }
    if (e == LOW && etatPrec[k] == HIGH) {               // relachement
      if (k == 2 && etat == MANUEL && !pompeContinue) arreterPompe("bouton 3 relache");
      delay(30);
    }
    etatPrec[k] = e;
  }

  // --- commandes du moniteur serie ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') demarrerArrosage("moniteur");
    if (c == 's') { pompeContinue = false; arreterPompe("commande s"); }
    if (c == 'm') basculerAuto();
    if (c == 'h') scannerHub();
    if (c == 'p') {
      pompeContinue = !pompeContinue;
      if (pompeContinue) demarrerManuel(); else arreterPompe("commande p");
    }
  }

  // --- fin d'arrosage / securite duree ---
  if (etat != ARRET && millis() - debutPompe >= dureePompe) {
    pompeContinue = false;
    arreterPompe(etat == ARROSAGE ? "dose distribuee" : "2 min maxi");
  }

  // --- mesures, securites et ecran, 2 fois par seconde ---
  if (millis() - derniereMesure < 500) return;
  derniereMesure = millis();

  for (byte k = 0; k < 3; k++) {
    int n = lireNiveau(k);
    if (n >= 0) { niveau[k] = n; erreursNiveau[k] = 0; }
    else if (++erreursNiveau[k] >= 3) niveau[k] = -1;   // 3 mauvaises lectures d'affilee
  }
  fermerCanaux();
  if (Wire.getWireTimeoutFlag()) Wire.clearWireTimeoutFlag();
  humidite = lireHumidite();

  if (etat == ARROSAGE) {                           // securites pendant l'arrosage
    if (NIV_CUVE < 0) arreterPompe("capteur de la cuve en erreur");
    else if (NIV_CUVE < NIVEAU_MINI) arreterPompe("reserve trop basse");
  }

  if (modeAuto && etat == ARRET && humidite < SOL_SEC_PCT && NIV_CUVE >= NIVEAU_MINI &&
      (!dejaArrose || millis() - finDernierArrosage >= PAUSE_AUTO_MS)) {
    demarrerArrosage("auto, sol sec");
  }

  majEcran();

  static byte compteur = 0;                          // une ligne d'etat par seconde
  if (++compteur >= 2) {
    compteur = 0;
    for (byte k = 0; k < 3; k++) {
      Serial.print(F("Niveau ")); Serial.print(k + 1); Serial.print(F(" : "));
      if (niveau[k] < 0) Serial.print(F("ERREUR")); else { Serial.print(niveau[k]); Serial.print('%'); }
      Serial.print(F(" | "));
    }
    Serial.print(F("Sol : ")); Serial.print(humidite); Serial.print('%');
    Serial.print(F(" | Pompe : "));
    Serial.print(etat == ARRET ? F("arretee") : etat == ARROSAGE ? F("ARROSAGE") : F("MANUELLE"));
    Serial.print(F(" | Auto : ")); Serial.println(modeAuto ? F("ON") : F("OFF"));
  }
}
