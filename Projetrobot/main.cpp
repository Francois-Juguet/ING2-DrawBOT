#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

#define EN_D   23
#define EN_G    4
#define IN_1_D 19
#define IN_2_D 18
#define IN_1_G 17
#define IN_2_G 16

#define CH_IN1_D 0
#define CH_IN2_D 1
#define CH_IN1_G 2
#define CH_IN2_G 3

#define VITESSE 150

const char* ssid     = "Livebox-16E0";
const char* password = "QvmMGZ7QcNgGdA3Ff3";
WebServer server(80);

// ── Mouvements ──────────────────────────────────────────────

void avancer() {
  // Stylo à l'avant : le robot recule physiquement, stylo en tête
  ledcWrite(CH_IN1_D, 0);       ledcWrite(CH_IN2_D, VITESSE);
  ledcWrite(CH_IN1_G, VITESSE); ledcWrite(CH_IN2_G, 0);
}

void reculer() {
  ledcWrite(CH_IN1_D, VITESSE); ledcWrite(CH_IN2_D, 0);
  ledcWrite(CH_IN1_G, 0);       ledcWrite(CH_IN2_G, VITESSE);
}

void arreter() {
  ledcWrite(CH_IN1_D, 0); ledcWrite(CH_IN2_D, 0);
  ledcWrite(CH_IN1_G, 0); ledcWrite(CH_IN2_G, 0);
}

void pirouette() {
  // Roue droite recule + roue gauche avance = rotation sur place indéfinie
  ledcWrite(CH_IN1_D, 0);       ledcWrite(CH_IN2_D, VITESSE);
  ledcWrite(CH_IN1_G, 0);       ledcWrite(CH_IN2_G, VITESSE);
}

void tournerGauche() {
  // Roue droite avance + roue gauche recule = pivot gauche
  ledcWrite(CH_IN1_D, VITESSE); ledcWrite(CH_IN2_D, 0);
  ledcWrite(CH_IN1_G, VITESSE); ledcWrite(CH_IN2_G, 0);
}

void tournerDroite() {
  // Roue droite recule + roue gauche avance = pivot droite (= pirouette)
  ledcWrite(CH_IN1_D, 0);       ledcWrite(CH_IN2_D, VITESSE);
  ledcWrite(CH_IN1_G, 0);       ledcWrite(CH_IN2_G, VITESSE);
}

// ── Séquence Escalier ────────────────────────────────────────
#define T_20CM       580   // calibré
#define T_10CM       290   // T_20CM / 2
#define T_40CM      1160   // T_20CM × 2

#define NB_ACCOUPS     5   // nombre d'accoups pour 90°
#define DUREE_ACCOUP  50   // durée de chaque accoup en ms
#define PAUSE_ACCOUP  30   // pause entre accoups

// Distance stylo → axle des roues convertie en durée
// Mesure cette distance sur le robot (en mm) et calcule :
// T_OFFSET = (distance_mm / 690) * 580   (690mm = 580ms d'après calibrage)
// Exemple : stylo à 40mm derrière → T_OFFSET = (40/690)*580 ≈ 34ms
#define T_OFFSET  126  // calibré : stylo à 150mm de l'axle → (150/690)*580

void tourner90Gauche() {
  for (int i = 0; i < NB_ACCOUPS; i++) {
    tournerGauche(); delay(DUREE_ACCOUP);
    arreter();       delay(PAUSE_ACCOUP);
  }
}

void tourner90Droite() {
  for (int i = 0; i < NB_ACCOUPS; i++) {
    tournerDroite(); delay(DUREE_ACCOUP);
    arreter();       delay(PAUSE_ACCOUP);
  }
}

void escalier() {
  // Les virages sont inversés car le sens de déplacement est inversé
  avancer();        delay(T_20CM); arreter(); delay(150);
  tourner90Droite();                           delay(150);
  avancer();        delay(T_10CM); arreter(); delay(150);
  tourner90Gauche();                           delay(150);
  avancer();        delay(T_40CM); arreter();
}

// ── Calibrage ────────────────────────────────────────────────
// Chaque bouton lance UN seul mouvement puis s'arrête.
// Mesure le résultat à la règle/rapporteur et rapporte-moi les valeurs.

void handleTestDist() {
  server.send(200, "text/plain", "OK");
  avancer(); delay(T_20CM); arreter();
}

void handleTestGauche() {
  server.send(200, "text/plain", "OK");
  tourner90Gauche();
}

void handleTestDroite() {
  server.send(200, "text/plain", "OK");
  tourner90Droite();
}

// ── Handlers HTTP (chaque route doit renvoyer une réponse) ──

void handleAvancer()   { avancer();   server.send(200, "text/plain", "OK"); }
void handleReculer()   { reculer();   server.send(200, "text/plain", "OK"); }
void handleArreter()   { arreter();   server.send(200, "text/plain", "OK"); }
void handleStop()      { arreter();   server.send(200, "text/plain", "OK"); }
void handlePirouette() { pirouette(); server.send(200, "text/plain", "OK"); }
void handleStairs() {
  server.send(200, "text/plain", "OK"); // répondre avant de lancer (évite timeout navigateur)
  escalier();
}

// ── Setup ────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) { delay(500); }
  Serial.println(WiFi.localIP());

  server.on("/avancer",   handleAvancer);
  server.on("/reculer",   handleReculer);
  server.on("/arreter",   handleArreter);
  server.on("/stop",      handleStop);
  server.on("/pirouette", handlePirouette);
  server.on("/stairs",    handleStairs);
  server.on("/test_dist",   handleTestDist);
  server.on("/test_gauche", handleTestGauche);
  server.on("/test_droite", handleTestDroite);
  server.begin();

  pinMode(EN_D, OUTPUT); pinMode(EN_G, OUTPUT);
  digitalWrite(EN_D, HIGH); digitalWrite(EN_G, HIGH);

  ledcSetup(CH_IN1_D, 1000, 8); ledcSetup(CH_IN2_D, 1000, 8);
  ledcSetup(CH_IN1_G, 1000, 8); ledcSetup(CH_IN2_G, 1000, 8);
  ledcAttachPin(IN_1_D, CH_IN1_D); ledcAttachPin(IN_2_D, CH_IN2_D);
  ledcAttachPin(IN_1_G, CH_IN1_G); ledcAttachPin(IN_2_G, CH_IN2_G);
}

void loop() {
  server.handleClient();
}