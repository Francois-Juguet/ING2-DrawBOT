#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ═══════════════════════════════════════════════════════════════
//  BROCHAGE  (d'après le schéma d'interfaçage Gyrobot)
// ═══════════════════════════════════════════════════════════════
#define EN_D        23
#define EN_G         4
#define IN_1_D      19
#define IN_2_D      18
#define IN_1_G      17
#define IN_2_G      16

#define ENC_D_CH_A  27
#define ENC_D_CH_B  14
#define ENC_G_CH_A  32
#define ENC_G_CH_B  33

// ═══════════════════════════════════════════════════════════════
//  CANAUX PWM  (ESP32 LEDC — 8 bits, 1 kHz)
// ═══════════════════════════════════════════════════════════════
#define CH_IN1_D  0
#define CH_IN2_D  1
#define CH_IN1_G  2
#define CH_IN2_G  3
#define PWM_FREQ  1000
#define PWM_BITS     8   // 0 … 255

// ═══════════════════════════════════════════════════════════════
//  GÉOMÉTRIE  — à calibrer avant la première utilisation
// ═══════════════════════════════════════════════════════════════

// Résolution encodeur :
//   Moteur N20 E1210GM-060100 → réducteur 60:1
//   Capteur Hall : 7 impulsions / tour moteur
//   On compte uniquement le flanc montant de CH_A
//   → 7 × 60 = 420 counts / tour de roue
#define COUNTS_PER_REV  420.0f

// Dimensions mécaniques
#define WHEEL_DIAM_MM    90.0f   // diamètre roue (mm) — donnée constructeur
#define WHEEL_BASE_MM   120.0f   // entraxe roues (mm) — MESURER sur le robot

// Conversion déduite (≈ 0.673 mm/count avec les valeurs ci-dessus)
#define MM_PER_COUNT    (PI * WHEEL_DIAM_MM / COUNTS_PER_REV)

// ═══════════════════════════════════════════════════════════════
//  GAINS PID  — à tuner (voir Teleplot)
// ═══════════════════════════════════════════════════════════════

// Boucle principale : contrôle de la DISTANCE parcourue
#define KP_DIST    3.0f
#define KI_DIST    0.05f
#define KD_DIST    0.3f
#define IMAX_DIST  200.0f

// Boucle de correction : maintien du CAP (zéro dérive gauche/droite)
#define KP_DIFF    2.0f
#define KI_DIFF    0.1f
#define KD_DIFF    0.0f
#define IMAX_DIFF  100.0f

// Boucle ROTATION sur place
#define KP_TURN    3.0f
#define KI_TURN    0.08f
#define KD_TURN    0.2f
#define IMAX_TURN  200.0f

// ═══════════════════════════════════════════════════════════════
//  CONTRAINTES MOTEURS
// ═══════════════════════════════════════════════════════════════
#define PWM_MIN          60   // seuil minimal pour vaincre la friction statique
#define PWM_MAX         200   // commande maximale (laisser de la marge pour la correction)
#define VITESSE_MANUEL  150   // PWM fixe pour les déplacements manuels (avancer/reculer)

// ═══════════════════════════════════════════════════════════════
//  CRITÈRES D'ARRÊT DES BOUCLES PID
// ═══════════════════════════════════════════════════════════════
#define DIST_TOL    5    // ±5 counts ≈ ±3 mm  (exigence ET1.2 : erreur < 1 cm)
#define TURN_TOL    4    // ±4 counts ≈ ±2°    (exigence ET1.3 : erreur < 5°)
#define SETTLE_N   20    // itérations consécutives dans la tolérance avant arrêt
#define LOOP_MS    10    // période de la boucle PID (ms)
#define TIMEOUT_MS 9000  // sécurité anti-blocage (ms)

// ═══════════════════════════════════════════════════════════════
//  DÉBOGAGE TELEPLOT
//  Connecter le port série (115200 baud) à Teleplot dans VS Code.
//  Mettre à 0 pour libérer le port série si nécessaire.
// ═══════════════════════════════════════════════════════════════
#define TELEPLOT 1
#if TELEPLOT
  #define PLOT(name, val)  Serial.printf(">" name ":%.3f\n", (float)(val))
#else
  #define PLOT(name, val)
#endif

// ═══════════════════════════════════════════════════════════════
//  ENCODEURS
// ═══════════════════════════════════════════════════════════════
volatile long enc_D = 0;   // positif quand le moteur droit avance
volatile long enc_G = 0;   // positif quand le moteur gauche avance
volatile bool stopRequested = false;  // arrêt d'urgence

// ⚠  VÉRIFICATION OBLIGATOIRE au premier démarrage :
//    Lancer /test_dist et observer le moniteur série.
//    Si enc_D ou enc_G DIMINUE quand le robot avance → inverser le signe
//    (+1 ↔ -1) dans l'ISR correspondante.

void IRAM_ATTR isr_enc_D() {
    enc_D += digitalRead(ENC_D_CH_B) ? -1 : 1;
}
void IRAM_ATTR isr_enc_G() {
    enc_G += digitalRead(ENC_G_CH_B) ? -1 : 1;
}

void resetEncoders() {
    noInterrupts();
    enc_D = 0;
    enc_G = 0;
    interrupts();
}

// ═══════════════════════════════════════════════════════════════
//  COMMANDE MOTEURS
//  Convention : pwm > 0 → avancer (sens stylo) ; pwm < 0 → reculer
// ═══════════════════════════════════════════════════════════════
void setMotorD(int pwm) {
    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
    if (pwm >= 0) { ledcWrite(CH_IN1_D, 0);    ledcWrite(CH_IN2_D, pwm); }
    else          { ledcWrite(CH_IN1_D, -pwm); ledcWrite(CH_IN2_D, 0);   }
}

void setMotorG(int pwm) {
    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
    if (pwm >= 0) { ledcWrite(CH_IN1_G, pwm);  ledcWrite(CH_IN2_G, 0);   }
    else          { ledcWrite(CH_IN1_G, 0);    ledcWrite(CH_IN2_G, -pwm); }
}

void stopMotors() {
    ledcWrite(CH_IN1_D, 0); ledcWrite(CH_IN2_D, 0);
    ledcWrite(CH_IN1_G, 0); ledcWrite(CH_IN2_G, 0);
}

// Zone morte : si |val| < seuil → 0 ; sinon clamp vers PWM_MIN au minimum
int applyDeadband(float val) {
    if (fabsf(val) < 1.5f) return 0;
    int out = (int)roundf(val);
    if (out > 0 && out <  PWM_MIN) out =  PWM_MIN;
    if (out < 0 && out > -PWM_MIN) out = -PWM_MIN;
    return constrain(out, -PWM_MAX, PWM_MAX);
}

// ═══════════════════════════════════════════════════════════════
//  CORRECTEUR PID GÉNÉRIQUE
// ═══════════════════════════════════════════════════════════════
struct PID {
    float integral;
    float prevError;

    PID() : integral(0.0f), prevError(0.0f) {}

    float compute(float error, float kp, float ki, float kd,
                  float dt, float imax) {
        integral += error * dt;
        integral  = constrain(integral, -imax, imax);
        float deriv  = (error - prevError) / dt;
        prevError = error;
        return kp * error + ki * integral + kd * deriv;
    }

    void reset() { integral = 0.0f; prevError = 0.0f; }
};

// ═══════════════════════════════════════════════════════════════
//  DÉPLACEMENT EN LIGNE DROITE
//
//  Architecture à double boucle :
//    - Boucle "distance"     : pilote la vitesse commune des deux roues
//    - Boucle "différentiel" : corrige la dérive (enc_D ≠ enc_G)
//
//  dist_mm > 0 → avance (sens stylo)
// ═══════════════════════════════════════════════════════════════
void moveDistance(float dist_mm) {
    const float target = dist_mm / MM_PER_COUNT;
    resetEncoders();

    PID pidDist, pidDiff;
    const float dt = LOOP_MS * 0.001f;
    int  settled   = 0;
    unsigned long t0 = millis();

    while (settled < SETTLE_N && (millis() - t0) < TIMEOUT_MS && !stopRequested) {

        // Lecture atomique des compteurs
        long d, g;
        noInterrupts(); d = enc_D; g = enc_G; interrupts();

        float avg     = (d + g) * 0.5f;   // position moyenne (en counts)
        float diff    = (float)(d - g);    // dérive : 0 = ligne droite

        float errDist = target - avg;      // erreur de position
        float errDiff = -diff;             // erreur de cap (on veut diff → 0)

        float speedOut = pidDist.compute(errDist, KP_DIST, KI_DIST, KD_DIST, dt, IMAX_DIST);
        float corrOut  = pidDiff.compute(errDiff, KP_DIFF, KI_DIFF, KD_DIFF, dt, IMAX_DIFF);

        // La correction s'ajoute d'un côté et se soustrait de l'autre
        setMotorD(applyDeadband(speedOut - corrOut));
        setMotorG(applyDeadband(speedOut + corrOut));

        // Téléplot
        PLOT("err_dist",  errDist);
        PLOT("avg_count", avg);
        PLOT("enc_D",     (float)d);
        PLOT("enc_G",     (float)g);
        PLOT("diff",      diff);
        PLOT("speed_out", speedOut);

        if (fabsf(errDist) < DIST_TOL) settled++;
        else                            settled = 0;

        delay(LOOP_MS);
    }
    stopMotors();
    delay(150);
}

// ═══════════════════════════════════════════════════════════════
//  ROTATION SUR PLACE  (pivot symétrique)
//
//  deg > 0 → DROITE (dans l'espace de dessin)
//  deg < 0 → GAUCHE (dans l'espace de dessin)
//
//  Le robot se déplaçant en sens inverse (stylo en tête),
//  droite en dessin = pivot physique gauche (D recule, G avance).
//
//  Convention encodeurs pour un virage à droite (dessin) :
//    enc_G augmente (G avance) ; enc_D diminue (D recule)
//    → "turned" = (enc_G − enc_D) / 2 > 0 pour un virage droite dessin
// ═══════════════════════════════════════════════════════════════
void turnAngle(float deg) {
    // Arc parcouru par chaque roue pour un pivot symétrique
    float arc    = fabsf(deg) * PI / 180.0f * (WHEEL_BASE_MM * 0.5f);
    float target = arc / MM_PER_COUNT;
    resetEncoders();

    PID pidTurn;
    const float dt   = LOOP_MS * 0.001f;
    const float sign = (deg > 0) ? 1.0f : -1.0f;
    int  settled     = 0;
    unsigned long t0 = millis();

    while (settled < SETTLE_N && (millis() - t0) < TIMEOUT_MS && !stopRequested) {

        long d, g;
        noInterrupts(); d = enc_D; g = enc_G; interrupts();

        float turned  = (g - d) * 0.5f;               // angle tourné (counts)
        float errTurn = sign * target - turned;         // erreur restante

        float out = pidTurn.compute(errTurn, KP_TURN, KI_TURN, KD_TURN, dt, IMAX_TURN);

        // out > 0 → tourne à droite (dessin) : G avance, D recule
        setMotorG( applyDeadband( out));
        setMotorD( applyDeadband(-out));

        PLOT("err_turn", errTurn);
        PLOT("turned",   turned);
        PLOT("turn_out", out);

        if (fabsf(errTurn) < TURN_TOL) settled++;
        else                            settled = 0;

        delay(LOOP_MS);
    }
    stopMotors();
    delay(150);
}

// ═══════════════════════════════════════════════════════════════
//  SÉQUENCE n°1 — L'ESCALIER
//
//  En espace de dessin (référentiel stylo) :
//    1. Avancer 20 cm
//    2. Tourner 90° à gauche
//    3. Avancer 10 cm
//    4. Tourner 90° à droite
//    5. Avancer 40 cm
// ═══════════════════════════════════════════════════════════════
void escalier() {
    moveDistance(200.0f);   // segment 1 : 20 cm
    turnAngle(-90.0f);      // virage 1  : 90° gauche
    moveDistance(100.0f);   // segment 2 : 10 cm
    turnAngle( 90.0f);      // virage 2  : 90° droite
    moveDistance(400.0f);   // segment 3 : 40 cm
}

// ═══════════════════════════════════════════════════════════════
//  SERVEUR HTTP
// ═══════════════════════════════════════════════════════════════
const char* ssid     = "Livebox-16E0";
const char* password = "QvmMGZ7QcNgGdA3Ff3";
WebServer server(80);

void sendOK() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "text/plain", "OK");
}

// ── Commandes asservies ─────────────────────────────────────────
void handleStairs() {
    sendOK();
    escalier();
}

// ── Calibrage (un mouvement unitaire, résultat mesurable à la règle) ──
void handleTestDist()   { sendOK(); moveDistance(200.0f); }
void handleTestGauche() { sendOK(); turnAngle(-90.0f); }
void handleTestDroite() { sendOK(); turnAngle( 90.0f); }

// ── Mode manuel continu (sans asservissement, arrêt via /stop) ──
void handleAvancer()  {
    setMotorD(VITESSE_MANUEL); setMotorG(VITESSE_MANUEL);
    sendOK();
}
void handleReculer()  {
    setMotorD(-VITESSE_MANUEL); setMotorG(-VITESSE_MANUEL);
    sendOK();
}
void handleStop() {
    stopRequested = true;   // coupe les boucles PID immédiatement
    stopMotors();
    sendOK();
    stopRequested = false;  // prêt pour la prochaine commande
}
void handleArreter() { stopMotors(); sendOK(); }

void handlePirouette() {
    sendOK();
    turnAngle(360.0f);
}

// Stub cercle (à implémenter — séquence n°2)
void handleCircle() { sendOK(); }

// ═══════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════
void setup() {
    Serial.begin(115200);

    // ── Encodeurs ──
    pinMode(ENC_D_CH_A, INPUT_PULLUP);
    pinMode(ENC_D_CH_B, INPUT_PULLUP);
    pinMode(ENC_G_CH_A, INPUT_PULLUP);
    pinMode(ENC_G_CH_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_D_CH_A), isr_enc_D, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_G_CH_A), isr_enc_G, RISING);

    // ── Drivers moteurs ──
    pinMode(EN_D, OUTPUT); digitalWrite(EN_D, HIGH);
    pinMode(EN_G, OUTPUT); digitalWrite(EN_G, HIGH);

    ledcSetup(CH_IN1_D, PWM_FREQ, PWM_BITS);
    ledcSetup(CH_IN2_D, PWM_FREQ, PWM_BITS);
    ledcSetup(CH_IN1_G, PWM_FREQ, PWM_BITS);
    ledcSetup(CH_IN2_G, PWM_FREQ, PWM_BITS);
    ledcAttachPin(IN_1_D, CH_IN1_D);
    ledcAttachPin(IN_2_D, CH_IN2_D);
    ledcAttachPin(IN_1_G, CH_IN1_G);
    ledcAttachPin(IN_2_G, CH_IN2_G);

    // ── WiFi ──
    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) { delay(500); }
    Serial.println(WiFi.localIP());

    // ── Routes HTTP ──
    server.on("/avancer",     handleAvancer);
    server.on("/reculer",     handleReculer);
    server.on("/arreter",     handleArreter);
    server.on("/stop",        handleStop);
    server.on("/pirouette",   handlePirouette);
    server.on("/stairs",      handleStairs);
    server.on("/circle",      handleCircle);
    server.on("/test_dist",   handleTestDist);
    server.on("/test_gauche", handleTestGauche);
    server.on("/test_droite", handleTestDroite);
    server.begin();

}

// ═══════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════
void loop() {
    server.handleClient();
}
