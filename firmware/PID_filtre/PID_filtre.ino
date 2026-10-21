// Librairies
#include <SparkFun_TB6612.h>

// Définition des pins
#define AI1 10
#define AI2 13
#define STBY 9
#define BI1 8
#define BI2 7
#define PWMA 11
#define PWMB 6
#define encodeur_1A 2
#define encodeur_1B 4
#define encodeur_2A 3
#define encodeur_2B 5

// Liste des consignes
struct Mouvements {
  int orientation;
  int nbCases;
};
const int nombre_mouvements = 7; 
Mouvements liste_consignes[nombre_mouvements] {
  {0,2},
  {-90, 1},
  {-90, 1},
  {90, 2},
  {90, 8},
  {90, 3},
  {-90, 1}
  // {-90, 4},
  // {-90, 2},
  // {90, 2}
};

// VARIABLES
// Debug mode
bool debug = true;

// Définition des objets de classe
Motor moteur1 = Motor(AI1, AI2, PWMA, -1, STBY);
Motor moteur2 = Motor(BI1, BI2, PWMB, 1, STBY);

// Roues & véhicule
float dia_roue = 70; // diamètre de roue en mm
float empattement = 155; // distance entre les roues en mm
float Z = 0.7; // un coefficient de multiplication de la vitesse
// Encodeurs
volatile long compte_encodeur1 = 0;
volatile long compte_encodeur2 = 0;
bool sens_rotation1 = true;
bool sens_rotation2 = false;
float n_clic = 103;
// État
float x0 = 0; // pour le calcul de la vitesse
float a0 = 0; // pour le calcul de la vitesse angulaire

// Labyrinthe
float d_case = 300; // distance d'une cellule

// PID
// gains linéaires
const float kp_l = 3; // gain proportionnel linéaire
const float kd_l = 0.5; // gain dérivé linéaire
const float ki_l = 0; // gain intégral linéaire
// gains angulaires
const float kp_a = 5; // gain proportionnel angulaire
const float kd_a = 0; // gain dérivé angulaire
const float ki_a = 3; // gain intégral angulaire
// gains correctionnels
const float kp_c = 1.5; //gain proportionnel de correction
const float kd_c = 0; //gain dérivé de correction
const float ki_c = 1; //gain intégral de correction
// erreur
float ed0_l = 0; // pour le calcul de l'erreur dérivée
float ed0_a = 0; // pour le calcul de l'erreur dérivée
float ei_l = 0; // pour le calcul de l'erreur intégrale
float ei_a = 0; // pour le calcul de l'erreur intégrale
// consigne
float cons_p = 0; // consigne en position en m
float cons_a = 0; // consigne angulaire en deg
// tolerance
float tol_p = 5; //mm
float tol_a = 1; //deg
float tol_v = 50; //mm/s
float tol_w = 40; //deg/s

// Horloge
float periode_ctrl = 0.020; // période de calcul (s)
unsigned long temps_actuel = 0;
unsigned long dernier_temps = 0;

// Orchestration du mouvement
enum MOVES {ATTENTE, GO, AVANCE, TOURNE, CELEBRE, TEST};
MOVES dance_moves = GO;
int compte = 0;

// FILTRE
struct Butterworth {
  float b0, b1, b2, a1, a2;
  float x1, x2, y1, y2;
};
Butterworth filtre_l; // filtre de la dérivée linéaire
Butterworth filtre_a; // filtre de la dérivée angulaire
float fc_filtre = 5; // fréquence de coupure (Hz), doit rester sous la moitié de la fréquence de contrôle

// FONCTIONS 
// Compte encodeurs
void encodeur1_ISR() {
  if (digitalRead(encodeur_1B) == sens_rotation1) {
    compte_encodeur1++;
  } else {
    compte_encodeur1--;
  }
}
void encodeur2_ISR() {
  if (digitalRead(encodeur_2B) == sens_rotation2) {
    compte_encodeur2++;
  } else {
    compte_encodeur2--;
  }
}
// Filtre Butterworth passe-bas d'ordre 2
void init_butterworth(Butterworth &f, float fc, float fs) {
  float K = tan(PI * fc / fs);
  float norm = 1.0 / (1.0 + sqrt(2.0) * K + K * K);
  f.b0 = K * K * norm;
  f.b1 = 2.0 * f.b0;
  f.b2 = f.b0;
  f.a1 = 2.0 * (K * K - 1.0) * norm;
  f.a2 = (1.0 - sqrt(2.0) * K + K * K) * norm;
  f.x1 = f.x2 = f.y1 = f.y2 = 0;
}
void reset_filtre(Butterworth &f, float valeur) {
  f.x1 = f.x2 = f.y1 = f.y2 = valeur;
}
float filtrer(Butterworth &f, float x) {
  float y = f.b0 * x + f.b1 * f.x1 + f.b2 * f.x2 - f.a1 * f.y1 - f.a2 * f.y2;
  f.x2 = f.x1;
  f.x1 = x;
  f.y2 = f.y1;
  f.y1 = y;
  return y;
}
// Odométrie
float position() {
  float distance_mesure = (compte_encodeur1 + compte_encodeur2)*PI*dia_roue/(2*n_clic);
  return distance_mesure;
}
float orientation() {
  float orientation_mesure = (compte_encodeur1 - compte_encodeur2)*180*dia_roue/(empattement*n_clic);
  return orientation_mesure;
}
float vitesse(float x, float dt) {
  float v = (x-x0)/dt;
  x0 = x;
  return v;
}
float vitesse_angulaire(float a, float dt) {
  float w = (a-a0)/dt;
  a0 = a;
  return w;
}
void reset_odo() {
  moteur1.brake();
  moteur2.brake();
  delay(1000);
  switch (dance_moves) {
    case GO: {
      cons_a = liste_consignes[compte].orientation;
      ed0_a = cons_a;
      reset_filtre(filtre_a, cons_a);
      reset_filtre(filtre_l, 0);
      dance_moves = TOURNE;
      break;
    }
    case AVANCE: {
      compte += 1;
      if (compte >= nombre_mouvements) {
        dance_moves = CELEBRE;
      } 
      else {
        cons_a = liste_consignes[compte].orientation;
        ed0_l = 0;
        ed0_a = cons_a;
        reset_filtre(filtre_l, 0);
        reset_filtre(filtre_a, cons_a);
        dance_moves = TOURNE;
      }
      break;
    }
    case TOURNE: {
      cons_p = liste_consignes[compte].nbCases * d_case;
      ed0_l = cons_p;
      ed0_a = 0;
      reset_filtre(filtre_l, cons_p);
      reset_filtre(filtre_a, 0);
      dance_moves = AVANCE;
      break;
    }
  }
  compte_encodeur1 = 0;
  compte_encodeur2 = 0;
  x0 = 0;
  a0 = 0;
  ei_a = 0;
  ei_l = 0;
  dernier_temps = millis();
}
// Contrôleur PID
int PID_lineaire(float erreur, float kp, float kd, float ki, float dt) {
  float cmd = erreur*kp + kd*erreur_derivee(erreur, ed0_l, filtre_l, dt) + ki*erreur_integrale(erreur, ei_l, dt);
  cmd = Z*constrain(cmd, -200, 200);
  return (int) cmd;
}
int PID_angulaire(float erreur, float kp, float kd, float ki, float dt) {
  float cmd = erreur*kp + kd*erreur_derivee(erreur, ed0_a, filtre_a, dt) + ki*erreur_integrale(erreur, ei_a, dt);
  cmd = Z*constrain(cmd, -255, 255);
  return (int) cmd;
}
float erreur_derivee(float erreur1, float &erreur0, Butterworth &f, float dt) {
  float e = filtrer(f, erreur1); // l'erreur est filtrée seulement pour la dérivée
  float ed = (e-erreur0)/dt;
  erreur0 = e;
  if (debug) {
    Serial.print(" E_d : ");
    Serial.print(ed);
  }
  return ed;
}
float erreur_integrale(float erreur, float &ei, float dt) {
  ei += erreur*dt;
  if (debug) {
    Serial.print(" E_i : ");
    Serial.print(ei);
  }
  return ei;
}
// Set-up et loop
void setup() {
  pinMode(encodeur_1A,  INPUT_PULLUP);
  pinMode(encodeur_1B,  INPUT_PULLUP);
  pinMode(encodeur_2A,  INPUT_PULLUP);
  pinMode(encodeur_2B,  INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encodeur_1A), encodeur1_ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(encodeur_2A), encodeur2_ISR, RISING);

  init_butterworth(filtre_l, fc_filtre, 1.0/periode_ctrl);
  init_butterworth(filtre_a, fc_filtre, 1.0/periode_ctrl);

  Serial.begin(115200);
}
void loop() {
  temps_actuel = millis();
  float dt = (temps_actuel-dernier_temps)/1000.0;

  if (dt > periode_ctrl) {
    dernier_temps = temps_actuel;
    switch (dance_moves) {
      case ATTENTE: {

        break;
      }
      case TEST: {
        Serial.print("Position : ");
        Serial.print(position());
        Serial.print(" Orientation : ");
        Serial.println(orientation()); 
        break;
      }
      case GO: {
        reset_odo();
        break;
      }
      case AVANCE: {
        float x = position();
        float v = vitesse(x, dt);
        float erreur = cons_p - x;
        float theta = orientation();
        
        if (abs(erreur) > tol_p || abs(v) > tol_v) {
          int cmd = PID_lineaire(erreur, kp_l, kd_l, ki_l, dt);
          int cmd_c = constrain(PID_angulaire(-theta, kp_c, kd_c, ki_c, dt), -55,55);
          moteur1.drive(cmd+cmd_c);
          moteur2.drive(cmd-cmd_c);
          if (debug) {
            Serial.print("Erreur : ");
            Serial.print(erreur);
            Serial.print(" Commande : ");
            Serial.print(cmd);
            Serial.print(" Commande correction : ");
            Serial.println(cmd_c);
          }
        } 
        else {
          reset_odo();
        }
        break;
      }
      case TOURNE: {
          float theta = orientation();
          float erreur = cons_a - theta;
          float w = vitesse_angulaire(theta, dt);
          if (abs(erreur) > tol_a || abs(w) > tol_w) {
            int cmd = PID_angulaire(erreur, kp_a, kd_a, ki_a, dt);
            moteur1.drive(cmd);
            moteur2.drive(-cmd);
          } 
          else {
            reset_odo();
          }
        break;
      }
      case CELEBRE: {
        Serial.println("yippe");
        dance_moves = ATTENTE;
        break;
      }
    }
  }
  if (debug) {
    Serial.print(" Position : ");
    Serial.print(position());
    Serial.print(" Orientation : ");
    Serial.println(orientation());
  }
}
