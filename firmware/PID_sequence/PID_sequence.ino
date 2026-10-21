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

// Orchestration du mouvement
enum MOVES {ATTENTE, GO, AVANCE, TOURNE, CELEBRE, TEST};
MOVES dance_moves = GO;
int compte = 0;

// Liste des consignes
struct Mouvements {
  int orientation;
  int nbCases;
};
const int nombre_mouvements = 1; 
Mouvements liste_consignes[nombre_mouvements] {
  {0,7}
  // {-90, 1},
  // {90, 2},
  // {90, 1},
  // {-90, 3}
  // {90, 3},
  // {-90, 1}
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
float empattement = 172; // distance entre les roues en mm
float Z = 0.5; // un coefficient de multiplication de la vitesse
int cmd_min = 0; // commande minimale pour faire avancer le robot 30 ok
// Encodeurs
volatile long compte_encodeur1 = 0;
volatile long compte_encodeur2 = 0;
bool sens_rotation1 = true;
bool sens_rotation2 = false;
float n_clic1 = 106.4;
float n_clic2 = 102.0;
// État
float x0 = 0; // pour le calcul de la vitesse
float a0 = 0; // pour le calcul de la vitesse angulaire

// Labyrinthe
float d_case = 300; // distance d'une cellule

// PID
// gains linéaires
const float kp_l = 10; // gain proportionnel linéaire 3 ok
const float kd_l = 0.5; // gain dérivé linéaire 0.5 ok
const float ki_l = 1; // gain intégral linéaire
// gains angulaires
const float kp_a = 5; // gain proportionnel angulaire 5 pas pire
const float kd_a = 0; // gain dérivé angulaire 0.3 ok
const float ki_a = 4; // gain intégral angulaire 4 ok
// gains correctionnels
const float kp_c = 10; //gain proportionnel de correction
const float kd_c = 0; //gain dérivé de correction
const float ki_c = 1; //gain intégral de correction
// erreur
float ed0_l = 0; // pour le calcul de l'erreur dérivée
float ed0_a = 0; // pour le calcul de l'erreur dérivée
float ei_l = 0; // pour le calcul de l'erreur intégrale
float ei_max_l = 40/(Z*ki_l); //borner la commande intégrale
float zone_l = 30; //zone de calcul pour l'erreur intégrale
float ei_a = 0; // pour le calcul de l'erreur intégrale
float ei_max_a = 40/(Z*ki_a); //borner la commande intégrale
float zone_a = 10; //zone de calcul pour l'erreur intégrale

// consigne
float cons_p = 0; // consigne en position en m
float cons_a = 0; // consigne angulaire en deg
// tolerance
float tol_p = 5; //mm
float tol_a = 1; //deg
float tol_v = 60; //mm/s
float tol_w = 40; //deg/s

// Horloge
float periode_ctrl = 0.020; // période de calcul (s)
unsigned long temps_actuel = 0;
unsigned long dernier_temps = 0;


// FILTRE
struct Butterworth {
  float b0, b1, b2, a1, a2;
  float x1, x2, y1, y2;
};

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
// Odométrie
float position() {
  float tours1 = compte_encodeur1 / n_clic1;
  float tours2 = compte_encodeur2 / n_clic2;
  return 0.5 * PI * dia_roue * (tours1 + tours2);
}
float orientation() {
  float tours1 = compte_encodeur1 / n_clic1;
  float tours2 = compte_encodeur2 / n_clic2;
  return (tours1 - tours2) * 180 * dia_roue / empattement;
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
        dance_moves = TOURNE;
      }
      break;
    }
    case TOURNE: {
      cons_p = liste_consignes[compte].nbCases * d_case;
      ed0_l= cons_p;
      ed0_a = 0;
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
  float cmd = erreur*kp + kd*erreur_derivee(erreur, ed0_l, dt) + ki*erreur_integrale(erreur, ei_l, dt, zone_l, ei_max_l);
  cmd = Z*constrain(cmd, -200, 200);
  return (int) cmd;
}
int PID_angulaire(float erreur, float kp, float kd, float ki, float dt) {
  float cmd = erreur*kp + kd*erreur_derivee(erreur, ed0_a, dt) + ki*erreur_integrale(erreur, ei_a, dt, zone_a, ei_max_a);
  cmd = Z*constrain(cmd, -255, 255);
  return (int) cmd;
}
float erreur_derivee(float erreur1, float &erreur0, float dt) {
  float ed = (erreur1-erreur0)/dt;
  erreur0 = erreur1;
  // if (debug) {
  //   Serial.print(" E_d : ");
  //   Serial.print(ed);
  // }
  return ed;
}
// float erreur_integrale(float erreur, float &ei, float dt) {
//   ei += erreur*dt;
//   if (debug) {
//     Serial.print(" E_i : ");
//     Serial.print(ei);
//   }
//   return ei;
// }
float erreur_integrale(float erreur, float &ei, float dt, float &zone, float &ei_max) {
  if (abs(erreur) < zone) {
    ei += erreur*dt;
    ei = constrain(ei, -ei_max, ei_max);
  } else {
    ei = 0;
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
        Serial.print(orientation()); 
        Serial.print(" Encodeur 1 : ");
        Serial.print(compte_encodeur1);
        Serial.print(" Encodeur 2 : ");
        Serial.println(compte_encodeur2); 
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
          // if (abs(erreur) > tol_p) {
          //     if (cmd > 0 && cmd < cmd_min) {
          //       cmd = cmd_min;
          //     } else if (cmd < 0 && cmd > -cmd_min) {
          //       cmd = -cmd_min;
          //     }
          //   }
          int cmd_c = constrain(PID_angulaire(-theta, kp_c, kd_c, ki_c, dt), -55,55);
          moteur1.drive(cmd+cmd_c);
          moteur2.drive(cmd-cmd_c);
          // if (debug) {
          //   Serial.print("Erreur : ");
          //   Serial.print(erreur);
          //   Serial.print(" Commande : ");
          //   Serial.print(cmd);
          //   Serial.print(" Commande correction : ");
          //   Serial.println(cmd_c);
          // }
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
            // if (abs(erreur) > tol_a) {
            //   if (cmd > 0 && cmd < cmd_min) {
            //     cmd = cmd_min;
            //   } else if (cmd < 0 && cmd > -cmd_min) {
            //     cmd = -cmd_min;
            //   }
            // }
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