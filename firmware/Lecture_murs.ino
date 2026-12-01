// Librairies
#include <Wire.h>
#include <VL53L0X.h>

// Objets capteurs
VL53L0X capteur_g;
VL53L0X capteur_a;
VL53L0X capteur_d;

// Lecture moyennée et plafonnée d'un capteur
float lire_distance(VL53L0X &capteur) {
  float somme = 0;
  for (int i = 0; i < nb_lectures; i++) {
    float d = capteur.readRangeSingleMillimeters();
    if (capteur.timeoutOccurred() || d > plafond) {
      d = plafond;   // pas de mur détecté ou erreur
    }
    somme += d;
  }
  return somme / nb_lectures;
}

// Lecture des 3 murs
EtatMurs lire_murs() {
  EtatMurs m;
  m.dg = lire_distance(capteur_g);
  m.da = lire_distance(capteur_a);
  m.dd = lire_distance(capteur_d);
  m.g = (m.dg < seuil_lat);
  m.a = (m.da < seuil_av);
  m.d = (m.dd < seuil_lat);
  if (debug) {
    Serial.print("Murs G/A/D : ");
    Serial.print(m.g); Serial.print(m.a); Serial.print(m.d);
    Serial.print("  Dist : ");
    Serial.print(m.dg); Serial.print(" ");
    Serial.print(m.da); Serial.print(" ");
    Serial.println(m.dd);
  }
  return m;
}

// Initialisation d'un capteur : réveil puis nouvelle adresse
void init_capteur(VL53L0X &capteur, int xshut, byte adresse) {
  pinMode(xshut, INPUT);   // relâche XSHUT (pull-up de la carte)
  delay(10);
  capteur.setTimeout(100);
  if (!capteur.init()) {
    Serial.print("Erreur ToF sur XSHUT ");
    Serial.println(xshut);
  }
  capteur.setAddress(adresse);
}

// Initialisation des 3 capteurs, à appeler dans setup()
void init_capteurs() {
  pinMode(XSHUT_G, OUTPUT); digitalWrite(XSHUT_G, LOW);
  pinMode(XSHUT_A, OUTPUT); digitalWrite(XSHUT_A, LOW);
  pinMode(XSHUT_D, OUTPUT); digitalWrite(XSHUT_D, LOW);
  delay(10);
  Wire.begin();
  init_capteur(capteur_g, XSHUT_G, adr_g);
  init_capteur(capteur_a, XSHUT_A, adr_a);
  init_capteur(capteur_d, XSHUT_D, adr_d);
}