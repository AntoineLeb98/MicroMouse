/*
 * floodfill.h — Module « boîte noire » de résolution de labyrinthe (flood fill)
 *
 * Transparence IA : le contenu a été généré presque entièrement par l'IA,
 * à partir d'une simple consigne de l'enseignant.
 *
 * ------------------------------------------------------------------
 * UTILISATION
 *   1. Placer ce fichier dans le même dossier que le fichier .ino
 *   2. En haut du .ino :          #include "floodfill.h"
 *   3. Dans setup() :             ff_init(0, 0, FF_NORD, 2, 2);
 *                                 (départ x, départ y, direction de départ, but x, but y)
 *   4. À chaque cellule, robot arrêté au centre :
 *        Commande c = ff_prochaine_commande(mur_g, mur_a, mur_d);
 *        if (c.fini)        -> le robot est arrivé
 *        else if (c.erreur) -> aucun chemin possible vers le but
 *        else               -> tourner de c.orientation degrés,
 *                              puis avancer de c.nbCases cases
 *
 * HYPOTHÈSES
 *   - Le robot exécute TOUJOURS la commande reçue avant le prochain appel.
 *     Le module met à jour sa position interne en supposant que c'est fait.
 *   - Repère : x vers l'Est, y vers le Nord, (0, 0) = coin sud-ouest.
 *   - Si le robot tourne du mauvais côté, changer FF_ANGLE_DROITE pour -90.
 *
 * OPTIONS (à définir AVANT le #include, sinon valeurs par défaut)
 *   #define FF_N 5              taille du labyrinthe (FF_N x FF_N cellules, max 16)
 *   #define FF_ANGLE_DROITE 90  angle à envoyer pour un virage à droite
 * ------------------------------------------------------------------
 */

#ifndef FLOODFILL_H
#define FLOODFILL_H

#include <Arduino.h>

#ifndef FF_N
#define FF_N 5
#endif

#ifndef FF_ANGLE_DROITE
#define FF_ANGLE_DROITE 90
#endif
#define FF_ANGLE_GAUCHE (-(FF_ANGLE_DROITE))

enum { FF_NORD = 0, FF_EST = 1, FF_SUD = 2, FF_OUEST = 3 };

struct Commande {
  int orientation;   // virage relatif en degrés : 0, ±90 ou 180
  int nbCases;       // nombre de cases à avancer après le virage
  bool fini;         // true = cellule but atteinte
  bool erreur;       // true = aucun chemin possible vers le but
};

// ================= ÉTAT INTERNE (ne pas modifier) =================
static byte ff_murs[FF_N][FF_N];      // bits : 1=N, 2=E, 4=S, 8=O
static byte ff_dist[FF_N][FF_N];      // distance au but (255 = inaccessible)
static byte ff_file[FF_N * FF_N];     // file pour le parcours en largeur
static int ff_cx, ff_cy, ff_dir;      // position et direction du robot
static int ff_bx, ff_by;              // cellule but
static const int ff_dx[4] = {0, 1, 0, -1};
static const int ff_dy[4] = {1, 0, -1, 0};

static bool ff_dans_grille(int x, int y) {
  return x >= 0 && x < FF_N && y >= 0 && y < FF_N;
}

static bool ff_mur(int x, int y, int d) {
  return ff_murs[x][y] & (1 << d);
}

// Ajoute un mur à la cellule (x, y) ET le mur opposé dans la voisine
static void ff_ajouter_mur(int x, int y, int d) {
  ff_murs[x][y] |= (1 << d);
  int vx = x + ff_dx[d];
  int vy = y + ff_dy[d];
  if (ff_dans_grille(vx, vy)) {
    ff_murs[vx][vy] |= (1 << ((d + 2) % 4));
  }
}

// Calcule la distance de chaque cellule au but, selon les murs connus.
// Les murs inconnus sont supposés absents (exploration optimiste).
static void ff_flood_fill() {
  for (int x = 0; x < FF_N; x++) {
    for (int y = 0; y < FF_N; y++) {
      ff_dist[x][y] = 255;
    }
  }
  int tete = 0;
  int queue = 0;
  ff_dist[ff_bx][ff_by] = 0;
  ff_file[queue++] = ff_bx * FF_N + ff_by;

  while (tete < queue) {
    int c = ff_file[tete++];
    int x = c / FF_N;
    int y = c % FF_N;
    for (int d = 0; d < 4; d++) {
      if (ff_mur(x, y, d)) continue;
      int vx = x + ff_dx[d];
      int vy = y + ff_dy[d];
      if (!ff_dans_grille(vx, vy)) continue;
      if (ff_dist[vx][vy] == 255) {
        ff_dist[vx][vy] = ff_dist[x][y] + 1;
        ff_file[queue++] = vx * FF_N + vy;
      }
    }
  }
}

// ================= FONCTIONS PUBLIQUES =================

// À appeler une fois dans setup()
void ff_init(int depart_x, int depart_y, int dir_depart, int but_x, int but_y) {
  for (int x = 0; x < FF_N; x++) {
    for (int y = 0; y < FF_N; y++) {
      ff_murs[x][y] = 0;
    }
  }
  // Murs extérieurs du labyrinthe
  for (int i = 0; i < FF_N; i++) {
    ff_ajouter_mur(i, 0, FF_SUD);
    ff_ajouter_mur(i, FF_N - 1, FF_NORD);
    ff_ajouter_mur(0, i, FF_OUEST);
    ff_ajouter_mur(FF_N - 1, i, FF_EST);
  }
  ff_cx = depart_x;
  ff_cy = depart_y;
  ff_dir = dir_depart;
  ff_bx = but_x;
  ff_by = but_y;
}

// À appeler à chaque cellule avec la présence des murs (gauche, avant, droite)
Commande ff_prochaine_commande(bool mur_g, bool mur_a, bool mur_d) {
  Commande c = {0, 0, false, false};

  // 1. Ajouter les murs vus (relatif -> absolu)
  if (mur_a) ff_ajouter_mur(ff_cx, ff_cy, ff_dir);
  if (mur_d) ff_ajouter_mur(ff_cx, ff_cy, (ff_dir + 1) % 4);
  if (mur_g) ff_ajouter_mur(ff_cx, ff_cy, (ff_dir + 3) % 4);

  // 2. Arrivé au but ?
  if (ff_cx == ff_bx && ff_cy == ff_by) {
    c.fini = true;
    return c;
  }

  // 3. Recalculer les distances
  ff_flood_fill();
  if (ff_dist[ff_cx][ff_cy] == 255) {
    c.erreur = true;
    return c;
  }

  // 4. Choisir le voisin ouvert le plus proche du but
  //    En cas d'égalité : tout droit, puis droite, puis gauche, puis demi-tour
  const int ordre[4] = {0, 1, 3, 2};
  int meilleure = -1;
  byte dmin = 255;
  for (int i = 0; i < 4; i++) {
    int nd = (ff_dir + ordre[i]) % 4;
    if (ff_mur(ff_cx, ff_cy, nd)) continue;
    int vx = ff_cx + ff_dx[nd];
    int vy = ff_cy + ff_dy[nd];
    if (!ff_dans_grille(vx, vy)) continue;
    if (ff_dist[vx][vy] < dmin) {
      dmin = ff_dist[vx][vy];
      meilleure = nd;
    }
  }
  if (meilleure < 0) {
    c.erreur = true;
    return c;
  }

  // 5. Traduire en commande relative
  int delta = (meilleure - ff_dir + 4) % 4;
  if (delta == 0)      c.orientation = 0;
  else if (delta == 1) c.orientation = FF_ANGLE_DROITE;
  else if (delta == 3) c.orientation = FF_ANGLE_GAUCHE;
  else                 c.orientation = 180;
  c.nbCases = 1;

  // 6. Mettre à jour la position interne (on suppose la commande exécutée)
  ff_dir = meilleure;
  ff_cx += ff_dx[ff_dir];
  ff_cy += ff_dy[ff_dir];
  return c;
}

// Accès en lecture à l'état interne (débogage)
int ff_x() { return ff_cx; }
int ff_y() { return ff_cy; }
int ff_direction() { return ff_dir; }

// Affiche la carte connue et les distances dans le moniteur série
void ff_afficher() {
  const char fleche[4] = {'^', '>', 'v', '<'};
  for (int y = FF_N - 1; y >= 0; y--) {
    for (int x = 0; x < FF_N; x++) {
      Serial.print('+');
      Serial.print(ff_mur(x, y, FF_NORD) ? "---" : "   ");
    }
    Serial.println('+');
    for (int x = 0; x < FF_N; x++) {
      Serial.print(ff_mur(x, y, FF_OUEST) ? '|' : ' ');
      if (x == ff_cx && y == ff_cy) {
        Serial.print(' ');
        Serial.print(fleche[ff_dir]);
        Serial.print(' ');
      } else if (ff_dist[x][y] == 255) {
        Serial.print(" ? ");
      } else {
        int d = ff_dist[x][y];
        if (d < 10) Serial.print("  ");
        else if (d < 100) Serial.print(' ');
        Serial.print(d);
      }
    }
    Serial.println(ff_mur(FF_N - 1, y, FF_EST) ? '|' : ' ');
  }
  for (int x = 0; x < FF_N; x++) {
    Serial.print('+');
    Serial.print(ff_mur(x, 0, FF_SUD) ? "---" : "   ");
  }
  Serial.println('+');
}

#endif
