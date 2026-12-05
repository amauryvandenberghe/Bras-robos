// Servos du robot : broches, calage et commande (voir servo.h).
#include "servo.h"
#include <ESP32Servo.h>
#include "driver/gpio.h"

// ================= REGLAGES (a modifier ici seulement) =================
// Broches (cablage du 12/11 soir).
const char *NOM_SERVO[N_BRAS] = {"base", "epaule", "coude", "poignet", "pince"};
static const int BROCHE[N_BRAS] = {21, 4, 13, 22, 16};
static const int BROCHE_DIRECTION = 17;
// Servo hors service = false. Poignet coupe le 12/11 (tres chaud, ne bougeait plus) : a remettre a true une fois
// le servo remplace ET cale (voir CENTRE_DEG). Sans poignet, le bouton 1 fait la sequence fixe, pas le reseau.
bool ACTIF[N_BRAS] = {true, true, true, true, true};
// Calage des palonniers : angle du servo (degres) quand q = 0, c'est-a-dire bras vertical et droit (calage du 12/11 :
// base 90 droit devant, epaule 54,4, coude 15). GAIN = degres de servo par radian (negatif si le servo tourne a l'envers).
// Poignet (servo neuf, vu a la camera le 13/11) : un angle croissant le plie vers le DESSUS du bras, l'inverse du
// reseau (q > 0 = vers le dessous, comme le coude et l'epaule) : GAIN negatif. Pince remontee sur la cannelure pour etre
// dans le prolongement de l'avant-bras a 115 degres : il couvre alors -0,96 a +1,83 rad, repos du reseau = 48 degres.
// (Alignee a 30 degres, il ne restait que 20 degres du cote utile.) L'ancien calage mettait le poignet a 2 degres au
// repos, colle a sa butee : c'est probablement ce qui l'a fait chauffer puis griller.
// Pince : le reseau commande l'angle du pignon de SERVO_FERME (-0,13) a SERVO_OUVERT (+0,25). Sur la vraie pince,
// fermee = 60 degres, a demi ouverte = 90, ouverte = 110 : d'ou 77,1 degres a q = 0 et 131,6 degres par radian.
// 05/12 PINCE COMPACTE (09_NOUVELLES IDEES/1_Pince compacte) : le MG90S entraine DIRECTEMENT une machoire (plus de pignon) :
// 1 radian de machoire = 1 radian de servo (GAIN 57,3 deg/rad). q = 0 : machoires qui touchent juste une balle de 23 mm.
// CALAGE (une fois, voir le LISEZMOI de ce dossier) : servo seul a 90 deg (D 4 90), monter palonnier + machoire fermees sur une
// balle, puis D 4 95 SANS balle : les machoires doivent S'ECARTER ; sinon mettre le GAIN de la pince a -57.29578 (et D 4 90).
// Affiner : balle entre les machoires, J 4 1 / J 4 -1 jusqu'au contact juste, ecrire cet angle dans CENTRE_DEG[4].
static const float CENTRE_DEG[N_BRAS] = {90.0f, 54.4f, 15.0f, 115.0f, 90.0f};   // pince : 90 = A CALER (77,1 avec l'ancienne pince)
static const float GAIN[N_BRAS] = {57.29578f, 57.29578f, 57.29578f, -57.29578f, 57.29578f};   // pince : 131,6 avec l'ancienne
// Plage du reseau (butees de l'URDF ; pince : SERVO_FERME a SERVO_OUVERT).
static const float Q_BAS[N_BRAS] = {-1.5708f, -0.95f, -0.05f, -1.2f, -0.13f};
static const float Q_HAUT[N_BRAS] = {1.5708f, 2.1916f, 3.0916f, 1.9416f, 0.25f};
// =======================================================================

// 27/11 : LISSAGE des mouvements du bras. Chaque servo ne saute plus a sa consigne : sa position commandee la rejoint comme
// un ressort amorti critique (pulsation OMEGA_LISSAGE, pas de depassement), vitesse bornee a V_MAX_LISSAGE. Les a-coups
// (marches de 3 degres du reseau toutes les 100 ms, departs et arrets brusques) deviennent des mouvements continus.
// Tous les servos (pince comprise) ont le meme retard (~2 / OMEGA = 0,14 s) : la pince se ferme toujours au meme
// moment du geste qu'avant. Plus OMEGA est petit, plus c'est doux (et en retard).
// 04/12 : 14 -> 8 rad/s (retard ~0,25 s). Simulation dynamique du kart + bras (simulation_vibrations_bras/sim_vibrations.log) :
// vibration de la pince -30 % (0,21 mm RMS au lieu de 0,31 ; pics 1,6 mm au lieu de 2,2 aux departs du reseau), moitie moins
// de vibration a l'arret, et l'appui de la roulette du kart ne descend plus qu'a 1,07 N au lieu de 0,60 N (il ne decolle dans
// aucun cas). Meme retard pour tous les servos : la trajectoire de la pince garde sa forme.
static const float OMEGA_LISSAGE = 8.0f;     // rad/s (14 avant le 04/12)
static const float V_MAX_LISSAGE = 4.0f;     // rad/s (~230 degres/s, un MG996R a vide fait ~350)

static ESP32PWM pwm[N_BRAS], pwm_direction;
static float consigne[N_BRAS], position_lissee[N_BRAS], vitesse[N_BRAS];

static void ecrire_us(ESP32PWM &s, int us) {
    if (s.attached()) s.write((uint32_t)(constrain(us, 500, 2500) * 65536.0f / 20000.0f + 0.5f));
}
static int vers_us(float deg) { return (int)lroundf(500.0f + deg * 2000.0f / 180.0f); }

// OUVERTURE de la pince. Le reseau commande la pince de SERVO_FERME (-0,13) a SERVO_OUVERT (+0,25) ; a q = 0 les machoires
// touchent juste la balle. Seule la partie ouverte (q > 0) est etiree : les machoires touchent la balle au meme moment du geste,
// et le reseau ne voit aucune difference (il garde ses propres unites, etat.servo).
// 05/12 PINCE COMPACTE : ses pivots sont 2 fois plus pres de la balle, il faut donc l'ouvrir plus (en angle) pour le meme
// passage : OUVERTURE_PINCE = 3 -> 0,75 rad par machoire (servo a 133 deg au lieu de 90), valeur choisie par la simulation de
// prise (1_Pince compacte/sim_prise_compacte.log).
static const float OUVERTURE_PINCE = 3.0f;
// 05/12 SERRAGE DOUX : le reseau ferme jusqu'a SERVO_FERME (-0,13 rad), soit 7,4 deg AU-DELA du contact : le servo cale alors a
// pleine force sur la balle (~0,7 A en continu pour un MG90S, il gresille, chauffe, et fait chuter la tension des autres servos,
// qui tremblent). Avec SERRAGE_PINCE = 0,3 on ne commande que 2,2 deg au-dela du contact : environ 70 % de la force (zone
// proportionnelle d'un servo ~3 deg), largement assez pour 2 g, et moins de courant. 1 = comme le reseau.
static const float SERRAGE_PINCE = 0.3f;

float servo_degres(int i, float q) {
    if (i == PINCE) q *= (q > 0 ? OUVERTURE_PINCE : SERRAGE_PINCE);
    return CENTRE_DEG[i] + GAIN[i] * q;
}
float servo_q(int i, float deg) {
    float q = (deg - CENTRE_DEG[i]) / GAIN[i];
    if (i == PINCE) q /= (q > 0 ? OUVERTURE_PINCE : SERRAGE_PINCE);
    return q;
}

float servo_borne(int i, float q) {
    float a = servo_q(i, ANGLE_MIN), b = servo_q(i, ANGLE_MAX);
    float bas = max(Q_BAS[i], min(a, b)), haut = min(Q_HAUT[i], max(a, b));
    return constrain(q, bas, haut);
}

void servos_demarrer() {
    for (int t = 0; t < 4; t++) ESP32PWM::allocateTimer(t);
    pwm_direction.attachPin(BROCHE_DIRECTION, 50.0, 16);  // 16 bits : pas de 0,03 degre
    direction_ecrire(90);
    for (int i = 0; i < N_BRAS; i++) {
        consigne[i] = 0;
        pinMode(BROCHE[i], OUTPUT);
        digitalWrite(BROCHE[i], LOW);  // pas de signal tant que le servo n'est pas commande
    }
}

void bras_poser(int i, float q) {   // nouvelle consigne : le servo la rejoint en douceur (servos_lisser)
    consigne[i] = servo_borne(i, q);
    if (!ACTIF[i]) return;
    if (!pwm[i].attached()) {           // 1re commande : position inconnue, on y va directement
        pwm[i].attachPin(BROCHE[i], 50.0, 16);
        position_lissee[i] = consigne[i]; vitesse[i] = 0;
        ecrire_us(pwm[i], vers_us(servo_degres(i, position_lissee[i])));
    }
}

void servos_lisser(float dt) {
    for (int i = 0; i < N_BRAS; i++) {
        if (!ACTIF[i] || !pwm[i].attached()) continue;
        float a = OMEGA_LISSAGE * OMEGA_LISSAGE * (consigne[i] - position_lissee[i]) - 2.0f * OMEGA_LISSAGE * vitesse[i];
        vitesse[i] = constrain(vitesse[i] + a * dt, -V_MAX_LISSAGE, V_MAX_LISSAGE);
        position_lissee[i] = servo_borne(i, position_lissee[i] + vitesse[i] * dt);
        if (fabsf(consigne[i] - position_lissee[i]) < 1e-4f && fabsf(vitesse[i]) < 1e-3f) { position_lissee[i] = consigne[i]; vitesse[i] = 0; }
        ecrire_us(pwm[i], vers_us(servo_degres(i, position_lissee[i])));
    }
}

void bras_poser_tout(const float q[N_BRAS]) {
    for (int i = 0; i < N_BRAS; i++) bras_poser(i, q[i]);
}

float bras_consigne(int i) { return consigne[i]; }

void bras_relacher() {
    for (int i = 0; i < N_BRAS; i++) {
        if (pwm[i].attached()) pwm[i].detachPin(BROCHE[i]);
        pinMode(BROCHE[i], OUTPUT);
        digitalWrite(BROCHE[i], LOW);
    }
}

void direction_ecrire(float deg) { ecrire_us(pwm_direction, vers_us(constrain(deg, ANGLE_MIN, ANGLE_MAX))); }

void servos_diagnostic(Print &sortie) {
    for (int i = 0; i < N_BRAS; i++) {
        gpio_input_enable((gpio_num_t)BROCHE[i]);  // permet de relire l'impulsion sur une broche de sortie
        sortie.printf("  %-8s broche %2d actif %d consigne %+.3f rad = %5.1f deg (lissee %5.1f), impulsion mesuree %4lu us\n", NOM_SERVO[i],
                      BROCHE[i], ACTIF[i] && pwm[i].attached(), consigne[i], servo_degres(i, consigne[i]), servo_degres(i, position_lissee[i]),
                      pulseIn(BROCHE[i], HIGH, 30000));
    }
}
