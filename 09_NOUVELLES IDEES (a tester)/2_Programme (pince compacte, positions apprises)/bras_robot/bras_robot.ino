// =====================================================================================================================
// VARIANTE A TESTER (05/12/2026, dossier 09_NOUVELLES IDEES) : programme final du robot "VERSION NORMALE" (00_CODE VERSION
// FINALE (ESP32)/bras_robot) + 3 changements, et RIEN d'autre (meme suivi de ligne, memes reglages, meme reseau) :
//   1. PINCE COMPACTE (servo.cpp) : servo en prise directe sur une machoire (GAIN 57,3 deg/rad), ouverture x3, A CALER
//      (CENTRE_DEG[4]) ; a televerser SEULEMENT avec la pince compacte montee (avec l'ancienne pince, garder le programme final).
//   2. SERRAGE DOUX de la pince (servo.cpp, SERRAGE_PINCE) : le servo ne cale plus a pleine force sur la balle.
//   3. POSITIONS APPRISES : on apprend au bras ses gestes (une sequence par balle) et il les rejoue ; bouton 1 = sequence de
//      la balle suivante si elle existe, sinon le reseau. Commandes {J} {D} {A} {R} {C} {B} {L} ci-dessous.
//   + Home pince fermee (plus compacte pour rouler) et RELACHER_EN_HOME (option, false).
// =====================================================================================================================
// FICHIERS DE CE DOSSIER
//   bras_robot.ino   ce fichier : suivi de ligne, conduite, bras (mission), commandes Bluetooth et USB, reglages
//   servo.h/.cpp     broches, calage, lissage et ouverture de la pince des servos du bras (a regler la, et seulement la)
//   reseau.h         reseau de neurones du bras (poids + calcul), genere par 03_Reseau_de_neurones/export_esp32
//
// TELEVERSER (Arduino IDE) : carte "ESP32 Dev Module", Outils > Partition Scheme "Huge APP (3MB No OTA)" (les poids du
//   reseau font 1,1 Mo : sans ce schema la compilation echoue), port COM4. Bibliotheque ESP32Servo.
//   Les reglages memorises dans l'ESP32 (W) sont GARDES apres un televersement ; Z revient aux valeurs de ce fichier.
//
// CABLAGE
//   Moteur (L298N sur la batterie 14 V) : ENA 25, IN1 33, IN2 32        Servo de direction : 17 (servo.cpp)
//   Bras : base 21, epaule 4, coude 13, poignet 22, pince 16 (servo.cpp)  Ne pas utiliser la broche 23.
//   Capteurs de ligne TCRT5000 (sortie analogique) : CONFIG_CAPTEURS 4 (robot actuel) 36 ext. G, 39 int. G, 34 int. D,
//   35 ext. D ; CONFIG_CAPTEURS 3 (ancien cablage) 27 gauche, 15 milieu, 34 droite.
//
// COMMANDES BLUETOOTH (nom "Bras_ESP32_Robot", application MAVE de 07_APP_BLUETOOTH) - aussi au moniteur serie (115 200 bauds)
//   O<n>     direction : angle du servo 0 a 180, 90 = tout droit (borne a 10..170). Terminer par ; (O90;), sinon 30 ms d'attente
//   V<n>A    avance a la vitesse n (PWM 0 a 255, plafonnee a pwm_max) ; V<n>B recule ; V0A coupe
//   S        arret immediat : moteur coupe, direction droite, suivi de ligne arrete, bras fige sur place
//   H        bras en position Home (replie, centre de gravite bas, pour rouler), par un chemin sur
//   N        suivi de ligne : la roue balaie pour etalonner les capteurs, puis le robot suit la ligne (perdue 1,5 s = arret)
//   1        mission (depuis Home) : balle et panier tires au hasard a portee du bras, annonces a l'application ; le reseau
//            prend la balle au sol, la lache au-dessus du panier, puis le bras revient en Home. Sans poignet (ACTIF dans
//            servo.cpp) : sequence fixe a la place. NE PAS LANCER tant que le coude n'a pas ete verifie (HISTORIQUE.md).
//   {...}    REGLAGES EN DIRECT (virgule ou point pour les decimales ; on peut n'envoyer que les premieres valeurs) :
//            {G kp ki kd tau vit_servo}  PID de direction        {T v_max v_min braq_lent ecart_lent braq_max}  vitesses
//            {E pwm_max pwm_mini coup_ms zone_douce loi_vitesse braq_perdu v_perdu}  moteur et modes
//            {K v255}  vitesse a PWM 255 (m/s)       {?}  renvoie tous les reglages (ligne "R ...")
//            {W}  memorise les reglages dans l'ESP32        {Z}  oublie la memoire, revient aux valeurs de ce fichier
//   POSITIONS APPRISES (05/12 ; Bluetooth avec un terminal serie, ou moniteur serie, toujours entre accolades) :
//            {J i d}  tourne le servo i de d degres (0 base, 1 epaule, 2 coude, 3 poignet, 4 pince)   {D i d}  l'envoie a d deg
//            {A s}  ajoute la position actuelle du bras a la sequence s (1, 2 ou 3 : une par balle ; 12 positions au plus)
//            {R s}  rejoue la sequence s puis revient en Home     {C s}  efface la sequence s     {L}  liste les sequences
//            {B s}  la prochaine balle du bouton 1 sera la s      (sequences gardees dans l'ESP32, meme apres televersement)
//   Pendant une mission, V, O et N sont refuses : S pour tout arreter, ou H pour ramener le bras.
//   L (envoye par l'application a la connexion), 2, 3 : ignores.
// COMMANDES USB EN PLUS (moniteur serie, une ligne par commande) :
//   J i d    tourne le servo i (0 base, 1 epaule, 2 coude, 3 poignet, 4 pince) de d degres
//   D i d    essai : active le servo i et l'envoie a d degres servo (10 a 170)
//   C        bras vertical et droit (posture de calage des palonniers), lentement
//   X        relache tous les servos du bras (tenir le bras !)
//   L        valeurs brutes des capteurs de ligne et position estimee de la ligne
//   M        test de la direction, moteur coupe : la roue doit suivre une bande noire deplacee sous les capteurs (S pour finir)
//   G T K W Z  memes reglages que {G ...} {T ...} {K ...} {W} {Z}, sans accolades ({E ...} et {?} : avec accolades)
//   P        etat et diagnostic des servos
// =====================================================================================================================

#include <ESP32Servo.h>
#include "BluetoothSerial.h"
#include <Preferences.h>
#include "servo.h"
#include "reseau.h"

BluetoothSerial SerialBT;

// ############################################################################################################
// ########  REGLAGES : a modifier ICI puis televerser, OU en direct depuis l'application MAVE (panneau Reglages) ########
// ########  ou le moniteur serie (G, T, K, {E ...}) ; W les memorise dans l'ESP32 (gardes apres extinction et       ########
// ########  apres un televersement) ; Z revient aux valeurs ecrites ici.                                            ########
// ############################################################################################################
// Valeurs ci-dessous = celles des essais sur piste du 03/12 (robot a 4 capteurs en V). Effet de chaque reglage, et quoi
// changer selon ce que fait le robot : 07_APP_BLUETOOTH/GUIDE_REGLAGES.md.
//
// --- DIRECTION (servo de la roue avant)
float vit_servo = 100.0f;            // vitesse maximale de rotation de la roue demandee au servo (degres/s), au repos.
                                     // Simulation du 04/12 (etude_oscillation2.log) : 257 suit mieux la ligne.
float braq_max = 50.0f;              // braquage maximal (degres) de part et d'autre du tout droit (borne a 75). Le monter par
                                     // pas de 5 en regardant la roue : elle ne doit JAMAIS forcer contre une butee.
const int SIGNE_BRAQUAGE = 1;        // -1 si, au test M, la roue s'ecarte de la ligne au lieu d'aller vers elle
// --- VITESSE (m/s). Elle baisse de v_max vers v_min quand la roue braque (braq_lent degres) ou que la ligne s'ecarte (ecart_lent mm).
float v_max = 0.80f, v_min = 0.50f;
float braq_lent = 35.0f, ecart_lent = 20.0f;
float v_perdu = 0.12f;               // vitesse quand la ligne est perdue (arret apres 1,5 s)
float accel = 2.5f;                  // acceleration maximale (m/s2)
// --- MOTEUR (L298N sur la batterie 14 V). Conversion m/s -> PWM : PWM = pwm_mini + v / v255 x (255 - pwm_mini).
float v255 = 0.5f;                   // vitesse du robot a PWM 255 (m/s), mesuree sur piste le 03/12
float pwm_mini = 60;                 // PWM minimale quand il roule (en dessous, le moteur ne demarre pas)
float coup_ms = 300;                 // au depart du suivi, pwm_max pendant coup_ms millisecondes (vaincre le frottement)
float pwm_max = 170;                 // plafond pour TOUT (suivi et commande V) : 170 = ~9 V moyens au moteur. Jusqu'a 255 = toute
                                     // la batterie (~12 V au moteur apres le L298N) : plus vite, mais le moteur chauffe plus.
const bool MOTEUR_FILS_INVERSES = true;   // fils du moteur inverses sur OUT1 / OUT2 ; false s'ils sont remis dans l'ordre
// --- CAPTEURS. CONFIG_CAPTEURS 4 = le robot actuel : 4 capteurs en V sur le support du bloc de direction (ils tournent avec
//     la roue), broches 36 ext. G, 39 int. G, 34 int. D, 35 ext. D. CONFIG_CAPTEURS 3 = ancien cablage : 3 capteurs en ligne 27 / 15 / 34.
#define CONFIG_CAPTEURS 4
#if CONFIG_CAPTEURS == 3
// ECART_CAPTEURS_MM : distance entre 2 capteurs VOISINS, d'un element infrarouge (petite fenetre noire) a l'autre. A MESURER :
//   elle donne la position de la ligne en mm ET choisit le PID. 22 = capteurs ecartes (26/11) ; 15,2 = cartes collees (conseille).
const float ECART_CAPTEURS_MM = 22.0f;
const int N_CAPT = 3;
const int CAPT_TETE[N_CAPT] = {27, 15, 34};                                   // gauche, milieu, droite (sens de marche)
const float POS_CAPT_MM[N_CAPT] = {-ECART_CAPTEURS_MM, 0.0f, ECART_CAPTEURS_MM};
const char *const NOM_CAPT[N_CAPT] = {"gauche 27", "milieu 15", "droite 34"};
const bool CAPT_OBLIGATOIRE[N_CAPT] = {false, true, false};                   // a l'etalonnage : il faut le milieu...
const int N_CAPT_MIN = 2;                                                     // ...et au moins 2 capteurs valides
// PID choisi selon l'ecartement (simulation etude_3capteurs.log du 29/11) : cartes collees kp 2,5 ki 0 kd 0,06 ;
//   ecartees (22 mm) kp 1,3 ki 2 kd 0,05 = la version qui a marche sur piste le 26/11.
const bool CAPTEURS_COLLES = ECART_CAPTEURS_MM < 18.0f;
float kp = CAPTEURS_COLLES ? 2.5f : 1.3f;
float ki = CAPTEURS_COLLES ? 0.0f : 2.0f;
float kd = CAPTEURS_COLLES ? 0.06f : 0.05f;
float tau_dir = 0.10f;
const float BRAQ_BALAYAGE = 35.0f;            // etalonnage : aller-retour +-35 degres en 1,2 s
const unsigned long DUREE_BALAYAGE_MS = 1200;
#else
const int N_CAPT = 4;
const int CAPT_TETE[N_CAPT] = {36, 39, 34, 35};      // exterieur gauche (VP), interieur gauche (VN), interieur droit, exterieur droit
const float B_INT_MM = 7.6f, B_EXT_MM = 19.5f;     // demi-ecarts (mm) : capteurs du milieu, capteurs exterieurs
const float POS_CAPT_MM[N_CAPT] = {-B_EXT_MM, -B_INT_MM, B_INT_MM, B_EXT_MM};
const char *const NOM_CAPT[N_CAPT] = {"ext. gauche 36", "int. gauche 39", "int. droit 34", "ext. droit 35"};
const bool CAPT_OBLIGATOIRE[N_CAPT] = {false, true, true, false};             // a l'etalonnage : les 2 du milieu...
const int N_CAPT_MIN = 3;                                                     // ...et au moins un exterieur
// --- PID DE LA DIRECTION. e = ecart de la ligne au centre des capteurs (mm, + = ligne a droite).
//     braquage (degres) = kp x e + ki x (somme de e dans le temps) + kd x (vitesse de variation de e), puis lissage tau_dir (s).
//     kp : tourne plus fort vers la ligne (trop : zigzag)     ki : memoire des ecarts, aide dans les longs virages (trop : deborde)
//     kd : anticipe et amortit (trop : nerveux)               tau_dir (case "lissage") : + grand = plus doux mais en retard
//     Valeurs des essais sur piste du 03/12. Simulation du 04/12 : kd 0,05, lissage 0,05 et vit_servo 257 font encore mieux.
float kp = 1.2f, ki = 1.4f, kd = 0.0f, tau_dir = 0.15f;
const float BRAQ_BALAYAGE = 45.0f;            // etalonnage : +-45 degres pour que les capteurs exterieurs passent sur la ligne
const unsigned long DUREE_BALAYAGE_MS = 1600;
#endif
// --- MODES (communs aux 2 cablages, reglables dans l'appli)
float zone_douce = 0.0f;    // ZONE DOUCE en ligne droite (mm) : sous cet ecart, la partie P braque moins (P = kp x e x |e| / zone),
                            //   contre le zigzag autour d'une ligne droite. 0 = sans.
float loi_vitesse = 0.0f;   // 0 = ralentit sur le braquage instantane (loi d'origine) ; 1 = ralentit sur le braquage MOYEN
                            //   (0,4 s : un zigzag ne fait plus ralentir) et atteint vraiment v_max en ligne droite.
float braq_perdu = 100.0f;  // ligne perdue -> braquage = braq_perdu % de braq_max du cote ou elle est sortie (100 = a fond)
// --- DETECTION DE LA LIGNE
const int CONTRASTE_MIN = 500;       // ecart noir / blanc minimal (sur 4095) vu a l'etalonnage pour qu'un capteur serve
const float SEUIL_NOIR = 0.5f;       // un capteur voit la ligne au-dessus de 50 % de l'ecart blanc -> noir...
const float SEUIL_BLANC = 0.35f;     // ...et ne la quitte qu'en dessous de 35 % (hysteresis : pas de clignotement)
// ############################################################################################################

// ---- PROPULSION (L298N) ----
const int PIN_ENA = 25, PIN_IN1 = 33, PIN_IN2 = 32;
const uint32_t FREQ_MOTEUR_HZ = 1000;   // 5 kHz le 19/11 : le moteur ne partait plus, retour a 1 kHz
// 19/11 : le robot roule du cote du moteur de direction (la direction est a l'AVANT). true : le sens A de l'application
// et du suivi de ligne est un recul du point de vue de l'ancien robot, et la direction manuelle (O) est en miroir.
const bool INVERSER_AVANT_ARRIERE = true;
const char SENS_AVANCE = INVERSER_AVANT_ARRIERE ? 'B' : 'A';
const int CENTRE_DIR = 90;

// ---- BRAS ----
// Postures en radians (convention du reseau ; pince : SERVO_OUVERT / SERVO_FERME). Entre parentheses : degres servo.
// Home : epaule penchee de 40 degres, coude replie : centre de gravite 6,5 cm plus bas qu'au repos du reseau.
// Trajets repos <-> Home <-> vertical verifies (ni sol, ni robot) en simulation le 13/11.
// 05/12 (pince compacte) : en Home, pince FERMEE (q = 0, machoires l'une contre l'autre, sans forcer) : plus compacte pour rouler.
const float Q_HOME[N_BRAS] = {0.0f, 0.69f, 2.46f, 1.1704f, 0.0f};             // (90, 93.9, 155.9, 39.9, 90)
const float Q_VERTICAL[N_BRAS] = {0.0f, 0.0f, 0.0f, 1.1704f, SERVO_OUVERT};   // (90, 54.4, 15, 39.9, 110)
float Q_DEPART_RESEAU[N_BRAS];                                                // Q_REPOS du reseau + pince ouverte
// Mission : balle a 21-29 cm de l'axe du bras et a moins de 50 degres de l'axe du robot ; panier a 22-28 cm, a moins
// de 70 degres, a plus de 45 degres de la balle. Lacher a 18 cm (hauteur apprise pour un petit receptacle) :
// la balle tombe de 8 cm dans le panier de 10 cm. Simulation du 13/11 : 99 missions reussies sur 100, ~15 s chacune.
const float Z_BALLE_SOL = 0.0148f, Z_LACHER = 0.18f;
const float R_TENUE = 0.02f;               // pince fermee a moins de 2 cm de la balle = balle tenue (pas de capteur)
const unsigned long PERIODE_RESEAU_MS = 100, PERIODE_BRAS_MS = 20, PAUSE_DEPOT_MS = 600;
const int PAS_MAX = 700;                   // 70 s au plus
// Sequence fixe (sans poignet), en degres servo : celle du 12/11, vue a la camera.
struct PasFixe { int servo; float deg; unsigned long ms; };
// 05/12 (pince compacte) : la pince en unites du reseau (fermee / ouverte), plus en degres de l'ancienne pince (60 / 110).
const PasFixe SEQ_FIXE[] = {{BASE, 115, 2000}, {EPAULE, 85, 2500}, {COUDE, 105, 2500}, {EPAULE, 115, 3000},
                            {PINCE, servo_degres(PINCE, SERVO_FERME), 1000}, {EPAULE, 80, 3000}, {COUDE, 15, 2500},
                            {EPAULE, 54.4f, 2500}, {PINCE, servo_degres(PINCE, SERVO_OUVERT), 1000}, {BASE, 90, 2000}};

// ======================================================================== CONDUITE ET SUIVI DE LIGNE (barycentre + PID)
// Capteurs TCRT5000 analogiques sur le support du bloc moteur de direction : ils TOURNENT AVEC LA ROUE.
// Position de la ligne = BARYCENTRE : e = somme(POS_CAPT_MM x n) / somme(n), n = 0 sur le blanc ... 1 sur le noir (etalonne).
// Direction par PID sur l'ecart e (mm, + = ligne a droite), recalcule toutes les 5 ms :
//   braquage vise (degres) = kp x e + ki x integrale de e + kd x derivee de e (derivee filtree sur 20 ms).
//   L'integrale ne grossit plus quand la roue est en butee, et elle est bornee (ki x integrale <= braq_max).
//   Puis LISSAGE ADAPTATIF (LISSAGE_ADAPTATIF, plus bas) : doux en ligne droite, vif en entree de virage ;
//   le servo recoit une consigne neuve a chaque impulsion (50 Hz).
// Vitesse (en m/s, convertie en PWM avec v255 et pwm_mini) : v_max quand la roue est droite et la ligne centree,
//   descend vers v_min avec le braquage et l'ecart ; frein moteur (L298N : IN1 = IN2) quand elle doit baisser vite.
//   Ligne perdue : braquage du dernier cote vu (braq_perdu), vitesse v_perdu, arret apres 1,5 s.
// Lancement (N) : la roue balaie +-BRAQ_BALAYAGE a l'arret (DUREE_BALAYAGE_MS) : chaque capteur voit le noir et le blanc
//   (etalonnage) ; il faut les capteurs CAPT_OBLIGATOIRE et au moins N_CAPT_MIN capteurs valides.
// Sens de marche : le robot roule du cote du moteur de direction (INVERSER_AVANT_ARRIERE, section PROPULSION).
// Historique des essais et simulations : HISTORIQUE.md (section 12), 08_Annexes (simulations, ancien programme).
const bool NOIR_ELEVE = true;                 // la ligne noire donne une valeur haute
const unsigned long PERIODE_SUIVI_MS = 5, PERTE_MAX_MS = 1500;   // DUREE_BALAYAGE_MS et BRAQ_BALAYAGE : avec les capteurs, en tete

// Une rangee de capteurs (declaree avant toute fonction : l'IDE Arduino place ses prototypes devant la 1re fonction)
struct Rangee {
    const int *pin;
    int brut[N_CAPT], cmin[N_CAPT], cmax[N_CAPT];
    float n[N_CAPT];      // 0 blanc ... 1 noir
    bool noir[N_CAPT];    // ce capteur voit la ligne (avec hysteresis)
    bool vu;
    float e;              // position de la ligne (mm), + = a DROITE du bloc
};
Rangee TETE = {CAPT_TETE};

ESP32PWM moteur;

static void signaler(const char *m) { Serial.println(m); SerialBT.println(m); }

enum Suivi { SUIVI_OFF, SUIVI_BALAYAGE, SUIVI_ATTENTE, SUIVI_ROULE };
Suivi suivi = SUIVI_OFF;
bool sans_moteur = false;   // test M : la roue suit la ligne, le moteur reste coupe

static void moteur_commande(int v, char sens) {
    v = constrain(v, 0, (int)pwm_max);
    if (MOTEUR_FILS_INVERSES) sens = (sens == 'A') ? 'B' : 'A';
    digitalWrite(PIN_IN1, (v > 0 && sens == 'B') ? HIGH : LOW);
    digitalWrite(PIN_IN2, (v > 0 && sens == 'A') ? HIGH : LOW);
    moteur.write(v);
}
static void moteur_freiner() { digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, HIGH); moteur.write(255); }   // L298N : arret rapide
static void arreter_conduite() { suivi = SUIVI_OFF; moteur_commande(0, SENS_AVANCE); direction_ecrire(CENTRE_DIR); }
static void ecrire_braquage(float b) { direction_ecrire(CENTRE_DIR + SIGNE_BRAQUAGE * b); }   // b > 0 : vers la droite
static int pwm_pour(float v_ms) {             // vitesse voulue (m/s) -> PWM du L298N
    if (v_ms <= 0.0f) return 0;
    return min((int)pwm_max, (int)lroundf(pwm_mini + v_ms / v255 * (255 - pwm_mini)));
}

static void lire_rangee(Rangee &r) {   // 7 mesures par capteur, moyenne des 3 du milieu : les pics de bruit sont ecartes
    for (int i = 0; i < N_CAPT; i++) {
        int m[7];
        for (int k = 0; k < 7; k++) {
            int v = analogRead(r.pin[i]), j = k;
            while (j > 0 && m[j - 1] > v) { m[j] = m[j - 1]; j--; }
            m[j] = v;
        }
        r.brut[i] = (m[2] + m[3] + m[4]) / 3;
    }
}
static void etalonner_debut(Rangee &r) { lire_rangee(r); for (int i = 0; i < N_CAPT; i++) { r.cmin[i] = r.cmax[i] = r.brut[i]; r.noir[i] = false; } r.vu = false; r.e = 0; }
static void etalonner(Rangee &r) { for (int i = 0; i < N_CAPT; i++) { r.cmin[i] = min(r.cmin[i], r.brut[i]); r.cmax[i] = max(r.cmax[i], r.brut[i]); } }
static int capteurs_valides(const Rangee &r) { int k = 0; for (int i = 0; i < N_CAPT; i++) if (r.cmax[i] - r.cmin[i] >= CONTRASTE_MIN) k++; return k; }
// Detection : reference blanc / noir prise au balayage du depart (en roulant, le noir peut seulement monter : moins sensible,
// jamais plus) ; un capteur voit le noir au-dessus de SEUIL_NOIR et ne le quitte qu'en dessous de SEUIL_BLANC (hysteresis) ;
// la ligne est vue si au moins un capteur voit le noir ; le barycentre ignore les 20 % du bas (le bruit sur le blanc ne tire
// pas la mesure).
static void estimer(Rangee &r) {
    lire_rangee(r);
    float s = 0, se = 0;
    bool vu = false;
    for (int i = 0; i < N_CAPT; i++) {
        if (NOIR_ELEVE ? r.brut[i] > r.cmax[i] : r.brut[i] < r.cmin[i]) { if (NOIR_ELEVE) r.cmax[i] = r.brut[i]; else r.cmin[i] = r.brut[i]; }
        int d = r.cmax[i] - r.cmin[i];
        float x = d >= CONTRASTE_MIN ? constrain((r.brut[i] - r.cmin[i]) / (float)d, 0.0f, 1.0f) : (NOIR_ELEVE ? 0.0f : 1.0f);
        r.n[i] = NOIR_ELEVE ? x : 1.0f - x;
        r.noir[i] = r.noir[i] ? r.n[i] >= SEUIL_BLANC : r.n[i] >= SEUIL_NOIR;
        vu = vu || r.noir[i];
        float w = constrain((r.n[i] - 0.2f) / 0.8f, 0.0f, 1.0f);
        s += w;
        se += w * POS_CAPT_MM[i];
    }
    r.vu = vu && s > 0;
    if (r.vu) r.e = se / s;            // barycentre
}

// ---- etat du suivi
float braq = 0, braq_envoye = 0, braq_est = 0, braq_f = 0, braq_moy = 0, v_cmd = 0, v_est = 0;   // braq_moy : virage (03/12)
float integ = 0, e_prec = 0, deriv = 0;   // PID
// LISSAGE ADAPTATIF de la direction (filtre "1 euro", 04/12) : au repos, le lissage (tau_dir) et la vitesse (vit_servo) de
//   l'appli -> petites corrections douces, pas de tremblement ; quand la consigne bouge franchement (entree de virage), le
//   lissage s'ouvre (+LISSAGE_ADAPTATIF Hz par degre/s de variation de la consigne) et le servo peut aller jusqu'a
//   VITESSE_ADAPTATIVE x la vitesse de la consigne. Simulation (etude_oscillation3.log, reglages du 03/12, 48 trajets) :
//   48/48 trajets finis au lieu de 33, ecart a la ligne 7,4 mm au lieu de 14,3, deux fois moins de pertes de ligne.
//   Les deux a 0 = ancien comportement exact.
const float LISSAGE_ADAPTATIF = 0.1f;    // Hz par degre/s
const float VITESSE_ADAPTATIVE = 2.0f;   // x vitesse de la consigne (degres/s)
float vit_cible = 0, cible_prec = 0;     // vitesse de la consigne (degres/s, filtree 50 ms)
int cote = 1, pertes = 0;
bool vu_prec = true, frein = false;
unsigned long t_vue = 0, t_depart = 0, t_servo = 0, t_debut = 0, dernier_us = 0, prochain_suivi = 0, prochain_aff = 0;

static void lancer_suivi(bool moteur_coupe) {
    arreter_conduite();
    sans_moteur = moteur_coupe;
    etalonner_debut(TETE);
    braq = braq_envoye = braq_est = braq_f = braq_moy = v_cmd = v_est = 0;
    integ = e_prec = deriv = 0;
    vit_cible = cible_prec = 0;
    pertes = 0; vu_prec = true; dernier_us = 0;
    t_debut = millis();
    suivi = SUIVI_BALAYAGE;
    signaler(moteur_coupe ? "M test de la direction (moteur coupe) : etalonnage, la roue balaie" : "N suivi de ligne : etalonnage, la roue balaie");
}

// Toutes les PERIODE_SUIVI_MS.
static void pas_suivi() {
    unsigned long t = millis();
    unsigned long us = micros();
    float dt = dernier_us ? (us - dernier_us) * 1e-6f : PERIODE_SUIVI_MS * 1e-3f;
    dernier_us = us;
    if (dt <= 0 || dt > 0.05f) dt = PERIODE_SUIVI_MS * 1e-3f;

    if (suivi == SUIVI_BALAYAGE) {   // aller-retour +-45 degres : chaque capteur passe sur le noir et sur le blanc
        float s = (t - t_debut) / (float)DUREE_BALAYAGE_MS;
        lire_rangee(TETE); etalonner(TETE);
        if (s < 1.0f) { ecrire_braquage(BRAQ_BALAYAGE * sinf(2.0f * (float)M_PI * s)); return; }
        ecrire_braquage(0);
        int vt = capteurs_valides(TETE);
        bool obligatoires = true;
        char m[200];
        int k = snprintf(m, sizeof(m), "N etalonnage : %d/%d capteurs voient la ligne (blanc-noir :", vt, N_CAPT);
        for (int i = 0; i < N_CAPT; i++) {
            bool ok = TETE.cmax[i] - TETE.cmin[i] >= CONTRASTE_MIN;
            if (CAPT_OBLIGATOIRE[i] && !ok) obligatoires = false;
            k += snprintf(m + k, sizeof(m) - k, " %s %d-%d%s", NOM_CAPT[i], TETE.cmin[i], TETE.cmax[i], ok ? "" : " (FAIBLE)");
        }
        snprintf(m + k, sizeof(m) - k, ")");
        signaler(m);
        if (vt < N_CAPT_MIN || !obligatoires) { arreter_conduite(); signaler("N pas assez de contraste (il faut le capteur du milieu et un autre) : poser la roue sur la ligne et renvoyer N"); return; }
        suivi = SUIVI_ATTENTE;
        return;
    }
    estimer(TETE);
    if (suivi == SUIVI_ATTENTE) {
        if (!TETE.vu) return;
        suivi = SUIVI_ROULE; t_vue = t; t_depart = t;
        signaler(sans_moteur ? "M ligne vue : deplacer la ligne sous les capteurs, la roue doit la suivre (S pour finir)" : "N ligne trouvee : depart");
    }
    float cible;
    if (TETE.vu) {
        t_vue = t;
        if (fabsf(TETE.e) > 4.0f) cote = TETE.e > 0 ? 1 : -1;
        if (!vu_prec) e_prec = TETE.e;                            // ligne retrouvee : pas de pic de derivee
        deriv += ((TETE.e - e_prec) / dt - deriv) * (1.0f - expf(-dt / 0.02f));
        e_prec = TETE.e;
        float ae = fabsf(TETE.e);
        float e_p = (zone_douce > 0 && ae < zone_douce) ? TETE.e * ae / zone_douce : TETE.e;   // zone douce (03/12)
        float pid = kp * e_p + ki * integ + kd * deriv;
        if (fabsf(pid) < braq_max || pid * TETE.e < 0) integ += TETE.e * dt;   // pas d'integration en butee
        if (ki > 0) integ = constrain(integ, -braq_max / ki, braq_max / ki);
        cible = kp * e_p + ki * integ + kd * deriv;
    } else {
        cible = braq_max * braq_perdu / 100.0f * cote;   // la ligne est sortie par un cote : on braque de ce cote
        if (!sans_moteur && t - t_vue > PERTE_MAX_MS) { arreter_conduite(); signaler("N ligne perdue : arret (renvoyer N)"); return; }
        if (sans_moteur) cible = braq;  // test : on attend que la ligne revienne
    }
    if (!TETE.vu && vu_prec) pertes++;
    vu_prec = TETE.vu;
    cible = constrain(cible, -braq_max, braq_max);
    vit_cible += ((cible - cible_prec) / dt - vit_cible) * (1.0f - expf(-dt / 0.05f));   // lissage adaptatif (04/12)
    cible_prec = cible;
    float tau = tau_dir / (1.0f + 2.0f * (float)M_PI * tau_dir * LISSAGE_ADAPTATIF * fabsf(vit_cible));
    float vmax = fmaxf(vit_servo, VITESSE_ADAPTATIVE * fabsf(vit_cible));
    float d = (cible - braq) * (1.0f - expf(-dt / tau));
    braq += constrain(d, -vmax * dt, vmax * dt);
    if (t - t_servo >= 20) { t_servo = t; braq_envoye = braq; ecrire_braquage(braq_envoye); }   // une consigne par impulsion (50 Hz)
    // position estimee du servo (retard ~50 ms, 350 degres/s au plus) : c'est la que sont les capteurs
    float de = (braq_envoye - braq_est) * (1.0f - expf(-dt / 0.05f));
    braq_est += constrain(de, -350.0f * dt, 350.0f * dt);
    braq_f += (braq_est - braq_f) * (1.0f - expf(-dt / 0.08f));
    braq_moy += (braq_est - braq_moy) * (1.0f - expf(-dt / 0.4f));   // moyenne sur ~0,4 s : un zigzag s'annule, un virage reste

    // vitesse variable (m/s)
    float vc;
    if (TETE.vu) {
        // 03/12 : ralentit sur le braquage MOYEN (virage) et non plus instantane (un zigzag ne fait plus ralentir),
        //   et plus de +0,3 fixe : en ligne droite bien centree, le robot atteint vraiment v_max (avant : 70 % du chemin).
        float gene = loi_vitesse >= 0.5f ? fabsf(braq_moy) / braq_lent + fabsf(TETE.e) / ecart_lent
                                         : fabsf(braq_f) / braq_lent + fabsf(TETE.e) / ecart_lent + 0.3f;
        vc = v_max - (v_max - v_min) * min(1.0f, gene);
    } else vc = v_perdu;
    if (vc > v_cmd) v_cmd = min(vc, v_cmd + accel * dt); else v_cmd = vc;
    frein = v_est > v_cmd + 0.08f;
    v_est += (v_cmd - v_est) * (1.0f - expf(-dt / (frein ? 0.05f : 0.15f)));
    if (sans_moteur) { v_est = 0; frein = false; moteur_commande(0, SENS_AVANCE); }
    else if (t - t_depart < (unsigned long)coup_ms) moteur_commande((int)pwm_max, SENS_AVANCE);   // coup de pouce au depart
    else if (frein) moteur_freiner();
    else moteur_commande(pwm_pour(v_cmd), SENS_AVANCE);

    static unsigned long dernier_pas = 0, pire = 0;
    if (dernier_pas) pire = max(pire, t - dernier_pas);
    dernier_pas = t;
    if ((long)(t - prochain_aff) >= 0) {
        prochain_aff = t + 200;
        char cs[64]; int k = 0;
        for (int i = 0; i < N_CAPT; i++) k += snprintf(cs + k, sizeof(cs) - k, "%d%s ", TETE.brut[i], TETE.noir[i] ? "*" : "");
        Serial.printf("N ligne %+5.1f mm%s brq %+5.1f (P %+5.1f I %+5.1f D %+5.1f) v %.2f m/s (PWM %d)%s | capteurs (* = noir) %s| pertes %d | pas max %lu ms\n",
                      TETE.e, TETE.vu ? "" : "(-)", braq, kp * TETE.e, ki * integ, kd * deriv,
                      v_cmd, sans_moteur ? 0 : pwm_pour(v_cmd), frein ? " FREIN" : "", cs, pertes, pire);
        pire = 0;
    }
}

// ======================================================================== BRAS
enum Mode { LIBRE, TRAJET, RESEAU, DEPOT, REBOURS };
enum Suite { FIN_RIEN, FIN_HOME, FIN_RESEAU };
Mode mode = LIBRE;
bool au_home = false;      // bras immobile en Home
bool mission = false;      // mission (bouton 1) en cours, jusqu'au retour en Home
bool histo_valide = false; // le bras est sur le chemin du reseau : le retour sur passe par l'historique

// Trajet : suite de postures rejointes en douceur (tous les servos ensemble, ou un seul si servo >= 0).
struct Etape { float q[N_BRAS]; unsigned long ms; int servo; };
const int N_ETAPES_MAX = 32;   // 05/12 : 16 -> 32 (sequences apprises : 12 positions + pauses de la pince + Home)
Etape etapes[N_ETAPES_MAX];
int n_etapes = 0, etape_i = 0;
Suite suite = FIN_RIEN;
float depart[N_BRAS], fin_file[N_BRAS];
unsigned long debut_etape = 0, prochain_bras = 0;

static void vider_file() {
    n_etapes = 0;
    for (int i = 0; i < N_BRAS; i++) fin_file[i] = bras_consigne(i);
}
static void ajouter(const float q[N_BRAS], unsigned long ms) {
    if (n_etapes >= N_ETAPES_MAX) return;
    Etape &E = etapes[n_etapes++];
    for (int i = 0; i < N_BRAS; i++) E.q[i] = fin_file[i] = servo_borne(i, q[i]);
    E.ms = ms;
    E.servo = -1;
}
static void ajouter_un(int servo, float deg, unsigned long ms) {
    float q[N_BRAS];
    memcpy(q, fin_file, sizeof(q));
    q[servo] = servo_q(servo, deg);
    ajouter(q, ms);
    etapes[n_etapes - 1].servo = servo;
}
static void lancer_trajet(int s) {  // s : une valeur de Suite
    etape_i = 0;
    for (int i = 0; i < N_BRAS; i++) depart[i] = bras_consigne(i);
    debut_etape = prochain_bras = millis();
    suite = (Suite)s;
    au_home = false;
    mode = TRAJET;
}

// Reseau
EtatBras etat;
float balle[3], cible[3], prec[N_BRAS], suiv[N_BRAS], bas_reseau[4], haut_reseau[4];
bool tenue = false;
int pas_n = 0, n_histo = 0;
float histo[PAS_MAX][N_BRAS];  // consignes du reseau, pour revenir par le meme chemin (14 Ko)
unsigned long t_pas = 0, prochain_reseau = 0, debut_depot = 0;

// 05/12 (option, A ESSAYER) : servos du bras RELACHES une fois en Home (plus de gresillement ni de chauffe a l'arret, moins de
// courant). Seulement si le bras reste en place tout seul en Home : le verifier d'abord avec X (relache tout) en tenant le bras.
// La commande suivante les rattache sur place.
const bool RELACHER_EN_HOME = false;

static void finir_home() {
    mode = LIBRE;
    au_home = true;
    histo_valide = false;
    if (RELACHER_EN_HOME) bras_relacher();
    if (mission) { mission = false; signaler("Mission terminee : bras en Home"); }
    else signaler("Bras en Home");
}

static void aller_home_direct() {
    histo_valide = false;
    vider_file();
    ajouter(Q_HOME, 3000);
    lancer_trajet(FIN_HOME);
}

static void lancer_rebours() {
    mode = REBOURS;
    au_home = false;
    for (int i = 0; i < N_BRAS; i++) prec[i] = suiv[i] = bras_consigne(i);
    t_pas = prochain_reseau = millis();
    signaler("Retour par le chemin du reseau");
}

static void aller_home() {
    if (mode == RESEAU || (mode == LIBRE && histo_valide && n_histo > 0)) { lancer_rebours(); return; }
    if (mode == REBOURS || mode == DEPOT) return;                                       // deja en route vers Home
    if (mode == TRAJET && suite == FIN_HOME && etape_i == n_etapes - 1) return;          // derniere etape : Home
    if (au_home && mode == LIBRE) { signaler("Deja en Home"); return; }
    signaler("H : retour en Home");
    aller_home_direct();
}

static float hasard(float a, float b) { return a + (b - a) * (float)(esp_random() / 4294967296.0); }

static void lancer_mission() {
    if (mode != LIBRE || !au_home) { signaler("1 refuse : bras pas en Home (appuyer sur H, puis 1)"); return; }
    arreter_conduite();
    mission = true;
    if (!ACTIF[POIGNET]) {
        signaler("Poignet hors service : sequence fixe (le reseau a besoin du poignet)");
        vider_file();
        ajouter(Q_VERTICAL, 3000);
        for (const PasFixe &p : SEQ_FIXE) ajouter_un(p.servo, p.deg, p.ms);
        ajouter(Q_HOME, 3000);
        lancer_trajet(FIN_HOME);
        return;
    }
    const float D = (float)M_PI / 180.0f;
    float rb, ab, rp, ap;
    do {
        rb = hasard(0.21f, 0.29f); ab = hasard(-50, 50) * D;
        rp = hasard(0.22f, 0.28f); ap = hasard(-70, 70) * D;
    } while (fabsf(ap - ab) < 45 * D);
    balle[0] = rb * cosf(ab); balle[1] = rb * sinf(ab); balle[2] = Z_BALLE_SOL;
    cible[0] = rp * cosf(ap); cible[1] = rp * sinf(ap); cible[2] = Z_LACHER;
    char m[160];
    snprintf(m, sizeof(m), "Mission : balle a %.0f cm, %s de %.0f deg (x %.1f y %.1f cm) ; panier a %.0f cm, %s de %.0f deg "
             "(x %.1f y %.1f cm)", rb * 100, ab >= 0 ? "gauche" : "droite", fabsf(ab) / D, balle[0] * 100, balle[1] * 100,
             rp * 100, ap >= 0 ? "gauche" : "droite", fabsf(ap) / D, cible[0] * 100, cible[1] * 100);
    signaler(m);
    vider_file();
    ajouter(Q_DEPART_RESEAU, 2500);
    lancer_trajet(FIN_RESEAU);
}

static void demarrer_reseau() {
    memcpy(etat.q, Q_REPOS, sizeof(etat.q));
    etat.servo = SERVO_OUVERT;
    tenue = false;
    pas_n = n_histo = 0;
    histo_valide = true;
    for (int i = 0; i < N_BRAS; i++) prec[i] = suiv[i] = Q_DEPART_RESEAU[i];
    t_pas = prochain_reseau = millis();
    mode = RESEAU;
    signaler("Reseau : prise de la balle");
}

static void pas_reseau() {  // toutes les 100 ms
    float o[3];
    reseau_outil(etat.q, o);
    if (etat.servo > SERVO_CONTACT) {
        if (tenue) { tenue = false; signaler("Balle lachee"); mode = DEPOT; debut_depot = millis(); return; }
    } else {
        float dx = o[0] - balle[0], dy = o[1] - balle[1], dz = o[2] - balle[2];
        if (!tenue && sqrtf(dx * dx + dy * dy + dz * dz) < R_TENUE) { tenue = true; signaler("Balle saisie"); }
    }
    if (pas_n >= PAS_MAX) { signaler("Mission trop longue : abandon"); lancer_rebours(); return; }
    reseau_pas(&etat, tenue ? o : balle, cible, 0, bas_reseau, haut_reseau);
    pas_n++;
    memcpy(prec, suiv, sizeof(prec));
    for (int i = 0; i < 4; i++) suiv[i] = etat.q[i];
    suiv[PINCE] = etat.servo;
    memcpy(histo[n_histo++], suiv, sizeof(suiv));
    t_pas = millis();
}

static void pas_rebours() {  // toutes les 100 ms : l'historique a l'envers
    memcpy(prec, suiv, sizeof(prec));
    if (n_histo > 0) { memcpy(suiv, histo[--n_histo], sizeof(suiv)); t_pas = millis(); return; }
    histo_valide = false;
    vider_file();
    ajouter(Q_DEPART_RESEAU, 1000);
    ajouter(Q_HOME, 2500);
    lancer_trajet(FIN_HOME);
}

static void pas_trajet() {  // toutes les 20 ms
    const Etape &E = etapes[etape_i];
    unsigned long t = millis() - debut_etape;
    float s = t >= E.ms ? 1.0f : (float)t / E.ms;
    s = s * s * (3.0f - 2.0f * s);
    for (int i = 0; i < N_BRAS; i++)
        if (E.servo < 0 || E.servo == i) bras_poser(i, depart[i] + (E.q[i] - depart[i]) * s);
    if (t < E.ms) return;
    if (++etape_i < n_etapes) {
        for (int i = 0; i < N_BRAS; i++) depart[i] = bras_consigne(i);
        debut_etape = millis();
        return;
    }
    mode = LIBRE;
    if (suite == FIN_HOME) finir_home();
    else if (suite == FIN_RESEAU) demarrer_reseau();
}

static void interpoler() {  // toutes les 20 ms en RESEAU et REBOURS : pas de saut de 3 degres tous les 100 ms
    float s = min(1.0f, (millis() - t_pas) / (float)PERIODE_RESEAU_MS);
    for (int i = 0; i < N_BRAS; i++) bras_poser(i, prec[i] + (suiv[i] - prec[i]) * s);
}

static void tout_arreter(const char *m) {
    arreter_conduite();
    if (mode != LIBRE) { mode = LIBRE; au_home = false; }  // bras fige sur place
    mission = false;
    signaler(m);
}

// ======================================================================== COMMANDES
char trame = 0;
int valeur = 0, nb_chiffres = 0;
unsigned long debut_trame = 0, dernier_refus = 0;

static bool conduite_refusee() {
    if (!mission) return false;
    if (millis() - dernier_refus > 1000) { dernier_refus = millis(); signaler("Mission en cours : S pour tout arreter, H pour ramener le bras"); }
    return true;
}
static void commande_direction(int n) {
    if (conduite_refusee()) return;
    suivi = SUIVI_OFF;
    direction_ecrire(INVERSER_AVANT_ARRIERE ? 180 - n : n);
}

// ---- reglages du suivi : USB (G, T, K, W, Z) ou Bluetooth / USB entre accolades ({G 1.3 2 0.05}, {?}, {W}...)
Preferences memoire;
float *const REGLAGE[] = {&kp, &ki, &kd, &tau_dir, &vit_servo, &v_max, &v_min, &braq_lent, &ecart_lent, &v255, &braq_max,
                          &pwm_max, &pwm_mini, &coup_ms, &zone_douce, &loi_vitesse, &braq_perdu, &v_perdu};
const char *NOM_REGLAGE[] = {"kp", "ki", "kd", "tau", "vservo", "vmax", "vmin", "brqlent", "ecalent", "v255", "brqmax",
                             "pwmmax", "pwmmin", "coupms", "zone", "loiv", "brqperdu", "vperdu"};
const int N_REGLAGES = sizeof(REGLAGE) / sizeof(REGLAGE[0]);
float reglage_code[N_REGLAGES];   // valeurs ecrites dans ce fichier (pour Z)

static void repondre(const char *fmt, ...) {   // au moniteur serie ET a l'application
    char m[200];
    va_list a; va_start(a, fmt); vsnprintf(m, sizeof(m), fmt, a); va_end(a);
    Serial.println(m); SerialBT.println(m);
}
static void borner_reglages() {
    kp = constrain(kp, 0.0f, 20.0f); ki = constrain(ki, 0.0f, 100.0f); kd = constrain(kd, 0.0f, 2.0f);
    tau_dir = constrain(tau_dir, 0.005f, 0.5f); vit_servo = constrain(vit_servo, 50.0f, 800.0f);
    v_max = constrain(v_max, 0.05f, 2.0f); v_min = constrain(v_min, 0.05f, v_max);
    pwm_max = constrain(roundf(pwm_max), 80.0f, 255.0f); pwm_mini = constrain(roundf(pwm_mini), 0.0f, pwm_max);
    coup_ms = constrain(roundf(coup_ms), 0.0f, 2000.0f); zone_douce = constrain(zone_douce, 0.0f, 15.0f);
    loi_vitesse = loi_vitesse >= 0.5f ? 1.0f : 0.0f; braq_perdu = constrain(braq_perdu, 20.0f, 100.0f);
    v_perdu = constrain(v_perdu, 0.05f, 1.0f);
    braq_lent = constrain(braq_lent, 2.0f, 90.0f); braq_max = constrain(braq_max, 10.0f, 75.0f); ecart_lent = constrain(ecart_lent, 2.0f, 90.0f); v255 = constrain(v255, 0.1f, 3.0f);
}
static void envoyer_reglages() {
    repondre("R %.3f %.3f %.3f %.3f %.0f %.2f %.2f %.1f %.1f %.2f %.0f %.0f %.0f %.0f %.1f %.0f %.0f %.2f", kp, ki, kd, tau_dir, vit_servo,
             v_max, v_min, braq_lent, ecart_lent, v255, braq_max, pwm_max, pwm_mini, coup_ms, zone_douce, loi_vitesse, braq_perdu, v_perdu);
}
static bool reglages_charger() {
    memoire.begin("suivi", true);
    bool ok = memoire.isKey("kp");   // 03/12 : les reglages memorises sont GARDES apres un televersement (avant : oublies)
    if (ok) for (int i = 0; i < N_REGLAGES; i++) *REGLAGE[i] = memoire.getFloat(NOM_REGLAGE[i], *REGLAGE[i]);
    memoire.end();
    borner_reglages();
    return ok;
}
// ======================================================================== POSITIONS APPRISES (05/12/2026, a tester)
// Les balles sont toujours dans les memes trous et les receptacles ne bougent pas : au lieu de faire calculer le geste par le
// reseau, on peut l'APPRENDRE une fois au vrai bras, puis le rejouer. Avantages : 2 a 3 fois plus rapide (le reseau est bride a
// 0,6 rad/s), et les erreurs reelles (affaissement du bras, jeux, calage des servos) sont comprises dans les positions apprises.
// Limite : le robot doit s'arreter au meme endroit a chaque fois (comme pour le reseau, qui n'a pas de camera non plus).
// 3 sequences (une par balle), 12 positions au plus chacune, gardees dans l'ESP32 (espace "poses", a part des reglages).
const bool MISSION_APPRISE = true;          // bouton 1 : sequence apprise de la balle suivante si elle existe, sinon le reseau
const float VITESSE_APPRISE = 1.5f;         // rad/s : vitesse de pointe du servo qui bouge le plus entre 2 positions
const unsigned long DUREE_MIN_MS = 400;     // entre 2 positions
const unsigned long PAUSE_PINCE_MS = 350;   // attente apres un mouvement de la pince (le lissage la retarde de ~0,25 s)
const int N_SEQ = 3, N_POSES_MAX = 12;
float poses[N_SEQ][N_POSES_MAX][N_BRAS];
int n_poses[N_SEQ] = {0, 0, 0};
int balle_suivante = 0;

static void cle_seq(char *k, char c, int s) { k[0] = c; k[1] = (char)('1' + s); k[2] = 0; }
static void poses_charger() {
    memoire.begin("poses", true);
    for (int s = 0; s < N_SEQ; s++) {
        char k[3], kn[3];
        cle_seq(k, 's', s); cle_seq(kn, 'n', s);
        n_poses[s] = 0;
        if (memoire.getBytes(k, poses[s], sizeof(poses[s])) == sizeof(poses[s])) n_poses[s] = constrain(memoire.getInt(kn, 0), 0, N_POSES_MAX);
    }
    memoire.end();
}
static void poses_ecrire(int s) {
    char k[3], kn[3];
    cle_seq(k, 's', s); cle_seq(kn, 'n', s);
    memoire.begin("poses", false);
    memoire.putBytes(k, poses[s], sizeof(poses[s]));
    memoire.putInt(kn, n_poses[s]);
    memoire.end();
}
static unsigned long duree_entre(const float *a, const float *b) {   // le bras ; la pince a sa pause a part
    float m = 0;
    for (int i = 0; i < PINCE; i++) m = max(m, fabsf(b[i] - a[i]));
    return max(DUREE_MIN_MS, (unsigned long)(1500.0f * m / VITESSE_APPRISE));   // profil en S : pointe = 1,5 x moyenne
}
static void lister_poses() {
    for (int s = 0; s < N_SEQ; s++) {
        repondre("Sequence %d : %d position(s)%s", s + 1, n_poses[s], s == balle_suivante ? " (prochaine balle du bouton 1)" : "");
        for (int k = 0; k < n_poses[s]; k++)
            repondre("  %2d : %5.1f %5.1f %5.1f %5.1f %5.1f deg servo", k + 1, servo_degres(0, poses[s][k][0]), servo_degres(1, poses[s][k][1]),
                     servo_degres(2, poses[s][k][2]), servo_degres(3, poses[s][k][3]), servo_degres(4, poses[s][k][4]));
    }
}
static bool rejouer(int s) {
    if (n_poses[s] == 0) { repondre("Sequence %d vide : amener le bras ({J i d}) puis {A %d}", s + 1, s + 1); return false; }
    if (mode != LIBRE) { repondre("Refuse : bras en mouvement (S, puis H)"); return false; }
    arreter_conduite();
    mission = true;
    histo_valide = false;
    vider_file();
    float q0[N_BRAS];
    for (int i = 0; i < N_BRAS; i++) q0[i] = bras_consigne(i);
    for (int k = 0; k < n_poses[s]; k++) {
        ajouter(poses[s][k], duree_entre(q0, poses[s][k]));
        if (fabsf(poses[s][k][PINCE] - q0[PINCE]) > 0.02f) ajouter(poses[s][k], PAUSE_PINCE_MS);
        memcpy(q0, poses[s][k], sizeof(q0));
    }
    ajouter(Q_HOME, duree_entre(q0, Q_HOME) + 300);   // DERNIERE position apprise : bras degage (au-dessus du receptacle)
    lancer_trajet(FIN_HOME);
    repondre("Sequence %d : %d positions, puis Home", s + 1, n_poses[s]);
    return true;
}
static void bras_a_la_main(char c, int i, float d) {   // {J i d} / {D i d} (et J / D au moniteur serie)
    tout_arreter(c == 'J' ? "J : bras fige" : "D : bras fige");
    au_home = false;   // bouge a la main : H doit pouvoir le ramener
    if (c == 'D') { ACTIF[i] = true; d = constrain(d, ANGLE_MIN, ANGLE_MAX); }
    else d = servo_degres(i, bras_consigne(i)) + d;
    bras_poser(i, servo_q(i, d));
    repondre("%c %s : %.1f degres servo", c, NOM_SERVO[i], servo_degres(i, bras_consigne(i)));
}
static void bouton_1() {
    if (MISSION_APPRISE && n_poses[balle_suivante] > 0) {
        if (rejouer(balle_suivante)) balle_suivante = (balle_suivante + 1) % N_SEQ;
        return;
    }
    lancer_mission();
}

static void commande_reglage(char *l) {   // l en majuscules ; virgules deja changees en points
    while (*l == ' ') l++;
    char c = l[0];
    if (c == 'J' || c == 'D') {
        int i; float d;
        if (sscanf(l + 1, "%d %f", &i, &d) == 2 && i >= 0 && i < N_BRAS) bras_a_la_main(c, i, d);
        else repondre("{J i d} tourne le servo i de d degres, {D i d} l'envoie a d degres (0 base 1 epaule 2 coude 3 poignet 4 pince)");
        return;
    }
    if (c == 'L') { lister_poses(); return; }
    if (c == 'A' || c == 'R' || c == 'C' || c == 'B') {
        int s = 0;
        sscanf(l + 1, "%d", &s);
        s -= 1;
        if (s < 0 || s >= N_SEQ) { repondre("{%c s} : s = 1 a %d (une sequence par balle)", c, N_SEQ); return; }
        if (c == 'A') {
            if (n_poses[s] >= N_POSES_MAX) { repondre("Sequence %d pleine (%d positions) : {C %d} pour l'effacer", s + 1, N_POSES_MAX, s + 1); return; }
            for (int i = 0; i < N_BRAS; i++) poses[s][n_poses[s]][i] = bras_consigne(i);
            n_poses[s]++;
            poses_ecrire(s);
            repondre("Sequence %d : position %d apprise", s + 1, n_poses[s]);
        } else if (c == 'C') {
            n_poses[s] = 0;
            poses_ecrire(s);
            repondre("Sequence %d effacee", s + 1);
        } else if (c == 'B') {
            balle_suivante = s;
            repondre("Prochaine balle (bouton 1) : %d", s + 1);
        } else rejouer(s);
        return;
    }
    if (c == 'G') {
        sscanf(l + 1, "%f %f %f %f %f", &kp, &ki, &kd, &tau_dir, &vit_servo);
        borner_reglages(); integ = 0;
        repondre("G kp %.2f ki %.2f kd %.3f tau %.3f s vit_servo %.0f deg/s", kp, ki, kd, tau_dir, vit_servo);
    } else if (c == 'T') {
        sscanf(l + 1, "%f %f %f %f %f", &v_max, &v_min, &braq_lent, &ecart_lent, &braq_max);   // braq_max facultatif (ancienne appli)
        borner_reglages(); integ = 0;
        repondre("T v_max %.2f m/s (PWM %d) v_min %.2f m/s (PWM %d) braq_lent %.0f ecart_lent %.0f braq_max %.0f deg", v_max, pwm_pour(v_max), v_min, pwm_pour(v_min), braq_lent, ecart_lent, braq_max);
    } else if (c == 'E') {   // 03/12 : moteur et modes (case vide dans l'appli = "x" : la suite garde sa valeur)
        sscanf(l + 1, "%f %f %f %f %f %f %f", &pwm_max, &pwm_mini, &coup_ms, &zone_douce, &loi_vitesse, &braq_perdu, &v_perdu);
        borner_reglages();
        repondre("E pwm_max %.0f pwm_mini %.0f coup %.0f ms zone %.1f mm loi %.0f braq_perdu %.0f %% v_perdu %.2f",
                 pwm_max, pwm_mini, coup_ms, zone_douce, loi_vitesse, braq_perdu, v_perdu);
    } else if (c == 'K') {
        sscanf(l + 1, "%f", &v255); borner_reglages();
        repondre("K vitesse a PWM 255 : %.2f m/s -> v_max = PWM %d, v_min = PWM %d", v255, pwm_pour(v_max), pwm_pour(v_min));
    } else if (c == 'W') {
        memoire.begin("suivi", false);
        for (int i = 0; i < N_REGLAGES; i++) memoire.putFloat(NOM_REGLAGE[i], *REGLAGE[i]);
        memoire.end();
        repondre("W reglages memorises (gardes apres extinction ET apres un televersement ; Z = valeurs du programme)");
    } else if (c == 'Z') {
        memoire.begin("suivi", false); memoire.clear(); memoire.end();
        for (int i = 0; i < N_REGLAGES; i++) *REGLAGE[i] = reglage_code[i];
        integ = 0;
        repondre("Z retour aux reglages du programme");
    } else if (c != '?') { repondre("reglage inconnu : %s", l); return; }
    envoyer_reglages();
}

char reglage_bt[80];
int n_reglage = -1;    // >= 0 : reglage {...} en cours de reception

static void traiter_octet(char c) {
    if (n_reglage >= 0) {
        if (c == '}') { reglage_bt[n_reglage] = 0; n_reglage = -1; commande_reglage(reglage_bt); }
        else if (c != '\r' && c != '\n' && n_reglage < 79) reglage_bt[n_reglage++] = c == ',' ? '.' : (char)toupper(c);
        return;
    }
    if (c == '{') { n_reglage = 0; trame = 0; return; }
    c = toupper(c);
    if (c == '\r' || c == '\n' || c == ' ') return;
    if (c >= '0' && c <= '9') {
        if (trame && nb_chiffres < 4) { valeur = valeur * 10 + (c - '0'); nb_chiffres++; debut_trame = millis(); }
        else if (c == '1') bouton_1();   // 05/12 : sequence apprise de la balle suivante s'il y en a une, sinon le reseau
        return;
    }
    char en_cours = trame;
    int n = nb_chiffres > 0 ? valeur : -1;
    trame = 0;
    if (en_cours == 'O' && n >= 0) commande_direction(n);
    switch (c) {
        case 'S': tout_arreter("S arret"); break;
        case 'N': if (!conduite_refusee()) lancer_suivi(false); break;
        case 'H': aller_home(); break;
        case 'V': case 'O': trame = c; valeur = nb_chiffres = 0; debut_trame = millis(); break;
        case 'A': case 'B':
            if (en_cours == 'V' && n >= 0 && !conduite_refusee()) { suivi = SUIVI_OFF; moteur_commande(n, INVERSER_AVANT_ARRIERE ? (c == 'A' ? 'B' : 'A') : c); }
            break;
        default: break;  // L (connexion) et le reste : ignores
    }
}

static void etat_complet() {
    lire_rangee(TETE);
    Serial.printf("P %lu ms, mode %d, mission %d, home %d, suivi %d, capteurs", millis(), (int)mode, mission, au_home, (int)suivi);
    for (int i = 0; i < N_CAPT; i++) Serial.printf(" %d", TETE.brut[i]);
    Serial.println();
    servos_diagnostic(Serial);
}

static void ligne_usb(char *l) {
    int i;
    float d;
    if ((l[0] == 'J' || l[0] == 'D') && sscanf(l + 1, "%d %f", &i, &d) == 2 && i >= 0 && i < N_BRAS) {
        bras_a_la_main(l[0], i, d);   // J : tourne de d degres ; D : active le servo et l'envoie a d degres (10 a 170)
    } else if (l[0] == 'G' || l[0] == 'T' || l[0] == 'K' || ((l[0] == 'W' || l[0] == 'Z') && !l[1])) {
        for (char *p = l; *p; p++) if (*p == ',') *p = '.';
        commande_reglage(l);
    } else if (l[0] == 'M' && !l[1]) {
        if (!conduite_refusee()) lancer_suivi(true);
    } else if (l[0] == 'C' && !l[1]) {
        tout_arreter("C : bras vertical et droit (calage)");
        vider_file();
        ajouter(Q_VERTICAL, 3000);
        lancer_trajet(FIN_RIEN);
    } else if (l[0] == 'X' && !l[1]) {
        tout_arreter("X : bras relache");
        bras_relacher();
    } else if (l[0] == 'P' && !l[1]) etat_complet();
    else if (l[0] == 'L' && !l[1]) {
        if (suivi == SUIVI_OFF) lire_rangee(TETE);
        Serial.print("L capteurs");
        for (int i = 0; i < N_CAPT; i++) Serial.printf("%s %s : %d", i ? " |" : "", NOM_CAPT[i], TETE.brut[i]);
        if (suivi != SUIVI_OFF) Serial.printf(" | ligne %+.1f mm%s", TETE.e, TETE.vu ? "" : " (pas vue)");
        Serial.println();
    }
    else for (char *p = l; *p; p++) traiter_octet(*p);
}

static void lire_usb() {
    static char l[64];
    static int n = 0;
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') { l[n] = 0; n = 0; if (l[0]) ligne_usb(l); }
        else if (n < 63) l[n++] = (char)toupper(c);
    }
}

// ======================================================================== DEMARRAGE ET BOUCLE
void setup() {
    pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
    digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW);
    Serial.begin(115200);
    servos_demarrer();
    moteur.attachPin(PIN_ENA, FREQ_MOTEUR_HZ, 8);
    moteur.write(0);
    for (int j = 0; j < 4; j++) {
        Q_DEPART_RESEAU[j] = Q_REPOS[j];
        bas_reseau[j] = servo_borne(j, -10.0f);
        haut_reseau[j] = servo_borne(j, 10.0f);
    }
    Q_DEPART_RESEAU[PINCE] = SERVO_OUVERT;
    const int ordre[N_BRAS] = {PINCE, POIGNET, COUDE, EPAULE, BASE};  // un servo toutes les 0,4 s, droit en Home
    for (int k = 0; k < N_BRAS; k++) {
        bras_poser(ordre[k], Q_HOME[ordre[k]]);
        if (ACTIF[ordre[k]]) delay(400);
    }
    au_home = true;
    for (int i = 0; i < N_REGLAGES; i++) reglage_code[i] = *REGLAGE[i];
    bool memorises = reglages_charger();
    poses_charger();
    SerialBT.begin("Bras_ESP32_Robot");
    Serial.println("Robot pret : O, V..A/B, S, H, N, 1, {reglages} (USB : J, D, C, X, L, M, G, T, K, W, Z, P)");
    Serial.println(memorises ? "Reglages MEMORISES charges (Z pour revenir a ceux du programme) :" : "Reglages du programme :");
    envoyer_reglages();
    Serial.printf("Positions apprises : sequences de %d, %d et %d positions ({L} pour les voir)\n", n_poses[0], n_poses[1], n_poses[2]);
}

void loop() {
    while (SerialBT.available() > 0) traiter_octet((char)SerialBT.read());
    lire_usb();
    if (trame == 'O' && nb_chiffres > 0 && millis() - debut_trame > 30) { commande_direction(valeur); trame = 0; }
    if (trame && millis() - debut_trame > 200) trame = 0;

    static bool connecte_avant = false;
    bool connecte = SerialBT.hasClient();
    if (connecte_avant && !connecte) tout_arreter("Bluetooth perdu : arret");
    connecte_avant = connecte;

    unsigned long t = millis();
    if ((mode == RESEAU || mode == REBOURS) && (long)(t - prochain_reseau) >= 0) {
        prochain_reseau = t + PERIODE_RESEAU_MS;
        if (mode == RESEAU) pas_reseau(); else pas_rebours();
    }
    if (mode == DEPOT && t - debut_depot >= PAUSE_DEPOT_MS) {  // la balle est tombee : retour direct (sur, verifie)
        histo_valide = false;
        vider_file();
        ajouter(Q_DEPART_RESEAU, 2500);
        ajouter(Q_HOME, 2500);
        lancer_trajet(FIN_HOME);
    }
    if ((long)(t - prochain_bras) >= 0) {
        prochain_bras = t + PERIODE_BRAS_MS;
        if (mode == TRAJET) pas_trajet();
        else if (mode == RESEAU || mode == REBOURS) interpoler();
        servos_lisser(PERIODE_BRAS_MS * 1e-3f);   // 27/11 : les servos du bras suivent leurs consignes en douceur (servo.cpp)
    }
    if (suivi != SUIVI_OFF && (long)(t - prochain_suivi) >= 0) { prochain_suivi = t + PERIODE_SUIVI_MS; pas_suivi(); }
}
