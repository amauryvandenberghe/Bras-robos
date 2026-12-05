// =====================================================================================================================
// kart_robot.ino : PROGRAMME FINAL (05/12/2026) du robot "KART" v4 = 2 moteurs a courant continu a l'ARRIERE (direction par
// difference de vitesse, pas de servo de direction), 5 capteurs en V au bout du nez (160,6 mm devant l'essieu). Meme bras,
// meme reseau, memes commandes Bluetooth et memes cases de reglage que bras_robot (programme de la VERSION NORMALE).
// =====================================================================================================================
// Fichiers : servo.h / servo.cpp (bras ; servo de direction desactive : BROCHE_DIRECTION = -1), reseau.h (reseau du bras).
// TELEVERSER : Arduino IDE, carte "ESP32 Dev Module", Partition Scheme "Huge APP (3MB No OTA)", port COM4.
// CABLAGE (DIFFERENT du robot a roue directrice) : moteur GAUCHE ENA 25, IN1 33, IN2 26 ; moteur DROIT ENB 27, IN3 18, IN4 19
//   (enlever les cavaliers ENA/ENB du L298N) ; capteurs 36 ext. G, 39 int. G, 32 milieu, 34 int. D, 35 ext. D ;
//   bras : base 21, epaule 4, coude 13, poignet 22, pince 16. Ne pas utiliser la broche 23.
// JAMAIS ESSAYE SUR UN VRAI KART (il n'est pas encore monte). Premiers essais, dans l'ordre : LISEZMOI.txt de ce dossier.
//
// BLUETOOTH ("Bras_ESP32_Robot", meme application MAVE) - aussi au moniteur serie USB (115 200 bauds)
//   O<n>     virage en conduite manuelle : 90 = tout droit, 10 = a fond a gauche, 170 = a fond a droite
//   V<n>A    avance (PWM 0 a 255, plafonnee a pwm_max) ; V<n>B recule ; V0A coupe
//   S        arret immediat (moteurs coupes, suivi arrete, bras fige)      H  bras en Home
//   N        suivi de ligne : le kart pivote sur place a gauche puis a droite pour etalonner les capteurs, puis suit la ligne
//   1        mission du bras (comme bras_robot)
//   {...}    reglages en direct, MEMES CASES que dans l'appli (le SENS de certaines change, voir le tableau plus bas)
// USB EN PLUS : J i d, D i d, C, X, P, L (comme bras_robot) ;
//   A        test des moteurs : roue GAUCHE en avant 1 s, puis roue DROITE en avant 1 s (kart sur cale !). Si une roue tourne
//            a l'envers : MOTEUR_G_INVERSE / MOTEUR_D_INVERSE plus bas.
//   M        test du suivi moteurs coupes : passer la ligne sous les 5 capteurs pendant 3 s (etalonnage), puis la deplacer :
//            l'affichage donne l'ecart (mm) et les vitesses des 2 roues. Ligne a DROITE -> roue gauche plus rapide.
//   G T K E W Z  reglages (comme bras_robot)

#include <ESP32Servo.h>
#include "BluetoothSerial.h"
#include <Preferences.h>
#include "servo.h"
#include "reseau.h"

BluetoothSerial SerialBT;

// ############################################################################################################
// ########  REGLAGES DU SUIVI DE LIGNE DU KART : a modifier ICI ou depuis l'application (panneau Reglages)    ########
// ############################################################################################################
// Direction DIFFERENTIELLE : dv = difference de vitesse entre les roues (m/s) ; roue gauche = v + dv/2, roue droite = v - dv/2.
//   dv (cm/s) = kp x e + ki x integrale(e) + kd x derivee(e), e = position de la ligne (mm, + = a droite).
// Valeurs : etude_nez_v4.log (04/12, simulation PESSIMISTE : moteurs lents 150 ms, 20 ms de retard, 10 % d'ecart entre les
//   2 moteurs ; virages de 200, 230 et 260 mm ; nez 160,6 mm, voie 156,5 mm) :
//     0,8 m/s : 18/18, 10,7 s   kp 3,5 ki 2 kd 0,2 ralent. 50      1,0 m/s : 18/18, 9,05 s   kp 2,5 ki 0 kd 0,4 ralent. 50
//     1,2 m/s : 18/18, 9,5 s (plus lent qu'a 1,0 : il doit trop ralentir dans les virages)  kp 2,5 ki 0 kd 0,2 ralent. 200
//   -> valeurs de 1,0 m/s, mais v_max 0,6 pour les PREMIERS essais (monter ensuite par l'appli, 1,0 = le plus rapide simule).
// CASES DE L'APPLICATION (meme ordre qu'avant, sens pour le kart) :
//   kp ki kd     PID, en cm/s de difference de vitesse par mm d'ecart (kp 2,5 : 10 mm d'ecart -> 25 cm/s de difference)
//   lissage      tau_dir (s) : lissage de dv (0,01 = presque rien, comme la simulation)
//   vit. servo   NE SERT PAS sur le kart (pas de servo de direction)
//   braq. max    dv_max (cm/s) : difference de vitesse maximale entre les roues (100 = 1 m/s)
//   v_max v_min  vitesses (m/s) : v_max en ligne droite, jamais moins que v_min en virage (sauf ligne perdue)
//   braq. lent   RALENTISSEMENT EN VIRAGE (%) : v = v_max / (1 + ralent./100 x |dv| / v_max) (50 = simulation)
//   ecart lent   ecart (mm) qui ramene la vitesse a v_min (200 = presque pas d'effet : la simulation ne l'utilise pas)
//   v255 pwm_max pwm_min coup  comme avant (v255 = vitesse des roues a PWM 255 : A MESURER avec K)
//   zone douce   comme avant (mm)      loi vitesse  0 = ralentit sur dv instantane, 1 = sur dv moyen (0,4 s)
//   braq. perdu  ligne perdue : dv = braq_perdu % de dv_max du cote ou elle est sortie      v perdu  vitesse ligne perdue
float kp = 2.5f, ki = 0.0f, kd = 0.4f, tau_dir = 0.01f;
float vit_servo = 100.0f;            // inutilise (garde pour que l'application et la memoire aient les memes cases)
float braq_max = 100.0f;             // dv_max (cm/s)
float v_max = 0.60f, v_min = 0.30f;  // m/s. Simulation : 1,0 m/s est le plus rapide (au-dela, plus lent : trop de ralentissement)
float braq_lent = 50.0f;             // ralentissement en virage (%)
float ecart_lent = 200.0f;           // mm
float v_perdu = 0.25f;               // m/s quand la ligne est perdue (arret apres 1,5 s)
float accel = 2.0f;                  // acceleration maximale (m/s2), comme la simulation
float v255 = 1.2f;                   // vitesse des roues a PWM 255 (m/s) : ESTIMEE, a mesurer (K)
float pwm_mini = 40;                 // PWM minimale quand une roue tourne (frottement : a regler)
float coup_ms = 0;                   // au depart, pwm_max pendant coup_ms (ms) sur les 2 roues. 0 : au-dela de 2,4 m/s2
                                     // d'acceleration le NEZ SE LEVE (stabilite.log du 04/12 : centre de gravite 28 mm devant
                                     // l'essieu, 114 mm de haut) ; accel 2,0 m/s2 reste en dessous
float pwm_max = 170;                 // plafond pour tout. Batterie 14 V : 170 = ~9 V moyens aux moteurs
float zone_douce = 0.0f, loi_vitesse = 0.0f;
float braq_perdu = 60.0f;            // % de dv_max (simulation : 0,6 m/s)
const float SEUIL_ROUE = 0.03f;      // m/s : en dessous, la roue est coupee (sinon pwm_mini la ferait tourner)

// ---- CAPTEURS : 5 TCRT5000 en V au bout du nez (CAO kart v4). Positions (mm) : de travers (+ = a droite) et recul vers l'essieu.
//   Tous sur l'ADC1 (32 a 39) : l'ADC2 (25, 26, 27, 14, 12, 13, 15, 2, 4) peut etre perturbe par la radio Bluetooth.
const int N_CAPT = 5;
const int CAPT_TETE[N_CAPT] = {36, 39, 32, 34, 35};   // ext. gauche, int. gauche, milieu, int. droit, ext. droit
const float POS_CAPT_MM[N_CAPT] = {-30.4f, -15.2f, 0.0f, 15.2f, 30.4f};
const float RECUL_CAPT_MM[N_CAPT] = {12.0f, 5.0f, 0.0f, 5.0f, 12.0f};   // pour memoire (le barycentre n'en tient pas compte)
const char *const NOM_CAPT[N_CAPT] = {"ext.G 36", "int.G 39", "milieu 32", "int.D 34", "ext.D 35"};
const bool CAPT_OBLIGATOIRE[N_CAPT] = {false, false, true, false, false};   // il faut le milieu...
const int N_CAPT_MIN = 3;                                                   // ...et au moins 3 capteurs valides
const int CONTRASTE_MIN = 500;       // ecart noir / blanc minimal (sur 4095) vu a l'etalonnage pour qu'un capteur serve
const float SEUIL_NOIR = 0.5f, SEUIL_BLANC = 0.35f;   // hysteresis (comme bras_robot)
// Etalonnage : pivot sur place (roues en sens contraires) : droite 1/4, gauche 1/2, droite 1/4 du temps.
// Il faut que la pointe balaie +-35 mm (12 degres) : si les capteurs exterieurs restent FAIBLES, augmenter BALAYAGE_PWM.
const int BALAYAGE_PWM = 110;
const unsigned long DUREE_BALAYAGE_MS = 1200;
// ############################################################################################################

// ---- PROPULSION : L298N, 2 voies. Moteur GAUCHE sur OUT1/OUT2 (ENA, IN1, IN2), moteur DROIT sur OUT3/OUT4 (ENB, IN3, IN4).
//   (Ancien robot : ENA 25 IN1 33 IN2 32 ; la 32 sert maintenant au capteur du milieu, IN2 passe sur la 26.)
const int PIN_ENA = 25, PIN_IN1 = 33, PIN_IN2 = 26;    // gauche
const int PIN_ENB = 27, PIN_IN3 = 18, PIN_IN4 = 19;    // droite
const uint32_t FREQ_MOTEUR_HZ = 1000;
const bool MOTEUR_G_INVERSE = false, MOTEUR_D_INVERSE = false;   // a regler avec le test A
const int SIGNE_VIRAGE = 1;          // -1 si, au test M, la roue EXTERIEURE au virage est la mauvaise

// ---- BRAS (identique a bras_robot) ----
const float Q_HOME[N_BRAS] = {0.0f, 0.69f, 2.46f, 1.1704f, SERVO_OUVERT};     // (90, 93.9, 155.9, 39.9, 110)
const float Q_VERTICAL[N_BRAS] = {0.0f, 0.0f, 0.0f, 1.1704f, SERVO_OUVERT};   // (90, 54.4, 15, 39.9, 110)
float Q_DEPART_RESEAU[N_BRAS];
const float Z_BALLE_SOL = 0.0148f, Z_LACHER = 0.18f;
const float R_TENUE = 0.02f;
const unsigned long PERIODE_RESEAU_MS = 100, PERIODE_BRAS_MS = 20, PAUSE_DEPOT_MS = 600;
const int PAS_MAX = 700;
struct PasFixe { int servo; float deg; unsigned long ms; };
const PasFixe SEQ_FIXE[] = {{BASE, 115, 2000}, {EPAULE, 85, 2500}, {COUDE, 105, 2500}, {EPAULE, 115, 3000},
                            {PINCE, 60, 1000}, {EPAULE, 80, 3000}, {COUDE, 15, 2500}, {EPAULE, 54.4f, 2500},
                            {PINCE, 110, 1000}, {BASE, 90, 2000}};

// ======================================================================== CONDUITE ET SUIVI DE LIGNE (differentiel, 04/12/2026)
const bool NOIR_ELEVE = true;
const unsigned long PERIODE_SUIVI_MS = 5, PERTE_MAX_MS = 1500;

struct Rangee {
    const int *pin;
    int brut[N_CAPT], cmin[N_CAPT], cmax[N_CAPT];
    float n[N_CAPT];
    bool noir[N_CAPT];
    bool vu;
    float e;              // position de la ligne (mm), + = a DROITE du kart
};
Rangee TETE = {CAPT_TETE};

ESP32PWM moteur_g, moteur_d;

static void signaler(const char *m) { Serial.println(m); SerialBT.println(m); }

enum Suivi { SUIVI_OFF, SUIVI_BALAYAGE, SUIVI_ATTENTE, SUIVI_ROULE };
Suivi suivi = SUIVI_OFF;
bool sans_moteur = false;

// une roue : pwm 0..255 signee (+ = avance)
static void roue_pwm(bool gauche, int p) {
    bool inv = gauche ? MOTEUR_G_INVERSE : MOTEUR_D_INVERSE;
    if (inv) p = -p;
    int a = constrain(abs(p), 0, (int)pwm_max);
    int in_av = gauche ? PIN_IN1 : PIN_IN3, in_ar = gauche ? PIN_IN2 : PIN_IN4;
    digitalWrite(in_av, (a > 0 && p > 0) ? HIGH : LOW);
    digitalWrite(in_ar, (a > 0 && p < 0) ? HIGH : LOW);
    (gauche ? moteur_g : moteur_d).write(a);
}
static int pwm_pour(float v_ms) {             // vitesse voulue (m/s, >= 0) -> PWM du L298N
    if (v_ms <= 0.0f) return 0;
    return min((int)pwm_max, (int)lroundf(pwm_mini + v_ms / v255 * (255 - pwm_mini)));
}
static void roue_vitesse(bool gauche, float v) {   // m/s signee
    if (fabsf(v) < SEUIL_ROUE) { roue_pwm(gauche, 0); return; }
    int p = pwm_pour(fabsf(v));
    roue_pwm(gauche, v > 0 ? p : -p);
}
static void moteurs_couper() { roue_pwm(true, 0); roue_pwm(false, 0); }
static void arreter_conduite() { suivi = SUIVI_OFF; moteurs_couper(); }

static void lire_rangee(Rangee &r) {   // 7 mesures par capteur, moyenne des 3 du milieu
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
static void estimer(Rangee &r) {   // barycentre (comme bras_robot, et comme la simulation 'bary2')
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
    if (r.vu) r.e = se / s;
}

// ---- etat du suivi
float dv = 0, dv_moy = 0, v_cmd = 0, v_g = 0, v_d = 0;   // dv en m/s
float integ = 0, e_prec = 0, deriv = 0;
int cote = 1, pertes = 0;
bool vu_prec = true;
unsigned long t_vue = 0, t_depart = 0, t_debut = 0, dernier_us = 0, prochain_suivi = 0, prochain_aff = 0;

static void lancer_suivi(bool moteur_coupe) {
    arreter_conduite();
    sans_moteur = moteur_coupe;
    etalonner_debut(TETE);
    dv = dv_moy = v_cmd = v_g = v_d = 0;
    integ = e_prec = deriv = 0;
    pertes = 0; vu_prec = true; dernier_us = 0;
    t_debut = millis();
    suivi = SUIVI_BALAYAGE;
    signaler(moteur_coupe ? "M test moteurs coupes : passer la ligne sous les 5 capteurs pendant 3 s (etalonnage)"
                          : "N suivi de ligne : etalonnage, le kart pivote a gauche et a droite");
}

static void pas_suivi() {
    unsigned long t = millis();
    unsigned long us = micros();
    float dt = dernier_us ? (us - dernier_us) * 1e-6f : PERIODE_SUIVI_MS * 1e-3f;
    dernier_us = us;
    if (dt <= 0 || dt > 0.05f) dt = PERIODE_SUIVI_MS * 1e-3f;

    if (suivi == SUIVI_BALAYAGE) {
        unsigned long duree = sans_moteur ? 3000 : DUREE_BALAYAGE_MS;
        float s = (t - t_debut) / (float)duree;
        lire_rangee(TETE); etalonner(TETE);
        if (s < 1.0f) {
            if (!sans_moteur) {   // pivot : + = vers la droite (gauche avance, droite recule)
                int sens = (s < 0.25f || s >= 0.75f) ? 1 : -1;
                roue_pwm(true, sens * BALAYAGE_PWM); roue_pwm(false, -sens * BALAYAGE_PWM);
            }
            return;
        }
        moteurs_couper();
        int vt = capteurs_valides(TETE);
        bool obligatoires = true;
        char m[220];
        int k = snprintf(m, sizeof(m), "N etalonnage : %d/%d capteurs voient la ligne (blanc-noir :", vt, N_CAPT);
        for (int i = 0; i < N_CAPT; i++) {
            bool ok = TETE.cmax[i] - TETE.cmin[i] >= CONTRASTE_MIN;
            if (CAPT_OBLIGATOIRE[i] && !ok) obligatoires = false;
            k += snprintf(m + k, sizeof(m) - k, " %s %d-%d%s", NOM_CAPT[i], TETE.cmin[i], TETE.cmax[i], ok ? "" : " (FAIBLE)");
        }
        snprintf(m + k, sizeof(m) - k, ")");
        signaler(m);
        if (vt < N_CAPT_MIN || !obligatoires) {
            arreter_conduite();
            signaler("N pas assez de contraste (il faut le milieu et 2 autres) : poser le nez sur la ligne, renvoyer N (ou augmenter BALAYAGE_PWM)");
            return;
        }
        suivi = SUIVI_ATTENTE;
        return;
    }
    estimer(TETE);
    if (suivi == SUIVI_ATTENTE) {
        if (!TETE.vu) return;
        suivi = SUIVI_ROULE; t_vue = t; t_depart = t;
        signaler(sans_moteur ? "M ligne vue : deplacer la ligne, regarder les vitesses des roues (S pour finir)" : "N ligne trouvee : depart");
    }
    const float dv_max = braq_max / 100.0f;   // m/s
    float cible;
    if (TETE.vu) {
        t_vue = t;
        if (fabsf(TETE.e) > 4.0f) cote = TETE.e > 0 ? 1 : -1;
        if (!vu_prec) e_prec = TETE.e;
        deriv += ((TETE.e - e_prec) / dt - deriv) * (1.0f - expf(-dt / 0.02f));
        e_prec = TETE.e;
        float ae = fabsf(TETE.e);
        float e_p = (zone_douce > 0 && ae < zone_douce) ? TETE.e * ae / zone_douce : TETE.e;
        float pid = (kp * e_p + ki * integ + kd * deriv) / 100.0f;
        if (fabsf(pid) < dv_max || pid * TETE.e < 0) integ += TETE.e * dt;   // pas d'integration en butee
        if (ki > 0) integ = constrain(integ, -braq_max / ki, braq_max / ki);
        cible = (kp * e_p + ki * integ + kd * deriv) / 100.0f;
    } else {
        cible = dv_max * braq_perdu / 100.0f * cote;
        if (!sans_moteur && t - t_vue > PERTE_MAX_MS) { arreter_conduite(); signaler("N ligne perdue : arret (renvoyer N)"); return; }
        if (sans_moteur) cible = dv;
    }
    if (!TETE.vu && vu_prec) pertes++;
    vu_prec = TETE.vu;
    cible = constrain(cible, -dv_max, dv_max);
    dv += (cible - dv) * (1.0f - expf(-dt / tau_dir));
    dv_moy += (dv - dv_moy) * (1.0f - expf(-dt / 0.4f));

    // vitesse (m/s) : loi de la simulation (etude_nez.py) : v = v_max / (1 + ralent. x |dv| / v_max)
    float vc;
    if (TETE.vu) {
        float adv = loi_vitesse >= 0.5f ? fabsf(dv_moy) : fabsf(dv);
        vc = v_max / (1.0f + braq_lent / 100.0f * adv / max(v_max, 0.05f));
        vc = max(vc, v_min);
        vc = min(vc, v_max - (v_max - v_min) * min(1.0f, fabsf(TETE.e) / ecart_lent));
    } else vc = v_perdu;
    if (vc > v_cmd) v_cmd = min(vc, v_cmd + accel * dt); else v_cmd = vc;
    v_g = v_cmd + SIGNE_VIRAGE * dv / 2;
    v_d = v_cmd - SIGNE_VIRAGE * dv / 2;
    if (sans_moteur) moteurs_couper();
    else if (t - t_depart < (unsigned long)coup_ms) { roue_pwm(true, (int)pwm_max); roue_pwm(false, (int)pwm_max); }   // coup de pouce
    else { roue_vitesse(true, v_g); roue_vitesse(false, v_d); }

    static unsigned long dernier_pas = 0, pire = 0;
    if (dernier_pas) pire = max(pire, t - dernier_pas);
    dernier_pas = t;
    if ((long)(t - prochain_aff) >= 0) {
        prochain_aff = t + 200;
        char cs[64]; int k = 0;
        for (int i = 0; i < N_CAPT; i++) k += snprintf(cs + k, sizeof(cs) - k, "%d%s ", TETE.brut[i], TETE.noir[i] ? "*" : "");
        Serial.printf("N ligne %+5.1f mm%s dv %+4.0f cm/s (P %+4.0f I %+4.0f D %+4.0f) v %.2f | roues G %+.2f D %+.2f m/s | capteurs (* = noir) %s| pertes %d | pas max %lu ms\n",
                      TETE.e, TETE.vu ? "" : "(-)", dv * 100, kp * TETE.e, ki * integ, kd * deriv, v_cmd, v_g, v_d, cs, pertes, pire);
        pire = 0;
    }
}

// ======================================================================== BRAS (copie de bras_robot du 04/12, sans changement)
enum Mode { LIBRE, TRAJET, RESEAU, DEPOT, REBOURS };
enum Suite { FIN_RIEN, FIN_HOME, FIN_RESEAU };
Mode mode = LIBRE;
bool au_home = false;      // bras immobile en Home
bool mission = false;      // mission (bouton 1) en cours, jusqu'au retour en Home
bool histo_valide = false; // le bras est sur le chemin du reseau : le retour sur passe par l'historique

// Trajet : suite de postures rejointes en douceur (tous les servos ensemble, ou un seul si servo >= 0).
struct Etape { float q[N_BRAS]; unsigned long ms; int servo; };
const int N_ETAPES_MAX = 16;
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

static void finir_home() {
    mode = LIBRE;
    au_home = true;
    histo_valide = false;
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
int pwm_man = 0;          // conduite manuelle (application) : PWM signee (+ = avance)
float virage_man = 0;     // -1 (a gauche) .. +1 (a droite)

static bool conduite_refusee() {
    if (!mission) return false;
    if (millis() - dernier_refus > 1000) { dernier_refus = millis(); signaler("Mission en cours : S pour tout arreter, H pour ramener le bras"); }
    return true;
}
// Conduite manuelle : la roue exterieure au virage garde la PWM, l'interieure ralentit (a fond : elle s'arrete).
static void appliquer_manuel() {
    int a = abs(pwm_man), sg = pwm_man >= 0 ? 1 : -1;
    float k = constrain(virage_man, -1.0f, 1.0f) * SIGNE_VIRAGE;
    int g = lroundf(a * (k < 0 ? 1.0f + k : 1.0f)), d = lroundf(a * (k > 0 ? 1.0f - k : 1.0f));
    roue_pwm(true, sg * g); roue_pwm(false, sg * d);
}
static void commande_direction(int n) {
    if (conduite_refusee()) return;
    suivi = SUIVI_OFF;
    virage_man = (constrain(n, 10, 170) - 90) / 80.0f;
    if (fabsf(virage_man) < 0.05f) virage_man = 0;
    appliquer_manuel();
}

// ---- reglages : memes cases et memes commandes que bras_robot (sens pour le kart : voir le tableau en tete)
Preferences memoire;
float *const REGLAGE[] = {&kp, &ki, &kd, &tau_dir, &vit_servo, &v_max, &v_min, &braq_lent, &ecart_lent, &v255, &braq_max,
                          &pwm_max, &pwm_mini, &coup_ms, &zone_douce, &loi_vitesse, &braq_perdu, &v_perdu};
const char *NOM_REGLAGE[] = {"kp", "ki", "kd", "tau", "vservo", "vmax", "vmin", "brqlent", "ecalent", "v255", "brqmax",
                             "pwmmax", "pwmmin", "coupms", "zone", "loiv", "brqperdu", "vperdu"};
const int N_REGLAGES = sizeof(REGLAGE) / sizeof(REGLAGE[0]);
float reglage_code[N_REGLAGES];
const char *const ESPACE_NVS = "kart";   // memoire a part : les reglages du robot a roue directrice ne sont pas melanges

static void repondre(const char *fmt, ...) {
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
    braq_lent = constrain(braq_lent, 0.0f, 300.0f); braq_max = constrain(braq_max, 10.0f, 200.0f);
    ecart_lent = constrain(ecart_lent, 2.0f, 200.0f); v255 = constrain(v255, 0.1f, 3.0f);
}
static void envoyer_reglages() {
    repondre("R %.3f %.3f %.3f %.3f %.0f %.2f %.2f %.1f %.1f %.2f %.0f %.0f %.0f %.0f %.1f %.0f %.0f %.2f", kp, ki, kd, tau_dir, vit_servo,
             v_max, v_min, braq_lent, ecart_lent, v255, braq_max, pwm_max, pwm_mini, coup_ms, zone_douce, loi_vitesse, braq_perdu, v_perdu);
}
static bool reglages_charger() {
    memoire.begin(ESPACE_NVS, true);
    bool ok = memoire.isKey("kp");
    if (ok) for (int i = 0; i < N_REGLAGES; i++) *REGLAGE[i] = memoire.getFloat(NOM_REGLAGE[i], *REGLAGE[i]);
    memoire.end();
    borner_reglages();
    return ok;
}
static void commande_reglage(char *l) {
    while (*l == ' ') l++;
    char c = l[0];
    if (c == 'G') {
        sscanf(l + 1, "%f %f %f %f %f", &kp, &ki, &kd, &tau_dir, &vit_servo);
        borner_reglages(); integ = 0;
        repondre("G kp %.2f ki %.2f kd %.3f (cm/s par mm) lissage %.3f s", kp, ki, kd, tau_dir);
    } else if (c == 'T') {
        sscanf(l + 1, "%f %f %f %f %f", &v_max, &v_min, &braq_lent, &ecart_lent, &braq_max);
        borner_reglages(); integ = 0;
        repondre("T v_max %.2f m/s (PWM %d) v_min %.2f m/s (PWM %d) ralent. virage %.0f %% ecart_lent %.0f mm dv_max %.0f cm/s",
                 v_max, pwm_pour(v_max), v_min, pwm_pour(v_min), braq_lent, ecart_lent, braq_max);
    } else if (c == 'E') {
        sscanf(l + 1, "%f %f %f %f %f %f %f", &pwm_max, &pwm_mini, &coup_ms, &zone_douce, &loi_vitesse, &braq_perdu, &v_perdu);
        borner_reglages();
        repondre("E pwm_max %.0f pwm_mini %.0f coup %.0f ms zone %.1f mm loi %.0f perdu %.0f %% v_perdu %.2f",
                 pwm_max, pwm_mini, coup_ms, zone_douce, loi_vitesse, braq_perdu, v_perdu);
    } else if (c == 'K') {
        sscanf(l + 1, "%f", &v255); borner_reglages();
        repondre("K vitesse a PWM 255 : %.2f m/s -> v_max = PWM %d, v_min = PWM %d", v255, pwm_pour(v_max), pwm_pour(v_min));
    } else if (c == 'W') {
        memoire.begin(ESPACE_NVS, false);
        for (int i = 0; i < N_REGLAGES; i++) memoire.putFloat(NOM_REGLAGE[i], *REGLAGE[i]);
        memoire.end();
        repondre("W reglages memorises (Z = valeurs du programme)");
    } else if (c == 'Z') {
        memoire.begin(ESPACE_NVS, false); memoire.clear(); memoire.end();
        for (int i = 0; i < N_REGLAGES; i++) *REGLAGE[i] = reglage_code[i];
        integ = 0;
        repondre("Z retour aux reglages du programme");
    } else if (c != '?') { repondre("reglage inconnu : %s", l); return; }
    envoyer_reglages();
}

char reglage_bt[80];
int n_reglage = -1;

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
        else if (c == '1') lancer_mission();
        return;
    }
    char en_cours = trame;
    int n = nb_chiffres > 0 ? valeur : -1;
    trame = 0;
    if (en_cours == 'O' && n >= 0) commande_direction(n);
    switch (c) {
        case 'S': pwm_man = 0; virage_man = 0; tout_arreter("S arret"); break;
        case 'N': if (!conduite_refusee()) { pwm_man = 0; lancer_suivi(false); } break;
        case 'H': aller_home(); break;
        case 'V': case 'O': trame = c; valeur = nb_chiffres = 0; debut_trame = millis(); break;
        case 'A': case 'B':
            if (en_cours == 'V' && n >= 0 && !conduite_refusee()) {
                suivi = SUIVI_OFF;
                pwm_man = (c == 'A' ? 1 : -1) * constrain(n, 0, (int)pwm_max);
                appliquer_manuel();
            }
            break;
        default: break;
    }
}

static void etat_complet() {
    lire_rangee(TETE);
    Serial.printf("P %lu ms, mode %d, mission %d, home %d, suivi %d, capteurs", millis(), (int)mode, mission, au_home, (int)suivi);
    for (int i = 0; i < N_CAPT; i++) Serial.printf(" %d", TETE.brut[i]);
    Serial.println();
    servos_diagnostic(Serial);
}

static void test_moteurs() {   // A : chaque roue en avant 1 s (kart sur cale)
    tout_arreter("A test des moteurs : roue GAUCHE en avant 1 s, puis roue DROITE en avant 1 s");
    int p = max(BALAYAGE_PWM, (int)pwm_mini + 30);
    roue_pwm(true, p); delay(1000); moteurs_couper(); delay(500);
    roue_pwm(false, p); delay(1000); moteurs_couper();
    signaler("A fini : une roue a l'envers -> MOTEUR_G_INVERSE / MOTEUR_D_INVERSE ; mauvaise roue en premier -> echanger les moteurs");
}

static void ligne_usb(char *l) {
    int i;
    float d;
    if (l[0] == 'J' && sscanf(l + 1, "%d %f", &i, &d) == 2 && i >= 0 && i < N_BRAS) {
        tout_arreter("J : bras fige");
        au_home = false;
        bras_poser(i, servo_q(i, servo_degres(i, bras_consigne(i)) + d));
        Serial.printf("J %s : %.1f degres servo\n", NOM_SERVO[i], servo_degres(i, bras_consigne(i)));
    } else if (l[0] == 'D' && sscanf(l + 1, "%d %f", &i, &d) == 2 && i >= 0 && i < N_BRAS) {
        tout_arreter("D : bras fige");
        au_home = false;
        ACTIF[i] = true;
        bras_poser(i, servo_q(i, constrain(d, ANGLE_MIN, ANGLE_MAX)));
        Serial.printf("D %s actif : %.1f degres servo\n", NOM_SERVO[i], servo_degres(i, bras_consigne(i)));
    } else if (l[0] == 'G' || l[0] == 'T' || l[0] == 'K' || l[0] == 'E' || ((l[0] == 'W' || l[0] == 'Z') && !l[1])) {
        for (char *p = l; *p; p++) if (*p == ',') *p = '.';
        commande_reglage(l);
    } else if (l[0] == 'M' && !l[1]) {
        if (!conduite_refusee()) lancer_suivi(true);
    } else if (l[0] == 'A' && !l[1]) {
        if (!conduite_refusee()) test_moteurs();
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
    const int sorties[] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
    for (int p : sorties) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    Serial.begin(115200);
    servos_demarrer();
    moteur_g.attachPin(PIN_ENA, FREQ_MOTEUR_HZ, 8);
    moteur_d.attachPin(PIN_ENB, FREQ_MOTEUR_HZ, 8);
    moteurs_couper();
    for (int j = 0; j < 4; j++) {
        Q_DEPART_RESEAU[j] = Q_REPOS[j];
        bas_reseau[j] = servo_borne(j, -10.0f);
        haut_reseau[j] = servo_borne(j, 10.0f);
    }
    Q_DEPART_RESEAU[PINCE] = SERVO_OUVERT;
    const int ordre[N_BRAS] = {PINCE, POIGNET, COUDE, EPAULE, BASE};
    for (int k = 0; k < N_BRAS; k++) {
        bras_poser(ordre[k], Q_HOME[ordre[k]]);
        if (ACTIF[ordre[k]]) delay(400);
    }
    au_home = true;
    for (int i = 0; i < N_REGLAGES; i++) reglage_code[i] = *REGLAGE[i];
    bool memorises = reglages_charger();
    SerialBT.begin("Bras_ESP32_Robot");
    Serial.println("KART pret : O, V..A/B, S, H, N, 1, {reglages} (USB : A, M, J, D, C, X, L, G, T, K, E, W, Z, P)");
    Serial.println(memorises ? "Reglages MEMORISES charges (Z pour revenir a ceux du programme) :" : "Reglages du programme :");
    envoyer_reglages();
}

void loop() {
    while (SerialBT.available() > 0) traiter_octet((char)SerialBT.read());
    lire_usb();
    if (trame == 'O' && nb_chiffres > 0 && millis() - debut_trame > 30) { commande_direction(valeur); trame = 0; }
    if (trame && millis() - debut_trame > 200) trame = 0;

    static bool connecte_avant = false;
    bool connecte = SerialBT.hasClient();
    if (connecte_avant && !connecte) { pwm_man = 0; tout_arreter("Bluetooth perdu : arret"); }
    connecte_avant = connecte;

    unsigned long t = millis();
    if ((mode == RESEAU || mode == REBOURS) && (long)(t - prochain_reseau) >= 0) {
        prochain_reseau = t + PERIODE_RESEAU_MS;
        if (mode == RESEAU) pas_reseau(); else pas_rebours();
    }
    if (mode == DEPOT && t - debut_depot >= PAUSE_DEPOT_MS) {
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
        servos_lisser(PERIODE_BRAS_MS * 1e-3f);
    }
    if (suivi != SUIVI_OFF && (long)(t - prochain_suivi) >= 0) { prochain_suivi = t + PERIODE_SUIVI_MS; pas_suivi(); }
}
