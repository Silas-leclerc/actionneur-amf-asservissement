/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Asservissement en position d'un ressort AMF (VL53L0X + PI)
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vl53l0x_api.h"        // inclut aussi vl53l0x_platform.h (capteur, VL53L0XDevs...)
#include <stdbool.h>
#include <stdio.h>              // snprintf
#include <stdlib.h>             // atof
#include <string.h>             // strlen, memset
#include <ctype.h>              // toupper, isdigit
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* ---------- Réglages de la boucle ---------- */
#define TE_MS           50U      // Période d'échantillonnage en ms
#define TE              (TE_MS / 1000.0f)  // ... en secondes, pour l'intégrale
#define COMMANDE_MAX    100.0f   // Commande max en % (mettre 90.0f pour garder une marge)
#define COMMANDE_MIN    0.0f
#define POSITION_MIN    20.0f    // Consigne et mesure acceptées (mm)
#define POSITION_MAX    350.0f

/* Sens de l'erreur.
 * +1 : chauffer doit FAIRE AUGMENTER la distance mesurée par le capteur.
 * -1 : chauffer doit FAIRE DIMINUER la distance (capteur placé au-dessus de la masse).
 * Si la commande part à 100 % et que la masse s'éloigne de la consigne, change le signe. */
#define SENS_ERREUR     (+1.0f)

/* ---------- Sécurités ---------- */
#define TIMEOUT_CAPTEUR_MS  500U   // en AUTO : plus de mesure valide depuis 500 ms -> arrêt chauffe
/* Courant max autorisé dans le ressort. ATTENTION : la mesure sature vers
 * 3,3 V / (GAIN_COURANT x R_SHUNT) ≈ 6,0 A, donc I_MAX doit rester en dessous.
 * À régler d'après la fiche du fil AMF (courant de chauffe recommandé). */
#define I_MAX               1.54f   // A
#define NB_DEPASSEMENTS_MAX 3      // échantillons consécutifs au-dessus de I_MAX avant défaut

/* ---------- Conversion des mesures ADC ---------- */
#define ADC_RESOLUTION  4095.0f  // 12 bits
#define VREF            3.3f

/* Gains réels réglés sur TA carte (valeurs fixées directement, pas recalculées
 * depuis une formule Rg) : */
#define GAIN_TENSION    1.0f     // gain 1 : ampli sur le ressort (A0)
#define GAIN_COURANT    11.0f    // gain 11 : ampli sur le shunt (A1)
#define R_SHUNT         0.05f    // Ω
#define NB_MOYENNE      32       // lectures par voie à chaque période, puis moyenne

/* ---------- Modes de fonctionnement ---------- */
typedef enum {
    MODE_STOP   = 0,   // PWM à 0 %, rien ne chauffe (mode au démarrage)
    MODE_MANUEL = 1,   // boucle ouverte : PWM imposée par l'IHM (identification)
    MODE_AUTO   = 2,   // boucle fermée : correcteur PI sur la position
    MODE_DEFAUT = 3    // sécurité déclenchée : PWM à 0 % jusqu'à acquittement ("R")
} Mode_t;

typedef enum {
    DEFAUT_AUCUN        = 0,
    DEFAUT_CAPTEUR      = 1,   // plus de mesure de position valide en AUTO
    DEFAUT_SURINTENSITE = 2,   // courant > I_MAX
    DEFAUT_BOUTON       = 3    // bouton bleu (arrêt d'urgence)
} Defaut_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// Réception UART par interruption : un octet à la fois, ligne complète dans rx_ligne
static uint8_t rx_octet;
static char rx_buffer[32];
static uint8_t rx_index = 0;
static char rx_ligne[32];
static volatile bool rx_ligne_prete = false;

// Mesures électriques (valeurs réelles, pas les volts sur les broches)
uint16_t adc_tension_raw = 0;
uint16_t adc_courant_raw = 0;
float tension = 0.0f;     // V aux bornes du ressort
float courant = 0.0f;     // A dans le ressort
float puissance = 0.0f;   // W
float offset_tension = 0.0f;   // V lus sur A0 quand la tension du ressort est nulle
float offset_courant = 0.0f;   // V lus sur A1 quand le courant est nul

// Capteur
int status = 0;
uint16_t position_courante = 0;   // mm
uint8_t capteur_ok = 0;           // 1 si la dernière mesure était valide
uint32_t t_derniere_mesure_ok = 0;

// Mode et sécurités
Mode_t mode = MODE_STOP;          // on démarre TOUJOURS sans chauffer
Defaut_t defaut = DEFAUT_AUCUN;
uint8_t nb_depassements = 0;

// Asservissement PI
float consigne = 150.0f;          // mm
float integrale = 0.0f;
float commande = 0.0f;            // % réellement appliqué (0..100)
float commande_manuelle = 0.0f;   // % demandé en mode MANUEL
uint16_t commande_pwm = 0;        // valeur écrite dans TIM3 (0..ARR)

// Gains du correcteur PI : valeurs au démarrage, modifiables depuis l'IHM (KP / KI)
float Kp = 6.0f;
float Ki = 1.50f;

char msg3[96];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Lit un canal ADC (conversion unique, en attente active)
uint16_t ADC_Read_Channel(ADC_HandleTypeDef* hadc, uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    uint16_t valeur = 0;

    sConfig.Channel = channel;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
    HAL_ADC_ConfigChannel(hadc, &sConfig);

    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10) == HAL_OK)
    {
        valeur = (uint16_t)HAL_ADC_GetValue(hadc);
    }
    HAL_ADC_Stop(hadc);
    return valeur;
}

// Envoie une chaîne sur l'UART (bloquant : ~5 ms pour une trame complète à 115200 bauds)
static void UART_Envoyer(const char *txt)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)txt, (uint16_t)strlen(txt), 50);
}

// Écrit un float avec 2 décimales sans %f (printf des float désactivé par défaut avec newlib-nano)
static void Float_Vers_Texte(char *dst, size_t taille, float x)
{
    int32_t c = (int32_t)(x * 100.0f + (x >= 0.0f ? 0.5f : -0.5f));
    const char *signe = (c < 0) ? "-" : "";
    if (c < 0) c = -c;
    snprintf(dst, taille, "%s%ld.%02ld", signe, (long)(c / 100), (long)(c % 100));
}

// Applique un pourcentage de chauffe (0..100 %) au PWM du MOSFET
static void Appliquer_Commande(float pct)
{
    if (pct > COMMANDE_MAX) pct = COMMANDE_MAX;
    if (pct < COMMANDE_MIN) pct = COMMANDE_MIN;
    commande = pct;

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
    commande_pwm = (uint16_t)((pct / 100.0f) * (float)arr);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, commande_pwm);
}

// P,<Kp>,<Ki>,<consigne mm>,<I_MAX A>,<Te ms>,<pos min>,<pos max>
static void Envoyer_Parametres(void)
{
    char kp[16], ki[16], im[16];
    Float_Vers_Texte(kp, sizeof(kp), Kp);
    Float_Vers_Texte(ki, sizeof(ki), Ki);
    Float_Vers_Texte(im, sizeof(im), I_MAX);
    snprintf(msg3, sizeof(msg3), "P,%s,%s,%d,%s,%u,%d,%d\r\n",
             kp, ki, (int)consigne, im, (unsigned)TE_MS,
             (int)POSITION_MIN, (int)POSITION_MAX);
    UART_Envoyer(msg3);
}

// D,<t ms>,<position mm>,<consigne mm>,<commande % x10>,<tension mV>,<courant mA>,<mode>,<capteur_ok>,<defaut>,<puissance mW>
static void Envoyer_Trame(void)
{
    snprintf(msg3, sizeof(msg3), "D,%lu,%u,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
             (unsigned long)HAL_GetTick(),
             (unsigned)position_courante,
             (int)consigne,
             (int)(commande * 10.0f + 0.5f),
             (int)(tension * 1000.0f + 0.5f),
             (int)(courant * 1000.0f + 0.5f),
             (int)mode, (int)capteur_ok, (int)defaut,
             (int)(puissance * 1000.0f + 0.5f));
    UART_Envoyer(msg3);
}

// Coupe la chauffe et passe en défaut (acquittement par "R" depuis l'IHM)
static void Declencher_Defaut(Defaut_t d)
{
    static const char *noms[] = { "AUCUN", "CAPTEUR", "SURINTENSITE", "BOUTON" };

    Appliquer_Commande(0.0f);
    mode = MODE_DEFAUT;
    defaut = d;
    snprintf(msg3, sizeof(msg3), "!DEFAUT %s\r\n", noms[d]);
    UART_Envoyer(msg3);
}

// Passage en AUTO sans à-coup : l'intégrale est initialisée pour que le PI
// reparte de la commande actuelle (sinon la masse chute au changement de mode)
static void Passer_En_Auto(void)
{
    float erreur = SENS_ERREUR * (consigne - (float)position_courante);

    if (Ki > 0.0f)
    {
        integrale = (commande - Kp * erreur) / Ki;
        // la part intégrale seule doit rester dans [0 ; COMMANDE_MAX]
        if (integrale * Ki > COMMANDE_MAX) integrale = COMMANDE_MAX / Ki;
        if (integrale < 0.0f) integrale = 0.0f;
    }
    else
    {
        integrale = 0.0f;
    }

    t_derniere_mesure_ok = HAL_GetTick();   // laisse au capteur le temps de répondre
    mode = MODE_AUTO;
}

// Nouvelle consigne en mm. L'intégrale est conservée : c'est elle qui "porte"
// la masse en régime établi, la remettre à 0 ferait chuter la masse.
static void Changer_Consigne(float v)
{
    if (v >= POSITION_MIN && v <= POSITION_MAX)
    {
        consigne = v;
        snprintf(msg3, sizeof(msg3), "#OK consigne=%d mm\r\n", (int)consigne);
    }
    else
    {
        snprintf(msg3, sizeof(msg3), "#ERR consigne hors [%d ; %d] mm\r\n",
                 (int)POSITION_MIN, (int)POSITION_MAX);
    }
    UART_Envoyer(msg3);
}

/* Traite une ligne reçue de l'IHM (terminée par \n) :
 *   C<mm>   nouvelle consigne       (ex. "C180" ; un nombre seul "180" marche aussi)
 *   A       mode AUTO (boucle fermée PI)
 *   M<%>    mode MANUEL, PWM imposée (ex. "M25" = 25 %)
 *   S       STOP (PWM à 0 %)
 *   R       acquitter un défaut
 *   ?       renvoyer les paramètres (ligne "P,...")
 *   KP<v>   nouveau gain proportionnel (ex. "KP8")
 *   KI<v>   nouveau gain intégral      (ex. "KI1.5")                       */
void UART_Traiter_Ligne(void)
{
    if (!rx_ligne_prete)
        return;

    char ligne[sizeof(rx_ligne)];
    memcpy(ligne, rx_ligne, sizeof(ligne));   // copie avant de libérer le tampon de réception
    rx_ligne_prete = false;

    char *p = ligne;
    while (*p == ' ') p++;
    char cmd = (char)toupper((unsigned char)*p);

    switch (cmd)
    {
    case 'C':
        Changer_Consigne((float)atof(p + 1));
        break;

    case 'A':
        if (mode == MODE_DEFAUT)
        {
            UART_Envoyer("#ERR acquitter le defaut (R) avant\r\n");
        }
        else
        {
            Passer_En_Auto();
            UART_Envoyer("#OK mode AUTO\r\n");
        }
        break;

    case 'M':
        {
            float valeur = (float)atof(p + 1);
            if (valeur < COMMANDE_MIN) valeur = COMMANDE_MIN;
            if (valeur > COMMANDE_MAX) valeur = COMMANDE_MAX;
            commande_manuelle = valeur;
            if (mode == MODE_DEFAUT)
            {
                UART_Envoyer("#ERR acquitter le defaut (R) avant\r\n");
            }
            else
            {
                char txt[16];
                mode = MODE_MANUEL;
                Float_Vers_Texte(txt, sizeof(txt), commande_manuelle);
                snprintf(msg3, sizeof(msg3), "#OK mode MANUEL %s %%\r\n", txt);
                UART_Envoyer(msg3);
            }
        }
        break;

    case 'S':
        if (mode != MODE_DEFAUT) mode = MODE_STOP;
        Appliquer_Commande(0.0f);
        UART_Envoyer("#OK mode STOP\r\n");
        break;

    case 'R':
        if (mode == MODE_DEFAUT)
        {
            defaut = DEFAUT_AUCUN;
            nb_depassements = 0;
            mode = MODE_STOP;
            UART_Envoyer("#OK defaut acquitte, mode STOP\r\n");
        }
        else
        {
            UART_Envoyer("#OK aucun defaut\r\n");
        }
        break;

    case '?':
        Envoyer_Parametres();
        break;

    case 'K':   // KP<valeur> ou KI<valeur> : nouveau gain du correcteur PI
        {
            char quoi = (char)toupper((unsigned char)p[1]);
            float v = (float)atof(p + 2);
            if ((quoi == 'P' || quoi == 'I') && v >= 0.0f && v <= 100.0f)
            {
                if (quoi == 'P') Kp = v;
                else             Ki = v;
                // En AUTO, on recale l'intégrale pour que la commande ne saute pas
                if (mode == MODE_AUTO) Passer_En_Auto();
                Envoyer_Parametres();   // confirme à l'IHM les gains appliqués
            }
            else
            {
                UART_Envoyer("#ERR gain invalide\r\n");
            }
        }
        break;

    default:
        if (isdigit((unsigned char)cmd))
            Changer_Consigne((float)atof(p));
        else if (cmd != '\0')
            UART_Envoyer("#ERR commande inconnue\r\n");
        break;
    }
}

// Arrêt d'urgence, surintensité, perte capteur : coupe la chauffe si besoin
static void Verifier_Securites(void)
{
    if (mode == MODE_DEFAUT)
        return;

    // Bouton bleu B1 de la Nucleo = arrêt d'urgence (actif à l'état bas)
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET)
    {
        Declencher_Defaut(DEFAUT_BOUTON);
        return;
    }

    // Surintensité confirmée sur plusieurs échantillons (évite les pics de bruit)
    if (courant > I_MAX)
    {
        if (++nb_depassements >= NB_DEPASSEMENTS_MAX)
        {
            Declencher_Defaut(DEFAUT_SURINTENSITE);
            return;
        }
    }
    else
    {
        nb_depassements = 0;
    }

    // En AUTO, sans position valide on ne sait plus où est la masse : on coupe
    if (mode == MODE_AUTO && (HAL_GetTick() - t_derniere_mesure_ok) > TIMEOUT_CAPTEUR_MS)
    {
        Declencher_Defaut(DEFAUT_CAPTEUR);
    }
}

// LED verte LD2 : éteinte = STOP, allumée = chauffe possible, clignote = défaut
static void Mettre_A_Jour_LED(void)
{
    GPIO_PinState etat;

    if (mode == MODE_DEFAUT)
        etat = ((HAL_GetTick() / 250U) % 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    else if (mode == MODE_STOP)
        etat = GPIO_PIN_RESET;
    else
        etat = GPIO_PIN_SET;

    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, etat);
}

// Lit la tension du ressort (A0 = PA0) et le courant (A1 = PA1).
// NB_MOYENNE lectures par voie, en alternant A0 et A1, puis moyenne
// le bruit de l'ADC et l'ondulation du PWM se compensent.
void Lire_Tension_Courant(void)
{
    uint32_t somme_u = 0, somme_i = 0;

    for (int k = 0; k < NB_MOYENNE; k++)
    {
        somme_u += ADC_Read_Channel(&hadc1, ADC_CHANNEL_0);
        somme_i += ADC_Read_Channel(&hadc1, ADC_CHANNEL_1);
    }

    adc_tension_raw = (uint16_t)(somme_u / NB_MOYENNE);   // moyenne brute (0..4095)
    adc_courant_raw = (uint16_t)(somme_i / NB_MOYENNE);

    float v_a0 = (somme_u / (float)NB_MOYENNE) * VREF / ADC_RESOLUTION;   // volts sur A0
    tension = (v_a0 - offset_tension) / GAIN_TENSION;                    // volts aux bornes du ressort

    float v_a1 = (somme_i / (float)NB_MOYENNE) * VREF / ADC_RESOLUTION;   // volts sur A1
    courant = (v_a1 - offset_courant) / (GAIN_COURANT * R_SHUNT);         // ampères dans le ressort

    if (commande > 5.0f)                                     // commande > 5 %
        puissance = tension * courant / (commande / 100.0f); //   → calcul normal
    else                                                     // commande ≤ 5 % (y compris 0)
        puissance = 0.0f;                                    //   → on affiche 0
}

// Mesure les offsets des AD623. À appeler PWM à 0 % : U et I sont alors nuls,
// donc ce que lisent A0 et A1 est uniquement la tension REF des amplis.
static void Calibrer_Offsets(void)
{
    const int N = 32;              // moyenne sur 32 lectures pour éliminer le bruit
    uint32_t somme_u = 0, somme_i = 0;

    HAL_Delay(200);                // laisse le filtre RC se stabiliser à 0 %

    for (int k = 0; k < N; k++)
    {
        somme_u += ADC_Read_Channel(&hadc1, ADC_CHANNEL_0);
        somme_i += ADC_Read_Channel(&hadc1, ADC_CHANNEL_1);
        HAL_Delay(2);
    }

    offset_tension = (somme_u / (float)N) * VREF / ADC_RESOLUTION;
    offset_courant = (somme_i / (float)N) * VREF / ADC_RESOLUTION;

    // Contrôle de vraisemblance : un offset > 1 V signifie qu'un courant circulait
    // (ou un problème de câblage) -> on garde la valeur théorique de la carte
    if (offset_tension > 1.0f) offset_tension = 0.505f;
    if (offset_courant > 1.0f) offset_courant = 0.505f;

    char u[16], i[16];
    Float_Vers_Texte(u, sizeof(u), offset_tension);
    Float_Vers_Texte(i, sizeof(i), offset_courant);
    snprintf(msg3, sizeof(msg3), "#Offsets AD623 : A0=%s V  A1=%s V\r\n", u, i);
    UART_Envoyer(msg3);
}


// Correcteur PI avec anti-emballement de l'intégrale (anti-windup)
void Asservissement_PI(void)
{
    float erreur = SENS_ERREUR * (consigne - (float)position_courante);

    // On essaie d'intégrer l'erreur
    float integrale_essai = integrale + erreur * TE;
    float u = Kp * erreur + Ki * integrale_essai;

    // Saturation de la commande
    if (u > COMMANDE_MAX)
    {
        u = COMMANDE_MAX;
        // déjà au maximum : on n'accumule pas si l'erreur pousse encore vers le haut
        if (erreur < 0.0f) integrale = integrale_essai;
    }
    else if (u < COMMANDE_MIN)
    {
        u = COMMANDE_MIN;
        // déjà à 0 % : on n'accumule pas si l'erreur pousse encore vers le bas
        if (erreur > 0.0f) integrale = integrale_essai;
    }
    else
    {
        integrale = integrale_essai;
    }

    Appliquer_Commande(u);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  RangingConfig_e RangingConfig = LONG_RANGE;   // mesure en ~33 ms, compatible avec Te = 50 ms
  uint32_t last_time = 0;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */

  // 1. Sécurité : PWM démarré à 0 % (MOSFET bloqué) avant tout le reste
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);

  // 2. Réception UART par interruption (ne perd plus de caractères pendant la mesure)
  HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  HAL_UART_Receive_IT(&huart2, &rx_octet, 1);
  // 2,1 bis. Mesure des offsets des AD623 (le PWM est à 0 % depuis l'étape 1)
    Calibrer_Offsets();

  // 3. Le pilote du capteur utilise sa propre copie du bus I2C1
  XNUCLEO53L0A1_hi2c = hi2c1;

  // Les lignes commençant par '#' sont des messages texte affichés dans le journal de l'IHM
  UART_Envoyer("#Asservissement AMF - init capteur...\r\n");

  // 4. Réveil du capteur (XSHUT sur PA9 = D8), détection et réglage
  //    En cas d'échec, le programme s'arrête et envoie "JMEr-1" sur l'UART.
  ResetAndDetectSensor(0);
  SetupSingleShot(RangingConfig);

  HAL_Delay(500);

  // 5. Première mesure de position
  status = VL53L0X_PerformSingleRangingMeasurement(&VL53L0XDevs[0], &RangingMeasurementData);
  if (status == 0 && RangingMeasurementData.RangeStatus == 0)
  {
      position_courante = RangingMeasurementData.RangeMilliMeter;
      capteur_ok = 1;
      t_derniere_mesure_ok = HAL_GetTick();
  }

  // 6. Prêt, en mode STOP : la chauffe ne démarre que sur ordre de l'IHM ("A" ou "M<%>")
  UART_Envoyer("#Capteur OK - mode STOP (envoyer A pour AUTO)\r\n");
  Envoyer_Parametres();
  last_time = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    // Commande reçue de l'IHM ? (consigne, mode...)
    UART_Traiter_Ligne();

    // Échantillonnage toutes les 50 ms
    if ((HAL_GetTick() - last_time) >= TE_MS)
    {
        last_time += TE_MS;   // cadence régulière, sans dérive

        // Lecture du capteur de distance (~33 ms)
        status = VL53L0X_PerformSingleRangingMeasurement(&VL53L0XDevs[0], &RangingMeasurementData);
        if (status == 0 && RangingMeasurementData.RangeStatus == 0)
        {
            // Mesure valide uniquement : sinon on garde la dernière position connue
            uint16_t mesure = RangingMeasurementData.RangeMilliMeter;
            if (mesure < POSITION_MIN) mesure = (uint16_t)POSITION_MIN;
            if (mesure > POSITION_MAX) mesure = (uint16_t)POSITION_MAX;
            position_courante = mesure;
            capteur_ok = 1;
            t_derniere_mesure_ok = HAL_GetTick();
        }
        else
        {
            capteur_ok = 0;
        }

        // Lecture tension et courant
        Lire_Tension_Courant();

        // Arrêt d'urgence / surintensité / perte capteur
        Verifier_Securites();

        // Commande selon le mode
        switch (mode)
        {
        case MODE_AUTO:   Asservissement_PI();                    break;
        case MODE_MANUEL: Appliquer_Commande(commande_manuelle);  break;
        default:          Appliquer_Commande(0.0f);               break;
        }

        // Une trame vers l'IHM à chaque échantillon (20 par seconde)
        Envoyer_Trame();
        Mettre_A_Jour_LED();

        // Si la boucle a pris trop de retard (ex. capteur lent), on se recale
        if ((HAL_GetTick() - last_time) >= TE_MS)
            last_time = HAL_GetTick();
    }
  }
  /* USER CODE END 3 */
}




/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 49;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;            // 1 MHz / 1000 = PWM a 1 kHz, 1000 niveaux
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|RESET_VL53_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin RESET_VL53_Pin */
  GPIO_InitStruct.Pin = LD2_Pin|RESET_VL53_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Interruption USART2 : appelée par le matériel à chaque octet reçu.
 * (Ne coche PAS "USART2 global interrupt" dans CubeMX, sinon ce gestionnaire
 *  sera en double avec celui de stm32f4xx_it.c : supprime alors celui-ci.) */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* Un octet est arrivé : on construit la ligne jusqu'au retour à la ligne */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        char c = (char)rx_octet;

        if (c == '\n' || c == '\r')
        {
            if (rx_index > 0)
            {
                if (!rx_ligne_prete)   // la ligne précédente a déjà été traitée
                {
                    memcpy(rx_ligne, rx_buffer, rx_index);
                    rx_ligne[rx_index] = '\0';
                    rx_ligne_prete = true;
                }
                rx_index = 0;
            }
        }
        else if (rx_index < sizeof(rx_buffer) - 1)
        {
            rx_buffer[rx_index++] = c;
        }

        HAL_UART_Receive_IT(&huart2, &rx_octet, 1);   // on réarme pour l'octet suivant
    }
}

/* Erreur de réception (octet écrasé, bruit...) : on vide et on réarme */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        rx_index = 0;
        HAL_UART_Receive_IT(&huart2, &rx_octet, 1);
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */


