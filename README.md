# Asservissement en position d'un actionneur en alliage à mémoire de forme

> Une masse est suspendue à un ressort en nickel-titane. Chauffé par effet Joule, le ressort se contracte et la masse monte. Le but : placer la masse à la hauteur voulue, au millimètre, en réglant la puissance de chauffe.

<p align="center">
  <img src="docs/img/banc.jpg" width="62%" alt="Banc d'essai de l'actionneur AMF">
  <img src="docs/img/banc_essai.gif" width="27%" alt="La masse monte quand le ressort chauffe">
</p>

**Projet ACE (Actionneurs, Capteurs et Énergie) · ENIB, 4e année · projet d'équipe · soutenu le 16 décembre 2026**
`STM32F411` `C` `KiCad` `AD623` `MOSFET IRLZ34N` `VL53L0X` `PWM` `correcteur PI` `Python` `Tkinter` `Matplotlib`

---

## Résultats

| Critère | Objectif | Montée (91 → 137 mm) | Descente (137 → 93 mm) |
|---|---|---|---|
| Temps de réponse | le plus court possible | **21,3 s** | **20,5 s** |
| Dépassement | ≤ 10 % | **5,8 %** | **5,6 %** |
| Erreur statique | ± 2 mm | **0,6 mm** | **0,5 mm** |

Réglage retenu : **Kp = 8 %/mm, Ki = 1,5**. Moyennes sur 2 essais en montée et 9 en descente. En montée, la commande reste saturée à 100 % pendant environ 18 s sur 21 : c'est la puissance de chauffe qui limite la rapidité, pas le correcteur.

![L'IHM pendant un essai](docs/img/ihm_essai.gif)

## Comment ça marche

![Schéma fonctionnel](docs/img/schema_fonctionnel.png)

Toutes les **50 ms**, la carte STM32 :

1. lit la position de la masse avec le télémètre laser **VL53L0X** (I²C) ;
2. mesure la tension et le courant du ressort, puis calcule la puissance ;
3. calcule la commande du **correcteur PI**, bornée entre 0 et 100 %, avec **anti-saturation** ;
4. applique le rapport cyclique au MOSFET en **PWM à 1 kHz** et envoie une trame au PC.

**Chaîne de mesure du courant** : un shunt de 0,05 Ω ne donne que 60 à 75 mV. Un amplificateur d'instrumentation **AD623** (gain 11) le porte à un niveau lisible par l'ADC, et un filtre RC de 16 Hz en extrait la valeur moyenne.

**Sécurités** : coupure logicielle au-delà de 1,54 A, arrêt si le capteur est perdu plus de 500 ms, arrêt d'urgence par l'IHM ou par le bouton de la Nucleo.

<p align="center">
  <img src="docs/img/routage_kicad.png" height="260" alt="Routage KiCad">
  <img src="docs/img/carte_soudee.jpg" height="260" alt="Carte réalisée">
</p>

*De la CAO à la carte : routage KiCad double face (ERC et DRC sans erreur), puis la carte soudée.*

## Ce que j'ai réalisé : le choix et le réglage du correcteur

J'ai pris en charge **la partie correcteur**, de la théorie jusqu'à la confrontation avec les mesures :

- **Pourquoi un PI.** Un correcteur proportionnel seul laisse une erreur : pour tenir la masse en l'air, il faut une puissance non nulle, donc un écart non nul. Le terme intégral trouve seul cette puissance et annule l'erreur. Pas de terme dérivé : le capteur est bruité et le système thermique est lent.
- **Trois critères pour juger un essai** : dépassement inférieur ou égal à 10 %, temps de réponse le plus court possible, erreur statique dans ± 2 mm (la précision du capteur).
- **Prévision avant les essais.** Avec un correcteur P seul, l'erreur finale vaut ε = u_m / Kp, où u_m (≈ 48 %) est la commande nécessaire pour tenir la masse. Au-delà de Kp ≈ 2,3, la commande sature au départ de l'échelon et le système ne va plus plus vite.
- **Gains de départ** : Kp = 6 et Ki = Kp / τ ≈ 1,5, avec une constante de temps τ ≈ 4 s estimée.

<p align="center">
  <img src="docs/img/prevision_P_seul.png" width="48%" alt="Prévision de l'erreur du correcteur P seul">
  <img src="docs/img/resultats.png" width="48%" alt="Mesures superposées à la théorie">
</p>

J'ai aussi participé à l'intégration du système et aux essais sur le banc.

**Ce que les mesures ont confirmé** : avec P seul, l'erreur suit bien la loi en 1/Kp (25,8, puis 12,2, 8,0 et 5,5 mm pour Kp = 2, 4, 6 et 8). L'écart à Kp = 1 (57 mm, la masse ne monte pas) vient de l'hystérésis de l'alliage. Avec Kp = 8, toutes les valeurs de Ki entre 0,75 et 3 respectent les critères ; Ki = 0,25 est trop lent (39 s).

Projet encadré par Jean-Matthieu Bourgeot (ENIB).

## Contenu du dépôt

```text
├── firmware/ips_vl53_final/   projet STM32CubeIDE (Nucleo-F411RE) : Core/Src/main.c contient la boucle et le PI
├── ihm/                       interface PC en Python : courbes, réglage de Kp et Ki en direct, export CSV
├── essais/                    mesures exportées par l'IHM (un essai par ligne)
└── docs/img/                  photos, schémas et courbes
```

## Utilisation

1. Ouvrir `firmware/ips_vl53_final/ips_vl53_final.ioc` dans STM32CubeIDE, qui régénère les pilotes ST (`Drivers/`, non inclus dans le dépôt), puis compiler et flasher la Nucleo-F411RE.
2. Installer l'IHM : `pip install -r ihm/requirements.txt`.
3. Lancer `python ihm/ihm_amf.py`, choisir le port *STLink Virtual COM Port*, puis **Connecter**.

La carte démarre à l'arrêt (PWM 0 %). Le protocole série est décrit dans [ihm/LISEZMOI.md](ihm/LISEZMOI.md).

## Limites et suites

- La voie de mesure de tension sous-estime la valeur réelle (0,43 V lus pour environ 2 V) : elle est à recalibrer, et la puissance affichée est donc trop faible. La mesure du courant, elle, est validée.
- La descente dépend du refroidissement naturel. Pistes : un ventilateur, des gains différents en montée et en descente, une diode de roue libre, un modèle qui tienne compte de l'hystérésis.
