# IHM – Asservissement AMF

L'asservissement (correcteur PI) est fait **dans la carte** (`main.c`, fonction `Asservissement_PI()`).
L'IHM ne fait qu'envoyer des ordres (mode, consigne, gains) et afficher / enregistrer les mesures.

## Installation (une seule fois)
1. Installer Python 3 depuis python.org (cocher « Add python.exe to PATH »).
2. Dans ce dossier :

       pip install -r requirements.txt

## Lancer
1. Flasher le firmware `ips_vl53_final` sur la Nucleo F411RE.
2. Fermer tout terminal série (console STM32CubeIDE, PuTTY…) : un seul programme peut ouvrir le port.
3. `python ihm_amf.py`, choisir le port *STLink Virtual COM Port*, « Connecter ».

## Sécurité
- La carte démarre en **STOP** (PWM 0 %).
- **Échap**, bouton rouge de l'IHM, ou **bouton bleu B1** de la Nucleo = arrêt de la chauffe.
- Défauts (chauffe coupée, « Acquitter le défaut ») : perte capteur > 500 ms en AUTO, courant > I_MAX, bouton bleu.
- Fermer l'IHM envoie STOP à la carte.

## Protocole série (115200 bauds, 8N1, lignes ASCII terminées par `\n`)

Carte → PC, toutes les 50 ms :

    D,<t ms>,<position mm>,<consigne mm>,<commande % x10>,<tension mV>,<courant mA>,<mode>,<capteur_ok>,<defaut>

- mode : 0 STOP, 1 MANUEL, 2 AUTO, 3 DÉFAUT
- defaut : 0 aucun, 1 capteur, 2 surintensité, 3 bouton

Autres lignes : `P,<Kp>,<Ki>,<consigne>,<I_MAX>,<Te ms>,<pos min>,<pos max>`, `#…` (info), `!…` (défaut).

PC → carte :

| Commande | Effet |
|---|---|
| `C150` (ou `150`) | consigne = 150 mm |
| `A` | mode AUTO (PI de la carte) |
| `M30` | mode MANUEL, PWM = 30 % |
| `S` | STOP |
| `R` | acquitter un défaut |
| `KP6.5` / `KI1.2` | changer Kp / Ki dans la carte |
| `?` | renvoyer les paramètres |
