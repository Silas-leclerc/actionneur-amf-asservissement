# =====================================================================
#  IHM - Asservissement en position d'un ressort AMF
#  Étape 1 : connexion au port série (UART via le ST-LINK de la Nucleo)
#  Étape 2 : décodage des trames D, P, #, !DEFAUT
#  Étape 3 : fenêtre - état, valeurs, paramètres, journal
#  Étape 4 : commandes - consigne, AUTO, MANUEL, STOP, acquittement
#  Étape 5 : une seule page - état, graphe, commandes, mesures, journal
#  Étape 6 : graphe position / consigne / commande en temps réel
# =====================================================================

import bisect
import csv
import time
import tkinter as tk             # fenêtres et boutons (installé avec Python)
from tkinter import ttk          # liste déroulante (fenêtre de temps du graphe)
from tkinter import filedialog   # fenêtre "Enregistrer sous" pour l'image du graphe

from matplotlib.figure import Figure                              # le graphe
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg   # graphe dans Tkinter

import serial                    # bibliothèque pyserial : accès au port COM
import serial.tools.list_ports   # pour lister les ports COM du PC

BAUDRATE = 115200                # même vitesse que huart2 dans main.c

# True  : fausse carte (simulateur.py), pour travailler sans la Nucleo
# False : vraie Nucleo branchée en USB
SIMULATION = False

# Port COM de la Nucleo. None = recherche automatique (conseillé).
# Si la carte n'est pas trouvée, écrire son port ici, ex. PORT_MANUEL = "COM5"
PORT_MANUEL = None

# =====================================================================
#  ÉTAPE 1 : CONNEXION
# =====================================================================
def lister_ports():
    """Retourne la liste des ports COM présents, ex. ['COM3', 'COM5']."""
    return [p.device for p in serial.tools.list_ports.comports()]


def trouver_port_nucleo():
    """Cherche le port de la Nucleo (nommé 'STLink' par Windows).
    Retourne 'COMx', ou None si la carte n'est pas trouvée."""
    for p in serial.tools.list_ports.comports():
        description = (p.description or "") + (p.manufacturer or "")
        if "STLink" in description or "STMicroelectronics" in description:
            return p.device
    return None


def ouvrir_port(nom_port):
    """Ouvre le port à 115200 bauds. Retourne l'objet port, ou None si échec."""
    try:
        return serial.Serial(nom_port, BAUDRATE, timeout=0.1)
    except serial.SerialException as erreur:
        print(f"Impossible d'ouvrir {nom_port} : {erreur}")
        return None


def connecter():
    """Retourne (port, nom) : la fausse carte si SIMULATION, sinon la Nucleo."""
    if SIMULATION:
        from simulateur import CarteSimulee
        return CarteSimulee(), "SIMULATION"

    nom = PORT_MANUEL or trouver_port_nucleo()
    if nom is None:
        return None, "Nucleo introuvable"
    return ouvrir_port(nom), nom


tampon = b""   # octets reçus mais pas encore terminés par '\n'

def lire_lignes(port):
    """Lit tout ce qui est arrivé et retourne la liste des lignes COMPLÈTES.
    Un morceau de ligne pas encore terminé reste dans le tampon pour la suite."""
    global tampon
    tampon += port.read(port.in_waiting or 1)   # lit ce qui est disponible
    *lignes, tampon = tampon.split(b"\n")       # le dernier morceau est incomplet
    return [l.decode("ascii", errors="replace").strip() for l in lignes if l.strip()]


def envoyer(port, commande):
    """Envoie une commande à la carte, terminée par '\\n' (ex. 'C180', 'S', '?')."""
    port.write((commande + "\n").encode("ascii"))

# =====================================================================
#  ÉTAPE 2 : DÉCODAGE DES TRAMES
# =====================================================================
# Ordre des champs de la trame D, exactement comme Envoyer_Trame() du main.c.
CHAMPS_D = ["t_ms", "position", "consigne", "commande_x10",
            "tension_mV", "courant_mA", "mode", "capteur_ok", "defaut"]
# Champs ajoutés à la fin de la trame : lus s'ils sont présents
# (une carte avec un ancien main.c ne les envoie pas, et l'IHM marche quand même).
CHAMPS_D_EN_PLUS = ["puissance_mW"]

NOMS_MODE   = {0: "STOP", 1: "MANUEL", 2: "AUTO", 3: "DÉFAUT"}
NOMS_DEFAUT = {0: "aucun", 1: "capteur", 2: "surintensité", 3: "bouton"}


def decoder_ligne(ligne):
    """Transforme une ligne reçue en dictionnaire avec un champ 'type' :
       'D' (mesures), 'P' (paramètres), 'message', 'alerte' ou 'inconnu'.
       Retourne None si la ligne est abîmée (trame coupée, caractère faux)."""

    # --- Trame de mesures : D,t,pos,cons,cmd,U,I,mode,capteur,defaut[,P] ---
    if ligne.startswith("D,"):
        morceaux = ligne.split(",")[1:]
        if len(morceaux) < len(CHAMPS_D):
            return None                              # trame incomplète : on l'ignore
        noms = CHAMPS_D + CHAMPS_D_EN_PLUS
        try:
            brut = dict(zip(noms, [int(x) for x in morceaux[:len(noms)]]))
        except ValueError:
            return None                              # un champ n'est pas un nombre
        # Puissance calculée par la carte si elle l'envoie, sinon None (l'IHM la calculera)
        puissance = brut["puissance_mW"] / 1000.0 if "puissance_mW" in brut else None
        return {
            "type":       "D",
            "t":          brut["t_ms"] / 1000.0,         # ms  -> s
            "position":   brut["position"],              # mm
            "consigne":   brut["consigne"],              # mm
            "commande":   brut["commande_x10"] / 10.0,   # % x10 -> %
            "tension":    brut["tension_mV"] / 1000.0,   # mV -> V
            "courant":    brut["courant_mA"] / 1000.0,   # mA -> A
            "mode":       brut["mode"],
            "capteur_ok": brut["capteur_ok"],
            "defaut":     brut["defaut"],
            "puissance":  puissance,                     # mW -> W (ou None)
        }

    # --- Paramètres : P,Kp,Ki,consigne,I_MAX,Te,pos_min,pos_max ---
    if ligne.startswith("P,"):
        m = ligne.split(",")[1:]
        if len(m) < 7:
            return None
        try:
            return {"type": "P", "Kp": float(m[0]), "Ki": float(m[1]),
                    "consigne": int(m[2]), "I_MAX": float(m[3]), "Te_ms": int(m[4]),
                    "pos_min": int(m[5]), "pos_max": int(m[6])}
        except ValueError:
            return None

    # --- Alertes : défaut de sécurité ou capteur absent au démarrage ---
    if ligne.startswith("!") or ligne.startswith("JMEr"):
        return {"type": "alerte", "texte": ligne.lstrip("!")}

    # --- Messages texte de la carte (#OK..., #ERR..., infos de démarrage) ---
    if ligne.startswith("#"):
        return {"type": "message", "texte": ligne[1:]}

    return {"type": "inconnu", "texte": ligne}


# =====================================================================
#  STYLE (fond gris très clair, blocs blancs, grandes valeurs)
# =====================================================================
POLICE        = "Segoe UI"
FOND          = "#F4F5F7"
CARTE         = "#FFFFFF"
BORD_CARTE    = "#E2E4E8"
BORD_CHAMP    = "#C9CDD3"
TEXTE         = "#1F2328"
TEXTE_DOUX    = "#6B7280"
GRIS_BOUTON   = "#E9ECF1"
GRIS_INACTIF  = "#D9DCE1"
VERT, ORANGE, ROUGE = "#16A34A", "#D97706", "#DC2626"
COULEUR_MODE  = {0: "#6B7280", 1: ORANGE, 2: VERT, 3: ROUGE}

# Couleurs des courbes
C_POSITION = "#1D4ED8"        # bleu : ce que fait le système
C_CONSIGNE = "#111827"        # noir pointillé : ce qu'on lui demande
C_COMMANDE = "#0F766E"        # vert-bleu : ce que fait le correcteur
SEUIL_SAT  = 99.5             # commande >= 99,5 % : saturée en haut (chauffe max)

PERIODE_MS     = 50           # l'IHM regarde le port toutes les 50 ms
# La carte ne garde qu'UNE ligne reçue en attente (rx_ligne) : deux commandes
# envoyées coup sur coup, la 2e est perdue. On les espace donc de 100 ms
# (plus que la période de 50 ms de la boucle de la carte).
ESPACEMENT_CMD_S = 0.10
DELAI_LIAISON  = 0.5          # s sans trame D -> liaison perdue
REDESSIN_TOURS = 4            # graphe redessiné tous les 4 tours = 5 fois par seconde
HISTORIQUE_MAX = 20 * 60 * 30 # 30 min de trames à 20 par seconde
FENETRES = {"30 s": 30, "1 min": 60, "2 min": 120, "5 min": 300, "Tout": None}

# Temps pour atteindre la consigne (temps de réponse à 5 %) :
# la consigne est "atteinte" quand la position reste dans la bande
# consigne ± tolérance pendant TENUE_S. La durée retenue va du changement
# de consigne jusqu'à l'entrée dans la bande.
TOL_POURCENT = 0.05           # 5 % de l'écart de départ
TOL_MIN_MM   = 2.0            # au moins ± 2 mm (le capteur bruite d'environ ± 1 mm)
TENUE_S      = 1.0            # doit rester 1 s dans la bande pour compter
FENETRE_ERR_S = 2.0           # erreur statique = moyenne de l'erreur sur les 2 dernières s
NB_CROISEMENTS_OSC = 3        # la position franchit la bande 3 fois : elle oscille
LISSAGE_N    = 10             # critères calculés sur la position lissée sur 10 trames
                              # (0,5 s) : le bruit du capteur ne compte pas comme oscillation
C_ATTEINTE   = "#16A34A"      # repère vertical sur le graphe


def puissance_ressort(tension, courant, commande):
    """Puissance de chauffe (W). U et I mesurés sont des MOYENNES filtrées :
    U_moy x I_moy = alpha² x U x I, donc P = alpha x U x I = U_moy x I_moy / alpha.
    Sous 5 % de commande, la division par alpha n'est plus fiable : P = 0."""
    alpha = commande / 100.0
    if alpha < 0.05:
        return 0.0
    return max(0.0, tension * courant / alpha)

# =====================================================================
#  ÉTAPES 3 à 6 : FENÊTRE, COMMANDES, GRAPHE
# =====================================================================
class IHM:
    def __init__(self, racine):
        self.racine = racine
        self.racine.title("IHM - Asservissement ressort AMF")
        self.racine.configure(bg=FOND)
        self.racine.minsize(1080, 700)

        self.t_derniere_trame = None   # instant (PC) de la dernière trame D reçue
        self.t0_carte = None           # temps carte de la 1re trame, pour partir de 0 s
        self.t_carte_prec = None       # temps carte de la trame précédente (détecte un reset)
        self.parametres = None         # dernière ligne P reçue
        self.mode = None               # dernier mode reçu (None = encore inconnu)

        # Historique pour les courbes (une entrée par trame D)
        self.h = {cle: [] for cle in ("t", "position", "consigne", "commande",
                                      "tension", "courant", "puissance",
                                      "kp", "ki", "mode")}
        self.en_pause = False
        self.tours = 0
        self.rep = None                # suivi du temps pour atteindre la consigne
        self.mode_prec = None          # mode de la trame précédente
        self.consigne_prec = None      # consigne de la trame précédente
        self.attente = None            # ligne du tableau créée par de nouveaux gains,
                                       # remplie par le prochain essai
        self.t_rel = 0.0               # temps (s) de la dernière trame, depuis le début

        self.var_consigne = tk.StringVar(value="150")   # contenu du champ consigne
        self.file_cmd = []             # commandes en attente d'envoi (espacées)
        self.t_dernier_envoi = 0.0
        self._style_ttk()
        self._construire_fenetre()

        # Connexion à la carte (vraie ou simulée)
        self.port, self.nom_port = connecter()
        if self.port is None:
            self.journal(f"Connexion impossible ({self.nom_port}). "
                         "Branche la Nucleo, ferme PuTTY, puis relance.", style="alerte")
        else:
            self.journal(f"Connecté à {self.nom_port}")
            envoyer(self.port, "?")    # redemande la ligne P (paramètres)

        self.mettre_a_jour_boutons()
        self.racine.bind("<Escape>", lambda e: self.cmd_stop())   # Échap = STOP
        self.racine.protocol("WM_DELETE_WINDOW", self.fermer)
        self.boucle()                  # lance la lecture périodique du port

    # -----------------------------------------------------------------
    #  Petits outils de construction
    # -----------------------------------------------------------------
    def _style_ttk(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")    # thème qui accepte les couleurs personnalisées
        except tk.TclError:
            pass
        style.configure("Treeview", font=(POLICE, 10), rowheight=24, background=CARTE,
                        fieldbackground=CARTE, foreground=TEXTE, borderwidth=0)
        style.configure("Treeview.Heading", font=(POLICE, 9, "bold"),
                        background=GRIS_BOUTON, foreground=TEXTE_DOUX, relief="flat")
        style.map("Treeview", background=[("selected", "#DBEAFE")],
                  foreground=[("selected", TEXTE)])

    def _cadre(self, parent, titre):
        """Bloc blanc avec un titre. Retourne (cadre, contenu) : les éléments
        vont dans 'contenu' (on peut y utiliser grid, le titre est à part)."""
        cadre = tk.Frame(parent, bg=CARTE, highlightbackground=BORD_CARTE,
                         highlightcolor=BORD_CARTE,   # pas de cadre noir au clic
                         highlightthickness=1, padx=14, pady=10)
        tk.Label(cadre, text=titre, bg=CARTE, fg=TEXTE_DOUX,
                 font=(POLICE, 10, "bold")).pack(anchor="w", pady=(0, 6))
        contenu = tk.Frame(cadre, bg=CARTE)
        contenu.pack(fill="both", expand=True)
        return cadre, contenu

    def _bouton(self, parent, texte, action, couleur=None, largeur=14):
        """Bouton plat. 'couleur' : fond coloré (vert AUTO, orange MANUEL, rouge STOP)."""
        b = tk.Button(parent, text=texte, command=action, width=largeur,
                      bg=couleur or GRIS_BOUTON, fg="white" if couleur else TEXTE,
                      activebackground=couleur or BORD_CHAMP,
                      activeforeground="white" if couleur else TEXTE,
                      disabledforeground="#9CA3AF", relief="flat", bd=0,
                      font=(POLICE, 10, "bold"), cursor="hand2", padx=6, pady=6)
        b.couleur = couleur or GRIS_BOUTON          # retenue pour l'état grisé
        return b

    def _champ(self, parent, valeur="", variable=None):
        e = tk.Entry(parent, width=7, justify="right", relief="flat", bg=CARTE, fg=TEXTE,
                     font=(POLICE, 13), highlightthickness=1, textvariable=variable,
                     highlightbackground=BORD_CHAMP, highlightcolor=BORD_CHAMP)
        if variable is None:
            e.insert(0, valeur)
        return e

    def _petit(self, parent, texte):
        return tk.Label(parent, text=texte, bg=CARTE, fg=TEXTE_DOUX, font=(POLICE, 9))

    # -----------------------------------------------------------------
    #  Construction de la fenêtre
    # -----------------------------------------------------------------
    def _construire_fenetre(self):
        # ---------- Bandeau d'état (en haut) ----------
        haut = tk.Frame(self.racine, bg=FOND, padx=12, pady=10)
        haut.pack(side="top", fill="x")

        self.lbl_mode = tk.Label(haut, text="MODE —", width=14, fg="white",
                                 bg=COULEUR_MODE[0], font=(POLICE, 18, "bold"),
                                 padx=10, pady=6)
        self.lbl_mode.pack(side="left")

        etat = tk.Frame(haut, bg=FOND, padx=16)
        etat.pack(side="left")
        self.lbl_defaut = tk.Label(etat, text="Défaut : —", bg=FOND, fg=TEXTE,
                                   font=(POLICE, 11))
        self.lbl_capteur = tk.Label(etat, text="● Capteur : —", bg=FOND, fg=TEXTE_DOUX,
                                    font=(POLICE, 11))
        self.lbl_defaut.pack(anchor="w")
        self.lbl_capteur.pack(anchor="w")

        self.btn_acquitter = self._bouton(haut, "Acquitter défaut", self.cmd_acquitter,
                                          largeur=16)
        self.btn_acquitter.pack(side="left")
        if SIMULATION:
            self.btn_simu = self._bouton(haut, "Simuler défaut", self.cmd_defaut_simule,
                                         largeur=14)
            self.btn_simu.pack(side="left", padx=(8, 0))

        self.btn_stop = self._bouton(haut, "■  STOP", self.cmd_stop,
                                     couleur=ROUGE, largeur=12)
        self.btn_stop.config(font=(POLICE, 13, "bold"), pady=10)
        self.btn_stop.pack(side="right")

        self.lbl_liaison = tk.Label(haut, text="● Liaison : —", bg=FOND, fg=TEXTE_DOUX,
                                    font=(POLICE, 11))
        self.lbl_liaison.pack(side="right", padx=16)

        # Les blocs du bas sont placés AVANT la zone centrale : quand la fenêtre
        # est petite, c'est le graphe qui rétrécit, pas les mesures ni le journal.

        # ---------- Performances : une ligne par essai en AUTO (tout en bas) ----------
        zone_p = tk.Frame(self.racine, bg=FOND, padx=12)
        zone_p.pack(side="bottom", fill="x", pady=(0, 12))
        cadre_p, zp = self._cadre(zone_p, "RÉGLAGE DU CORRECTEUR ET PERFORMANCES")
        cadre_p.pack(fill="x")

        gains = tk.Frame(zp, bg=CARTE)
        gains.pack(side="left", fill="y", padx=(0, 14))
        self._petit(gains, "Kp").grid(row=0, column=0, sticky="w")
        self.ent_kp = self._champ(gains, "")
        self.ent_kp.grid(row=0, column=1, padx=6, pady=(0, 4))
        self._petit(gains, "Ki").grid(row=1, column=0, sticky="w")
        self.ent_ki = self._champ(gains, "")
        self.ent_ki.grid(row=1, column=1, padx=6, pady=(0, 6))
        self.btn_gains = self._bouton(gains, "Envoyer gains", self.cmd_gains, largeur=14)
        self.btn_gains.grid(row=2, column=0, columnspan=2, sticky="ew")
        for e in (self.ent_kp, self.ent_ki):
            e.bind("<Return>", lambda ev: self.cmd_gains())
        colonnes = [("n", "N°", 36), ("kp", "Kp", 54), ("ki", "Ki", 54),
                    ("trajet", "Consigne (mm)", 110), ("tr", "Temps de rép. (s)", 120),
                    ("dep", "Dépass. (%)", 90), ("err", "Err. statique (mm)", 125),
                    ("stab", "Stable", 70), ("sat", "Saturation (s)", 105),
                    ("pmax", "P max (W)", 85), ("energie", "Énergie (J)", 90)]
        barre = tk.Frame(zp, bg=CARTE)
        barre.pack(side="right", fill="y", padx=(10, 0))
        self._bouton(barre, "Exporter CSV", self.exporter_performances,
                     largeur=12).pack(fill="x")
        self._bouton(barre, "Vider", self.vider_performances,
                     largeur=12).pack(fill="x", pady=(4, 0))
        self.tab_perf = ttk.Treeview(zp, columns=[c[0] for c in colonnes],
                                     show="headings", height=4)
        for cle, titre, largeur in colonnes:
            self.tab_perf.heading(cle, text=titre)
            self.tab_perf.column(cle, width=largeur, anchor="center", stretch=True)
        defil = ttk.Scrollbar(zp, orient="vertical", command=self.tab_perf.yview)
        self.tab_perf.configure(yscrollcommand=defil.set)
        defil.pack(side="right", fill="y")
        self.tab_perf.pack(side="left", fill="x", expand=True)
        self.essais = []               # un dictionnaire par essai (pour l'export)

        # ---------- Mesures (une ligne, au-dessus du journal) ----------
        zone_m = tk.Frame(self.racine, bg=FOND, padx=12)
        zone_m.pack(side="bottom", fill="x", pady=(0, 8))
        cadre_m, mesures = self._cadre(zone_m, "MESURES")
        cadre_m.pack(fill="x")
        cases = [("position", "Position", "mm"), ("consigne", "Consigne", "mm"),
                 ("erreur", "Erreur", "mm"), ("commande", "Commande", "%"),
                 ("tension", "Tension ressort", "V"), ("courant", "Courant ressort", "A"),
                 ("puissance", "Puissance", "W")]
        self.val = {}
        for i, (cle, libelle, unite) in enumerate(cases):
            case = tk.Frame(mesures, bg=CARTE, padx=4)
            case.grid(row=0, column=i, sticky="w", padx=(0, 14))
            tk.Label(case, text=f"{libelle} ({unite})", bg=CARTE, fg=TEXTE_DOUX,
                     font=(POLICE, 9)).pack(anchor="w")
            self.val[cle] = tk.Label(case, text="—", bg=CARTE, fg=TEXTE,
                                     font=(POLICE, 16, "bold"), width=6, anchor="w")
            self.val[cle].pack(anchor="w")
        self.val["position"].config(fg=C_POSITION)

        # ---------- Zone centrale : graphe à gauche, commandes à droite ----------
        milieu = tk.Frame(self.racine, bg=FOND, padx=12)
        milieu.pack(side="top", fill="both", expand=True, pady=(0, 8))

        droite = tk.Frame(milieu, bg=FOND)
        droite.pack(side="right", fill="y", padx=(10, 0))
        self._construire_commandes(droite)

        self._construire_graphe(milieu)

    # ================= GRAPHE =================
    def _construire_graphe(self, parent):
        cadre_g, zone_g = self._cadre(parent, "POSITION ET CONSIGNE EN FONCTION DU TEMPS")
        cadre_g.pack(side="left", fill="both", expand=True)

        self.fig = Figure(figsize=(7.4, 4.3), dpi=100, facecolor=CARTE)
        self.ax_pos = self.fig.add_subplot(2, 1, 1)
        self.ax_cmd = self.fig.add_subplot(2, 1, 2, sharex=self.ax_pos)
        # le graphe du haut (position) est 2 fois plus haut que celui de la commande
        self.ax_pos.set_position([0.10, 0.39, 0.88, 0.57])
        self.ax_cmd.set_position([0.10, 0.12, 0.88, 0.20])

        self.ligne_cons, = self.ax_pos.plot([], [], color=C_CONSIGNE, lw=1.6, ls="--",
                                            drawstyle="steps-post", label="Consigne")
        self.ligne_pos, = self.ax_pos.plot([], [], color=C_POSITION, lw=2.0,
                                           label="Position mesurée")
        self.ligne_cmd, = self.ax_cmd.plot([], [], color=C_COMMANDE, lw=1.6,
                                           label="Commande (%)")
        # Repère vertical : instant où la consigne est atteinte
        self.ligne_atteinte = self.ax_pos.axvline(0, color=C_ATTEINTE, lw=1.4, ls=":",
                                                  visible=False)
        self.txt_atteinte = self.ax_pos.text(0, 0, "", color=C_ATTEINTE, fontsize=9,
                                             fontweight="bold", ha="left", va="bottom",
                                             visible=False)

        for ax in (self.ax_pos, self.ax_cmd):
            ax.set_facecolor(CARTE)
            ax.grid(True, color="#E5E7EB", lw=0.8)
            ax.tick_params(colors=TEXTE_DOUX, labelsize=9)
            for bord in ax.spines.values():
                bord.set_color(BORD_CHAMP)
        self.ax_pos.set_ylabel("Position (mm)", color=TEXTE, fontsize=10)
        self.ax_pos.legend(loc="upper left", fontsize=9, frameon=False, ncol=2)
        self.ax_pos.tick_params(labelbottom=False)
        self.ax_cmd.set_ylabel("Commande (%)", color=TEXTE, fontsize=10)
        self.ax_cmd.set_xlabel("Temps (s)", color=TEXTE, fontsize=10)
        self.ax_cmd.set_ylim(-3, 103)

        self.canvas = FigureCanvasTkAgg(self.fig, master=zone_g)

        # Barre d'outils sous le graphe (placée avant le graphe pour rester visible)
        outils = tk.Frame(zone_g, bg=CARTE)
        outils.pack(side="bottom", fill="x", pady=(6, 0))
        self._petit(outils, "Fenêtre").pack(side="left")
        self.choix_fenetre = ttk.Combobox(outils, values=list(FENETRES), width=7,
                                          state="readonly", font=(POLICE, 10))
        self.choix_fenetre.set("1 min")
        self.choix_fenetre.pack(side="left", padx=(6, 16))
        self.choix_fenetre.bind("<<ComboboxSelected>>", lambda e: self.dessiner_courbes())
        self.btn_pause = self._bouton(outils, "❚❚  Pause", self.basculer_pause, largeur=10)
        self.btn_pause.pack(side="left", padx=(0, 6))
        self._bouton(outils, "Effacer", self.effacer_courbes, largeur=8).pack(
            side="left", padx=(0, 6))
        self._bouton(outils, "Exporter image", self.exporter_image, largeur=13).pack(
            side="left", padx=(0, 6))
        self._bouton(outils, "Exporter mesures", self.exporter_mesures, largeur=15).pack(
            side="left")

        self.canvas.get_tk_widget().pack(side="top", fill="both", expand=True)

    # ================= COMMANDES (colonne de droite) =================
    def _construire_commandes(self, parent):
        # --- Asservissement : consigne + AUTO ---
        cadre_a, za = self._cadre(parent, "ASSERVISSEMENT")
        cadre_a.pack(fill="x")
        self._petit(za, "Consigne").grid(row=0, column=0, sticky="w")
        self.ent_consigne_a = self._champ(za, variable=self.var_consigne)
        self.ent_consigne_a.grid(row=0, column=1, padx=6)
        self._petit(za, "mm").grid(row=0, column=2, sticky="w")
        self.ent_consigne_a.bind("<Return>",
                                 lambda e: self.cmd_consigne(self.ent_consigne_a))
        self.btn_consigne_a = self._bouton(
            za, "Envoyer consigne", lambda: self.cmd_consigne(self.ent_consigne_a),
            largeur=20)
        self.btn_consigne_a.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(8, 4))
        self.btn_auto_a = self._bouton(za, "▶  Démarrer AUTO",
                                       lambda: self.cmd_auto(self.ent_consigne_a),
                                       couleur=VERT, largeur=20)
        self.btn_auto_a.grid(row=2, column=0, columnspan=3, sticky="ew")

        # --- Temps pour atteindre la consigne ---
        cadre_t, zt = self._cadre(parent, "TEMPS POUR ATTEINDRE LA CONSIGNE")
        cadre_t.pack(fill="x", pady=(8, 0))
        self.lbl_rep = tk.Label(zt, text="—", bg=CARTE, fg=TEXTE, anchor="w",
                                font=(POLICE, 20, "bold"))
        self.lbl_rep.pack(anchor="w")

        # --- Manuel : PWM fixe ---
        cadre_m, zm = self._cadre(parent, "MODE MANUEL")
        cadre_m.pack(fill="x", pady=(8, 0))
        self._petit(zm, "PWM").grid(row=0, column=0, sticky="w")
        self.ent_manuel = self._champ(zm, "20")
        self.ent_manuel.grid(row=0, column=1, padx=6)
        self._petit(zm, "%").grid(row=0, column=2, sticky="w")
        self.ent_manuel.bind("<Return>", lambda e: self.cmd_manuel())
        self.btn_manuel = self._bouton(zm, "▶  Démarrer MANUEL", self.cmd_manuel,
                                       couleur=ORANGE, largeur=20)
        self.btn_manuel.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(8, 0))

        # Message d'erreur de saisie
        self.lbl_saisie = tk.Label(parent, text="", bg=FOND, fg=ROUGE,
                                   font=(POLICE, 9), wraplength=230, justify="left")
        self.lbl_saisie.pack(anchor="w", pady=(6, 0))

    # -----------------------------------------------------------------
    #  Journal
    # -----------------------------------------------------------------
    def journal(self, texte, style=""):
        """Messages de la carte et commandes envoyées : écrits dans la console
        (la fenêtre noire où on a lancé python), pour dépanner si besoin."""
        marque = {"alerte": "!!"}.get(style, "  ")
        print(time.strftime("%H:%M:%S"), marque, texte)

    # -----------------------------------------------------------------
    #  Commandes envoyées à la carte
    # -----------------------------------------------------------------
    def envoyer_commande(self, commande):
        """Met une commande dans la file : elle part au prochain créneau libre.
        STOP part tout de suite et annule les commandes encore en attente."""
        if self.port is None:
            self.journal("Pas de liaison : commande non envoyée.", style="alerte")
            return
        if commande == "S":
            self.file_cmd.clear()
            self._envoyer_maintenant("S")
        else:
            self.file_cmd.append(commande)
            self.vider_file()

    def vider_file(self):
        """Envoie la commande suivante si 100 ms se sont écoulées depuis la dernière."""
        if self.file_cmd and time.monotonic() - self.t_dernier_envoi >= ESPACEMENT_CMD_S:
            self._envoyer_maintenant(self.file_cmd.pop(0))

    def _envoyer_maintenant(self, commande):
        try:
            envoyer(self.port, commande)
            self.t_dernier_envoi = time.monotonic()
            self.journal(f"→ {commande}", style="envoi")
        except (serial.SerialException, OSError):
            self.journal("Erreur d'envoi : carte débranchée ?", style="alerte")

    def lire_nombre(self, entree, nom, mini, maxi):
        """Lit un nombre dans une zone de saisie et vérifie qu'il est dans [mini ; maxi].
        Retourne le nombre, ou None (avec un message rouge) s'il est invalide."""
        texte = entree.get().strip().replace(",", ".")     # accepte 12,5 comme 12.5
        try:
            valeur = float(texte)
        except ValueError:
            self.erreur_saisie(entree, f"{nom} : entrer un nombre.")
            return None
        if not mini <= valeur <= maxi:
            self.erreur_saisie(entree, f"{nom} : doit être entre {mini:g} et {maxi:g}.")
            return None
        self.erreur_saisie(entree, "")
        return valeur

    def erreur_saisie(self, entree, message):
        """Affiche (ou efface) une erreur de saisie et encadre le champ en rouge."""
        self.lbl_saisie.config(text=message)
        couleur = ROUGE if message else BORD_CHAMP
        entree.config(highlightbackground=couleur, highlightcolor=couleur)

    def cmd_consigne(self, entree):
        mini, maxi = 20, 350
        if self.parametres:                             # plage lue dans la ligne P
            mini, maxi = self.parametres["pos_min"], self.parametres["pos_max"]
        v = self.lire_nombre(entree, "Consigne", mini, maxi)
        if v is None:
            return False                                # saisie invalide : rien envoyé
        self.envoyer_commande(f"C{v:g}")
        return True

    def cmd_auto(self, entree):
        # On envoie d'abord la consigne du champ, pour démarrer AUTO sur la bonne valeur
        if self.cmd_consigne(entree):
            self.envoyer_commande("A")

    def cmd_manuel(self):
        v = self.lire_nombre(self.ent_manuel, "PWM", 0, 100)
        if v is not None:
            self.envoyer_commande(f"M{v:g}")

    def cmd_gains(self):
        """Envoie Kp puis Ki (KP<valeur>, KI<valeur>). La carte répond par une
        ligne P qui confirme les gains réellement appliqués."""
        kp = self.lire_nombre(self.ent_kp, "Kp", 0, 100)
        if kp is None:
            return
        ki = self.lire_nombre(self.ent_ki, "Ki", 0, 100)
        if ki is None:
            return
        self.envoyer_commande(f"KP{kp:g}")
        self.envoyer_commande(f"KI{ki:g}")

    def cmd_stop(self):
        self.envoyer_commande("S")

    def cmd_acquitter(self):
        self.envoyer_commande("R")

    def cmd_parametres(self):
        self.envoyer_commande("?")

    def cmd_defaut_simule(self):
        self.envoyer_commande("X")

    def _activer(self, bouton, actif):
        """Active un bouton, ou le grise (fond gris clair) s'il est interdit."""
        bouton.config(state="normal" if actif else "disabled",
                      bg=bouton.couleur if actif else GRIS_INACTIF)

    def mettre_a_jour_boutons(self):
        """Active ou grise les boutons selon le mode reçu de la carte."""
        connecte = self.port is not None
        mode_connu = self.mode is not None
        en_defaut = self.mode == 3
        autorise = connecte and mode_connu and not en_defaut

        for b in (self.btn_stop, self.btn_consigne_a, self.btn_gains):
            self._activer(b, connecte)
        for b in (self.btn_auto_a, self.btn_manuel):
            self._activer(b, autorise)
        self._activer(self.btn_acquitter, connecte and en_defaut)
        if SIMULATION:
            self._activer(self.btn_simu, autorise)

    # -----------------------------------------------------------------
    #  Boucle de lecture : appelée toutes les 50 ms par Tkinter
    # -----------------------------------------------------------------
    def boucle(self):
        if self.port is not None:
            try:
                lignes = lire_lignes(self.port) if self.port.in_waiting else []
            except (serial.SerialException, OSError):
                self.journal("Carte débranchée : liaison coupée.", style="alerte")
                self.port = None
                self.mettre_a_jour_boutons()
                lignes = []

            derniere_trame = None
            for ligne in lignes:
                donnees = decoder_ligne(ligne)
                if donnees is None:
                    continue
                if donnees["type"] == "D":
                    self.memoriser(donnees)            # TOUTES les trames vont aux courbes
                    derniere_trame = donnees           # seule la dernière est affichée
                elif donnees["type"] == "P":
                    self.afficher_parametres(donnees)
                elif donnees["type"] == "alerte":
                    self.journal(donnees["texte"], style="alerte")
                else:
                    self.journal(donnees["texte"])

            if derniere_trame is not None:
                self.t_derniere_trame = time.monotonic()
                self.afficher_mesures(derniere_trame)
                self.afficher_reponse()

        self.mettre_a_jour_liaison()
        if self.port is not None:
            self.vider_file()                        # commandes en attente

        # Graphe redessiné 5 fois par seconde (sauf en pause)
        self.tours += 1
        if self.tours % REDESSIN_TOURS == 0 and not self.en_pause:
            self.dessiner_courbes()

        self.racine.after(PERIODE_MS, self.boucle)   # se rappelle dans 50 ms

    # -----------------------------------------------------------------
    #  Historique et courbes
    # -----------------------------------------------------------------
    def memoriser(self, d):
        """Ajoute une trame à l'historique des courbes (temps en s depuis le début)."""
        # 1re trame, ou carte redémarrée (son temps repart en arrière) : on repart de 0 s
        if self.t0_carte is None or d["t"] < self.t_carte_prec - 1:
            self.t0_carte = d["t"]
            self.effacer_courbes(redessiner=False)
            if self.rep and self.rep["etat"] in ("en cours", "atteinte"):
                self.terminer_essai()
            self.rep = None
        self.t_carte_prec = d["t"]
        self.t_rel = d["t"] - self.t0_carte
        if d["puissance"] is None:          # ancienne trame sans puissance : on la calcule
            d["puissance"] = puissance_ressort(d["tension"], d["courant"], d["commande"])
        self.suivre_reponse(d)
        self.h["t"].append(d["t"] - self.t0_carte)
        for cle in ("position", "consigne", "commande", "tension", "courant", "puissance"):
            self.h[cle].append(d[cle])
        p = self.parametres or {}
        self.h["kp"].append(p.get("Kp"))
        self.h["ki"].append(p.get("Ki"))
        self.h["mode"].append(d["mode"])
        if len(self.h["t"]) > HISTORIQUE_MAX:                     # on oublie le plus ancien
            for liste in self.h.values():
                del liste[:len(liste) - HISTORIQUE_MAX]

    def suivre_reponse(self, d):
        """À chaque nouvelle consigne en AUTO, mesure : temps de réponse, dépassement,
        erreur statique et stabilité. Une ligne par essai dans le tableau."""
        t, mode = self.t_rel, d["mode"]
        nouvelle_consigne = d["consigne"] != self.consigne_prec
        self.consigne_prec = d["consigne"]
        if mode != 2:                                    # plus en AUTO : l'essai s'arrête
            if self.rep and self.rep["etat"] in ("en cours", "atteinte"):
                self.terminer_essai()
            self.mode_prec = mode
            return

        # Nouvel essai : passage en AUTO, ou consigne changée pendant l'AUTO
        if self.mode_prec != 2 or nouvelle_consigne:
            if self.rep and self.rep["etat"] in ("en cours", "atteinte"):
                self.terminer_essai()
            self.nouvel_essai(d)
        self.mode_prec = mode

        r = self.rep
        if r is None or r["etat"] not in ("en cours", "atteinte"):
            return                                       # essai figé : plus de mesure
        # Énergie, pic de puissance et saturation (dt = temps depuis la trame précédente)
        dt = min(max(t - r["t_prec"], 0.0), 0.5)
        r["t_prec"] = t
        puissance = max(0.0, d["puissance"])
        if r["etat"] == "en cours":                      # énergie pour ATTEINDRE la consigne
            r["energie"] += puissance * dt               # E = somme de P x dt (joules)
        r["pmax"] = max(r["pmax"], puissance)
        if d["commande"] >= SEUIL_SAT and r["etat"] == "en cours":
            r["sat"] += dt                               # temps à 100 % PENDANT la réponse

        r["dernieres"].append(d["position"])            # position lissée (moyenne 0,5 s)
        if len(r["dernieres"]) > LISSAGE_N:
            r["dernieres"].pop(0)
        position = sum(r["dernieres"]) / len(r["dernieres"])
        erreur = d["consigne"] - position
        dans_bande = abs(erreur) <= r["tol"]

        # Dépassement : la position va plus loin que la consigne, dans le sens du trajet
        au_dela = r["sens"] * (position - d["consigne"])
        r["max_au_dela"] = max(r["max_au_dela"], au_dela)

        # Stabilité : on compte les traversées de la bande (signe de l'erreur hors bande)
        if not dans_bande:
            signe = 1 if erreur > 0 else -1
            if r["dernier_signe"] is not None and signe != r["dernier_signe"]:
                r["croisements"] += 1
            r["dernier_signe"] = signe

        r["erreurs_fin"].append((t, erreur))             # erreur finale, même hors bande
        while r["erreurs_fin"] and r["erreurs_fin"][0][0] < t - FENETRE_ERR_S:
            r["erreurs_fin"].pop(0)

        if r["etat"] == "en cours":
            if dans_bande:
                if r["t_entree"] is None:
                    r["t_entree"] = t                    # entrée dans la bande
                elif t - r["t_entree"] >= TENUE_S:       # resté assez longtemps : atteint
                    r["etat"] = "atteinte"
                    r["duree"] = r["t_entree"] - r["t0"]
            else:
                r["t_entree"] = None                     # ressorti de la bande : on attend
        elif r["etat"] == "atteinte":
            if not dans_bande:
                r["sorti"] = True                        # ressorti après avoir atteint
            r["erreurs"].append((t, erreur))             # pour l'erreur statique
            while r["erreurs"] and r["erreurs"][0][0] < t - FENETRE_ERR_S:
                r["erreurs"].pop(0)

    def nouvel_essai(self, d):
        ecart = d["consigne"] - d["position"]
        p = self.parametres or {}
        self.rep = {"t0": self.t_rel, "depart": d["position"], "consigne": d["consigne"],
                    "ecart": abs(ecart), "sens": 1 if ecart >= 0 else -1,
                    "tol": max(TOL_MIN_MM, TOL_POURCENT * abs(ecart)),
                    "etat": "en cours", "t_entree": None, "duree": None,
                    "max_au_dela": 0.0, "croisements": 0, "dernier_signe": None,
                    "sorti": False, "erreurs": [], "erreurs_fin": [], "dernieres": [],
                    "t_prec": self.t_rel, "energie": 0.0, "pmax": 0.0, "sat": 0.0,
                    "Kp": p.get("Kp"), "Ki": p.get("Ki")}
        self.rep["n"] = len(self.essais) + 1
        self.essais.append(self.rep)
        if self.attente is not None:                     # ligne déjà créée par les gains
            self.rep["iid"] = self.attente["iid"]
            self.attente = None
            self.tab_perf.item(self.rep["iid"], values=self.valeurs_essai(self.rep))
        else:
            self.rep["iid"] = self.tab_perf.insert("", "end",
                                                   values=self.valeurs_essai(self.rep))
        self.tab_perf.see(self.rep["iid"])

    def terminer_essai(self):
        """Fige la ligne de l'essai en cours (nouvelle consigne, STOP, MANUEL, défaut)."""
        r = self.rep
        if r["etat"] == "en cours":
            r["etat"] = "non atteinte"
        else:
            r["etat"] = "terminé"
        self.tab_perf.item(r["iid"], values=self.valeurs_essai(r))

    def mesures_essai(self, r):
        """Calcule les 4 critères d'un essai (None = pas encore connu)."""
        tr = r["duree"]
        dep = None
        if r["ecart"] > 0 and r["etat"] != "en cours":
            dep = 100.0 * max(0.0, r["max_au_dela"]) / r["ecart"]
        err = None
        if r["erreurs"]:                                 # consigne atteinte : erreur statique
            err = sum(e for _, e in r["erreurs"]) / len(r["erreurs"])
        elif r["etat"] == "non atteinte" and r["erreurs_fin"]:
            # consigne jamais atteinte (ex. Ki = 0) : erreur finale sur les 2 dernières s
            err = sum(e for _, e in r["erreurs_fin"]) / len(r["erreurs_fin"])
        # Stable = pas d'oscillation entretenue autour de la consigne
        # (un léger dépassement n'est pas une instabilité : il est dans "Dépassement")
        if r["croisements"] >= NB_CROISEMENTS_OSC:
            stable = "non (oscille)"
        elif r["duree"] is None:
            stable = None
        elif r["sorti"]:
            stable = "ressort de la bande"               # Tr à prendre avec prudence
        else:
            stable = "oui"
        return tr, dep, err, stable

    def valeurs_essai(self, r):
        tr, dep, err, stable = self.mesures_essai(r)
        def f(x, motif):
            return motif.format(x) if x is not None else "—"
        if r["etat"] == "en cours":
            temps = f"{self.t_rel - r['t0']:.1f} …"
        elif r["etat"] == "non atteinte":
            temps = "non atteinte"
        else:
            temps = f(tr, "{:.1f}")
        return (r["n"], f(r["Kp"], "{:.2f}"), f(r["Ki"], "{:.2f}"),
                f"{r['depart']} → {r['consigne']}", temps,
                f(dep, "{:.1f}"),
                f(None if err is None else (0.0 if abs(err) < 0.05 else err), "{:+.1f}"),
                stable or "—", f"{r['sat']:.1f}", f"{r['pmax']:.2f}", f"{r['energie']:.1f}")

    def nouveaux_gains(self, p):
        """Nouveaux gains : l'essai en cours est figé (il a été fait avec les anciens
        gains) et une ligne apparaît avec les nouveaux. Elle se remplit au prochain
        changement de consigne (ou au prochain Démarrer AUTO)."""
        if self.rep and self.rep["etat"] in ("en cours", "atteinte"):
            self.terminer_essai()
        self.rep = None
        valeurs = (len(self.essais) + 1, f"{p['Kp']:.2f}", f"{p['Ki']:.2f}",
                   "—", "—", "—", "—", "—", "—", "—", "—")
        if self.attente is None:
            self.attente = {"iid": self.tab_perf.insert("", "end", values=valeurs)}
        else:                                            # gains rechangés avant l'essai
            self.tab_perf.item(self.attente["iid"], values=valeurs)
        self.tab_perf.see(self.attente["iid"])

    def vider_performances(self):
        for iid in self.tab_perf.get_children():
            self.tab_perf.delete(iid)
        self.essais = []
        self.rep = None
        self.attente = None            # le prochain essai commencera à la prochaine consigne

    def exporter_performances(self):
        """Enregistre le tableau des performances en CSV (ouvrable avec Excel)."""
        chemin = filedialog.asksaveasfilename(
            title="Enregistrer les performances", defaultextension=".csv",
            initialfile=time.strftime("performances_%Hh%M.csv"),
            filetypes=[("Fichier CSV", "*.csv")])
        if not chemin:
            return
        with open(chemin, "w", newline="", encoding="utf-8-sig") as fichier:
            ecrire = csv.writer(fichier, delimiter=";")
            ecrire.writerow(["N°", "Kp", "Ki", "Départ (mm)", "Consigne (mm)",
                             "Temps de réponse (s)", "Dépassement (%)",
                             "Erreur statique (mm)", "Stable", "Saturation (s)",
                             "P max (W)", "Énergie (J)"])
            for r in self.essais:
                tr, dep, err, stable = self.mesures_essai(r)
                ligne = [r["n"], r["Kp"], r["Ki"], r["depart"], r["consigne"],
                         None if tr is None else round(tr, 1),
                         None if dep is None else round(dep, 1),
                         None if err is None else round(err, 1), stable,
                         round(r["sat"], 1), round(r["pmax"], 2), round(r["energie"], 1)]
                ecrire.writerow(["" if v is None else str(v).replace(".", ",")
                                 for v in ligne])
        self.journal(f"Performances enregistrées : {chemin}")

    def exporter_mesures(self):
        """Enregistre TOUTES les trames reçues depuis le dernier « Effacer » (CSV, Excel) :
        temps, Kp, Ki, mode, position, consigne, PWM, tension, courant, puissance."""
        if not self.h["t"]:
            self.journal("Aucune mesure à exporter.", style="alerte")
            return
        chemin = filedialog.asksaveasfilename(
            title="Enregistrer les mesures brutes", defaultextension=".csv",
            initialfile=time.strftime("mesures_%Hh%M.csv"),
            filetypes=[("Fichier CSV", "*.csv")])
        if not chemin:
            return
        with open(chemin, "w", newline="", encoding="utf-8-sig") as fichier:
            ecrire = csv.writer(fichier, delimiter=";")
            ecrire.writerow(["Temps (s)", "Kp", "Ki", "Mode", "Position (mm)",
                             "Consigne (mm)", "PWM (%)", "Tension (V)", "Courant (A)",
                             "Puissance (W)"])
            h = self.h
            for i in range(len(h["t"])):
                ligne = [round(h["t"][i], 3), h["kp"][i], h["ki"][i],
                         NOMS_MODE.get(h["mode"][i], h["mode"][i]),
                         h["position"][i], h["consigne"][i], h["commande"][i],
                         round(h["tension"][i], 3), round(h["courant"][i], 3),
                         round(h["puissance"][i], 3)]
                ecrire.writerow(["" if v is None else str(v).replace(".", ",")
                                 for v in ligne])
        self.journal(f"Mesures brutes enregistrées ({len(h['t'])} lignes) : {chemin}")

    def afficher_reponse(self):
        r = self.rep
        if r is not None and r["etat"] in ("en cours", "atteinte"):
            self.tab_perf.item(r["iid"], values=self.valeurs_essai(r))
        if r is not None and r["duree"] is not None:     # consigne atteinte
            self.lbl_rep.config(text=f"{r['duree']:.1f} s", fg=VERT)
        elif r is not None and r["etat"] == "en cours":  # chronomètre
            self.lbl_rep.config(text=f"{self.t_rel - r['t0']:.1f} s", fg=ORANGE)
        else:
            self.lbl_rep.config(text="—", fg=TEXTE)

    def dessiner_courbes(self):
        t = self.h["t"]
        if not t:
            self.canvas.draw_idle()
            return
        duree = FENETRES.get(self.choix_fenetre.get())
        debut = 0
        if duree is not None:                       # seulement les N dernières secondes
            debut = bisect.bisect_left(t, t[-1] - duree)
        ts = t[debut:]
        self.ligne_pos.set_data(ts, self.h["position"][debut:])
        self.ligne_cons.set_data(ts, self.h["consigne"][debut:])
        self.ligne_cmd.set_data(ts, self.h["commande"][debut:])

        if duree is None:                           # "Tout" : du début à maintenant
            x_min = ts[0]
            x_max = max(t[-1], x_min + 5)
        else:                                       # fenêtre glissante de N secondes
            x_max = max(t[-1], ts[0] + duree)
            x_min = x_max - duree
        self.ax_pos.set_xlim(x_min, x_max)
        valeurs = self.h["position"][debut:] + self.h["consigne"][debut:]
        bas, haut = min(valeurs), max(valeurs)
        marge = max(5.0, 0.1 * (haut - bas))
        self.ax_pos.set_ylim(bas - marge, haut + marge)

        # Repère "consigne atteinte" (si l'instant est dans la fenêtre affichée)
        r = self.rep
        if r and r["duree"] is not None and x_min <= r["t_entree"] <= x_max:
            x = r["t_entree"]
            self.ligne_atteinte.set_xdata([x, x])
            self.txt_atteinte.set_position((x, bas - marge))
            self.txt_atteinte.set_text(f" {r['duree']:.1f} s")
            self.ligne_atteinte.set_visible(True)
            self.txt_atteinte.set_visible(True)
        else:
            self.ligne_atteinte.set_visible(False)
            self.txt_atteinte.set_visible(False)

        self.canvas.draw_idle()

    def basculer_pause(self):
        self.en_pause = not self.en_pause
        self.btn_pause.config(text="▶  Reprendre" if self.en_pause else "❚❚  Pause")
        if not self.en_pause:
            self.dessiner_courbes()

    def effacer_courbes(self, redessiner=True):
        """Vide l'historique : les courbes repartent de l'instant présent."""
        for liste in self.h.values():
            liste.clear()
        if redessiner:
            self.dessiner_courbes()

    def exporter_image(self):
        """Enregistre le graphe en PNG (pour le rapport ou la soutenance)."""
        chemin = filedialog.asksaveasfilename(
            title="Enregistrer le graphe", defaultextension=".png",
            initialfile=time.strftime("asservissement_%Hh%M.png"),
            filetypes=[("Image PNG", "*.png")])
        if chemin:
            self.fig.savefig(chemin, dpi=150, facecolor="white")
            self.journal(f"Graphe enregistré : {chemin}")

    # -----------------------------------------------------------------
    #  Affichage des valeurs
    # -----------------------------------------------------------------
    def afficher_mesures(self, d):
        mode = d["mode"]
        puissance = d["puissance"]          # reçue de la carte, ou calculée dans memoriser()
        # L'erreur n'a de sens qu'en AUTO : dans les autres modes la consigne est ignorée
        erreur = f"{d['consigne'] - d['position']:+d}" if mode == 2 else "—"
        temps = d["t"] - (self.t0_carte or d["t"])

        def propre(x, decimales):
            """Arrondit, sans valeur négative : U, I, P et la commande sont toujours >= 0,
            un petit négatif n'est que le bruit de mesure autour de zéro."""
            x = round(max(0.0, x), decimales)
            return f"{0.0 if x == 0 else x:.{decimales}f}"

        textes = {"position": f"{d['position']}", "consigne": f"{d['consigne']}",
                  "erreur": erreur, "temps": f"{temps:.1f}",
                  "commande": propre(d["commande"], 1), "tension": propre(d["tension"], 2),
                  "courant": propre(d["courant"], 2), "puissance": propre(puissance, 2)}
        for cle, texte in textes.items():
            if cle in self.val:                         # (le temps n'est pas affiché)
                self.val[cle].config(text=texte)

        self.lbl_mode.config(text=f"MODE {NOMS_MODE.get(mode, '?')}",
                             bg=COULEUR_MODE.get(mode, TEXTE_DOUX))

        defaut = d["defaut"]
        self.lbl_defaut.config(text=f"Défaut : {NOMS_DEFAUT.get(defaut, '?')}",
                               fg=ROUGE if defaut else TEXTE)

        if d["capteur_ok"]:
            self.lbl_capteur.config(text="● Capteur : OK", fg=VERT)
        else:
            self.lbl_capteur.config(text="● Capteur : mesure invalide", fg=ROUGE)

        if mode != self.mode:                        # le mode a changé : boutons à jour
            self.mode = mode
            self.mettre_a_jour_boutons()

    def afficher_parametres(self, p):
        """Ligne P : plage de consigne et gains réellement appliqués par la carte.
        Les champs Kp / Ki prennent les valeurs de la carte (sauf si on est en train
        d'écrire dedans)."""
        anciens = self.parametres
        self.parametres = p
        if anciens and (p["Kp"], p["Ki"]) != (anciens["Kp"], anciens["Ki"]):
            self.nouveaux_gains(p)
        focus = self.racine.focus_get()
        for entree, cle in ((self.ent_kp, "Kp"), (self.ent_ki, "Ki")):
            if focus is not entree:
                entree.delete(0, "end")
                entree.insert(0, f"{p[cle]:g}")

    def mettre_a_jour_liaison(self):
        if self.port is None:
            self.lbl_liaison.config(text="● Liaison : non connectée", fg=ROUGE)
        elif self.t_derniere_trame is None:
            self.lbl_liaison.config(text=f"● {self.nom_port} : en attente", fg=TEXTE_DOUX)
        elif time.monotonic() - self.t_derniere_trame > DELAI_LIAISON:
            self.lbl_liaison.config(text=f"● {self.nom_port} : plus de trames", fg=ROUGE)
        else:
            self.lbl_liaison.config(text=f"● {self.nom_port} : OK", fg=VERT)

    # -----------------------------------------------------------------
    def fermer(self):
        """Fermeture de la fenêtre : STOP par sécurité, puis on libère le port COM."""
        if self.port is not None:
            try:
                envoyer(self.port, "S")
            except (serial.SerialException, OSError):
                pass
            self.port.close()
        self.racine.destroy()


# =====================================================================
#  Lancement
# =====================================================================
if __name__ == "__main__":
    racine = tk.Tk()
    IHM(racine)
    racine.mainloop()
