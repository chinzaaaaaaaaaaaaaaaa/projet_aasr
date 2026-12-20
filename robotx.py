import heapq
import math
import random
import sys
import time
import tkinter as tk
from array import array
from collections import deque

# ----------------------------------------------------------------------
# PARAMETRES
# ----------------------------------------------------------------------
# Taille de la grille : python robot_autonome.py 120   (minimum 60)
N = 60
if len(sys.argv) > 1 and sys.argv[1].isdigit():
    N = max(60, int(sys.argv[1]))

TAILLE_PX = 600                 # taille du canevas en pixels (la case s'adapte a N)
CASE = max(2, TAILLE_PX // N)
DENSITE_INITIALE = 0.15         # 15 % d'obstacles au depart
DENSITE_MAX = 0.25              # jamais plus de 25 % d'obstacles
MARGE_REPARATION = 6            # marge (en cases) de la fenetre de la reparation locale
TOLERANCE_REPARATION = 4        # detour accepte : au plus 4 pas de plus que le troncon remplace
DIRECTIONS = [(-1, 0), (1, 0), (0, -1), (0, 1)]

# Couleurs
FOND = "#1e2430"
PANNEAU = "#272e3d"
TEXTE = "#e8ecf3"
TEXTE_DISCRET = "#8b96ab"
CASE_LIBRE = "#f4f6fa"
OBSTACLE_C = "#3b4558"
DEPART_C = "#2ecc71"
ARRIVEE_C = "#ff5c5c"
CHEMIN_C = "#3b82f6"
ROBOT_C = "#ffb020"
VERT = "#2ecc71"
ROUGE = "#ff5c5c"
BLEU = "#3b82f6"
GRIS = "#4a5568"

F = "Segoe UI"


def heuristique(l1, c1, l2, c2):
    """Distance de Manhattan : estimation optimiste du nombre de pas restants."""
    return abs(l1 - l2) + abs(c1 - c2)


def limite_temps_ms(m):
    """Limite de l'enonce : T(m) = 60 + m * ln(m / 60) ms (sur le temps MOYEN)."""
    return 60 + m * math.log(m / 60)


# ----------------------------------------------------------------------
# NAVIGATEUR  (aucune interface ici)
#   - grille plate (bytearray), cases = indices entiers i = l*N + c
#   - tableaux g / parent / ouvert / ferme reutilises a chaque recherche
#     grace a une estampille (pas de reallocation, pas de dictionnaire)
# ----------------------------------------------------------------------
class Navigateur:
    def __init__(self, n):
        self.n = n
        taille = n * n
        self.grille = bytearray(taille)          # 0 = libre, 1 = obstacle
        self.obstacles = []                      # liste des indices d'obstacles
        self.g = array('i', [0]) * taille
        self.parent = array('i', [-1]) * taille
        self.ouvert = array('i', [0]) * taille
        self.ferme = array('i', [0]) * taille
        self.estampille = 0
        self.raz_stats()

    def raz_stats(self):
        self.somme_ms = 0.0
        self.nb_calculs = 0
        self.dernier_ms = 0.0
        self.dernier_expl = 0
        self.nb_reparations = 0
        self.methode = "--"

    def moyenne_ms(self):
        return self.somme_ms / self.nb_calculs if self.nb_calculs else 0.0

    # ---------- recherche A* ----------
    def chercher(self, depart, arrivee, wg=1, wh=1, fen=None):
        """Retourne (chemin, nb_cases_explorees). chemin = [depart, ..., arrivee] ou None.
        fen = (lmin, lmax, cmin, cmax) limite la recherche a une fenetre."""
        n = self.n
        grille, g, parent = self.grille, self.g, self.parent
        ouvert, ferme = self.ouvert, self.ferme
        self.estampille += 1
        st = self.estampille

        la, ca = divmod(arrivee, n)
        lmin, lmax, cmin, cmax = fen if fen else (0, n - 1, 0, n - 1)
        l0, c0 = divmod(depart, n)
        h0 = heuristique(l0, c0, la, ca)

        g[depart] = 0
        parent[depart] = -1
        ouvert[depart] = st
        tas = [(wh * h0, h0, depart)]            # (f, h, case) : a f egal, plus proche d'abord
        explorees = 0

        while tas:
            _, _, i = heapq.heappop(tas)
            if ferme[i] == st:
                continue
            ferme[i] = st
            explorees += 1

            if i == arrivee:
                chemin = []
                while i != -1:
                    chemin.append(i)
                    i = parent[i]
                chemin.reverse()
                return chemin, explorees

            gv = g[i] + 1
            l, c = divmod(i, n)
            for dl, dc in DIRECTIONS:
                vl, vc = l + dl, c + dc
                if vl < lmin or vl > lmax or vc < cmin or vc > cmax:
                    continue
                v = vl * n + vc
                if grille[v] or ferme[v] == st:
                    continue
                if ouvert[v] != st or gv < g[v]:
                    ouvert[v] = st
                    g[v] = gv
                    parent[v] = i
                    h = abs(vl - la) + abs(vc - ca)
                    heapq.heappush(tas, (wg * gv + wh * h, h, v))
        return None, explorees

    # ---------- reparation locale ----------
    def reparer(self, robot, chemin):
        """Contourne seulement le tronçon bloque du chemin, dans une petite fenetre.
        Retourne (nouveau_chemin, cases_explorees) ou None si la reparation n'est pas possible
        (alors on lance une recherche complete)."""
        grille, n = self.grille, self.n
        liste = list(chemin)
        bloques = [x for x, i in enumerate(liste) if grille[i]]
        if not bloques:
            return None
        k, kl = bloques[0], bloques[-1]
        if kl + 1 >= len(liste):
            return None
        j = kl + 1                               # premiere case libre apres le dernier obstacle
        a = liste[k - 1] if k > 0 else robot
        cible = liste[j]

        la, ca = divmod(a, n)
        lb, cb = divmod(cible, n)
        fen = (max(0, min(la, lb) - MARGE_REPARATION), min(n - 1, max(la, lb) + MARGE_REPARATION),
               max(0, min(ca, cb) - MARGE_REPARATION), min(n - 1, max(ca, cb) + MARGE_REPARATION))
        detour, expl = self.chercher(a, cible, 1, 1, fen)
        if detour is None:
            return None
        ancien = j - k + 1                       # pas du troncon remplace
        if len(detour) - 1 > ancien + TOLERANCE_REPARATION:
            return None                          # detour trop long : mieux vaut un A* complet
        nouveau = liste[:k] + detour[1:] + liste[j + 1:]
        if any(grille[i] for i in nouveau):
            return None
        return nouveau, expl

    # ---------- planification (mesure du temps + selection dynamique) ----------
    def planifier(self, robot, arrivee, chemin, bloque):
        """Choisit la methode selon la situation : reparation locale si le chemin est bloque
        (rapide), sinon A* complet. Retourne (chemin_sans_le_robot ou None, temps_ms, methode)."""
        debut = time.perf_counter()
        nouveau, expl, methode = None, 0, ""

        if bloque and chemin:
            r = self.reparer(robot, chemin)
            if r is not None:
                nouveau, expl = r
                methode = "Reparation locale"
                self.nb_reparations += 1

        if nouveau is None:
            res, expl2 = self.chercher(robot, arrivee)
            expl += expl2
            methode = "A* complet"
            nouveau = res[1:] if res is not None else None

        ms = (time.perf_counter() - debut) * 1000
        self.somme_ms += ms
        self.nb_calculs += 1
        self.dernier_ms = ms
        self.dernier_expl = expl
        self.methode = methode
        return nouveau, ms, methode


# ----------------------------------------------------------------------
# APPLICATION
# ----------------------------------------------------------------------
class App:
    def __init__(self, racine):
        self.racine = racine
        racine.title("Robot autonome - A*")
        racine.configure(bg=FOND)
        racine.resizable(False, False)

        self.nav = Navigateur(N)
        self.depart = 3 * N + 3
        self.arrivee = (N - 4) * N + (N - 4)
        self.robot = self.depart
        self.chemin = deque()
        self.en_route = False
        self.tache = None
        self.disparus = []
        self.nb_pas = 0
        self.nb_recalculs = 0
        self.items = {}                       # case -> id du rectangle sur le canevas

        self.construire()
        self.generer_obstacles()

    # ---------- interface ----------
    def construire(self):
        self.canevas = tk.Canvas(self.racine, width=N * CASE, height=N * CASE,
                                 bg=CASE_LIBRE, highlightthickness=0)
        self.canevas.grid(row=0, column=0, padx=(12, 6), pady=12)
        self.canevas.bind("<Button-1>", self.clic)

        if CASE >= 5:                         # quadrillage (seulement si les cases sont assez grandes)
            for k in range(N + 1):
                self.canevas.create_line(k * CASE, 0, k * CASE, N * CASE, fill="#e3e7ee")
                self.canevas.create_line(0, k * CASE, N * CASE, k * CASE, fill="#e3e7ee")

        p = tk.Frame(self.racine, bg=PANNEAU, padx=14, pady=12, width=230)
        p.grid(row=0, column=1, sticky="ns", padx=(6, 12), pady=12)
        p.pack_propagate(False)
        p.grid_propagate(False)

        tk.Label(p, text="Robot autonome", font=(F, 15, "bold"), bg=PANNEAU, fg=TEXTE).pack(anchor="w")
        tk.Label(p, text=f"Navigation dynamique - grille {N} x {N}", font=(F, 9), bg=PANNEAU,
                 fg=TEXTE_DISCRET).pack(anchor="w", pady=(0, 10))

        # Temps MOYEN de calcul (le critere de l'enonce)
        tk.Label(p, text="TEMPS MOYEN DE CALCUL", font=(F, 8, "bold"), bg=PANNEAU,
                 fg=TEXTE_DISCRET).pack(anchor="w")
        self.v_temps = tk.StringVar(value="-- ms")
        self.l_temps = tk.Label(p, textvariable=self.v_temps, font=(F, 28, "bold"),
                                bg=PANNEAU, fg=VERT)
        self.l_temps.pack(anchor="w")
        self.v_limite = tk.StringVar(value=f"limite moyenne : {limite_temps_ms(N):.0f} ms")
        tk.Label(p, textvariable=self.v_limite, font=(F, 9), bg=PANNEAU,
                 fg=TEXTE_DISCRET).pack(anchor="w", pady=(0, 8))

        # Statistiques (temps, longueur du chemin, cases explorees)
        self.v_long = tk.StringVar()
        self.v_dernier = tk.StringVar()
        self.v_algo = tk.StringVar()
        self.v_recalc = tk.StringVar()
        self.v_obst = tk.StringVar()
        for v in (self.v_long, self.v_dernier, self.v_algo, self.v_recalc, self.v_obst):
            tk.Label(p, textvariable=v, font=(F, 10), bg=PANNEAU, fg=TEXTE, wraplength=205,
                     justify="left").pack(anchor="w", pady=1)

        # Boutons
        tk.Frame(p, bg=PANNEAU, height=8).pack()
        self.b_start = self.bouton(p, "Demarrer", VERT, self.demarrer_pause)
        self.b_start.pack(fill="x", pady=2)
        self.bouton(p, "Remettre au depart", GRIS, self.remettre).pack(fill="x", pady=2)
        self.bouton(p, "Nouveaux obstacles", GRIS, self.generer_obstacles).pack(fill="x", pady=2)

        # Vitesse
        tk.Label(p, text="Vitesse du robot", font=(F, 9), bg=PANNEAU,
                 fg=TEXTE_DISCRET).pack(anchor="w", pady=(8, 0))
        self.vitesse = tk.IntVar(value=5)
        tk.Scale(p, from_=1, to=10, orient="horizontal", variable=self.vitesse,
                 showvalue=False, bg=PANNEAU, fg=TEXTE, troughcolor=GRIS,
                 highlightthickness=0, bd=0, activebackground=BLEU).pack(fill="x")

        # Legende
        leg = tk.Frame(p, bg=PANNEAU)
        leg.pack(anchor="w", pady=(8, 0))
        for i, (t, col) in enumerate([("Robot", ROBOT_C), ("Depart", DEPART_C), ("Arrivee", ARRIVEE_C),
                                      ("Obstacle", OBSTACLE_C), ("Chemin", CHEMIN_C)]):
            tk.Label(leg, bg=col, width=2).grid(row=i // 2, column=(i % 2) * 2, padx=(0, 4), pady=1)
            tk.Label(leg, text=t, font=(F, 9), bg=PANNEAU, fg=TEXTE).grid(
                row=i // 2, column=(i % 2) * 2 + 1, sticky="w", padx=(0, 12))

        self.v_msg = tk.StringVar()
        tk.Label(p, textvariable=self.v_msg, font=(F, 9, "bold"), bg=PANNEAU, fg=ROBOT_C,
                 wraplength=200, justify="left").pack(anchor="w", pady=(8, 0))
        tk.Label(p, text="Astuce : cliquez sur la grille pour\nchanger la destination.",
                 font=(F, 8), bg=PANNEAU, fg=TEXTE_DISCRET, justify="left").pack(
            side="bottom", anchor="w")

    def bouton(self, parent, texte, couleur, commande):
        return tk.Button(parent, text=texte, command=commande, bg=couleur, fg="white",
                         activebackground=couleur, activeforeground="white", relief="flat",
                         bd=0, font=(F, 10, "bold"), cursor="hand2", pady=5)

    # ---------- dessin ----------
    def couleur(self, i):
        if i == self.depart:
            return DEPART_C
        if i == self.arrivee:
            return ARRIVEE_C
        return OBSTACLE_C if self.nav.grille[i] else None

    def maj_case(self, i):
        """Seules les cases colorees (obstacles, depart, arrivee) ont un rectangle : economie de memoire."""
        ancien = self.items.pop(i, None)
        if ancien is not None:
            self.canevas.delete(ancien)
        col = self.couleur(i)
        if col is not None:
            l, c = divmod(i, N)
            self.items[i] = self.canevas.create_rectangle(
                c * CASE, l * CASE, (c + 1) * CASE, (l + 1) * CASE,
                fill=col, outline="#e3e7ee" if CASE >= 5 else "", tags="cel")

    def centre(self, i):
        l, c = divmod(i, N)
        return c * CASE + CASE // 2, l * CASE + CASE // 2

    def dessiner_robot(self):
        self.canevas.delete("dyn")
        if self.chemin:
            pts = [self.centre(self.robot)] + [self.centre(c) for c in self.chemin]
            self.canevas.create_line(*[v for pt in pts for v in pt], fill=CHEMIN_C,
                                     width=3 if CASE >= 5 else 2, tags="dyn")
        x, y = self.centre(self.robot)
        r = max(1, CASE // 2 - 1)
        self.canevas.create_oval(x - r, y - r, x + r, y + r, fill=ROBOT_C,
                                 outline="#7a5200", width=1, tags="dyn")

    def maj_stats(self):
        nav = self.nav
        moy = nav.moyenne_ms()
        self.v_temps.set(f"{moy:.2f} ms" if nav.nb_calculs else "-- ms")
        self.l_temps.config(fg=VERT if moy <= limite_temps_ms(N) else ROUGE)
        self.v_long.set(f"Chemin restant : {len(self.chemin)} pas")
        self.v_dernier.set(f"Dernier calcul : {nav.dernier_ms:.2f} ms, {nav.dernier_expl} cases explorees")
        self.v_algo.set(f"Methode : {nav.methode}")
        self.v_recalc.set(f"Recalculs : {self.nb_recalculs} (dont {nav.nb_reparations} reparations)")
        self.v_obst.set(f"Obstacles : {len(nav.obstacles) / (N * N) * 100:.0f} %")

    # ---------- calcul du chemin ----------
    def calculer(self, bloque=False):
        res, _, methode = self.nav.planifier(self.robot, self.arrivee, self.chemin, bloque)
        if res is None:
            self.chemin = deque()
            self.v_msg.set("Aucun chemin pour l'instant...")
        else:
            self.chemin = deque(res)
            if methode == "Reparation locale":
                self.v_msg.set("Detour local trouve.")
            else:
                self.v_msg.set("Plus court chemin trouve.")
        self.dessiner_robot()
        self.maj_stats()
        return res is not None

    # ---------- obstacles aleatoires ----------
    def generer_obstacles(self):
        self.arreter()
        nav = self.nav
        nav.grille = bytearray(N * N)
        nav.obstacles = []
        for i in range(N * N):
            if i not in (self.depart, self.arrivee) and random.random() < DENSITE_INITIALE:
                nav.grille[i] = 1
                nav.obstacles.append(i)
        self.canevas.delete("cel")
        self.items.clear()
        for i in nav.obstacles + [self.depart, self.arrivee]:
            self.maj_case(i)
        self.remettre()

    def changer_obstacles(self):
        """Environnement dynamique : a chaque pas, des obstacles disparaissent et d'autres
        apparaissent a des endroits tires au hasard."""
        nav = self.nav
        obs = nav.obstacles
        protege = (self.robot, self.depart, self.arrivee)

        for _ in range(random.randint(2, 5)):             # disparitions
            if obs:
                x = random.randrange(len(obs))
                cel = obs[x]
                obs[x] = obs[-1]                           # retrait en O(1)
                obs.pop()
                nav.grille[cel] = 0
                self.disparus.append(cel)
                self.maj_case(cel)

        for _ in range(random.randint(2, 5)):             # apparitions
            if len(obs) >= DENSITE_MAX * N * N:
                break
            cel = random.randrange(N * N)
            if not nav.grille[cel] and cel not in protege:
                nav.grille[cel] = 1
                obs.append(cel)
                self.maj_case(cel)
        self.canevas.tag_raise("dyn")

    def chemin_bloque(self):
        if not self.chemin:
            return self.robot != self.arrivee
        grille = self.nav.grille
        return any(grille[i] for i in self.chemin)

    def raccourci_possible(self):
        """Un obstacle disparu ne peut raccourcir le chemin que si
        h(robot, x) + h(x, arrivee) < longueur du chemin actuel."""
        lr, cr = divmod(self.robot, N)
        la, ca = divmod(self.arrivee, N)
        restant = len(self.chemin)
        for x in self.disparus:
            lx, cx = divmod(x, N)
            if heuristique(lr, cr, lx, cx) + heuristique(lx, cx, la, ca) < restant:
                return True
        return False

    # ---------- deplacement ----------
    def demarrer_pause(self):
        if self.en_route:
            self.arreter()
            return
        if self.robot == self.arrivee:
            self.remettre()
        self.en_route = True
        self.b_start.config(text="Pause", bg=ROUGE, activebackground=ROUGE)
        self.pas()

    def arreter(self):
        self.en_route = False
        if self.tache is not None:
            self.racine.after_cancel(self.tache)
            self.tache = None
        if hasattr(self, "b_start"):
            self.b_start.config(text="Demarrer", bg=VERT, activebackground=VERT)

    def pas(self):
        if not self.en_route:
            return
        self.changer_obstacles()

        bloque = self.chemin_bloque()
        raccourci = (not bloque) and self.raccourci_possible()
        self.disparus = []
        if bloque or raccourci:
            self.nb_recalculs += 1
            self.calculer(bloque)

        if self.chemin:
            self.robot = self.chemin.popleft()
            self.nb_pas += 1
            self.dessiner_robot()
            self.maj_stats()

        if self.robot == self.arrivee:
            self.arreter()
            self.v_msg.set(f"Destination atteinte en {self.nb_pas} pas !")
            return
        self.tache = self.racine.after(int(500 / self.vitesse.get()), self.pas)

    def remettre(self):
        self.arreter()
        self.robot = self.depart
        self.nb_pas = 0
        self.nb_recalculs = 0
        self.nav.raz_stats()
        self.disparus = []
        self.chemin = deque()
        self.calculer()
        self.v_msg.set("Pret : cliquez sur Demarrer.")

    def clic(self, ev):
        c, l = ev.x // CASE, ev.y // CASE
        if not (0 <= l < N and 0 <= c < N):
            return
        i = l * N + c
        if i in (self.robot, self.depart):
            return
        nav = self.nav
        ancienne = self.arrivee
        if nav.grille[i]:
            nav.grille[i] = 0
            nav.obstacles.remove(i)
        self.arrivee = i
        self.maj_case(ancienne)
        self.maj_case(i)
        self.chemin = deque()
        self.calculer()


if __name__ == "__main__":
    fenetre = tk.Tk()
    App(fenetre)
    fenetre.mainloop()