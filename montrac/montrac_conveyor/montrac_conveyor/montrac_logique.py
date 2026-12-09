# Shuttle supervision of the Montrac: tracking of the shuttles from the sensors, shortest route,
# stop corridor, switch confirmation, anti-derailment hold.
#
# Written by the PGE team members who did the Montrac PLC part, in the team repository
# 5A-SRI-PGE-USINE4-0-2026/montrac (branch Merged, ros2_ws/src/montrac_driver/montrac_driver/
# montrac_logique.py, MIT license as declared in that package), copied here as of 09/12/2026.
#
# Only change: the import of their Modbus class (automate_plc.AutomateConvoyeur). The supervision
# only calls connected, ip, getCapteur(), setActionneur() and setAiguillage() on the object it is
# given; here that object is montrac_conveyor.gpio_plc.GpioPlc, which reads and writes the conveyor
# through ros2_control, so that the same logic runs on the real PLC and in Gazebo. Keep the rest
# identical to the team repository, so that their changes can be copied again as they are.

import json
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

AutomateConvoyeur = object  # PGE: see the header; was: from .automate_plc import AutomateConvoyeur

DELAI_DEGAGEMENT_AIG_S = 2.5

TRONCONS: List[str] = [
    "T0_HAUT", "T0_GAUCHE", "T0_BAS", "T0_DROITE",
    "T2_P2", "T1_P1", "T6_OUEST",
    "T3_P3", "T4_P4", "T8_BAS_D",
]

BOUCLE_CENTRALE = {"T0_HAUT", "T0_GAUCHE", "T0_BAS", "T0_DROITE"}

# (suivant_tout_droit_G, suivant_deviation_D)
TRANSITIONS: Dict[str, Tuple[Optional[str], Optional[str]]] = {
    "T0_HAUT":   ("T0_GAUCHE", None),
    "T0_GAUCHE": ("T0_BAS",    "T3_P3"),
    "T0_BAS":    ("T0_DROITE", None),
    "T0_DROITE": ("T0_HAUT",   "T2_P2"),
    "T2_P2":     ("T1_P1",     None),
    "T1_P1":     ("T6_OUEST",  None),
    "T6_OUEST":  ("T0_GAUCHE", None),
    "T3_P3":     ("T4_P4",     None),
    "T4_P4":     ("T8_BAS_D",  None),
    "T8_BAS_D":  ("T0_DROITE", None),
}

# Capteurs associés aux tronçons (noms identiques à automate_plc.py)
CAPTEURS_TRONCONS: List[Tuple[str, str]] = [
    ("PS22", "T1_P1"),
    ("PS2",  "T3_P3"),
    ("PS21", "T2_P2"),
    ("PS1",  "T0_GAUCHE"),
    ("PS4",  "T0_BAS"),
    ("PS3",  "T4_P4"),
    ("PS20", "T0_DROITE"),
    ("PS23", "T0_HAUT"),
    ("PS24", "T6_OUEST"),
    ("PS5",  "T8_BAS_D"),
    ("CP1",  "T3_P3"),
    ("CP9",  "T2_P2"),
    ("CPI1", "T3_P3"),
    ("CPI2", "T4_P4"),
    ("CPI7", "T2_P2"),
    ("CPI8", "T1_P1"),
]

NOM_STOP_TRONCON: Dict[str, str] = {
    "T0_GAUCHE": "ST1",
    "T3_P3":     "ST2",
    "T4_P4":     "ST3",
    "T0_BAS":    "ST4",
    "T8_BAS_D":  "ST5",
    "T0_DROITE": "ST20",
    "T2_P2":     "ST21",
    "T1_P1":     "ST22",
    "T0_HAUT":   "ST23",
    "T6_OUEST":  "ST24",
}

NOM_INDEX_TRONCON: Dict[str, str] = {
    "T3_P3": "PI1",
    "T4_P4": "PI2",
    "T2_P2": "PI7",
    "T1_P1": "PI8",
}

AIG_CAPTEURS: Dict[str, Tuple[str, str]] = {
    "A1":  ("D1D",  "D1G"),
    "A2":  ("D2D",  "D2G"),
    "A11": ("D11D", "D11G"),
    "A12": ("D12D", "D12G"),
}

# (aig_nom, pos_G_est_droite, pos_D_est_droite)
AIGUILLAGE_SORTIE: Dict[str, Tuple[str, bool, bool]] = {
    "T0_HAUT":   ("A12", False, False),
    "T0_GAUCHE": ("A1",  False, True),
    "T0_BAS":    ("A2",  False, False),
    "T0_DROITE": ("A11", False, True),
    "T6_OUEST":  ("A12", True,  True),
    "T8_BAS_D":  ("A2",  True,  True),
}


@dataclass
class Navette:
    nav_id: str
    troncon: str
    capteur: str = ""
    cible: Optional[str] = None
    en_attente_livraison: bool = False
    decision_txt: str = "INIT"


def trouver_chemin_plus_court(depart: str, cible: str) -> List[str]:
    if depart == cible:
        return [depart]
    file = deque([[depart]])
    visites = {depart}
    while file:
        chemin = file.popleft()
        courant = chemin[-1]
        suiv_g, suiv_d = TRANSITIONS.get(courant, (None, None))
        for voisin in (suiv_d, suiv_g):
            if voisin and voisin not in visites:
                nouveau_chemin = chemin + [voisin]
                if voisin == cible:
                    return nouveau_chemin
                visites.add(voisin)
                file.append(nouveau_chemin)
    return [depart]


class SupervisionMontrac:
    MAX_NAVETTES = 3

    def __init__(self, automate: AutomateConvoyeur):
        self.plc = automate
        self.running = False
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

        # Options de supervision
        self.pilotage_actif = True
        self.attendre_confirm_aig = True
        self.mode_test_aig = False
        self.test_aig_positions: Dict[str, str] = {"A1": "G", "A2": "G", "A11": "G", "A12": "G"}

        # Modes manuels (AUTO / ACTIF / DESACTIF) par nom d'actionneur
        self.mode_stops: Dict[str, str] = {nom: "AUTO" for nom in NOM_STOP_TRONCON.values()}
        self.mode_indexeurs: Dict[str, str] = {nom: "AUTO" for nom in NOM_INDEX_TRONCON.values()}

        # États courants lus depuis getCapteur()
        self.capteurs_actuels: Dict[str, int] = {}
        self.actionneurs_actuels: Dict[str, int] = {}
        self._anciens_capteurs: Dict[str, int] = {}

        # Capteurs ignorés temporairement suite à un retrait manuel (tant qu'ils restent à 1)
        self._capteurs_ignores_jusqua_zero: Set[str] = set()

        # Suivi des navettes et anti-déraillement
        self.occupation: Dict[str, Optional[str]] = {t: None for t in TRONCONS}
        self.navettes: Dict[str, Navette] = {}
        self._prochain_num = 1
        self._maintien_aig_jusqua: Dict[str, Tuple[bool, float]] = {}
        self._derniere_cmd_aig: Dict[str, str] = {}

    def demarrer(self):
        if not self.running:
            self.running = True
            self._thread = threading.Thread(target=self._boucle_supervision, daemon=True)
            self._thread.start()

    def arreter(self):
        self.running = False

    def reset_navettes(self):
        with self._lock:
            self.occupation = {t: None for t in TRONCONS}
            self.navettes.clear()
            self._maintien_aig_jusqua.clear()
            self._derniere_cmd_aig.clear()
            self._capteurs_ignores_jusqua_zero.clear()
            self._prochain_num = 1
            self._anciens_capteurs.clear()

    def retirer_navette(self, nav_id: str) -> Tuple[bool, str]:
        """Supprime une navette de la gestion et de l'IHM jusqu'à une nouvelle détection."""
        with self._lock:
            if nav_id not in self.navettes:
                return False, f"{nav_id} introuvable"

            nav = self.navettes.pop(nav_id)
            if self.occupation.get(nav.troncon) == nav_id:
                self.occupation[nav.troncon] = None

            # Ignorer les capteurs actifs sur ce tronçon tant qu'ils ne retombent pas à 0
            for cap, tr in CAPTEURS_TRONCONS:
                if tr == nav.troncon and self.capteurs_actuels.get(cap, 0) == 1:
                    self._capteurs_ignores_jusqua_zero.add(cap)

        return True, f"RETRAIT : {nav_id} retiree (en attente nouvelle detection)"

    def valider_destination(self, nav_id: str, cible: str) -> Tuple[bool, str]:
        if cible not in TRONCONS:
            return False, f"Troncon inconnu : {cible}"
        with self._lock:
            if self.mode_test_aig:
                self.mode_test_aig = False
            if nav_id not in self.navettes:
                return False, f"{nav_id} pas encore detectee par les capteurs"
            nav = self.navettes[nav_id]
            nav.cible = cible
            nav.en_attente_livraison = (nav.troncon == cible)
        return True, f"DESTINATION VALIDEE : {nav_id} -> {cible}"

    def liberer_navette(self, nav_id: str) -> Tuple[bool, str]:
        with self._lock:
            if nav_id not in self.navettes:
                return False, f"{nav_id} introuvable"
            nav = self.navettes[nav_id]
            nav.cible = None
            nav.en_attente_livraison = False
        return True, f"LIBERATION : {nav_id} libre -> tourne en rond au centre"

    def _aiguillage_est_en_position(self, aig: str, vers_droite: bool) -> bool:
        cap_d, cap_g = AIG_CAPTEURS[aig]
        cap = cap_d if vers_droite else cap_g
        return self.capteurs_actuels.get(cap, 0) == 1

    def _section_est_libre(self, troncon: str, nav_id: str) -> bool:
        occupant = self.occupation.get(troncon)
        return (occupant is None) or (occupant == nav_id)

    def _construire_itineraire_navette(self, nav: Navette) -> List[str]:
        if nav.cible:
            return trouver_chemin_plus_court(nav.troncon, nav.cible)

        itineraire = [nav.troncon]
        courant = nav.troncon
        for _ in range(4):
            suiv_c, _ = TRANSITIONS.get(courant, (None, None))
            if suiv_c is None or suiv_c in itineraire:
                break
            itineraire.append(suiv_c)
            courant = suiv_c
        return itineraire

    def _verifier_rotation_aiguillage(
        self, troncon_courant: str, troncon_suivant: str, maintenant: float
    ) -> Tuple[Optional[str], Optional[bool], bool, str]:
        info_aig = AIGUILLAGE_SORTIE.get(troncon_courant)
        if info_aig is None:
            return None, None, True, "VOIE DIRECTE"

        aig_nom, pos_g, pos_d = info_aig
        _, suiv_dev = TRANSITIONS.get(troncon_courant, (None, None))
        rotation_droite = pos_d if (suiv_dev is not None and troncon_suivant == suiv_dev) else pos_g
        sens_str = "D" if rotation_droite else "G"

        # 1. Maintien anti-deraillement
        if aig_nom in self._maintien_aig_jusqua:
            pos_maintenue, fin_maintien = self._maintien_aig_jusqua[aig_nom]
            if maintenant < fin_maintien and pos_maintenue != rotation_droite:
                return aig_nom, pos_maintenue, False, f"DEGAGEMENT {aig_nom} ({fin_maintien - maintenant:.1f}s)"

        # 2. Confirmation capteur position (DiD / DiG)
        if not self.attendre_confirm_aig:
            return aig_nom, rotation_droite, True, f"{aig_nom}->{sens_str} (CMD)"

        if self._aiguillage_est_en_position(aig_nom, rotation_droite):
            return aig_nom, rotation_droite, True, f"{aig_nom}={sens_str} OK"
        return aig_nom, rotation_droite, False, f"ATTENTE {aig_nom}->{sens_str}"

    def _mettre_a_jour_detection(self, maintenant: float):
        aucune_navette = (len(self.navettes) == 0)

        for cap, troncon in CAPTEURS_TRONCONS:
            val = self.capteurs_actuels.get(cap, 0)
            ancien = self._anciens_capteurs.get(cap, 0)
            front = (val == 1 and ancien == 0)
            self._anciens_capteurs[cap] = val

            # Réarmer le capteur dès qu'il repasse à 0 après un retrait manuel
            if val == 0:
                self._capteurs_ignores_jusqua_zero.discard(cap)
                continue

            # Ignorer tant que la navette retirée n'a pas dégagé le capteur
            if cap in self._capteurs_ignores_jusqua_zero:
                continue

            if not (aucune_navette or front or val == 1):
                continue

            occupant = self.occupation.get(troncon)
            if occupant is not None and occupant in self.navettes:
                nav = self.navettes[occupant]
                nav.capteur = cap
                if nav.cible == troncon:
                    nav.en_attente_livraison = True
                continue

            deplacee = False
            for nav in self.navettes.values():
                suiv_c, suiv_d = TRANSITIONS.get(nav.troncon, (None, None))
                if troncon in (suiv_c, suiv_d) and not nav.en_attente_livraison:
                    ancien_troncon = nav.troncon
                    self.occupation[ancien_troncon] = None
                    self.occupation[troncon] = nav.nav_id
                    nav.troncon = troncon
                    nav.capteur = cap
                    if nav.cible == troncon:
                        nav.en_attente_livraison = True

                    # Maintien 2.5s anti-deraillement sur A12 et A2
                    if ancien_troncon == "T6_OUEST" and troncon == "T0_GAUCHE":
                        self._maintien_aig_jusqua["A12"] = (True, maintenant + DELAI_DEGAGEMENT_AIG_S)
                    elif ancien_troncon == "T8_BAS_D" and troncon == "T0_DROITE":
                        self._maintien_aig_jusqua["A2"] = (True, maintenant + DELAI_DEGAGEMENT_AIG_S)

                    deplacee = True
                    break

            if not deplacee and self.occupation.get(troncon) is None and len(self.navettes) < self.MAX_NAVETTES:
                # Attribuer le plus petit identifiant libre (NAV_1, NAV_2 ou NAV_3)
                ids_utilises = set(self.navettes.keys())
                nav_id = next(
                    (f"NAV_{i}" for i in range(1, self.MAX_NAVETTES + 1) if f"NAV_{i}" not in ids_utilises),
                    f"NAV_{self._prochain_num}",
                )
                self._prochain_num += 1
                self.occupation[troncon] = nav_id
                self.navettes[nav_id] = Navette(nav_id=nav_id, troncon=troncon, capteur=cap)

    def _calculer_consignes(self, maintenant: float) -> Tuple[Dict[str, int], Dict[str, str], Dict[str, int]]:
        consignes_stops: Dict[str, int] = {nom: 0 for nom in NOM_STOP_TRONCON.values()}
        consignes_pi: Dict[str, int] = {nom: 0 for nom in NOM_INDEX_TRONCON.values()}
        consignes_aig: Dict[str, str] = {}

        if self.mode_test_aig:
            consignes_aig = dict(self.test_aig_positions)
            self._appliquer_modes_manuels(consignes_stops, consignes_pi)
            return consignes_stops, consignes_aig, consignes_pi

        if not self.navettes:
            self._appliquer_modes_manuels(consignes_stops, consignes_pi)
            return consignes_stops, consignes_aig, consignes_pi

        # Regle 2 : ST1 toujours ouvert (1) en AUTO
        consignes_stops["ST1"] = 1

        aig_d_req = {"A1": False, "A2": False, "A11": False, "A12": False}
        aig_verrouilles_cycle: Dict[str, str] = {}
        sections_reservees: Dict[str, str] = {}

        for aig_nom in list(self._maintien_aig_jusqua.keys()):
            pos_d_maintenue, fin_ts = self._maintien_aig_jusqua[aig_nom]
            if maintenant < fin_ts:
                aig_d_req[aig_nom] = pos_d_maintenue
                aig_verrouilles_cycle[aig_nom] = "TEMPO_DEGAGEMENT"
            else:
                del self._maintien_aig_jusqua[aig_nom]

        for nav in sorted(self.navettes.values(), key=lambda n: n.nav_id):
            # 1. Navette sur cible -> STi=0, PIi=1
            if nav.cible and nav.troncon == nav.cible:
                nav.en_attente_livraison = True
                nav.decision_txt = f"POSTE {nav.capteur or nav.troncon} (VERROU PI ACTIF)"
                nom_pi = NOM_INDEX_TRONCON.get(nav.troncon)
                if nom_pi:
                    consignes_pi[nom_pi] = 1
                continue

            nav.en_attente_livraison = False
            itineraire = self._construire_itineraire_navette(nav)
            if len(itineraire) < 2:
                nav.decision_txt = f"ARRET {nav.capteur} (PAS DE VOIE)"
                continue

            # 2. Regle 3 : Anticipation A1 des PS23 (T0_HAUT) ou PS24 (T6_OUEST)
            a1_prete = True
            if nav.troncon in ("T0_HAUT", "T6_OUEST", "T0_GAUCHE"):
                a1_vers_d = ("T3_P3" in itineraire)
                if aig_verrouilles_cycle.get("A1") in (None, nav.nav_id):
                    aig_verrouilles_cycle["A1"] = nav.nav_id
                    aig_d_req["A1"] = a1_vers_d
                if self.attendre_confirm_aig and not self._aiguillage_est_en_position("A1", a1_vers_d):
                    a1_prete = False

            if nav.troncon in ("T0_HAUT", "T6_OUEST") and not a1_prete:
                sens_a1 = "D" if ("T3_P3" in itineraire) else "G"
                nav.decision_txt = f"STOP {NOM_STOP_TRONCON[nav.troncon]} | ANTICIPATION A1->{sens_a1}"
                continue

            # 3. Regle 1 : Ouverture corridor STi
            stops_ouverts: List[str] = []
            motif_fin = ""

            for idx in range(len(itineraire) - 1):
                tr_actuel = itineraire[idx]
                tr_suivant = itineraire[idx + 1]

                if not self._section_est_libre(tr_suivant, nav.nav_id):
                    occupant = self.occupation.get(tr_suivant)
                    motif_fin = f"CANTON {tr_suivant} ({occupant})"
                    break
                if tr_suivant in sections_reservees and sections_reservees[tr_suivant] != nav.nav_id:
                    motif_fin = f"RESERVE {tr_suivant}"
                    break

                aig_nom, rot_droite, aig_pret, msg_aig = self._verifier_rotation_aiguillage(
                    tr_actuel, tr_suivant, maintenant
                )
                if aig_nom is not None and rot_droite is not None:
                    owner = aig_verrouilles_cycle.get(aig_nom)
                    if owner is not None and owner != nav.nav_id:
                        motif_fin = f"ATTENTE {aig_nom} ({owner})"
                        break
                    aig_verrouilles_cycle[aig_nom] = nav.nav_id
                    aig_d_req[aig_nom] = rot_droite

                if not aig_pret:
                    motif_fin = f"STOP {NOM_STOP_TRONCON.get(tr_actuel, tr_actuel)} : {msg_aig}"
                    break

                sections_reservees[tr_suivant] = nav.nav_id
                nom_st = NOM_STOP_TRONCON.get(tr_actuel)
                if nom_st:
                    consignes_stops[nom_st] = 1
                    stops_ouverts.append(nom_st)

                if nav.cible and tr_suivant == nav.cible:
                    motif_fin = f"CIBLE {nav.cible}"
                    break

            if stops_ouverts:
                nav.decision_txt = f"STi ACTIFS [{'->'.join(stops_ouverts)}] | {motif_fin}"
            else:
                nav.decision_txt = motif_fin or f"ATTENTE {nav.capteur}"

        for aig, vers_droite in aig_d_req.items():
            consignes_aig[aig] = "D" if vers_droite else "G"

        self._appliquer_modes_manuels(consignes_stops, consignes_pi)
        return consignes_stops, consignes_aig, consignes_pi

    def _appliquer_modes_manuels(self, consignes_stops: Dict[str, int], consignes_pi: Dict[str, int]):
        for nom, mode in self.mode_stops.items():
            if mode == "ACTIF":
                consignes_stops[nom] = 1
            elif mode == "DESACTIF":
                consignes_stops[nom] = 0

        for nom, mode in self.mode_indexeurs.items():
            if mode == "ACTIF":
                consignes_pi[nom] = 1
            elif mode == "DESACTIF":
                consignes_pi[nom] = 0

    def _appliquer_sorties_bas_niveau(
        self,
        consignes_stops: Dict[str, int],
        consignes_aig: Dict[str, str],
        consignes_pi: Dict[str, int],
    ):
        """Envoie uniquement les changements d'état via setActionneur et setAiguillage."""
        for nom_st, val in consignes_stops.items():
            if self.actionneurs_actuels.get(nom_st) != val:
                self.plc.setActionneur(nom_st, val)

        for nom_pi, val in consignes_pi.items():
            if self.actionneurs_actuels.get(nom_pi) != val:
                self.plc.setActionneur(nom_pi, val)

        for aig_nom, sens in consignes_aig.items():
            deja_en_pos = self._aiguillage_est_en_position(aig_nom, sens == "D")
            if not deja_en_pos or self._derniere_cmd_aig.get(aig_nom) != sens:
                nom_cmd = f"{aig_nom} {'Droite' if sens == 'D' else 'Gauche'}"
                self.plc.setAiguillage(nom_cmd)
                self._derniere_cmd_aig[aig_nom] = sens

    def _boucle_supervision(self):
        while self.running:
            if self.plc.connected:
                try:
                    data = json.loads(self.plc.getCapteur())
                    maintenant = time.monotonic()
                    with self._lock:
                        self.capteurs_actuels = data.get("capteurs", {})
                        self.actionneurs_actuels = data.get("actionneurs", {})
                        self._mettre_a_jour_detection(maintenant)

                        if self.pilotage_actif:
                            c_stops, c_aig, c_pi = self._calculer_consignes(maintenant)
                        else:
                            c_stops = {nom: 0 for nom in NOM_STOP_TRONCON.values()}
                            c_pi = {nom: 0 for nom in NOM_INDEX_TRONCON.values()}
                            c_aig = {}

                    if self.pilotage_actif:
                        self._appliquer_sorties_bas_niveau(c_stops, c_aig, c_pi)
                except Exception:
                    pass
            time.sleep(0.08)

    def get_snapshot_etat(self) -> dict:
        """Fournit une copie propre des données pour l'interface graphique."""
        with self._lock:
            return {
                "connected": self.plc.connected,
                "ip": self.plc.ip,
                "capteurs": dict(self.capteurs_actuels),
                "actionneurs": dict(self.actionneurs_actuels),
                "mode_test_aig": self.mode_test_aig,
                "navettes": {
                    k: Navette(v.nav_id, v.troncon, v.capteur, v.cible, v.en_attente_livraison, v.decision_txt)
                    for k, v in self.navettes.items()
                },
            }
    def appeler_navette(self, cible: str, nav_id: Optional[str] = None) -> Tuple[bool, str, str]:
        """
        Appelle une navette vers le troncon 'cible'.
        Si nav_id est None ou vide, selectionne automatiquement la navette la plus proche.
        Retourne (succes, nav_id_choisie, message).
        """
        if cible not in TRONCONS:
            return False, "", f"Troncon cible inconnu : {cible}"

        with self._lock:
            if self.mode_test_aig:
                self.mode_test_aig = False

            if not self.navettes:
                return False, "", "Aucune navette detectee sur le circuit"

            # Selection explicite ou automatique (plus court chemin)
            if nav_id and nav_id.strip():
                if nav_id not in self.navettes:
                    return False, nav_id, f"{nav_id} introuvable"
                nav_choisie = self.navettes[nav_id]
            else:
                # Priorite aux navettes libres (sans cible), sinon la plus proche
                candidates = [n for n in self.navettes.values() if n.cible is None] or list(self.navettes.values())
                nav_choisie = min(
                    candidates,
                    key=lambda n: len(trouver_chemin_plus_court(n.troncon, cible))
                )

            nav_choisie.cible = cible
            nav_choisie.en_attente_livraison = (nav_choisie.troncon == cible)
            return True, nav_choisie.nav_id, f"Appel {nav_choisie.nav_id} -> {cible} lance"