# Détection d'intrusions par apprentissage automatique (CIC-IDS2017)

IDS multi-classes (trafic normal et 14 types d'attaques).
Projet de TP, Master 1 ASR, Université de Béjaïa.

**Réalisé par :** Chinza Abdoudou et Ryma Allali
**Encadré par :** F. Cherifi

## Données
Télécharger les 8 fichiers CSV de [CIC-IDS2017](https://www.unb.ca/cic/datasets/ids-2017.html)
et les placer dans `data/row/` (les données ne sont pas dans le dépôt).

## Installation
Python 3.11 :

    pip install -r requirements.txt

## Exécution
Lancer les notebooks du dossier `notebooks/` dans l'ordre :

| Notebook | Rôle |
|---|---|
| 01_Chargerdataset | Chargement et échantillonnage |
| 02_visualisations | Exploration |
| 03_pretraitement_complet | Nettoyage et séparation train/test |
| 04_gestion_desequilibre | SMOTENC et poids de classes |
| 05_selectionVariables | Choix des 30 variables |
| 06_cv_comparaison | Validation croisée des 4 modèles |
| 07_entrainement_final | Entraînement et résultats sur le test |
| 08_evaluation_securite | Métriques de sécurité et seuil d'alerte |
| 09_analyse_critique | Vérification des scores élevés |

## Résultat principal
HistGradientBoosting, sur le test : F1 macro 0,909, rappel des attaques 99,97 %,
taux de faux positifs 0,35 %.

## Sources
- Sharafaldin, Lashkari, Ghorbani. *Toward Generating a New Intrusion Detection Dataset and Intrusion Traffic Characterization*. ICISSP, 2018.
- Engelen, Rimmer, Joosen. *Troubleshooting an Intrusion Detection Dataset: the CICIDS2017 Case Study*. IEEE SPW, 2021.
- Lashkari et al. *Characterization of Tor Traffic using Time based Features*. ICISSP, 2017 (CICFlowMeter).
- Bibliothèques : pandas, NumPy, scikit-learn, imbalanced-learn, Matplotlib, seaborn.
