# Guide de Workflow Python & Git — Robotic Laboratory (travail à 2)

> **Objectif :** même cadre propre que le [Guide Master](../../../Guide_Workflow_Python_Master.md) (venv hors OneDrive), adapté à un **projet `uv` partagé via Git** entre deux personnes.

---

## 1. Principe : ce qui est partagé vs ce qui reste local

| Élément | Où | Partagé ? |
| :--- | :--- | :--- |
| Code (`src/`), notebooks, `report/`, `docs/` | Dossier projet (OneDrive + Git) | **Oui, via Git** (GitHub = source de vérité) |
| `pyproject.toml` + `uv.lock` | Dossier projet | **Oui** : garantit les mêmes versions chez les deux |
| `.venv` | **Local, hors OneDrive** | **Non** : chacun le sien, recréé par `uv sync` |

> [!WARNING]
> Le `.venv` actuel dans le dossier projet contient ~14 000 fichiers qui sont synchronisés par OneDrive. À déplacer hors OneDrive (section 3).
> Ne jamais copier un `.venv` entre PC : on le recrée avec `uv sync`.

Différence avec le guide Master : ici on utilise le **mode projet** de `uv` (`pyproject.toml` + `uv.lock`), pas `uv pip install` à la main. Les dépendances se déclarent avec `uv add`, jamais avec `pip install` (sinon le collègue ne les aurait pas).

---

## 2. Installation (une fois, chaque personne)

```powershell
git clone https://github.com/noealmonte/MSc-Pres.-Eng.---Robotic-Laboratory.git
cd "Robotic Laboratory"
uv sync
```
`uv sync` crée le venv et installe exactement les versions de `uv.lock`.

---

## 3. Placer le venv hors OneDrive (Noé — Windows/OneDrive)

Variable d'environnement utilisateur `UV_PROJECT_ENVIRONMENT` : `uv` créera le venv à cet endroit au lieu de `.venv`.

```powershell
# 1. Définir (une seule fois, puis rouvrir VS Code / le terminal)
[Environment]::SetEnvironmentVariable("UV_PROJECT_ENVIRONMENT", "C:\Users\noeal\.venvs\robotics-lab", "User")

# 2. Supprimer l'ancien .venv (dans OneDrive) puis recréer le nouveau
Remove-Item -Recurse -Force ".venv"
uv sync

# 3. (optionnel) kernel Jupyter nommé
uv run python -m ipykernel install --user --name robotics-lab --display-name "Python (Robotics Lab)"
```

Le collègue n'a **rien à changer** : s'il n'est pas dans OneDrive, son `.venv` local au projet est ignoré par Git (`.gitignore`).

**VS Code** : `Ctrl+Shift+P` → *Python: Select Interpreter* → `C:\Users\noeal\.venvs\robotics-lab\Scripts\python.exe`. Notebook : *Select Kernel* → `Python (Robotics Lab)`.
Ce choix est stocké localement par VS Code, donc ne perturbe pas le collègue. Ne pas committer de chemin absolu personnel dans `.vscode/settings.json`.

---

## 4. Commandes quotidiennes

| Action | Commande |
| :--- | :--- |
| Lancer un script | `uv run python src/Meca500Test.py` |
| Ajouter une dépendance (modifie `pyproject.toml` + `uv.lock`) | `uv add <package>` |
| Ajouter une dépendance dev | `uv add --dev <package>` |
| Synchroniser après un `git pull` | `uv sync` |
| Lister les packages | `uv pip list` |
| Mettre à jour `uv` | `uv self update` |

> **Après un `git pull` qui touche `pyproject.toml`/`uv.lock` → toujours `uv sync`.**

---

## 5. Workflow Git à deux (éviter les conflits)

### Routine
```powershell
git pull --rebase        # AVANT de commencer
# ... travail ...
git add <fichiers>
git commit -m "message clair"
git pull --rebase
git push                 # dès que possible, petits commits fréquents
```

### Règles pour ne pas se marcher dessus
1. **Se répartir les fichiers** : un seul auteur à la fois par fichier (surtout `report/contenu/*.typ`, 1 fichier par session → répartir les sessions/sections).
2. **Notebooks `.ipynb`** : source de conflits (JSON + sorties). Un seul éditeur à la fois ; idéalement effacer les sorties avant commit (*Clear All Outputs*) ou mettre la logique réutilisable dans `src/`.
3. **`uv.lock`** : en cas de conflit, ne pas le fusionner à la main : garder `pyproject.toml` fusionné puis `uv lock`.
4. **Branches (optionnel)** : `git switch -c session3-noe`, puis merge/PR dans `main`.
5. **Ne jamais committer** : `.venv`, PDF générés, `downloads/`, données volumineuses (voir `.gitignore`).
6. **OneDrive + Git** : le dossier `.git` est dans OneDrive ; éviter d'ouvrir le projet sur 2 PC en même temps via OneDrive. Pour une machine différente, préférer un `git clone` hors OneDrive (ex. `C:\dev\`).

### Répartition suggérée (à valider avec le collègue)
| Zone | Responsable |
| :--- | :--- |
| `src/` Python (Meca500, répétabilité) | à définir |
| `notebooks/` (SymPy cinématique) | à définir |
| `report/contenu/N_*.typ` (1 fichier = 1 personne) | à définir |

---

## 6. Rappels labo (matériel)

- **Un seul client connecté au robot** (web *ou* script) ; finir par `del meca`.
- Ne pas exécuter `Meca500Test.py` d'un bloc : cellules `#%%`.
- Vitesse ≤ 5 %, main sur l'E-Stop.
- Détails sessions/rapport : [LAB_GUIDE.md](LAB_GUIDE.md).

---

## 7. État actuel

- **Projet** : `...\06_Control_and_Automation\Robotic Laboratory` (Python ≥ 3.12, `uv`)
- **Dépôt** : https://github.com/noealmonte/MSc-Pres.-Eng.---Robotic-Laboratory
- **Venv cible (Noé)** : `C:\Users\noeal\.venvs\robotics-lab` *(à créer, section 3)*
- **Dépendances** : numpy, scipy, sympy, matplotlib, grpcio, protobuf (+ ipykernel en dev)
