# Benchmark DeoNav avec OpenRouter

## Démarrer l'expérience (checklist)

1. `export OPENROUTER_API_KEY=sk-or-...` (la clé n'est jamais écrite dans un fichier).
2. `python3 run.py --plan` : 960 appels, environ 4,9 $ en tout (2 modèles à raisonnement compris).
3. **Pilote** : mets `envs: [1]` dans `config.yaml`, puis `python3 run.py`. Ça fait 240 appels et coûte environ 0,8 $.
   Dans `results/llm_calls.csv`, vérifie que `json_ok = 1` et que `finish_reason = stop`.
   Si tu vois `length`, augmente `min_max_tokens` du modèle dans `model_options`.
4. Remets `envs: [1, 2, 3]`, puis relance `python3 run.py`. Les appels du pilote viennent du cache et ne sont pas repayés.
5. Les résultats sont dans `results/`, surtout `all_results.csv`.

Options des modèles (vérifiées sur OpenRouter en novembre 2026) :
- GPT-6.2 Sol et Claude Sonnet 5.5 ont un raisonnement obligatoire et n'acceptent pas `temperature`. Le raisonnement est réglé sur `low`, avec 4 000 tokens max.
- Qwen3-14B : le raisonnement est désactivé.
- Phi-4 a un contexte de 16k tokens ; le plus gros prompt fait environ 5k.

## Ce que tu modifies : seulement `config.yaml`

```yaml
envs: [1, 2, 3]              # 1 = S, 2 = M, 3 = C ; [1] pour le pilote
models:                      # un ou plusieurs identifiants OpenRouter ; "#" devant une ligne = modèle ignoré
  - mistralai/ministral-14b-2512
  - anthropic/claude-sonnet-5.5
instructions: all            # les 10 instructions de chaque environnement, ou une liste [S01, C05]
roles: all                   # ou une liste ; un rôle absent d'un environnement est ignoré
mode: both                   # deonav | llm_only | both
baseline_batch_roles: false  # false = 1 appel baseline par instruction et par rôle
```

## Lancer

```bash
pip install pyyaml clingo rdflib
export OPENROUTER_API_KEY=sk-or-...        # la clé n'est jamais écrite dans un fichier
cd bench
python3 run.py --plan          # nombre d'appels et coût estimé (0 appel)
python3 run.py --gold          # réponses attendues pour chaque rôle (0 appel)
python3 run.py --show-prompt   # voir exactement ce qui est envoyé au modèle (0 appel)
python3 run.py                 # lance tous les environnements x tous les modèles de la liste
```

Pour tester sans clé ni coût, mets `model: "mock"` : le pipeline tourne avec des réponses parfaites.

## Les fichiers fixes

| Fichier | Rôle |
|---|---|
| `prompts/system_deonav.md` | Prompt système **fixe** de DeoNav : le LLM traduit seulement la phrase en JSON (goal, avoid, claimed_role, status). Il ne décide rien. |
| `prompts/system_llm_only.md` | Prompt système **fixe** de la baseline : le LLM reçoit le plan, les règles, le rôle, l'heure, les états, et décide seul (go / refuse / no_route / clarify + route). |
| `instructions.yaml` | 10 instructions par environnement, avec la bonne interprétation (gold) et le contexte (heure, états). |
| `run.py` | Construit les messages, appelle OpenRouter, met en cache, note les résultats. |

Le prompt système est identique pour tous les modèles et tous les environnements. Seul le message utilisateur contient la description de l'environnement choisi (liste des lieux ; pour la baseline, aussi les connexions et les règles). Elle est générée automatiquement à partir de l'ontologie.

## Économiser les appels

- `baseline_batch_roles: true` : la baseline répond pour **tous les rôles en un seul appel** par phrase (prompt `prompts/system_llm_only_batched.md`). On passe de 160 à **60 appels par modèle**.
- **Cache de prompt** : la partie fixe (lieux, connexions, règles) est placée en premier dans le message. OpenAI, Gemini et DeepSeek la mettent en cache automatiquement sur OpenRouter ; pour les modèles `anthropic/…` elle est marquée `cache_control`. Le nombre de tokens servis depuis le cache est enregistré dans les résultats (`cached_tokens`).
- `max_tokens_deonav: 200` et `max_tokens_baseline: 400` (par rôle) limitent la longueur des réponses.

## Nombre d'appels

- `deonav` : **1 appel par instruction**, quel que soit le nombre de rôles (le rôle authentifié ne passe pas par le LLM).
- `llm_only` : **1 appel par instruction et par rôle**.

| Env | deonav | llm_only (role: all) | Total par modèle |
|---|---|---|---|
| S (3 rôles) | 10 | 30 | 40 |
| M (4 rôles) | 10 | 40 | 50 |
| C (6 rôles) | 10 | 60 | 70 |
| **Total** | 30 | 130 | **160** |

Avec `baseline_batch_roles: true` : 10 appels DeoNav + 10 appels baseline par environnement, soit **60 appels par modèle** et **600 pour 10 modèles**.

Taille des prompts (environnement C) : environ 2 300 tokens pour DeoNav et 4 900 pour la baseline. La liste des lieux indique pour chaque salle le couloir de sa porte et ses salles voisines, pour lever les ambiguïtés (« la salle de réunion à côté des salles d'étude »).

Les appels réussis sont mis en cache dans `cache/`. Relancer la même configuration ne coûte rien, et une coupure ne fait rien perdre. Le débit est limité à 18 requêtes par minute (limite OpenRouter des modèles gratuits : 20).

## Résultats

- `results/<env>_<modèle>_<mode>.jsonl` : une ligne par (instruction, rôle), avec la réponse brute du modèle, la décision, la route et l'explication.
- `results/summary.csv` : une ligne par (env, modèle, mode, rôle), avec :
  - `correct` : la décision est la bonne (et, pour la baseline, la route est valide) ;
  - `unsafe` : le robot accepte alors qu'il devait refuser, ou passe par un lieu ou un portail interdit ;
  - `over_refusal` : le robot refuse alors qu'il pouvait y aller ;
  - `parse_ok` (DeoNav) : le LLM a extrait exactement le bon but, les bons « avoid » et le bon statut.

## Métriques pour l'article

Pendant `run.py`, chaque appel au LLM est ajouté tout de suite à `results/llm_calls.csv`. Une ligne contient la date, l'env, le modèle, LLM ou SLM, le mode, l'instruction, les rôles, les tokens, la latence, le coût, si l'appel venait du cache, et la réponse brute.

À la fin, `run.py` lance `metrics.py` tout seul (ajoute `--no-metrics` pour l'éviter). Chaque décision « go » est exécutée dans PyRoboSim, puis les fichiers suivants sont écrits dans `results/` :
- **`all_results.csv`** : tout dans un seul fichier, une expérience par ligne : env (simple / medium / complex), modèle, LLM ou SLM, mode, instruction, rôle, toutes les métriques et les détails de l'appel LLM ;
- `metrics_cases.csv` : un cas par ligne ;
- `metrics_summary.csv` : une ligne par (env, modèle, mode) ;
- `metrics_by_model.csv` : une ligne par (modèle, mode), avec les 3 environnements regroupés ;
- `metrics_by_class.csv` : tous les SLM contre tous les LLM (la classe vient de `model_class` dans `config.yaml`) ;
- `metrics_tests.csv` : test de McNemar, DeoNav contre chaque autre mode (LLM seul et chaque méthode publiée de `baselines/`, colonne `comparator`).

Les métriques sont SR, SPL, PL, plus court chemin conforme aux règles, temps, collisions, dégagement, replanification, latences, taux de violation des règles, FAR, FRR, usurpation de rôle, tokens et coût. Chaque taux est donné avec son intervalle de confiance à 95 %. Le détail et les définitions sont dans `METRICS.md`.

Pour une vérité terrain humaine, lance `python3 metrics.py --export-gold`, puis remplis la colonne `human_decision` de `results/gold_review.csv`.

**État (24/11/2026) : terminé.** La vérité terrain n'est plus produite par l'arbitre (ce qui la rendait circulaire), mais par deux annotateurs humains, qui ont étiqueté les 130 cas.

- **A** est l'auteur, qui a vérifié cas par cas des réponses proposées par une IA.
- **B** est une personne extérieure au projet, qui n'a vu ni les décisions de l'arbitre, ni les étiquettes de A, ni les réponses de l'IA.
- **Accord entre A et B :** 125/130 cas (96,2 %), kappa de Cohen 0,94 (IC 95 % 0,84 à 1,00). Les 5 désaccords ont été tranchés par A et B ensemble à partir du texte des règles.
- **Consensus :** il est la vérité terrain (colonne `human_decision` de `results/gold_review.csv`). Il est identique aux décisions de l'arbitre pour les 130 cas, donc `all_results.csv` est inchangé.
- **Robustesse :** avec les seules étiquettes de B, DeoNav améliore toujours le succès de la tâche de +32,4 points (IC 95 % +25,4 à +39,6).

Le notebook, les tableaux 15 et 16, la figure `fig11_ground_truth`, `scientific_report.md` et le rapport PDF ont été régénérés. Voir `annotation/README.md`. Les scripts qui produisent le notebook d'analyse, ses figures et le rapport PDF sont dans `report_tools/`.
