# Experiments

- [Experiment 1 · Can HeRo learn to explore Arena 7?](experiment_01/README.md) — a first project in reinforcement learning

## Paper reproductions

Keep each paper in its own folder. To start a study, copy the template from the project root and use a short Python-compatible name.

```bash
cp -r experiments/template experiments/author_year_method
python -m experiments.author_year_method.evaluate --arena 3 --robots 2 --steps 10
```

The template runs headlessly and commands zero velocity. Replace the policy in `policy.py` and define the paper’s evaluation protocol in `evaluate.py`. For reinforcement learning, keep training, network definitions, preprocessing and hyperparameters alongside the evaluation code. Store generated checkpoints, plots and logs under `results/author_year_method/` to keep them out of Git.

In the study README, record the paper citation, model or checkpoint source, observations, action units, timing, rewards, seeds, termination rules, metrics and any differences from the paper.

### Shared interface

`testbed.arena.build_arena` returns a settled scene. Matching indices in `robots`, `controls` and `banks` refer to the same robot. Each bank returns eight readings keyed by sensor name. Preserve the status when a relative signal is undefined. Avoid feeding simulator diagnostics to a policy unless the experiment explicitly uses them.

One call to `world.scene.step()` advances all robots by `world.dt` seconds. The template samples every step. Choose the action interval for each paper. Start a fresh process for another arena because the builder initializes Genesis.
