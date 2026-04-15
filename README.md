# Probabilistic Roadmap (PRM) Planner

Simple 2D PRM path planning demo with random triangular obstacles, hybrid node sampling, A* graph search, and path shortcutting.

## Files

- `main.py`: entry point, `CONFIG`, timing, and visualization.
- `prm.py`: roadmap sampling, collision-checked graph construction, A* query, and shortcut post-processing.
- `environment_2d.py`: random 2D world generation, obstacle collision tests, and plotting.

## Run

```bash
python3 main.py
```

Set `CONFIG["visualize"] = False` in `main.py` to run without plotting.

## Sampling Strategy

The roadmap uses a hybrid sampler:

- Uniform sampling spreads nodes across free space.
- Gaussian sampling biases samples toward obstacle boundaries by taking paired samples and keeping the free one when only one point is in collision.

This gives better obstacle coverage than pure uniform sampling while still maintaining global connectivity.

## Search Strategy

The planner:

1. Samples `num_samples` collision-free nodes.
2. Connects each node to its `k_neighbors` nearest neighbors when the edge is collision-free.
3. Inserts the start and goal into the roadmap at query time.
4. Runs A* on the roadmap using Euclidean edge cost and Euclidean heuristic.
5. Optionally shortens the returned path with random shortcut attempts.

## Parameter Tuning

`main.py` exposes a `CONFIG` dictionary:

- `num_samples`: More nodes improve coverage and success rate, but increase roadmap build time.
- `k_neighbors`: Higher values improve graph connectivity, but add more edge checks and can slow building.
- `step_size`: Resolution for edge collision checking. Smaller is safer but slower.
- `gaussian_sigma`: Spread of Gaussian samples around a seed point. Smaller values stay near obstacle boundaries; larger values behave more like broad exploration.
- `uniform_ratio`: Balance between uniform and Gaussian sampling. Increase it for more global coverage; decrease it to focus more on obstacle-rich regions.
- `shortcut_iterations`: More shortcut attempts can produce a shorter final path, but add post-processing time.
- `seed`: Fixes the random environment and query for repeatable runs.
- `visualize`: Enables or disables plotting.

Practical starting points:

- If no path is found often, increase `num_samples` first, then `k_neighbors`.
- If planning is too slow, reduce `num_samples` or increase `step_size` slightly.
- If narrow passages are hard to capture, lower `uniform_ratio` or tune `gaussian_sigma`.

## Example Outputs


### Given Environment
```bash
Start: (5.279088234179204, 5.625429503705652)
Goal: (5.21696122444958, 0.6491602973233841)
Initial path length: 51
Shortcut path length: 7
Roadmap build time: 5.4091 seconds
Path query time: 0.0239 seconds
Total planning time: 5.4330 seconds
Initial path plotted
Final shortcut path plotted
```
![Test_Env](/output/Test_Env.png)


### Random Environment 
```bash
Start: (9.658874866836143, 2.3989619778904787)
Goal: (3.146438228001509, 2.946581473701129)
Initial path length: 22
Shortcut path length: 4
Roadmap build time: 5.4500 seconds
Path query time: 0.0153 seconds
Total planning time: 5.4653 seconds
Initial path plotted
Final shortcut path plotted
```

![Random_Env](/output/Random_Env.png)