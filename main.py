import numpy as np
import pylab as pl
import environment_2d
from prm import PRM
import time

CONFIG = {
    "num_samples": 1000,
    "k_neighbors": 10,
    "step_size": 5e-3,
    "gaussian_sigma": 0.5,
    "uniform_ratio": 0.4,
    "shortcut_iterations": 200,
    "seed": 63,
    "visualize": True
}

def main(visualize):
  
  # Create environment and query states
  np.random.seed(CONFIG["seed"])
  env = environment_2d.Environment(10, 6, 5)
  q = env.random_query()

  if q is not None:

    # Get start and goal poses
    x_start, y_start, x_goal, y_goal = q
    print("Start: ({}, {})".format(x_start, y_start))
    print("Goal: ({}, {})".format(x_goal, y_goal))

    #Initialize paths
    initial_path = None 
    final_path = None

    # Initialize planner
    planner = PRM(env, num_samples=CONFIG["num_samples"], 
                       k_neighbours=CONFIG["k_neighbors"], 
                       step_size=CONFIG["step_size"])

    # Build Roadmap
    t_start_build = time.perf_counter()
    planner.sample_nodes(sigma = CONFIG["gaussian_sigma"], uniform_ratio = CONFIG["uniform_ratio"])
    planner.build_roadmap()
    t_end_build = time.perf_counter()

    # Query the roadmap
    t_start_query = time.perf_counter()
    initial_path = planner.query(x_start, y_start, x_goal, y_goal)
    t_end_query = time.perf_counter()

    # Shorten the path
    if initial_path is not None:
      print("Initial path length: {}".format(len(initial_path)))
      final_path = planner.shortcut_path(initial_path, max_iterations=CONFIG["shortcut_iterations"])
      print("Shortcut path length: {}".format(len(final_path)))
    
    # Report metrics
    build_time = t_end_build - t_start_build
    query_time = t_end_query - t_start_query
    print(f"Roadmap build time: {build_time:.4f} seconds")
    print(f"Path query time: {query_time:.4f} seconds")
    print(f"Total planning time: {build_time + query_time:.4f} seconds")


    # VISUALIZE
    if visualize:
      pl.ion()
      env.plot()
      env.plot_query(x_start, y_start, x_goal, y_goal)

      for x, y in planner.nodes: 
        pl.plot(x, y, 'ko', markersize=2)
      for node_idx, neighbours in planner.graph.items(): 
        x1, y1 = planner.nodes[node_idx]
        for neighbour_idx in neighbours: 
          x2, y2 = planner.nodes[neighbour_idx]
          pl.plot([x1, x2], [y1, y2], 'k-', linewidth=0.5, alpha=0.2)

      if initial_path is not None:
          path_x = [coord[0] for coord in initial_path]
          path_y = [coord[1] for coord in initial_path]
          pl.plot(path_x, path_y, 'g--', linewidth=2.5, label = 'Initial A* Path')
          print("Initial path plotted")
      else: 
          print("No valid path between start and goal")

      if final_path is not None: 
        short_path_x = [coord[0] for coord in final_path]
        short_path_y = [coord[1] for coord in final_path]
        pl.plot(short_path_x, short_path_y, 'g-', linewidth=3.0, label = 'Shortcut Path')
        print("Final shortcut path plotted")
      
      pl.legend(loc='lower left', shadow = True)
      pl.show(block=True)


if __name__ == "__main__":
  main(visualize = CONFIG["visualize"])
  


