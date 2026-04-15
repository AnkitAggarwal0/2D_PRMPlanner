import numpy as np
import collections
import heapq

class PRM: 
    def __init__(self, env, num_samples=100, k_neighbours=10, step_size = 5e-3):
        self.env = env
        self.num_samples = num_samples
        self.k_neighbours = k_neighbours
        self.nodes = []
        self.graph = collections.defaultdict(list)
        self.step_size = step_size
        
    def sample_nodes(self, sigma = 0.5, uniform_ratio = 0.4):
        '''
        Hybrid Strategy
        Gaussian Sampling to cluster nodes around obstacle boundaries
        Uniform Sampling to connect the gaussian sampled clusters properly
        '''
        while len(self.nodes) < self.num_samples: 

            if np.random.rand() < uniform_ratio:
                # Uniform Sampling
                x = np.random.uniform(0, self.env.size_x)
                y = np.random.uniform(0, self.env.size_y)
                if not self.env.check_collision(x, y):
                    self.nodes.append((x, y))
            else:
                # Gaussian Sampling
                x1 = np.random.uniform(0, self.env.size_x)
                y1 = np.random.uniform(0, self.env.size_y)
                x2 = np.random.normal(x1, sigma)
                y2 = np.random.normal(y1, sigma)

                if not (0 <= x2 <= self.env.size_x and 0 <= y2 <= self.env.size_y):
                    continue

                col1 = self.env.check_collision(x1, y1)
                col2 = self.env.check_collision(x2, y2)

                if col1 and not col2: 
                    self.nodes.append((x2, y2))
                elif not col1 and col2: 
                    self.nodes.append((x1, y1))

    def check_edge_collision(self, node_a,  node_b): 
        x1, y1 = node_a 
        x2, y2 = node_b 

        distance = np.hypot(x2 - x1, y2 - y1)

        num_steps = max(1, int(np.ceil(distance / self.step_size)))
        dx = (x2 - x1) / num_steps
        dy = (y2 - y1) / num_steps

        curr_x = x1
        curr_y = y1
        
        for _ in range(num_steps): 
            curr_x += dx
            curr_y += dy 

            if self.env.check_collision(curr_x, curr_y):
                return False 
        return True

    def get_kNN(self, target_coords, k): 
        distances = []
        x1, y1 = target_coords

        for i, (x2, y2) in enumerate(self.nodes): 
            if target_coords == (x2, y2):
                continue
            dist = np.hypot(x2-x1, y2-y1)
            distances.append((dist, i))

        distances.sort()
        closest_indices = [idx for dist, idx in distances[:k]]
        return closest_indices

    def build_roadmap(self):
        for i in range(len(self.nodes)): 
            closest_neighbours = self.get_kNN(self.nodes[i], self.k_neighbours)
            for neighbour in closest_neighbours: 
                is_safe = self.check_edge_collision(self.nodes[i], self.nodes[neighbour])
                if is_safe and neighbour not in self.graph[i]: 
                    self.graph[i].append(neighbour)
                    self.graph[neighbour].append(i)

    def find_path(self, start_idx, goal_idx):
        """
        A-Star Search
        """
        # Priority Queue (F_Score)
        open_set = []
        heapq.heappush(open_set, (0.0, start_idx)) 

        # Tracking distance traveled from start
        came_from = {}
        g_score = {start_idx: 0.0}

        goal_coords = self.nodes[goal_idx]

        while open_set: 
            current_f, current_idx = heapq.heappop(open_set)
            # If Goal Found
            if current_idx == goal_idx: 
                path_coords = []
                while current_idx in came_from: 
                    path_coords.append(self.nodes[current_idx])
                    current_idx = came_from[current_idx]

                path_coords.append(self.nodes[start_idx])
                path_coords.reverse()
                return path_coords
            
            # Evaluate neighbours 
            for neighbour_idx in self.graph[current_idx]: 
                curr_coords = self.nodes[current_idx]
                neighbour_coords = self.nodes[neighbour_idx]

                edge_weight = np.hypot(neighbour_coords[0] - curr_coords[0],
                                       neighbour_coords[1] - curr_coords[1])
                
                tentative_g_score = g_score[current_idx] + edge_weight

                # if unvisited or new route is shorter
                if neighbour_idx not in g_score or tentative_g_score < g_score[neighbour_idx]:
                    came_from[neighbour_idx] = current_idx
                    g_score[neighbour_idx] = tentative_g_score

                    heuristic = np.hypot(neighbour_coords[0] - goal_coords[0],
                                       neighbour_coords[1] - goal_coords[1])
                    
                    f_score = tentative_g_score + heuristic
                    heapq.heappush(open_set, (f_score, neighbour_idx))

        return None

    def query(self, x_start, y_start, x_goal, y_goal):
        start_node = (x_start, y_start)
        goal_node = (x_goal, y_goal)

        self.nodes.append(start_node)
        self.nodes.append(goal_node)

        start_idx = len(self.nodes) - 2
        goal_idx = len(self.nodes) - 1
        
        closest_neighbours = self.get_kNN(start_node, self.k_neighbours)
        for neighbour in closest_neighbours: 
            is_safe = self.check_edge_collision(start_node, self.nodes[neighbour])
            if is_safe: 
                self.graph[start_idx].append(neighbour)
                self.graph[neighbour].append(start_idx)

        closest_neighbours = self.get_kNN(goal_node, self.k_neighbours)
        for neighbour in closest_neighbours: 
            is_safe = self.check_edge_collision(goal_node, self.nodes[neighbour])
            if is_safe: 
                self.graph[goal_idx].append(neighbour)
                self.graph[neighbour].append(goal_idx)
       
        return self.find_path(start_idx, goal_idx)
    

    def shortcut_path(self, path, max_iterations=300):
        if path is None or len(path) <= 2:
            return path 
        
        shortened_path = list(path)

        for _ in range(max_iterations): 
            if len(shortened_path) <= 2: 
                break

            idx1 = np.random.randint(0, len(shortened_path))
            idx2 = np.random.randint(0, len(shortened_path))

            if idx1 > idx2: 
                idx1, idx2 = idx2, idx1
            
            if idx2 - idx1 <= 1: 
                continue

            if self.check_edge_collision(shortened_path[idx1], shortened_path[idx2]): 
                shortened_path = shortened_path[:idx1+1] + shortened_path[idx2:]

        return shortened_path