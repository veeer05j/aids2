import math
import heapq #heap is a small tree structure where the smallest value is always at the top.
import random #used for the random location for the lost hiker.

#(row change, column change, cost)
grid = [[0,0,1,1,0,0,0,1,0,0],
        [0,0,0,0,1,0,1,0,0,0],
        [1,0,0,1,0,1,0,0,0,0],
        [0,1,0,1,0,0,1,0,0,0],
        [1,0,1,0,0,0,1,0,0,0],
        [0,0,0,0,0,1,0,1,1,1],
        [0,0,1,0,1,0,0,0,0,0],
        [1,0,0,1,0,0,1,0,0,0],
        [0,1,0,0,0,0,1,0,0,0],
        [0,0,1,0,0,0,1,0,0,0]]

base = (6, 4)
drone_location = (6, 4)

#generates a random location for the lost hiker that is not an obstacle and not the base.
def lost_hiker():
    while True:
        r = random.randint(0, 9)
        c = random.randint(0, 9)    

        if grid[r][c] == 0 and (r, c) != base:
            return (r, c)
        
#it returns the straight the distance from the lost hiker to the drone's current position by determining its radio signal strength.
def heuristic(position, lost_hiker):
    return math.sqrt((position[0] - lost_hiker[0])**2 + (position[1] - lost_hiker[1])**2)

def get_neighbours(r, c):
    moves = [(-1,0,1),(1,0,1),(0,-1,1),(0,1,1),
             (-1,-1,math.sqrt(2)),(-1,1,math.sqrt(2)),
             (1,-1,math.sqrt(2)),(1,1,math.sqrt(2))]
    neighbors_from_base = [(base[0]+dr, base[1]+dc, cost) for dr,dc,cost in moves
                            if 0 <= base[0]+dr < len(grid) 
                            and 0 <= base[1]+dc < len(grid[0]) 
                            and grid[base[0]+dr][base[1]+dc] == 0]
    return neighbors_from_base

def astar(start, hiker):
    queue = [(0, start)] #queue is the priprity ques which will explore the next lowest f cost
    g_costs = {start: 0} #g cost  the calculation of lowest cost to reach a square.
    came_from = {start: None} #came from is where the track the drone came from to make the path to the end

    while queue:
        queue = [(0, start)]
    
    # Track actual cost to reach each square
    g_costs = {start: 0}
    
    # Track where we came from to reconstruct path
    came_from = {start: None}
    
    while queue:
        # Always explore lowest f cost square first
        current_f, current = heapq.heappop(queue)
        
        # If we reached the hiker stop searching
        if current == hiker:
            break
        
        # Explore neighbours
        for nr, nc, move_cost in get_neighbours(*current):
            neighbour = (nr, nc)
            
            # Calculate new cost to reach this neighbour
            new_g = g_costs[current] + move_cost
            
            # Only update if we found a cheaper path
            if neighbour not in g_costs or new_g < g_costs[neighbour]:
                g_costs[neighbour] = new_g
                f_cost = new_g + heuristic(neighbour, hiker)
                heapq.heappush(queue, (f_cost, neighbour))
                came_from[neighbour] = current
    
    # Reconstruct path from hiker back to base
    path = []
    current = hiker
    while current is not None:
        path.append(current)
        current = came_from[current]
    path.reverse()
    return path

# Run the search
hiker = lost_hiker()
path = astar(base, hiker)
print(f"Hiker found at {hiker}")
print(f"Path: {path}")