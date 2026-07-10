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