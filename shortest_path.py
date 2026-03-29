#!/usr/bin/env python3
"""shortest_path - Dijkstra, Bellman-Ford, Floyd-Warshall, A*."""
import sys, heapq, math

class WeightedGraph:
    def __init__(self, n, directed=False):
        self.n = n
        self.directed = directed
        self.adj = [[] for _ in range(n)]

    def add_edge(self, u, v, w):
        self.adj[u].append((v, w))
        if not self.directed:
            self.adj[v].append((u, w))

    def dijkstra(self, source):
        dist = [float('inf')]*self.n
        dist[source] = 0
        prev = [-1]*self.n
        pq = [(0, source)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            for v, w in self.adj[u]:
                nd = d + w
                if nd < dist[v]:
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        return dist, prev

    def bellman_ford(self, source):
        dist = [float('inf')]*self.n
        dist[source] = 0
        for _ in range(self.n - 1):
            for u in range(self.n):
                for v, w in self.adj[u]:
                    if dist[u] + w < dist[v]:
                        dist[v] = dist[u] + w
        for u in range(self.n):
            for v, w in self.adj[u]:
                if dist[u] + w < dist[v]:
                    return None  # negative cycle
        return dist

    def floyd_warshall(self):
        dist = [[float('inf')]*self.n for _ in range(self.n)]
        for i in range(self.n):
            dist[i][i] = 0
        for u in range(self.n):
            for v, w in self.adj[u]:
                dist[u][v] = min(dist[u][v], w)
        for k in range(self.n):
            for i in range(self.n):
                for j in range(self.n):
                    if dist[i][k] + dist[k][j] < dist[i][j]:
                        dist[i][j] = dist[i][k] + dist[k][j]
        return dist

def astar(grid, start, end):
    rows, cols = len(grid), len(grid[0])
    def h(r, c):
        return abs(r - end[0]) + abs(c - end[1])
    pq = [(h(*start), 0, start)]
    visited = set()
    g_score = {start: 0}
    while pq:
        f, g, pos = heapq.heappop(pq)
        if pos == end:
            return g
        if pos in visited:
            continue
        visited.add(pos)
        r, c = pos
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = r+dr, c+dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0:
                ng = g + 1
                npos = (nr, nc)
                if npos not in g_score or ng < g_score[npos]:
                    g_score[npos] = ng
                    heapq.heappush(pq, (ng + h(nr, nc), ng, npos))
    return -1

def test():
    g = WeightedGraph(5)
    g.add_edge(0,1,4); g.add_edge(0,2,1); g.add_edge(2,1,2)
    g.add_edge(1,3,1); g.add_edge(2,3,5); g.add_edge(3,4,3)
    dist, prev = g.dijkstra(0)
    assert dist[0] == 0
    assert dist[1] == 3
    assert dist[3] == 4
    assert dist[4] == 7
    bf = g.bellman_ford(0)
    assert bf == dist
    fw = g.floyd_warshall()
    assert fw[0][4] == 7
    grid = [
        [0,0,0,0],
        [0,1,1,0],
        [0,0,0,0],
    ]
    assert astar(grid, (0,0), (2,3)) == 5
    assert astar(grid, (0,0), (0,3)) == 3
    blocked = [[0,1],[1,0]]
    assert astar(blocked, (0,0), (1,1)) == -1
    print("All tests passed!")

if __name__ == "__main__":
    test() if "--test" in sys.argv else print("shortest_path: Shortest path algorithms. Use --test")
