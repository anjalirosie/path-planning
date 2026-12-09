// A* on an 8-connected occupancy grid -- C++ version of planners/astar.py.
//
// Same algorithm, same tie-breaking idea, but with flat arrays instead of
// Python dicts/sets. Used to show the speed-up you get from C++ for the
// inner loop of a planner (this is why most production planners are C++).
//
// Usage: ./astar_cpp <map.txt> <start_row> <start_col> <goal_row> <goal_col> [repeats]
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <vector>

struct Node {
  double f;
  long order;  // tie-breaker: earlier pushes win when f is equal
  int idx;
  bool operator>(const Node& o) const { return f != o.f ? f > o.f : order > o.order; }
};

struct Grid {
  int rows = 0, cols = 0;
  std::vector<char> occ;  // 1 = obstacle
  bool blocked(int r, int c) const { return occ[r * cols + c] != 0; }
};

static Grid loadMap(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  Grid g;
  in >> g.rows >> g.cols;
  g.occ.reserve(static_cast<size_t>(g.rows) * g.cols);
  std::string line;
  for (int r = 0; r < g.rows; ++r) {
    in >> line;
    for (char ch : line) g.occ.push_back(ch == '1');
  }
  return g;
}

static double octile(int r0, int c0, int r1, int c1) {
  const double dr = std::abs(r0 - r1), dc = std::abs(c0 - c1);
  return (dr + dc) + (std::sqrt(2.0) - 2.0) * std::min(dr, dc);
}

struct Result {
  std::vector<int> path;  // flat indices start..goal
  double cost = std::numeric_limits<double>::infinity();
  long expanded = 0;
};

static Result astar(const Grid& g, int sr, int sc, int gr, int gc) {
  const int n = g.rows * g.cols;
  const double INF = std::numeric_limits<double>::infinity();
  std::vector<double> gcost(n, INF);
  std::vector<int> parent(n, -1);
  std::vector<char> closed(n, 0);
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

  static const int DR[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
  static const int DC[8] = {0, 0, -1, 1, -1, 1, -1, 1};
  const double S2 = std::sqrt(2.0);
  const double cost[8] = {1, 1, 1, 1, S2, S2, S2, S2};

  const int start = sr * g.cols + sc, goal = gr * g.cols + gc;
  long order = 0;
  gcost[start] = 0.0;
  open.push({octile(sr, sc, gr, gc), order++, start});
  Result res;

  while (!open.empty()) {
    const Node cur = open.top();
    open.pop();
    if (closed[cur.idx]) continue;  // lazy deletion of stale entries
    closed[cur.idx] = 1;
    ++res.expanded;
    if (cur.idx == goal) {
      for (int i = goal; i != -1; i = parent[i]) res.path.push_back(i);
      std::reverse(res.path.begin(), res.path.end());
      res.cost = gcost[goal];
      return res;
    }
    const int r = cur.idx / g.cols, c = cur.idx % g.cols;
    for (int k = 0; k < 8; ++k) {
      const int nr = r + DR[k], nc = c + DC[k];
      if (nr < 0 || nr >= g.rows || nc < 0 || nc >= g.cols || g.blocked(nr, nc)) continue;
      if (DR[k] && DC[k] && (g.blocked(r + DR[k], c) || g.blocked(r, c + DC[k]))) continue;
      const int ni = nr * g.cols + nc;
      const double ng = gcost[cur.idx] + cost[k];
      if (ng < gcost[ni]) {
        gcost[ni] = ng;
        parent[ni] = cur.idx;
        open.push({ng + octile(nr, nc, gr, gc), order++, ni});
      }
    }
  }
  return res;
}

int main(int argc, char** argv) {
  if (argc < 6) {
    std::cerr << "usage: " << argv[0] << " map.txt sr sc gr gc [repeats]\n";
    return 1;
  }
  const Grid g = loadMap(argv[1]);
  const int sr = std::stoi(argv[2]), sc = std::stoi(argv[3]);
  const int gr = std::stoi(argv[4]), gc = std::stoi(argv[5]);
  const int repeats = argc > 6 ? std::stoi(argv[6]) : 1;

  Result res;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < repeats; ++i) res = astar(g, sr, sc, gr, gc);
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / repeats;

  // Machine-readable output, parsed by benchmark.py
  std::cout << std::setprecision(12) << "cost " << res.cost << "\n";
  std::cout << "expanded " << res.expanded << "\n";
  std::cout << "path_len " << res.path.size() << "\n";
  std::cout << "ms " << ms << "\n";
  return res.path.empty() ? 2 : 0;
}
