#include <cstdio>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
#include <algorithm>

#include "../src/assoc_tracker_dual/src/multi_assoc_tracker.cpp"

int main() {
  int r, c;
  while (std::cin >> r >> c) {
    std::vector<double> cost(static_cast<size_t>(r) * c);
    for (int i = 0; i < r; ++i)
      for (int j = 0; j < c; ++j) {
        std::string s;
        std::cin >> s;
        cost[static_cast<size_t>(i) * c + j] =
            (s == "inf") ? std::numeric_limits<double>::infinity() : std::stod(s);
      }
    std::vector<int> rows(r), cols(c);
    for (int i = 0; i < r; ++i) rows[i] = i;
    for (int j = 0; j < c; ++j) cols[j] = j;
    std::vector<assoc_tracker_dual::MatchRow> matches;
    std::vector<int> ur, uc;
    assoc_tracker_dual::hungarian_assign(cost, c, rows, cols, &matches, &ur, &uc);
    std::sort(matches.begin(), matches.end(),
              [](const assoc_tracker_dual::MatchRow& a, const assoc_tracker_dual::MatchRow& b) {
                return a.row != b.row ? a.row < b.row : a.col < b.col;
              });
    std::cout << matches.size();
    for (const auto& m : matches) std::cout << ' ' << m.row << ' ' << m.col;
    std::cout << '\n';
  }
  return 0;
}
