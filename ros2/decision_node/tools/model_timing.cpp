// Run time per decision and memory use of the Edge AI model (stage 6, 29.12.2026, 2209-A).
// Usage: model_timing <mlp.onnx> [repeats]. Single thread, same setting as in the node.
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "decision_node/edge_ai_model.hpp"

static long vmHwmKb() {
  std::ifstream f("/proc/self/status");
  std::string   s;
  while (std::getline(f, s)) {
    if (s.rfind("VmHWM:", 0) == 0) return std::stol(s.substr(6));
  }
  return -1;
}

int main(int argc, char **argv) {
  const int  n      = argc > 2 ? std::stoi(argv[2]) : 10000;
  const long before = vmHwmKb();
  auto       t0     = std::chrono::steady_clock::now();
  EdgeAiModel  model(argv[1]);
  const double load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ModelInputs  in{300.0, 0.5, 0.45, 0.01, 0.30, 7800.0, 0.12, 0.3};  // typical values from the training data
  std::vector<double> us(n);
  double sum = 0.0;
  for (int i = 0; i < n; ++i) {
    in[0] = 50.0 + i % 900;
    t0    = std::chrono::steady_clock::now();
    sum += model.continueProbability(in);
    us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
  }
  std::sort(us.begin(), us.end());
  std::cout << "{\"repeats\": " << n << ", \"load_ms\": " << load_ms << ", \"median_us\": " << us[n / 2]
            << ", \"p99_us\": " << us[n * 99 / 100] << ", \"max_us\": " << us.back()
            << ", \"peak_memory_kb\": " << vmHwmKb() << ", \"before_model_kb\": " << before << ", \"checksum\": " << sum
            << "}\n";
}
