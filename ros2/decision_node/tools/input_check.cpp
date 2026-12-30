// Checks the C++ input computation and the ONNX model against Python on recorded flights (29.12.2026).
// Usage: input_check <mlp.onnx> < rows.csv > result.csv
// Input row: flight,remaining_path,<15 bridge columns> (written by the export step of tools/measurement/input_check.py).
// Output row: flight,<8 model inputs>,continue_probability. The comparison is the compare step of the same script.
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>

#include "decision_node/edge_ai_model.hpp"
#include "decision_node/model_input.hpp"

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: input_check <mlp.onnx> < rows.csv\n";
    return 1;
  }
  EdgeAiModel model(argv[1]);
  ModelInput  input;
  std::string line, flight, previous;
  std::cout.precision(10);
  while (std::getline(std::cin, line)) {
    std::stringstream ss(line);
    std::string       field;
    std::getline(ss, flight, ',');
    std::getline(ss, field, ',');
    const double remaining = std::stod(field);
    InputRow     r{};
    for (int i = 0; i < C_COLUMN_COUNT && std::getline(ss, field, ','); ++i) {
      r[i] = (field == "nan" || field.empty()) ? std::nan("") : std::stod(field);
    }
    if (flight != previous) {
      input    = ModelInput();
      previous = flight;
    }
    if (auto in = input.add(r)) {
      (*in)[0] = remaining;
      std::cout << flight;
      for (double v : *in) std::cout << ',' << v;
      std::cout << ',' << model.continueProbability(*in) << '\n';
    }
  }
  return 0;
}
