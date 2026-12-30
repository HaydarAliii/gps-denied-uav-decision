// Runs the Edge AI model (ONNX) with ONNX Runtime (stage 5b, 29.12.2026).
// Model: data_collection/model_np/mlp.onnx (tools/measurement/onnx_export.py). Scaling is inside the graph, the
// input is raw values. Input "input" [1, 8] float32, output "probabilities" [1, 2], column 1 is the probability
// of "continue".
#pragma once

#include <onnxruntime_cxx_api.h>

#include <array>
#include <cmath>
#include <string>

#include "decision_node/model_input.hpp"

class EdgeAiModel {
public:
  // Throws Ort::Exception if the model file cannot be opened or the input shape is not the expected one.
  explicit EdgeAiModel(const std::string &file) : env_(ORT_LOGGING_LEVEL_WARNING, "edge_ai"), session_(nullptr) {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);  // single sample, extra threads do not pay off
    session_         = Ort::Session(env_, file.c_str(), options);
    const auto shape = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (shape.size() != 2 || shape[1] != kModelInputCount) {
      throw Ort::Exception("model input is not [N, 8]", ORT_INVALID_ARGUMENT);
    }
  }

  // Probability of "continue". Returns NaN if any input is not a number, and the caller treats that as "land".
  double continueProbability(const ModelInputs &in) {
    std::array<float, kModelInputCount> x{};
    for (int i = 0; i < kModelInputCount; ++i) {
      if (!std::isfinite(in[i])) {
        return std::nan("");
      }
      x[i] = static_cast<float>(in[i]);
    }
    const std::array<int64_t, 2> shape{1, kModelInputCount};
    const auto  memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value  tensor = Ort::Value::CreateTensor<float>(memory, x.data(), x.size(), shape.data(), shape.size());
    const char *input_names[]  = {"input"};
    const char *output_names[] = {"probabilities"};
    auto        out = session_.Run(Ort::RunOptions{nullptr}, input_names, &tensor, 1, output_names, 1);
    return out[0].GetTensorData<float>()[1];
  }

private:
  Ort::Env     env_;
  Ort::Session session_;
};
