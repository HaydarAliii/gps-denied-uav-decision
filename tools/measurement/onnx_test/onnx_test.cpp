// Runs mlp.onnx with the ONNX Runtime C++ API. Usage: onnx_test <mlp.onnx> <8 inputs>
#include <onnxruntime_cxx_api.h>

#include <array>
#include <cstdlib>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 10) {
    std::cerr << "usage: onnx_test <mlp.onnx> <8 inputs>\n";
    return 1;
  }
  Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "onnx_test");
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(1);
  Ort::Session session(env, argv[1], options);

  std::array<float, 8> input{};
  for (int i = 0; i < 8; ++i) input[i] = std::strtof(argv[i + 2], nullptr);
  std::array<int64_t, 2> shape{1, 8};
  auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ort::Value tensor = Ort::Value::CreateTensor<float>(memory, input.data(), input.size(), shape.data(), shape.size());

  const char* input_names[] = {"input"};
  const char* output_names[] = {"probabilities"};
  auto output = session.Run(Ort::RunOptions{nullptr}, input_names, &tensor, 1, output_names, 1);
  const float* p = output[0].GetTensorData<float>();
  std::cout.precision(9);
  std::cout << "continue_probability " << p[1] << "\n";
  return 0;
}
