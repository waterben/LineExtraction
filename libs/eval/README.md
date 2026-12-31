# Evaluation and Performance Benchmarking Library

The base of the benchmarks and of the programs that make the evaluation figures:
data providers, timed tasks, timing statistics and a result table.

Precision and recall against ground truth are not part of this library. They are in
[`libs/algorithm`](../algorithm/README.md) (`algorithm/accuracy_measure.hpp`,
`algorithm/ground_truth.hpp`).

All code resides in the `lsfm` namespace.

## Headers

| Header | Contents |
|--------|----------|
| `data_provider.hpp` | `DataProvider<T>`: `get()`, `rewind()`, `clear()` |
| `cv_data_provider.hpp` | `CVData` (name and image) and `FileCVDataProvider`, the images of a directory |
| `task.hpp` | `ITask`, `Task`, `TaskRunner` and `GenericInputData` |
| `input_task.hpp` | `InputTask<T>` and `InputTaskRunner`, tasks fed by data providers |
| `measure_task.hpp` | `MeasureTask` and `MeasureTaskRunner`, tasks that collect a measure per image |
| `performance_task.hpp` | `PerformanceTask` and `PerformanceTest`, the timed benchmark and its result table |
| `cv_performance_task.hpp` | `CVPerformanceData`, `FileCVPerformanceDataProvider`, `CVPerformanceTaskBase` and `CVPerformanceTest` for images |
| `measure.hpp`, `performance_measure.hpp`, `cv_measure.hpp` | Durations and their total, mean and standard deviation |
| `eval_app.hpp` | `EvalApp`, the base of an evaluation program with the common options |
| `results.hpp` | Helpers that save edge maps, directions and phases as images |
| `runfiles.hpp` | Paths of data files under `bazel run` and `bazel test` |

```
DataProvider<T>
  ├─ FileCVDataProvider             (DataProvider<CVData>)
  └─ FileCVPerformanceDataProvider  (DataProvider<CVPerformanceData>)

Task
  └─ InputTask<T>
       └─ MeasureTask<T, Measures>
            └─ PerformanceTask<T>
                 └─ CVPerformanceTaskBase

TaskRunner
  └─ InputTaskRunner
       └─ MeasureTaskRunner
            └─ PerformanceTest<Task>   (CVPerformanceTest)

ConsoleApp (libs/utility)
  └─ EvalApp
```

## Usage

### Benchmark over the images of a directory

A task overrides `prepareImpl()`, which is not timed, and `runImpl()`, which is.
Each image is run once to warm up and then `loops` times.

```cpp
#include <eval/cv_performance_task.hpp>
#include <opencv2/imgproc.hpp>

#include <iostream>
#include <memory>

struct BlurTask : lsfm::CVPerformanceTaskBase {
  BlurTask() : lsfm::CVPerformanceTaskBase("Blur", lsfm::TASK_SQR) {}  // gray input

  cv::Mat blurred;

 protected:
  void runImpl(const std::string& /*name*/, const cv::Mat& src) override { cv::blur(src, blurred, {5, 5}); }
};

int main() {
  auto provider = std::make_shared<lsfm::FileCVPerformanceDataProvider>(std::filesystem::path("dataset"), "dataset");
  lsfm::CVPerformanceTest test({provider}, "blur");
  test.input_tasks.push_back(std::make_shared<BlurTask>());

  test.run(10);
  std::cout << test.resultTable() << std::endl;
}
```

The benchmarks of the library are written this way
([evaluation/performance](../../evaluation/performance/README.md)).

### Evaluation program

`EvalApp` adds the options of the evaluation programs, such as `--output` and
`--write-visuals`. `--help` lists them. The
[thesis examples](../../examples/thesis/README.md) are built on it.

```cpp
#include <eval/eval_app.hpp>

struct MyEval : lsfm::EvalApp {
  using lsfm::EvalApp::EvalApp;
  using lsfm::ConsoleAppInterface::run;  // run(argc, argv)

 protected:
  void runEval() override {}
};

int main(int argc, char** argv) {
  MyEval app("my_eval");
  return app.run(argc, argv);
}
```

`EvalApp` requires `--input`. A program that has a default input overrides
`defineArgs()`, calls `lsfm::ConsoleApp::defineArgs()` and adds its own options.

## Dependencies

- **OpenCV**: image loading and matrices
- **Utility library**: console application, string table
- **Bazel runfiles**: locating data files

## See Also

- [Edge Detection Library](../edge/README.md) - Edge detection algorithms
- [LSD Library](../lsd/README.md) - Line segment detection methods
- [LFD Library](../lfd/README.md) - Feature matching and descriptors
- [Utility Library](../utility/README.md) - TestImages and core utilities
- [Algorithm Library](../algorithm/README.md) - Post-processing, accuracy evaluation, parameter optimization
- [Resources](../../resources/README.md) - Datasets, ground truth data, presets
- [Evaluation Examples](../../evaluation/README.md) - Performance benchmarks
- [Main README](../../README.md) - Project overview
