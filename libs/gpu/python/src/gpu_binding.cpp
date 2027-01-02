/// @file gpu_binding.cpp
/// @brief Python bindings of lib_gpu.

#include "gpu_binding.hpp"

#include <cvnp/cvnp.h>
#include <gpu/backend.hpp>
#include <gpu/calibrate.hpp>
#include <gpu/calibration.hpp>
#include <gpu/edge_source.hpp>
#include <gpu/frequency.hpp>
#include <gpu/gradient.hpp>
#include <gpu/lbd.hpp>
#include <gpu/line_filter.hpp>
#include <gpu/line_matcher.hpp>
#include <gpu/line_stream.hpp>
#include <gpu/lr_descriptor.hpp>
#include <gpu/lsd_chains.hpp>
#include <gpu/matcher.hpp>
#include <lsd/line_graph.hpp>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace lsfm {
namespace python {

namespace {

std::string backend_name(Backend backend) { return backend == Backend::kCuda ? "cuda" : "cpu"; }

BackendChoice choose(const BackendPolicy& policy,
                     const std::string& operation,
                     std::uint64_t pixels,
                     bool on_device,
                     std::optional<bool> cuda_usable,
                     const Calibration* calibration) {
  Workload work;
  work.operation = operation;
  work.pixels = pixels;
  work.on_device = on_device;
  BackendContext context;
  if (cuda_usable.has_value()) {
    context.cuda_usable = *cuda_usable;
    context.warner = &OnceWarner::standard_error();
  } else {
    context = BackendContext::detect(policy);
  }
  if (calibration != nullptr) context.calibration = calibration;
  return choose_backend(policy, work, context);
}

/// A mask as Python passes one: anything numpy turns into a 1-D array of truth values.
using MaskArray = py::array_t<bool, py::array::c_style | py::array::forcecast>;

/// @brief The mask in the matcher's form, empty without a mask.
///
/// The matcher reads an empty mask as none, so a given mask of the wrong length, 0 included, is refused here.
std::vector<uchar> mask_vector(const std::optional<MaskArray>& mask, int rows, const std::string& name) {
  if (!mask.has_value()) return {};
  if (mask->ndim() != 1 || mask->size() != rows) {
    throw std::invalid_argument("the " + name + " mask needs one dimension with " + std::to_string(rows) +
                                " entries, one per row");
  }
  return {mask->data(), mask->data() + mask->size()};
}

/// The matches of a graph as query indices, candidate indices and distances, in the graph's order, copied.
std::tuple<py::array_t<std::int32_t>, py::array_t<std::int32_t>, py::array_t<float>> match_arrays(
    const MatchGraph& graph) {
  const auto count = static_cast<py::ssize_t>(graph.distances.size());
  py::array_t<std::int32_t> queries(count);
  py::array_t<std::int32_t> candidates(count);
  py::array_t<float> distances(count);
  auto query = queries.mutable_unchecked<1>();
  auto candidate = candidates.mutable_unchecked<1>();
  auto distance = distances.mutable_unchecked<1>();
  for (py::ssize_t i = 0; i != count; ++i) {
    const auto& match = graph.distances[static_cast<std::size_t>(i)];
    query(i) = match.queryIdx;
    candidate(i) = match.matchIdx;
    distance(i) = match.distance;
  }
  return {std::move(queries), std::move(candidates), std::move(distances)};
}

/// @brief Call a function with an image a caller passes as an array.
/// @throws pybind11::value_error When it is not a two-dimensional uint8 array.
template <class Function>
void with_image(const py::array& image, const Function& function) {
  // The conversion to cv::Mat would take an array of rows x columns x 1 for an image of rows x columns.
  if (image.ndim() != 2 || !py::isinstance<py::array_t<std::uint8_t>>(image)) {
    throw py::value_error("the image must be a two-dimensional uint8 array");
  }
  // cvnp converts only arrays that are contiguous and writeable, so a slice, a transpose or a read-only array is
  // copied first.
  const bool plain = (image.flags() & py::array::c_style) != 0 && image.writeable();
  const py::object converted = plain ? py::object(image) : image.attr("copy")();
  function(converted.cast<cv::Mat>());
}

/// @brief Candidate pairs as an array of one row per pair: the index in the first and in the second list, copied.
py::array_t<std::int32_t> pair_array(const LinePairs& pairs) {
  py::array_t<std::int32_t> array({static_cast<py::ssize_t>(pairs.size()), py::ssize_t{2}});
  auto rows = array.mutable_unchecked<2>();
  for (py::ssize_t i = 0; i != rows.shape(0); ++i) {
    const auto& pair = pairs[static_cast<std::size_t>(i)];
    rows(i, 0) = pair.queryIdx;
    rows(i, 1) = pair.matchIdx;
  }
  return array;
}

/// @brief Matches as Python gets them: what `pair_array` gives, and the distance of each, copied.
std::pair<py::array_t<std::int32_t>, py::array_t<float>> pairs_and_distances(const LineMatches& matches) {
  py::array_t<float> distances(static_cast<py::ssize_t>(matches.size()));
  auto values = distances.mutable_unchecked<1>();
  for (py::ssize_t i = 0; i != values.shape(0); ++i) values(i) = matches[static_cast<std::size_t>(i)].distance;
  return {pair_array(matches), std::move(distances)};
}

/// @brief The images of one side as Python passes them: the two gradients and the image.
using ImageTuple = std::tuple<cv::Mat, cv::Mat, cv::Mat>;

LineImages line_images(const ImageTuple& images) {
  return {std::get<0>(images), std::get<1>(images), std::get<2>(images)};
}

/// @brief What a switched line filter or line matcher says about its last call.
/// @tparam Switched The class.
/// @param cls The Python class of it.
template <class Switched>
void bind_last_choice(py::class_<Switched>& cls) {
  cls.def_property_readonly(
         "backend", [](const Switched& switched) { return backend_name(switched.backend()); },
         "'cpu' or 'cuda': where the last call ran.")
      .def_property_readonly("reason", [](const Switched& switched) { return switched.choice().reason; });
}

/// @brief Bind the line filters.
/// @param m The module.
void bind_line_filters(py::module_& m) {
  py::class_<SwitchedStereoLineFilter> stereo(
      m, "SwitchedStereoLineFilter",
      "The candidate pairs of the lines of a rectified stereo image pair, those StereoLineFilter::create\n"
      "of lib_lfd gives, on the CPU or on a CUDA device as the policy decides per call.");
  stereo
      .def(py::init(
               [](int height, float max_disparity, float angle_th, float min_y_overlap, const BackendPolicy& policy) {
                 StereoFilterSpec spec;
                 spec.height = height;
                 spec.max_disparity = max_disparity;
                 spec.angle_th = angle_th;
                 spec.min_y_overlap = min_y_overlap;
                 return std::make_unique<SwitchedStereoLineFilter>(spec, policy);
               }),
           py::arg("height"), py::arg("max_disparity") = StereoFilterSpec().max_disparity,
           py::arg("angle_th") = StereoFilterSpec().angle_th,
           py::arg("min_y_overlap") = StereoFilterSpec().min_y_overlap, py::arg("policy") = BackendPolicy(),
           "height is the height of the images in pixels, max_disparity the largest disparity of the lines' middles,\n"
           "angle_th the largest difference of the directions in degrees and min_y_overlap the overlap in y a pair\n"
           "needs, as a part of the height of one of its lines.")
      .def(
          "candidates",
          [](SwitchedStereoLineFilter& filter, const std::vector<LineSegment2f>& left,
             const std::vector<LineSegment2f>& right) { return pair_array(filter.candidates(left, right)); },
          py::arg("left"), py::arg("right"),
          "The pairs of two lists of le_geometry.LineSegment as an int32 array of rows (left index, right index),\n"
          "sorted. Raises ValueError for a line that is not finite or reaches beyond 2^24 pixels.")
      .def_property_readonly(
          "operation", [](const SwitchedStereoLineFilter&) { return stereo_filter_operation(); },
          "The operation name of the policy and the calibration, 'filter.stereo'.");
  bind_last_choice(stereo);

  py::class_<SwitchedMotionLineFilter> motion(
      m, "SwitchedMotionLineFilter",
      "The candidate pairs of the lines of two frames of a video, those MotionLineFilter::create of lib_lfd\n"
      "gives, on the CPU or on a CUDA device as the policy decides per call.");
  motion
      .def(py::init([](int width, int height, float angle_th, float max_distance, const BackendPolicy& policy) {
             MotionFilterSpec spec;
             spec.width = width;
             spec.height = height;
             spec.angle_th = angle_th;
             spec.max_distance = max_distance;
             return std::make_unique<SwitchedMotionLineFilter>(spec, policy);
           }),
           py::arg("width"), py::arg("height"), py::arg("angle_th") = MotionFilterSpec().angle_th,
           py::arg("max_distance") = MotionFilterSpec().max_distance, py::arg("policy") = BackendPolicy(),
           "width and height are those of the images in pixels, angle_th the largest difference of the directions in\n"
           "degrees and max_distance the largest distance in pixels, 0 for no limit: a pair is left out when its\n"
           "start points and its end points are both farther apart after the movement.")
      .def(
          "candidates",
          [](SwitchedMotionLineFilter& filter, const std::vector<LineSegment2f>& current,
             const std::vector<LineSegment2f>& previous, const std::pair<float, float>& movement) {
            return pair_array(filter.candidates(current, previous, Vec2f(movement.first, movement.second)));
          },
          py::arg("current"), py::arg("previous"), py::arg("movement") = std::make_pair(0.0F, 0.0F),
          "The pairs of two lists of le_geometry.LineSegment as an int32 array of rows (index in current, index in\n"
          "previous), sorted. movement is that of the image from the previous frame to the new one, (x, y) in pixels.\n"
          "A line more than 1/12 of the image size outside the image has no pair. Raises ValueError for a movement or "
          "a\n"
          "line that is not finite and a line that reaches too far from the origin; the message names the line.")
      .def_property_readonly(
          "operation", [](const SwitchedMotionLineFilter&) { return motion_filter_operation(); },
          "The operation name of the policy and the calibration, 'filter.motion'.");
  bind_last_choice(motion);
}

LrSpec lr_spec(float pos, float step_dir, float lstep) {
  LrSpec spec;
  spec.pos = pos;
  spec.step_dir = step_dir;
  spec.lstep = lstep;
  return spec;
}

/// @brief Bind the line matchers.
/// @param m The module.
void bind_line_matchers(py::module_& m) {
  const StereoMatcherSpec stereo_defaults;
  py::class_<SwitchedStereoLineMatcher> stereo(
      m, "SwitchedStereoLineMatcher",
      "The matches of the lines of a rectified stereo image pair, those of StereoLineMatcher of lib_lfd: pairs of\n"
      "SwitchedStereoLineFilter whose lines are each other's nearest by their left-right descriptors, on the CPU or\n"
      "on a CUDA device as the policy decides per call.");
  stereo
      .def(py::init([](int height, float max_disparity, float angle_th, float min_y_overlap, float max_distance,
                       float pos, float step_dir, float lstep, const BackendPolicy& policy) {
             StereoMatcherSpec spec;
             spec.filter.height = height;
             spec.filter.max_disparity = max_disparity;
             spec.filter.angle_th = angle_th;
             spec.filter.min_y_overlap = min_y_overlap;
             spec.descriptor = lr_spec(pos, step_dir, lstep);
             spec.max_distance = max_distance;
             return std::make_unique<SwitchedStereoLineMatcher>(spec, policy);
           }),
           py::arg("height"), py::arg("max_disparity") = stereo_defaults.filter.max_disparity,
           py::arg("angle_th") = stereo_defaults.filter.angle_th,
           py::arg("min_y_overlap") = stereo_defaults.filter.min_y_overlap,
           py::arg("max_distance") = stereo_defaults.max_distance, py::arg("pos") = LrSpec().pos,
           py::arg("step_dir") = LrSpec().step_dir, py::arg("lstep") = LrSpec().lstep,
           py::arg("policy") = BackendPolicy(),
           "The arguments of SwitchedStereoLineFilter and SwitchedLrDescriptor, and max_distance, the largest\n"
           "distance of two descriptors that match, 0 for no limit.")
      .def(
          "match",
          [](SwitchedStereoLineMatcher& matcher, const ImageTuple& left_images, const std::vector<LineSegment2f>& left,
             const ImageTuple& right_images, const std::vector<LineSegment2f>& right) {
            return pairs_and_distances(matcher.match(line_images(left_images), left, line_images(right_images), right));
          },
          py::arg("left_images"), py::arg("left"), py::arg("right_images"), py::arg("right"),
          "The matches of two lists of le_geometry.LineSegment: an int32 array of rows (left index, right index),\n"
          "sorted, and a float32 array of the distances. The images of a side are (gx, gy, img) as\n"
          "SwitchedLrDescriptor.describe takes them. Raises ValueError for images and lines it refuses.")
      .def(
          "match_descriptors",
          [](SwitchedStereoLineMatcher& matcher, const cv::Mat& left_descriptors,
             const std::vector<LineSegment2f>& left, const cv::Mat& right_descriptors,
             const std::vector<LineSegment2f>& right) {
            return pairs_and_distances(matcher.match_descriptors(left_descriptors, left, right_descriptors, right));
          },
          py::arg("left_descriptors"), py::arg("left"), py::arg("right_descriptors"), py::arg("right"),
          "The same from descriptors SwitchedLrDescriptor.describe gave, a float32 array of one row per line.")
      .def_property_readonly(
          "operation", [](const SwitchedStereoLineMatcher&) { return stereo_matcher_operation(); },
          "The operation name of the policy and the calibration, 'match.stereo'.");
  bind_last_choice(stereo);

  const MotionMatcherSpec motion_defaults;
  py::class_<SwitchedMotionLineMatcher> motion(
      m, "SwitchedMotionLineMatcher",
      "The matches of the lines of two frames of a video, those of MotionLineMatcher of lib_lfd: pairs of\n"
      "SwitchedMotionLineFilter whose lines are each other's nearest by their left-right descriptors, at no more than\n"
      "the mean distance of the previous lines from their nearest, on the CPU or on a CUDA device as the policy\n"
      "decides per call.");
  motion
      .def(py::init([](int width, int height, float angle_th, float max_distance, float pos, float step_dir,
                       float lstep, const BackendPolicy& policy) {
             MotionMatcherSpec spec;
             spec.filter.width = width;
             spec.filter.height = height;
             spec.filter.angle_th = angle_th;
             spec.filter.max_distance = max_distance;
             spec.descriptor = lr_spec(pos, step_dir, lstep);
             return std::make_unique<SwitchedMotionLineMatcher>(spec, policy);
           }),
           py::arg("width"), py::arg("height"), py::arg("angle_th") = motion_defaults.filter.angle_th,
           py::arg("max_distance") = motion_defaults.filter.max_distance, py::arg("pos") = LrSpec().pos,
           py::arg("step_dir") = LrSpec().step_dir, py::arg("lstep") = LrSpec().lstep,
           py::arg("policy") = BackendPolicy(),
           "The arguments of SwitchedMotionLineFilter, whose max_distance is in pixels, and SwitchedLrDescriptor.")
      .def(
          "match",
          [](SwitchedMotionLineMatcher& matcher, const ImageTuple& current_images,
             const std::vector<LineSegment2f>& current, const ImageTuple& previous_images,
             const std::vector<LineSegment2f>& previous, const std::pair<float, float>& movement) {
            return pairs_and_distances(matcher.match(line_images(current_images), current, line_images(previous_images),
                                                     previous, Vec2f(movement.first, movement.second)));
          },
          py::arg("current_images"), py::arg("current"), py::arg("previous_images"), py::arg("previous"),
          py::arg("movement") = std::make_pair(0.0F, 0.0F),
          "The matches of two lists of le_geometry.LineSegment: an int32 array of rows (index in current, index in\n"
          "previous), sorted, and a float32 array of the distances. The images of a frame are (gx, gy, img) as\n"
          "SwitchedLrDescriptor.describe takes them, and movement is that of SwitchedMotionLineFilter.candidates.\n"
          "Raises ValueError for input one of the two refuses.")
      .def(
          "match_descriptors",
          [](SwitchedMotionLineMatcher& matcher, const cv::Mat& current_descriptors,
             const std::vector<LineSegment2f>& current, const cv::Mat& previous_descriptors,
             const std::vector<LineSegment2f>& previous, const std::pair<float, float>& movement) {
            return pairs_and_distances(matcher.match_descriptors(current_descriptors, current, previous_descriptors,
                                                                 previous, Vec2f(movement.first, movement.second)));
          },
          py::arg("current_descriptors"), py::arg("current"), py::arg("previous_descriptors"), py::arg("previous"),
          py::arg("movement") = std::make_pair(0.0F, 0.0F),
          "The same from descriptors SwitchedLrDescriptor.describe gave, a float32 array of one row per line.")
      .def_property_readonly(
          "operation", [](const SwitchedMotionLineMatcher&) { return motion_matcher_operation(); },
          "The operation name of the policy and the calibration, 'match.motion'.");
  bind_last_choice(motion);
}

/// @brief Deletes a stream with the interpreter lock released, since its thread first finishes the frame in work.
/// A destructor calls this, so it does not use `py::gil_scoped_release`, whose constructor can throw.
struct DeleteWithoutLock {
  void operator()(LineStream<float>* stream) const noexcept {
    PyThreadState* const state = PyEval_SaveThread();
    std::default_delete<LineStream<float>>()(stream);
    PyEval_RestoreThread(state);
  }
};

/// @brief What SwitchedQuadratureLgf and SwitchedPhaseCongruency read back alike. Every result is a clone, because the
/// CPU operators reuse their buffers.
/// @tparam Filter One of the two switched frequency operators.
/// @param cls The Python class of the operator.
template <class Filter>
void bind_frequency_results(py::class_<Filter>& cls) {
  cls.def(
         "process",
         [](Filter& filter, const py::array& image) {
           with_image(image, [&filter](const cv::Mat& img) { filter.process(img); });
         },
         py::arg("image"), "Filter a two-dimensional uint8 array; raises ValueError for any other array.")
      .def_property_readonly("even", [](const Filter& f) { return f.even().clone(); })
      .def_property_readonly("odd_x",
                             [](const Filter& f) {
                               cv::Mat ox;
                               cv::Mat oy;
                               f.odd(ox, oy);
                               return ox.clone();
                             })
      .def_property_readonly("odd_y",
                             [](const Filter& f) {
                               cv::Mat ox;
                               cv::Mat oy;
                               f.odd(ox, oy);
                               return oy.clone();
                             })
      .def_property_readonly(
          "odd", [](const Filter& f) { return f.odd().clone(); }, "The magnitude of the odd response.")
      .def_property_readonly(
          "direction", [](const Filter& f) { return f.direction().clone(); }, "atan2(odd_y, odd_x), radians.")
      .def_property_readonly("energy", [](const Filter& f) { return f.energy().clone(); })
      .def_property_readonly(
          "phase", [](const Filter& f) { return f.phase().clone(); }, "atan2(even, odd), radians.")
      .def_property_readonly(
          "backend", [](const Filter& f) { return backend_name(f.backend()); },
          "'cpu' or 'cuda': where the last image ran.")
      .def_property_readonly("choice", [](const Filter& f) { return f.choice(); })
      .def_property_readonly("reason", [](const Filter& f) { return f.choice().reason; })
      .def_property_readonly("operation", &Filter::operation,
                             "The operation name of the policy and the calibration, frequency.<kind>.<scales>.");
}

/// @brief Bind a switched edge source as an `EdgeSourceI` of le_edge, whose methods it has.
///
/// The getters are bound again to return copies, as every array of this module is one; the interface's return views
/// that the next image overwrites.
template <class Source>
void bind_edge_source(py::module_& m, const char* name, const std::string& doc) {
  py::class_<Source, EdgeSourceI>(
      m, name,
      (doc +
       "\non the CPU or on a CUDA device as the policy decides per image. The magnitude is the squared one, int32, so\n"
       "the edge segment detectors of le_edge that take the source are those with the suffix _i32. low and high are "
       "the\n"
       "thresholds nms_th_low and nms_th_high; values() lists every option.")
          .c_str())
      .def(py::init([](double low, double high, const BackendPolicy& policy) {
             auto source = std::make_unique<Source>();
             source->policy(policy);
             source->value("nms_th_low", low);
             source->value("nms_th_high", high);
             return source;
           }),
           py::arg("low") = 0.004, py::arg("high") = 0.012, py::arg("policy") = BackendPolicy())
      .def(
          "process",
          [](Source& source, const py::array& image) {
            with_image(image, [&source](const cv::Mat& img) {
              // The source itself finds no edge in such an image; a caller here learns why.
              const int border = source.pixelExtractor().border();
              if (std::min(img.rows, img.cols) <= 2 * static_cast<std::int64_t>(border)) {
                throw py::value_error("nms_border is " + std::to_string(border) +
                                      ", which leaves no pixel of the image");
              }
              source.process(img);
            });
          },
          py::arg("img"),
          "Find the edges of a two-dimensional uint8 array; raises ValueError for any other array, and for one without "
          "a\n"
          "pixel inside nms_border.")
      .def(
          "results",
          [](const Source& source) {
            FilterResults results = source.results();
            for (auto& [key, result] : results) result.data = result.data.clone();
            return results;
          },
          "All results of the filters, each with its value range.")
      .def("gx", [](const Source& source) { return source.gx().clone(); })
      .def("gy", [](const Source& source) { return source.gy().clone(); })
      .def(
          "magnitude", [](const Source& source) { return source.magnitude().clone(); }, "The squared magnitude, int32.")
      .def("direction", [](const Source& source) { return source.direction().clone(); })
      .def(
          "direction_map", [](const Source& source) { return source.directionMap().clone(); },
          "The direction of each edge pixel, int8, negative where there is none.")
      .def_property(
          "policy", [](const Source& source) { return source.policy(); },
          [](Source& source, const BackendPolicy& policy) { source.policy(policy); },
          "The policy the next image is decided with; a copy, so assign a changed one.")
      .def_property_readonly(
          "backend", [](const Source& source) { return backend_name(source.backend()); },
          "'cpu' or 'cuda': where the last image ran.")
      .def_property_readonly("choice", [](const Source& source) { return source.choice(); })
      .def_property_readonly("reason", [](const Source& source) { return source.choice().reason; })
      .def_property_readonly(
          "operation", [](const Source& source) { return source.operation(); },
          "The operation name of the policy and the calibration, such as 'edges.sobel.3'.");
}

void bind_edges(py::module_& m) {
  using Scharr = SwitchedEdgeSource<
      EdgeSourceGRAD<DerivativeGradient<uchar, short, int, float, ScharrDerivative, QuadraticMagnitude>,
                     NonMaximaSuppression<short, int, float, FastNMS8<short, int, float>>>>;
  bind_edge_source<SwitchedSobelEdgeSource<float>>(
      m, "SwitchedEdgeSourceSobel",
      "The edges of an 8-bit image by non-maximum suppression of its Sobel gradient, found and linked");
  bind_edge_source<Scharr>(
      m, "SwitchedEdgeSourceScharr",
      "The edges of an 8-bit image by non-maximum suppression of its Scharr gradient, found and linked");
  bind_edge_source<SwitchedLaplaceEdgeSource<float>>(m, "SwitchedEdgeSourceLaplace",
                                                     "The edges of an 8-bit image at the zero crossings of its "
                                                     "Laplacian, beside its Sobel gradient, found and linked");
}

/// @brief What a sweep over image sizes measures.
CalibrationRequest size_request(const std::vector<std::pair<int, int>>& sizes, int repetitions, int device) {
  CalibrationRequest request;
  for (const auto& [width, height] : sizes) request.sizes.emplace_back(width, height);
  request.repetitions = repetitions;
  request.device = device;
  return request;
}

/// @brief Add operations to a calibration a Python program holds.
///
/// The sweep takes long, so other Python threads run meanwhile and may read or change the calibration: it times into a
/// copy, and the new operations are added once the interpreter lock is held again.
/// @param calibration The calibration to add to.
/// @param calibrate Times the operations into the calibration it gets.
/// @param operations The names of the operations it adds.
template <class Calibrate>
void add_operations(Calibration& calibration, const Calibrate& calibrate, const std::vector<std::string>& operations) {
  Calibration timed = calibration;
  {
    const py::gil_scoped_release release;
    calibrate(timed);
  }
  for (const std::string& operation : operations) {
    calibration.set_samples(operation, timed.entries().at(operation).samples);
  }
}

/// @brief Register the quadrature filter and the phase congruency operators of the frequency domain.
/// @param m The module.
void bind_frequency(py::module_& m) {
  py::class_<SwitchedQuadratureLgf> quadrature(
      m, "SwitchedQuadratureLgf",
      "The Log-Gabor quadrature filter of an 8-bit image, on the CPU or on a CUDA device as the policy\n"
      "decides per image. Every result is float32.");
  quadrature.def(py::init([](float wavelength, float sigma_on_f, const BackendPolicy& policy) {
                   QuadratureLgfSpec spec;
                   spec.wavelength = wavelength;
                   spec.sigma_on_f = sigma_on_f;
                   return std::make_unique<SwitchedQuadratureLgf>(spec, policy);
                 }),
                 py::arg("wavelength") = QuadratureLgfSpec().wavelength,
                 py::arg("sigma_on_f") = QuadratureLgfSpec().sigma_on_f, py::arg("policy") = BackendPolicy());
  bind_frequency_results(quadrature);
  quadrature.def_property_readonly(
      "parameters",
      [](const SwitchedQuadratureLgf& f) {
        const QuadratureLgfSpec& spec = f.spec();
        return py::dict(py::arg("wavelength") = spec.wavelength, py::arg("sigma_on_f") = spec.sigma_on_f);
      },
      "The filter's parameters by keyword.");

  py::class_<SwitchedPhaseCongruency> congruency(
      m, "SwitchedPhaseCongruency",
      "Phase congruency of an 8-bit image with the Log-Gabor bank of PCLgf ('pc_lgf') or the difference\n"
      "of Poisson bank of PCSqf ('pc_sqf'), on the CPU or on a CUDA device as the policy decides per\n"
      "image. Every result is float32.");
  const PhaseCongruencySpec defaults;
  congruency.def(
      py::init([](const std::string& kind, int scales, const BackendPolicy& policy, float min_wavelength,
                  float wavelength_factor, float sigma_on_f, float scale, float scale_factor, float kernel_spacing,
                  float k, float cut_off, float gain, float deviation_gain, double noise_method) {
        PhaseCongruencySpec spec;
        spec.kind = parse_phase_congruency_kind(kind);
        spec.scales = scales;
        spec.min_wavelength = min_wavelength;
        spec.wavelength_factor = wavelength_factor;
        spec.sigma_on_f = sigma_on_f;
        spec.scale = scale;
        spec.scale_factor = scale_factor;
        spec.kernel_spacing = kernel_spacing;
        spec.k = k;
        spec.cut_off = cut_off;
        spec.gain = gain;
        spec.deviation_gain = deviation_gain;
        spec.noise_method = noise_method;
        return std::make_unique<SwitchedPhaseCongruency>(spec, policy);
      }),
      py::arg("kind") = to_string(defaults.kind), py::arg("scales") = defaults.scales,
      py::arg("policy") = BackendPolicy(), py::kw_only(), py::arg("min_wavelength") = defaults.min_wavelength,
      py::arg("wavelength_factor") = defaults.wavelength_factor, py::arg("sigma_on_f") = defaults.sigma_on_f,
      py::arg("scale") = defaults.scale, py::arg("scale_factor") = defaults.scale_factor,
      py::arg("kernel_spacing") = defaults.kernel_spacing, py::arg("k") = defaults.k,
      py::arg("cut_off") = defaults.cut_off, py::arg("gain") = defaults.gain,
      py::arg("deviation_gain") = defaults.deviation_gain, py::arg("noise_method") = defaults.noise_method,
      "min_wavelength, wavelength_factor and sigma_on_f are read for 'pc_lgf'; scale, scale_factor and\n"
      "kernel_spacing for 'pc_sqf'. noise_method is -1 (the median), -2 (the Rayleigh mode) or a fixed\n"
      "threshold. ValueError for a parameter out of range.");
  bind_frequency_results(congruency);
  congruency.def_property_readonly(
      "parameters",
      [](const SwitchedPhaseCongruency& f) {
        const PhaseCongruencySpec& spec = f.spec();
        return py::dict(py::arg("kind") = to_string(spec.kind), py::arg("scales") = spec.scales,
                        py::arg("min_wavelength") = spec.min_wavelength,
                        py::arg("wavelength_factor") = spec.wavelength_factor, py::arg("sigma_on_f") = spec.sigma_on_f,
                        py::arg("scale") = spec.scale, py::arg("scale_factor") = spec.scale_factor,
                        py::arg("kernel_spacing") = spec.kernel_spacing, py::arg("k") = spec.k,
                        py::arg("cut_off") = spec.cut_off, py::arg("gain") = spec.gain,
                        py::arg("deviation_gain") = spec.deviation_gain, py::arg("noise_method") = spec.noise_method);
      },
      "The operator's parameters by keyword.");
  congruency.def_property_readonly(
      "phase_congruency", [](const SwitchedPhaseCongruency& f) { return f.phaseCongruency().clone(); },
      "Values from 0 to 1.");
}

}  // namespace

void bind_gpu(py::module_& m) {
  m.attr("DEFAULT_MIN_PIXELS") = py::int_(kDefaultMinPixels);
  m.attr("NEVER_PIXELS") = py::int_(kNeverPixels);
  // Whether the module was built with fast-math, as --config=release builds it. Its results and those of the CPU
  // classes of another module can then differ in the last digits, which the tests of the module allow for.
#if defined(LSFM_FAST_MATH)
  m.attr("_fast_math") = py::bool_(true);
#else
  m.attr("_fast_math") = py::bool_(false);
#endif

  py::class_<BackendPolicy>(m, "BackendPolicy",
                            "What the caller asks for: mode ('auto', 'cpu' or 'cuda'), the threshold in pixels\n"
                            "mode auto applies to an operation without a calibration, where the default stands\n"
                            "for the threshold of the operation, and the CUDA device.")
      .def(py::init([](const std::string& mode, std::uint64_t min_pixels, int device) {
             BackendPolicy policy;
             policy.mode = parse_backend_mode(mode);
             policy.min_pixels = min_pixels;
             policy.device = device;
             return policy;
           }),
           py::arg("mode") = "auto", py::arg("min_pixels") = kDefaultMinPixels, py::arg("device") = 0)
      .def_property(
          "mode", [](const BackendPolicy& policy) { return to_string(policy.mode); },
          [](BackendPolicy& policy, const std::string& mode) { policy.mode = parse_backend_mode(mode); },
          "'auto', 'cpu' or 'cuda'")
      .def_readwrite("min_pixels", &BackendPolicy::min_pixels)
      .def_readwrite("device", &BackendPolicy::device)
      .def_static(
          "from_environment", [] { return BackendPolicy::from_environment(); },
          "The policy LSFM_BACKEND, LSFM_MIN_PIXELS and LSFM_CUDA_DEVICE set; ValueError for a malformed value.")
      .def("__repr__", [](const BackendPolicy& policy) {
        return "BackendPolicy(mode='" + to_string(policy.mode) + "', min_pixels=" + std::to_string(policy.min_pixels) +
               ", device=" + std::to_string(policy.device) + ")";
      });

  py::class_<BackendChoice>(m, "BackendChoice", "The backend chosen for a piece of work, and why.")
      .def_property_readonly(
          "backend", [](const BackendChoice& choice) { return backend_name(choice.backend); }, "'cpu' or 'cuda'")
      .def_readonly("reason", &BackendChoice::reason);

  py::class_<CudaDevice>(m, "CudaDevice", "A CUDA device: its name, compute capability and memory.")
      .def(py::init([](const std::string& name, int major, int minor, std::uint64_t total_memory, bool compatible) {
             CudaDevice device;
             device.name = name;
             device.major = major;
             device.minor = minor;
             device.total_memory = total_memory;
             device.compatible = compatible;
             return device;
           }),
           py::arg("name") = "", py::arg("major") = 0, py::arg("minor") = 0, py::arg("total_memory") = 0,
           py::arg("compatible") = false)
      .def_readwrite("name", &CudaDevice::name)
      .def_readwrite("major", &CudaDevice::major)
      .def_readwrite("minor", &CudaDevice::minor)
      .def_readwrite("total_memory", &CudaDevice::total_memory)
      .def_readwrite("compatible", &CudaDevice::compatible);

  py::class_<CalibrationSample>(m, "CalibrationSample", "One timed run of an operation on both backends.")
      .def(py::init([](std::uint64_t pixels, double cpu_ms, double gpu_ms) {
             return CalibrationSample{pixels, cpu_ms, gpu_ms};
           }),
           py::arg("pixels"), py::arg("cpu_ms"), py::arg("gpu_ms"))
      .def_readwrite("pixels", &CalibrationSample::pixels)
      .def_readwrite("cpu_ms", &CalibrationSample::cpu_ms)
      .def_readwrite("gpu_ms", &CalibrationSample::gpu_ms)
      .def("__eq__", [](const CalibrationSample& a, const CalibrationSample& b) { return a == b; });

  py::class_<Calibration>(m, "Calibration", "Timed runs per operation, the crossover found in them, for one device.")
      .def(py::init<>())
      .def(py::init<CudaDevice>(), py::arg("device"))
      .def_property_readonly("device", &Calibration::device)
      .def("set_samples", &Calibration::set_samples, py::arg("operation"), py::arg("samples"),
           "Record the samples of an operation and the crossover found in them.")
      .def("min_pixels", &Calibration::min_pixels, py::arg("operation"),
           "The crossover in pixels (NEVER_PIXELS where the GPU never wins), or None for an unknown operation.")
      .def_property_readonly("operations",
                             [](const Calibration& calibration) {
                               std::vector<std::string> names;
                               for (const auto& entry : calibration.entries()) names.push_back(entry.first);
                               return names;
                             })
      .def("matches", &Calibration::matches, py::arg("device"))
      .def("to_json", &Calibration::to_json)
      .def_static("from_json", &Calibration::from_json, py::arg("text"))
      .def("save", &Calibration::save, py::arg("path"))
      .def_static("load", &Calibration::load, py::arg("path"))
      .def("__eq__", [](const Calibration& a, const Calibration& b) { return a == b; });

  m.def("find_crossover", &find_crossover, py::arg("samples"),
        "The smallest sampled size from which the GPU is faster at every larger one (NEVER_PIXELS if never).");
  m.def(
      "default_calibration_path", [] { return default_calibration_path(process_environment()); },
      "The file the calibration is read from by default.");

  m.def("cuda_device_count", &cuda_device_count, "The number of usable CUDA devices; 0 in a build without CUDA.");
  m.def("cuda_device", &cuda_device, py::arg("index"), "One CUDA device, or None.");
  m.def("cuda_available", &cuda_available, py::arg("device") = 0,
        "True when the device exists and this build runs on it.");

  py::class_<SwitchedGradient>(m, "SwitchedGradient",
                               "The Sobel, Scharr or Gaussian gradient of an 8-bit image, on the CPU or on a CUDA\n"
                               "device as the policy decides per image. gx and gy are int16, the magnitude and the\n"
                               "direction (atan2, radians) float32.")
      .def(py::init(
               [](const std::string& kind, int kernel_size, const BackendPolicy& policy, double range, double scale) {
                 GradientSpec spec;
                 spec.kind = parse_gradient_kind(kind);
                 spec.kernel_size = kernel_size;
                 spec.range = range;
                 spec.scale = scale;
                 return std::make_unique<SwitchedGradient>(spec, policy);
               }),
           py::arg("kind") = "sobel", py::arg("kernel_size") = 3, py::arg("policy") = BackendPolicy(),
           py::arg("range") = 3.0, py::arg("scale") = 100.0,
           "kind is 'sobel', 'scharr' or 'gaussian'; range and scale are the Gaussian's.")
      .def(
          "process", [](SwitchedGradient& gradient, const cv::Mat& image) { gradient.process(image); },
          py::arg("image"), "Compute the gradient of a uint8 image; raises ValueError for any other image.")
      .def_property_readonly("gx", [](const SwitchedGradient& g) { return g.gx().clone(); })
      .def_property_readonly("gy", [](const SwitchedGradient& g) { return g.gy().clone(); })
      .def_property_readonly("magnitude", [](const SwitchedGradient& g) { return g.magnitude().clone(); })
      .def_property_readonly("direction", [](const SwitchedGradient& g) { return g.direction().clone(); })
      .def_property_readonly(
          "backend", [](const SwitchedGradient& g) { return backend_name(g.backend()); },
          "'cpu' or 'cuda': where the last image ran.")
      .def_property_readonly("reason", [](const SwitchedGradient& g) { return g.choice().reason; })
      .def_property_readonly("operation", &SwitchedGradient::operation,
                             "The operation name of the policy and the calibration, such as 'gradient.sobel.3'.");

  py::class_<SwitchedLbd>(m, "SwitchedLbd",
                          "The LBD descriptors of line segments, on the CPU or on a CUDA device as the policy decides\n"
                          "per call.")
      .def(py::init([](int bands, int band_width, const BackendPolicy& policy) {
             LbdSpec spec;
             spec.bands = bands;
             spec.band_width = band_width;
             return std::make_unique<SwitchedLbd>(spec, policy);
           }),
           py::arg("bands") = LbdSpec().bands, py::arg("band_width") = LbdSpec().band_width,
           py::arg("policy") = BackendPolicy(),
           "bands is the number of bands along a line and band_width the rows of pixels of one; both from 1 to 100.")
      .def(
          "describe",
          // Every call fills a matrix of its own, so the returned array never changes.
          [](SwitchedLbd& lbd, const cv::Mat& dx, const cv::Mat& dy, const std::vector<LineSegment2f>& lines) {
            return cv::Mat(lbd.describe(dx, dy, lines));
          },
          py::arg("dx"), py::arg("dy"), py::arg("lines"),
          "The descriptors of a list of le_geometry.LineSegment as a float32 array of one row of 8 * bands values per\n"
          "line. dx and dy are 2-D gradient arrays of one shape, both int16 or both float32. The row of a line "
          "shorter\n"
          "than a pixel, or over a region without a gradient, is all zeros. Raises ValueError for other arrays and for "
          "a "
          "line\n"
          "that is not finite or reaches beyond 2^24 pixels.")
      .def_property_readonly(
          "backend", [](const SwitchedLbd& lbd) { return backend_name(lbd.backend()); },
          "'cpu' or 'cuda': where the last call ran.")
      .def_property_readonly("reason", [](const SwitchedLbd& lbd) { return lbd.choice().reason; })
      .def_property_readonly(
          "operation", [](const SwitchedLbd& lbd) { return lbd_operation(lbd.spec()); },
          "The operation name of the policy and the calibration, such as 'lbd.9x7'.");

  py::class_<SwitchedLrDescriptor>(
      m, "SwitchedLrDescriptor",
      "The left-right gradient and image descriptors of line segments, those of\n"
      "le_lfd.FdcGenericLR, on the CPU or on a CUDA device as the policy decides per call.")
      .def(py::init([](float pos, float step_dir, float lstep, const BackendPolicy& policy) {
             return std::make_unique<SwitchedLrDescriptor>(lr_spec(pos, step_dir, lstep), policy);
           }),
           py::arg("pos") = LrSpec().pos, py::arg("step_dir") = LrSpec().step_dir, py::arg("lstep") = LrSpec().lstep,
           py::arg("policy") = BackendPolicy(),
           "pos is the offset of the left side's first row from the line, step_dir the direction to its second row, "
           "and\n"
           "lstep the step along the line in pixels, above 0; the arguments of le_lfd.FdcGenericLR.")
      .def(
          "describe",
          // Every call fills a matrix of its own, so the returned array never changes.
          [](SwitchedLrDescriptor& lr, const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& img,
             const std::vector<LineSegment2f>& lines) { return cv::Mat(lr.describe(gx, gy, img, lines)); },
          py::arg("gx"), py::arg("gy"), py::arg("img"), py::arg("lines"),
          "The descriptors of a list of le_geometry.LineSegment as a float32 array of one row of 40 values per line.\n"
          "gx, gy and img are 2-D arrays of one shape: int16 gradients with a uint8 image, or all float32. The row of\n"
          "a line whose length in whole pixels, at least one, is below lstep is NaN. Raises ValueError for other\n"
          "arrays and for a line that is not finite, reaches beyond 2^24 pixels or has more than 2^24 steps.")
      .def_property_readonly(
          "backend", [](const SwitchedLrDescriptor& lr) { return backend_name(lr.backend()); },
          "'cpu' or 'cuda': where the last call ran.")
      .def_property_readonly("reason", [](const SwitchedLrDescriptor& lr) { return lr.choice().reason; })
      .def_property_readonly(
          "operation", [](const SwitchedLrDescriptor&) { return lr_operation(); },
          "The operation name of the policy and the calibration, 'lr.grad_img'.");

  bind_line_filters(m);
  bind_line_matchers(m);

  using Chains = LsdChains<float>;
  py::class_<Chains, LsdBase<float>>(
      m, "LsdChains",
      "A line segment detector that links edge pixels by local rules, on the CPU or on a\n"
      "CUDA device as the policy decides per image. It is a le_lsd.LsdBase whose image\n"
      "data is the gradient, gx and gy, that the edges were found in.\n\n"
      "Parameters (via set_value), with the meaning they have for le_lsd.LsdCC:\n"
      "    'nms_th_low': Lower gradient threshold\n"
      "    'nms_th_high': Upper gradient threshold\n"
      "    'edge_min_pixels': Min supporting pixels\n"
      "    'edge_max_gap': Max gap in pixels over which chains are joined, 0 for none\n"
      "    'split_error_distance': Max split error\n"
      "    'line_flags': 0, or 2 (CC_CORNER_RULE) to cut chains at sharp corners\n"
      "    'grad_kernel_size': Taps of the Sobel kernel, 3, 5 or 7")
      .def(py::init([](float th_low, float th_high, int min_pix, int max_gap, float err_dist, int flags,
                       const BackendPolicy& policy) {
             return std::make_unique<Chains>(th_low, th_high, min_pix, max_gap, err_dist, flags, policy);
           }),
           py::arg("th_low") = 0.004F, py::arg("th_high") = 0.012F, py::arg("min_pix") = 10, py::arg("max_gap") = 0,
           py::arg("err_dist") = 2.0F, py::arg("flags") = 0, py::arg("policy") = BackendPolicy(),
           "The arguments of le_lsd.LsdCC; flags is 0 or 2, the corner rule. Raises ValueError for one out of range.")
      .def(
          "detect",
          [](Chains& detector, const py::array& image) {
            detector.clearData();  // so that an array refused here leaves no lines of an earlier image either
            with_image(image, [&](const cv::Mat& mat) { detector.detect(mat); });
          },
          py::arg("image"),
          "Detect line segments in a two-dimensional uint8 array; raises ValueError for any other array.")
      // Copies: the next image replaces the detector's own lines, which a list of an earlier one must not refer to.
      .def("line_segments", &Chains::lineSegments, py::return_value_policy::copy,
           "The segments of the last image, a list of le_geometry.LineSegment.")
      .def("lines", &Chains::lines, py::return_value_policy::copy,
           "The lines of the last image, a list of le_geometry.Line.")
      .def(
          "line_graph",
          [](const Chains& detector, const LineGraphBuilder<float>& builder) { return builder.build(detector); },
          py::arg("builder"),
          "The le_lsd.LineGraph of the last image's segments, built by a le_lsd.LineGraphBuilder from their\n"
          "support points, their chains and the gradient.")
      .def_property_readonly(
          "backend", [](const Chains& detector) { return backend_name(detector.backend()); },
          "'cpu' or 'cuda': where the last image ran.")
      .def_property_readonly("reason", [](const Chains& detector) { return detector.choice().reason; })
      .def_property_readonly(
          "operation", [](const Chains&) { return lsd_chains_operation(); },
          "The operation name of the policy and the calibration, 'lsd.chains'.");

  using Lines = StreamedLines<float>;
  py::class_<Lines>(m, "StreamedLines",
                    "The line segments of one frame of a LineStream, and their descriptors where asked for.")
      .def_readonly("frame", &Lines::frame, "The number of the frame, from 0 on, as push took them.")
      .def_readonly("segments", &Lines::segments, py::return_value_policy::copy,
                    "The segments, a list of le_geometry.LineSegment.")
      .def_readonly("milliseconds", &Lines::milliseconds, "The time from the call of push to the result.")
      .def_property_readonly(
          "backend", [](const Lines& lines) { return backend_name(lines.choice.backend); },
          "'cpu' or 'cuda': where the frame was detected.")
      .def_property_readonly("reason", [](const Lines& lines) { return lines.choice.reason; })
      // The matrix is the frame's own, and no later frame writes to it.
      .def_property_readonly(
          "descriptors",
          [](const Lines& lines) {
            return lines.descriptors.cols == 0 ? std::nullopt : std::optional<cv::Mat>(lines.descriptors);
          },
          "The LBD descriptors, a float32 array of one row of 8 * bands values per segment, or None where the\n"
          "stream computes none.")
      .def_property_readonly(
          "descriptor_backend",
          [](const Lines& lines) {
            return lines.descriptors.cols == 0
                       ? std::nullopt
                       : std::optional<std::string>(backend_name(lines.descriptor_choice.backend));
          },
          "'cpu' or 'cuda': where the descriptors were computed, or None.");

  using Stream = LineStream<float>;
  py::class_<Stream, std::unique_ptr<Stream, DeleteWithoutLock>>(
      m, "LineStream",
      "Detects the line segments of one frame after the other in the background, as LsdChains does\n"
      "with the same arguments. push copies a frame and returns, a thread detects it, and pop gives\n"
      "the results in the order of the frames.")
      .def(
          py::init([](float th_low, float th_high, int min_pix, int max_gap, float err_dist, int flags, int kernel_size,
                      int depth, const BackendPolicy& policy, const std::optional<std::pair<int, int>>& descriptors) {
            LineStreamSettings settings;
            settings.nms_th_low = th_low;
            settings.nms_th_high = th_high;
            settings.edge_min_pixels = min_pix;
            settings.edge_max_gap = max_gap;
            settings.split_error_distance = err_dist;
            settings.line_flags = flags;
            settings.grad_kernel_size = kernel_size;
            settings.depth = depth;
            if (descriptors) settings.descriptors = LbdSpec{descriptors->first, descriptors->second};
            return std::unique_ptr<Stream, DeleteWithoutLock>(std::make_unique<Stream>(settings, policy).release());
          }),
          py::arg("th_low") = LineStreamSettings().nms_th_low, py::arg("th_high") = LineStreamSettings().nms_th_high,
          py::arg("min_pix") = LineStreamSettings().edge_min_pixels,
          py::arg("max_gap") = LineStreamSettings().edge_max_gap,
          py::arg("err_dist") = LineStreamSettings().split_error_distance,
          py::arg("flags") = LineStreamSettings().line_flags,
          py::arg("kernel_size") = LineStreamSettings().grad_kernel_size, py::arg("depth") = LineStreamSettings().depth,
          py::arg("policy") = BackendPolicy(), py::arg("descriptors") = py::none(),
          "The arguments of LsdChains, the taps of its Sobel kernel (3, 5 or 7), the most frames between push and "
          "pop,\n"
          "the policy, and the number of bands and the band width of the LBD descriptors to compute, such as (9, 7),\n"
          "or None for none. Raises ValueError for one out of range.")
      .def(
          "push",
          [](Stream& stream, const py::array& image) {
            bool taken = false;
            with_image(image, [&](const cv::Mat& mat) { taken = stream.push(mat); });
            return taken;
          },
          py::arg("image"),
          "Copy a two-dimensional uint8 array and have it detected. Returns False when the stream is full; the frame\n"
          "was not taken then. Raises ValueError for any other array.")
      .def("pop", &Stream::pop, py::call_guard<py::gil_scoped_release>(),
           "Wait for the oldest frame and return its StreamedLines, or None at once when no frame is pending.")
      .def("ready", &Stream::ready, "Whether pop would return a frame without waiting.")
      .def_property_readonly("pending", &Stream::pending, "How many frames were taken and not popped.");

  py::class_<SwitchedMatcher>(m, "SwitchedMatcher",
                              "A brute-force matcher of float32 descriptors, one per row, by L2 distance, on the CPU\n"
                              "or on a CUDA device as the policy decides per call.")
      .def(py::init([](int k, float radius, const BackendPolicy& policy) {
             MatcherSpec spec;
             spec.k = k;
             spec.radius = radius;
             return std::make_unique<SwitchedMatcher>(spec, policy);
           }),
           py::arg("k") = 1, py::arg("radius") = 0.0F, py::arg("policy") = BackendPolicy(),
           "k is the number of nearest candidates per query (0 keeps every one, on the CPU); radius is the largest\n"
           "distance of a match (0 sets none).")
      .def(
          "match",
          [](SwitchedMatcher& matcher, const cv::Mat& queries, const cv::Mat& candidates,
             const std::optional<MaskArray>& query_mask, const std::optional<MaskArray>& candidate_mask) {
            return match_arrays(matcher.match(queries, candidates, mask_vector(query_mask, queries.rows, "query"),
                                              mask_vector(candidate_mask, candidates.rows, "candidate")));
          },
          py::arg("queries"), py::arg("candidates"), py::arg("query_mask") = py::none(),
          py::arg("candidate_mask") = py::none(),
          "Match 2-D float32 arrays and return (query indices, candidate indices, distances): int32, int32 and\n"
          "float32, by query and then by distance. A mask has one entry per row, non-zero to include it. Raises\n"
          "ValueError for an array that is not C-contiguous float32 rows of equal length, or a mask of another length.")
      .def_property_readonly(
          "backend", [](const SwitchedMatcher& matcher) { return backend_name(matcher.backend()); },
          "'cpu' or 'cuda': where the last match ran.")
      .def_property_readonly("reason", [](const SwitchedMatcher& matcher) { return matcher.choice().reason; });

  m.def("matcher_operation", &matcher_operation, py::arg("descriptor_size"),
        "The operation name of the policy and the calibration for a descriptor size, such as 'match.l2.72'.");

  m.def(
      "calibrate_gradient",
      [](const std::vector<std::pair<int, int>>& sizes, int repetitions, int device) {
        return calibrate_gradient(size_request(sizes, repetitions, device), machine_calibration_host());
      },
      py::arg("sizes") = std::vector<std::pair<int, int>>{}, py::arg("repetitions") = 9, py::arg("device") = 0,
      py::call_guard<py::gil_scoped_release>(),
      "Time the CPU and the GPU gradient (Sobel 3 and 7, Scharr, Gaussian 7) at (width, height) sizes, 0.02 MP to 4K\n"
      "by default, and return the Calibration of the device. Raises RuntimeError without a usable CUDA device.");

  bind_edges(m);
  m.def(
      "calibrate_edges",
      [](Calibration& calibration, const std::vector<std::pair<int, int>>& sizes, int repetitions, int device) {
        const CalibrationRequest request = size_request(sizes, repetitions, device);
        std::vector<std::string> operations;
        for (const EdgeCalibrationSpec spec : default_edge_calibration_specs()) {
          operations.push_back(edge_operation(spec));
        }
        add_operations(
            calibration,
            [&request](Calibration& timed) { calibrate_edges(timed, request, machine_calibration_host()); },
            operations);
      },
      py::arg("calibration"), py::arg("sizes") = std::vector<std::pair<int, int>>{}, py::arg("repetitions") = 9,
      py::arg("device") = 0,
      "Time the CPU and the GPU edge sources, Sobel, Scharr and Laplace, with their default options, and add them to "
      "a\n"
      "Calibration of the same device. Raises RuntimeError without a usable CUDA device and ValueError for a\n"
      "calibration of another device.");

  bind_frequency(m);
  m.def(
      "calibrate_frequency",
      [](Calibration& calibration, const std::vector<std::pair<int, int>>& sizes, int repetitions, int device) {
        const CalibrationRequest request = size_request(sizes, repetitions, device);
        std::vector<std::string> operations;
        for (const FrequencyCalibrationSpec& spec : default_frequency_calibration_specs()) {
          operations.push_back(frequency_operation(spec));
        }
        add_operations(
            calibration,
            [&request](Calibration& timed) { calibrate_frequency(timed, request, machine_calibration_host()); },
            operations);
      },
      py::arg("calibration"), py::arg("sizes") = std::vector<std::pair<int, int>>{}, py::arg("repetitions") = 9,
      py::arg("device") = 0,
      "Time the CPU and the GPU quadrature filter and phase congruency operators, with their default parameters,\n"
      "and add them to a Calibration of the same device. Raises RuntimeError without a usable CUDA device and\n"
      "ValueError for a calibration of another device.");

  m.def(
      "choose_backend",
      [](const BackendPolicy& policy, const std::string& operation, std::uint64_t pixels, bool on_device,
         std::optional<bool> cuda_usable, const Calibration* calibration) {
        return choose(policy, operation, pixels, on_device, cuda_usable, calibration);
      },
      py::arg("policy"), py::arg("operation"), py::arg("pixels"), py::arg("on_device") = false, py::kw_only(),
      py::arg("cuda_usable") = py::none(), py::arg("calibration") = py::none(),
      "Choose 'cpu' or 'cuda' for one piece of work. cuda_usable and calibration replace what this machine\n"
      "offers, for a test or a what-if; the default reads the device and the calibration file once.");
}

}  // namespace python
}  // namespace lsfm
