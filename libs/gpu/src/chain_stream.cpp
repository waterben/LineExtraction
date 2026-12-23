//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/detail/chain_stream.hpp>
#include <gpu/detail/chain_switch.hpp>
#include <gpu/detail/device_frame.hpp>
#include <gpu/detail/device_line_chains.hpp>

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <exception>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace lsfm {
namespace detail {

namespace {

using Clock = std::chrono::steady_clock;

/// @brief Refuse what no frame could be detected with, before a buffer or a thread exists.
/// @return The depth as the number of buffers.
std::size_t checked_depth(const ChainSettings& settings, int depth) {
  check_chain_settings(settings);
  check_threshold_order(settings);
  if (depth < 1) throw std::invalid_argument("LineStream needs a depth of at least 1, got " + std::to_string(depth));
  return static_cast<std::size_t>(depth);
}

/// @brief The buffers of one frame and what was found in it.
struct Slot {
  std::unique_ptr<DeviceFrame> device{};  // made by the first frame that goes to the device
  cv::Mat copy{};                         // of a frame that does not
  cv::Mat image{};                        // the frame in host memory, a header of one of the two above
  Clock::time_point pushed{};
  StreamedChains found{};
  std::exception_ptr error{};
};

/// @brief What computes the descriptors of a frame's segments.
struct Describer {
  Describer(const LbdSpec& spec, const BackendPolicy& policy, const BackendContext& context)
      : from_host(spec, policy, context), bands(spec.bands, spec.band_width) {}

  SwitchedLbd from_host;  // for a frame that was detected on the CPU; the first member, since it checks the spec
  LbdBands<float> bands;  // for one that was detected on the device
};

}  // namespace

/// The frames are numbered as they are taken, and frame n lives in buffer n modulo the depth. The three counters say
/// who may touch a buffer: from `popped` to `detected` the thread that pops, from there to `pushed` the worker, and
/// the others the thread that pushes. So `mutex` guards the counters alone, and no buffer is used under it. Of several
/// threads that push, or pop, one does so at a time.
struct ChainStream::Impl {
  Impl(const ChainSettings& chain_settings,
       int depth,
       const std::optional<LbdSpec>& descriptors,
       const BackendPolicy& p,
       const BackendContext& c,
       ChainFinders f)
      : settings(chain_settings),
        policy(p),
        context(c),
        finders(std::move(f)),
        slots(checked_depth(chain_settings, depth)),
        describer(descriptors ? std::make_unique<Describer>(*descriptors, p, c) : nullptr),
        worker([this](const std::stop_token& stop) { work(stop); }) {}

  [[nodiscard]] Slot& slot_of(std::uint64_t frame) { return slots[static_cast<std::size_t>(frame % slots.size())]; }

  /// @brief Copy a frame into its buffer and choose where it is detected; the device gets it right away.
  void fill(Slot& slot, const cv::Mat& frame) const {
    BackendChoice choice = choose_chain_backend(frame, settings, policy, context);
    if (choice.backend == Backend::kCuda) {
      try {
        if (!slot.device) slot.device = std::make_unique<DeviceFrame>(policy.device);
        slot.device->start_upload(frame);
        slot.image = slot.device->host();
      } catch (const std::exception& e) {
        slot.device.reset();
        choice = device_failed(e);
      }
    }
    if (choice.backend == Backend::kCpu) {
      frame.copyTo(slot.copy);
      slot.image = slot.copy;
    }
    slot.found.choice = std::move(choice);
  }

  DescribedChains detect_on_device(DeviceFrame& frame) {
    const LbdBands<float>* const bands = describer ? &describer->bands : nullptr;
    if (finders.on_device) return finders.on_device(frame, settings, bands);
    if (!detector) detector = std::make_unique<DeviceLineChains>(policy.device);
    DescribedChains found{detector->detect(frame, settings), cv::Mat()};
    if (bands != nullptr) found.descriptors = detector->describe(*bands);
    return found;
  }

  /// @brief Find the chains of a frame that was filled in, and describe its segments where that was asked for.
  void detect(Slot& slot) {
    StreamedChains& found = slot.found;
    if (found.choice.backend == Backend::kCuda) {
      try {
        DescribedChains described = detect_on_device(*slot.device);
        found.chains = std::move(described.chains);
        found.descriptors = std::move(described.descriptors);
        remove_undirected(found.chains);
        if (describer) found.descriptor_choice = {Backend::kCuda, "the segments and the gradient are on the device"};
        return;
      } catch (const std::exception& e) {
        // The device state may hold less than its bookkeeping says, so the next frame starts with a new one.
        detector.reset();
        found.choice = device_failed(e);
      }
    }
    ChainGradient gradient;
    found.chains = finders.on_cpu(slot.image, settings, describer ? &gradient : nullptr);
    remove_undirected(found.chains);
    if (!describer) return;
    SwitchedLbd& lbd = describer->from_host;
    found.descriptors = lbd.describe(gradient.dx, gradient.dy, to_line_segments<float>(found.chains));
    found.descriptor_choice = lbd.choice();
  }

  void work(const std::stop_token& stop) {
    std::unique_lock lock(mutex);
    for (;;) {
      taken.wait(lock, stop, [this] { return detected != pushed; });
      if (stop.stop_requested()) return;
      Slot& slot = slot_of(detected);
      lock.unlock();
      try {
        detect(slot);
      } catch (...) {
        slot.error = std::current_exception();
      }
      slot.found.milliseconds = std::chrono::duration<double, std::milli>(Clock::now() - slot.pushed).count();
      lock.lock();
      ++detected;
      done.notify_all();
    }
  }

  ChainSettings settings;
  BackendPolicy policy;
  BackendContext context;
  ChainFinders finders;
  std::vector<Slot> slots;
  std::unique_ptr<DeviceLineChains> detector{};  // the worker's
  std::unique_ptr<Describer> describer;          // the worker's; none where no descriptors were asked for

  std::mutex pushing{};  // held for a whole call, and taken before `mutex`
  std::mutex popping{};
  mutable std::mutex mutex{};
  std::condition_variable_any taken{};
  std::condition_variable done{};
  std::uint64_t pushed = 0;
  std::uint64_t detected = 0;
  std::uint64_t popped = 0;

  std::jthread worker;  // the last member, so that it ends before what it uses
};

ChainStream::ChainStream(const ChainSettings& settings,
                         int depth,
                         const std::optional<LbdSpec>& descriptors,
                         const BackendPolicy& policy,
                         const BackendContext& context,
                         ChainFinders finders)
    : impl_(std::make_unique<Impl>(settings, depth, descriptors, policy, context, std::move(finders))) {}

ChainStream::~ChainStream() = default;

bool ChainStream::push(const cv::Mat& image) {
  const Clock::time_point start = Clock::now();
  check_detector_image(image);
  Impl& stream = *impl_;
  const std::lock_guard one_at_a_time(stream.pushing);
  std::uint64_t number = 0;
  {
    const std::lock_guard lock(stream.mutex);
    if (stream.pushed - stream.popped == stream.slots.size()) return false;
    number = stream.pushed;
  }
  Slot& slot = stream.slot_of(number);
  slot.pushed = start;
  slot.error = nullptr;
  slot.found.number = number;
  // The copy has no pixels around it, so a region of a larger image may go to the device like any other image.
  stream.fill(slot, cv::Mat(image.rows, image.cols, image.type(), image.data, image.step));
  {
    const std::lock_guard lock(stream.mutex);
    ++stream.pushed;
  }
  stream.taken.notify_one();
  return true;
}

std::optional<StreamedChains> ChainStream::pop() {
  Impl& stream = *impl_;
  const std::lock_guard one_at_a_time(stream.popping);
  std::unique_lock lock(stream.mutex);
  if (stream.popped == stream.pushed) return std::nullopt;
  stream.done.wait(lock, [&] { return stream.detected != stream.popped; });
  Slot& slot = stream.slot_of(stream.popped);
  lock.unlock();
  StreamedChains found = std::move(slot.found);
  const std::exception_ptr error = slot.error;
  lock.lock();
  ++stream.popped;
  lock.unlock();
  if (error) std::rethrow_exception(error);
  return found;
}

bool ChainStream::ready() const {
  const std::lock_guard lock(impl_->mutex);
  return impl_->detected != impl_->popped;
}

int ChainStream::pending() const {
  const std::lock_guard lock(impl_->mutex);
  return static_cast<int>(impl_->pushed - impl_->popped);
}

}  // namespace detail
}  // namespace lsfm
