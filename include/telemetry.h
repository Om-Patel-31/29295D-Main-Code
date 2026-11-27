#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <atomic>
#include <cstddef>
#include <cstdint>

// One control-cycle sample written to the V5 Brain SD card.
// Motion states use inches for drive/bdrive and degrees for turn records.
// Keep this struct a C++11 POD/aggregate (no default member initializers or
// user-declared constructors) so existing 24-field aggregate initializers
// automatically zero-initialize the trailing extended diagnostic fields.
struct TelemetrySample
{
    unsigned int segment;
    const char* motion;
    bool spatial_valid;
    double time_s;
    const char* position_unit;
    double ref_position;
    double measured_position;
    double ref_velocity;
    double estimated_velocity;
    double ref_acceleration;
    double disturbance_z3;
    const char* velocity_unit;
    const char* acceleration_unit;
    double cmd_volts;
    double battery_v;
    double left_volts;
    double right_volts;
    double ref_heading_deg;
    double measured_heading_deg;
    double path_ref_x_in;
    double path_ref_y_in;
    double pose_x_in;
    double pose_y_in;
    double cross_track_in;
    // Extended diagnostics (zero-initialized by legacy 24-field aggregate init).
    double actual_dt_s;
    double max_drive_temp_c;
    double max_drive_current_a;
    double lift_pos_deg;
    double lift_target_deg;
    double lift_voltage;
    unsigned int dropped_samples;
};

static const std::size_t kTelemetryRingCapacity = 512;

// Fixed-size lock-free single-producer single-consumer (SPSC) ring buffer.
// Pure C++11 with zero VEX SDK dependencies and zero dynamic heap allocation.
// Capacity must be a power of two ≥ 2; all Capacity slots are usable.
template <typename T, std::size_t Capacity>
class SpscRingBuffer
{
    static_assert(Capacity >= 2 && ((Capacity & (Capacity - 1)) == 0),
                  "SpscRingBuffer Capacity must be a power of two >= 2");

public:
    SpscRingBuffer() : head_(0u), tail_(0u), dropped_(0u) {}

    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

    // Producer-only: O(1) wait-free enqueue. Never blocks; increments dropped() if full.
    bool push(const T& item)
    {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if (static_cast<uint32_t>(head - tail) >= static_cast<uint32_t>(Capacity)) {
            dropped_.store(dropped_.load(std::memory_order_relaxed) + 1u,
                           std::memory_order_relaxed);
            return false;
        }
        slots_[head & kMask] = item;
        head_.store(head + 1u, std::memory_order_release);
        return true;
    }

    // Consumer-only: O(1) wait-free dequeue. Returns false if empty.
    bool pop(T& out)
    {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail) {
            return false;
        }
        out = slots_[tail & kMask];
        tail_.store(tail + 1u, std::memory_order_release);
        return true;
    }

    // Resets indices and drop counter. Call only when producer and consumer are quiescent.
    void reset()
    {
        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        dropped_.store(0u, std::memory_order_release);
    }

    // Safe snapshot of queued item count (exact when quiescent, bounded concurrently).
    std::size_t size() const
    {
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        const uint32_t head = head_.load(std::memory_order_acquire);
        const uint32_t diff = static_cast<uint32_t>(head - tail);
        return diff > static_cast<uint32_t>(Capacity)
                   ? Capacity
                   : static_cast<std::size_t>(diff);
    }

    bool empty() const
    {
        return size() == 0;
    }

    bool full() const
    {
        return size() >= Capacity;
    }

    static constexpr std::size_t capacity()
    {
        return Capacity;
    }

    unsigned int dropped() const
    {
        return static_cast<unsigned int>(dropped_.load(std::memory_order_relaxed));
    }

private:
    static const uint32_t kMask = static_cast<uint32_t>(Capacity - 1);

    T slots_[Capacity];
    std::atomic<uint32_t> head_;
    std::atomic<uint32_t> tail_;
    std::atomic<uint32_t> dropped_;
};

typedef SpscRingBuffer<TelemetrySample, kTelemetryRingCapacity> TelemetryRingBuffer;

// Starts a new uniquely named research_NNN.csv file; never overwrites earlier runs.
bool TelemetryBegin(const char* experiment, const char* condition, const char* routine);
// Convenience single-label overload (experiment="run", condition="default", routine=label).
bool TelemetryBegin(const char* label);
// Signals the background SD writer task to drain and flush all remaining samples.
void TelemetryEnd();
bool TelemetryActive();
bool TelemetryHealthy();
const char* TelemetryFilename();
double TelemetryTime();
unsigned int TelemetryBeginSegment();
// Total samples dropped due to ring-buffer overflow since the last TelemetryBegin().
unsigned int TelemetryDroppedCount();
// Approximate number of samples currently queued in the async ring buffer.
std::size_t TelemetryQueuedCount();
// O(1) non-blocking enqueue into the async SPSC ring buffer (zero SD I/O in control loop).
void TelemetryLog(const TelemetrySample& sample);
// Extended non-blocking enqueue populating the trailing diagnostic fields.
void TelemetryLog(const TelemetrySample& sample,
                  double actual_dt_s,
                  double max_drive_temp_c = 0.0,
                  double max_drive_current_a = 0.0,
                  double lift_pos_deg = 0.0,
                  double lift_target_deg = 0.0,
                  double lift_voltage = 0.0);

#endif
