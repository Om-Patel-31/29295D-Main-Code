#include "telemetry.h"
#include "robot.h"
#include "vex.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdint.h>

namespace {
const int kFlushBufferSize = 8192;
const int kFlushThreshold = 4096;
const uint32_t kWriterSleepMs = 60;
const unsigned int kPeriodicFlushTicks = 4;
const unsigned int kMaxBatchPerTick = 64;
const uint32_t kDrainTimeoutMs = 1500;

TelemetryRingBuffer g_ring;

// Static formatting and batch-flush buffers (zero dynamic heap allocation;
// kept in BSS instead of the background vex::task's small stack).
uint8_t g_flush_buf[kFlushBufferSize];
int g_flush_used = 0;
char g_row_buf[640];
char g_spatial_buf[160];
TelemetrySample g_pop_sample;

char g_filename[32] = {0};
char g_experiment_label[48] = {0};
char g_condition_label[48] = {0};
char g_routine_label[48] = {0};

std::atomic<bool> g_active(false);
std::atomic<bool> g_healthy(false);
std::atomic<bool> g_writer_running(false);
std::atomic<bool> g_writer_stop_requested(false);
std::atomic<bool> g_writer_exited(true);

vex::task g_writer_task;
unsigned int g_segment = 0;
vex::timer g_run_clock;

void copy_label(char* destination, size_t capacity, const char* source)
{
    if (capacity == 0) return;
    size_t out = 0;
    if (source) {
        while (source[out] && out + 1 < capacity) {
            const char c = source[out];
            destination[out] = ((c >= 'a' && c <= 'z') ||
                                (c >= 'A' && c <= 'Z') ||
                                (c >= '0' && c <= '9') ||
                                c == '_' || c == '-') ? c : '_';
            ++out;
        }
    }
    destination[out] = '\0';
    if (out == 0) snprintf(destination, capacity, "unspecified");
}

bool sample_is_finite(const TelemetrySample& s)
{
    const double values[] = {
        s.time_s, s.ref_position, s.measured_position, s.ref_velocity,
        s.estimated_velocity, s.ref_acceleration, s.disturbance_z3,
        s.cmd_volts, s.battery_v, s.left_volts, s.right_volts,
        s.ref_heading_deg, s.measured_heading_deg,
        s.actual_dt_s, s.max_drive_temp_c, s.max_drive_current_a,
        s.lift_pos_deg, s.lift_target_deg, s.lift_voltage
    };
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
        if (!std::isfinite(values[i])) {
            return false;
        }
    }
    if (s.spatial_valid &&
        (!std::isfinite(s.path_ref_x_in) || !std::isfinite(s.path_ref_y_in) ||
         !std::isfinite(s.pose_x_in) || !std::isfinite(s.pose_y_in) ||
         !std::isfinite(s.cross_track_in))) {
        return false;
    }
    return true;
}

bool flush_buffer()
{
    if (g_flush_used == 0) return true;
    const int32_t written = Brain.SDcard.appendfile(g_filename, g_flush_buf, g_flush_used);
    if (written != g_flush_used) {
        g_healthy.store(false, std::memory_order_release);
        g_active.store(false, std::memory_order_release);
        return false;
    }
    g_flush_used = 0;
    return true;
}

bool append_bytes(const uint8_t* bytes, size_t length)
{
    if (!g_healthy.load(std::memory_order_acquire) || !bytes || length > sizeof(g_flush_buf)) {
        return false;
    }
    if (g_flush_used + static_cast<int>(length) > kFlushBufferSize && !flush_buffer()) {
        return false;
    }
    std::memcpy(g_flush_buf + g_flush_used, bytes, length);
    g_flush_used += static_cast<int>(length);
    if (g_flush_used >= kFlushThreshold) {
        return flush_buffer();
    }
    return true;
}

bool format_and_buffer_sample(const TelemetrySample& s)
{
    if (s.spatial_valid) {
        snprintf(g_spatial_buf, sizeof(g_spatial_buf),
            "%.4f,%.4f,%.4f,%.4f,%.4f", s.path_ref_x_in, s.path_ref_y_in,
            s.pose_x_in, s.pose_y_in, s.cross_track_in);
    } else {
        snprintf(g_spatial_buf, sizeof(g_spatial_buf), ",,,,");
    }

    const int length = snprintf(g_row_buf, sizeof(g_row_buf),
        "%s,%s,%s,%u,%s,%.4f,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%s,%s,"
        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%.5f,%.2f,%.3f,%.2f,%.2f,%.3f,%u\n",
        g_experiment_label, g_condition_label, g_routine_label, s.segment,
        s.motion ? s.motion : "unknown", s.time_s,
        s.position_unit ? s.position_unit : "unknown",
        s.ref_position, s.measured_position, s.ref_velocity,
        s.estimated_velocity, s.ref_acceleration, s.disturbance_z3,
        s.velocity_unit ? s.velocity_unit : "unknown",
        s.acceleration_unit ? s.acceleration_unit : "unknown",
        s.cmd_volts, s.battery_v, s.left_volts, s.right_volts,
        s.ref_heading_deg, s.measured_heading_deg, g_spatial_buf,
        s.actual_dt_s, s.max_drive_temp_c, s.max_drive_current_a,
        s.lift_pos_deg, s.lift_target_deg, s.lift_voltage,
        s.dropped_samples);

    if (length < 0 || length >= static_cast<int>(sizeof(g_row_buf))) {
        g_healthy.store(false, std::memory_order_release);
        g_active.store(false, std::memory_order_release);
        return false;
    }
    return append_bytes(reinterpret_cast<const uint8_t*>(g_row_buf),
                        static_cast<size_t>(length));
}

bool drain_all_and_flush()
{
    while (g_healthy.load(std::memory_order_acquire) && g_ring.pop(g_pop_sample)) {
        if (!format_and_buffer_sample(g_pop_sample)) {
            return false;
        }
    }
    if (g_healthy.load(std::memory_order_acquire) && g_flush_used > 0) {
        return flush_buffer();
    }
    return g_healthy.load(std::memory_order_acquire);
}

int writer_task_entry()
{
    unsigned int ticks_since_flush = 0;

    while (true) {
        const bool stopping = g_writer_stop_requested.load(std::memory_order_acquire);
        if (!g_healthy.load(std::memory_order_acquire)) {
            break;
        }

        unsigned int processed = 0;
        while (g_healthy.load(std::memory_order_acquire) &&
               (stopping || processed < kMaxBatchPerTick) &&
               g_ring.pop(g_pop_sample)) {
            if (!format_and_buffer_sample(g_pop_sample)) {
                break;
            }
            ++processed;
        }

        ++ticks_since_flush;
        if (g_healthy.load(std::memory_order_acquire) &&
            g_flush_used > 0 &&
            (stopping || ticks_since_flush >= kPeriodicFlushTicks)) {
            flush_buffer();
            ticks_since_flush = 0;
        } else if (g_flush_used == 0) {
            ticks_since_flush = 0;
        }

        if (stopping) {
            // Final pass after stop signal (producer is already inactive).
            drain_all_and_flush();
            break;
        }

        if (!g_healthy.load(std::memory_order_acquire)) {
            break;
        }

        vex::task::sleep(kWriterSleepMs);
    }

    g_writer_running.store(false, std::memory_order_release);
    g_writer_exited.store(true, std::memory_order_release);
    return 0;
}
} // namespace

bool TelemetryBegin(const char* experiment, const char* condition, const char* routine)
{
    TelemetryEnd();
    g_active.store(false, std::memory_order_release);
    g_healthy.store(false, std::memory_order_release);
    g_flush_used = 0;
    g_filename[0] = '\0';
    g_ring.reset();

    if (!Brain.SDcard.isInserted()) return false;

    char candidate[32];
    bool found_name = false;
    for (unsigned int index = 1; index <= 999; ++index) {
        snprintf(candidate, sizeof(candidate), "research_%03u.csv", index);
        if (!Brain.SDcard.exists(candidate)) {
            found_name = true;
            break;
        }
    }
    if (!found_name) return false;

    copy_label(g_experiment_label, sizeof(g_experiment_label), experiment);
    copy_label(g_condition_label, sizeof(g_condition_label), condition);
    copy_label(g_routine_label, sizeof(g_routine_label), routine);

    uint8_t header[] =
        "experiment,condition,routine,run_segment,motion,time_s,position_unit,"
        "ref_position,meas_position,ref_velocity,est_velocity,ref_acceleration,"
        "disturb_z3,velocity_unit,acceleration_unit,axis_cmd_volts,battery_v,"
        "left_volts,right_volts,ref_heading_deg,measured_heading_deg,"
        "path_ref_x_in,path_ref_y_in,pose_x_in,pose_y_in,cross_track_in,"
        "actual_dt_s,max_drive_temp_c,max_drive_current_a,"
        "lift_pos_deg,lift_target_deg,lift_voltage,dropped_samples\n";
    const int32_t header_size = static_cast<int32_t>(sizeof(header) - 1);
    if (Brain.SDcard.savefile(candidate, header, header_size) != header_size) {
        return false;
    }

    if (!Brain.SDcard.exists(candidate)) {
        g_healthy.store(false, std::memory_order_release);
        return false;
    }

    snprintf(g_filename, sizeof(g_filename), "%s", candidate);
    g_segment = 0;
    g_flush_used = 0;
    g_run_clock.reset();

    // 33 columns total: 3 labels + 30 trailing empty columns (32 commas).
    char metadata[192];
    const int metadata_size = snprintf(metadata, sizeof(metadata),
        "%s,%s,%s,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,\n",
        g_experiment_label, g_condition_label, g_routine_label);
    if (metadata_size < 0 || metadata_size >= static_cast<int>(sizeof(metadata))) {
        g_healthy.store(false, std::memory_order_release);
        return false;
    }
    if (Brain.SDcard.appendfile(g_filename,
                                reinterpret_cast<uint8_t*>(metadata),
                                static_cast<int32_t>(metadata_size)) != metadata_size) {
        g_healthy.store(false, std::memory_order_release);
        return false;
    }

    g_ring.reset();
    g_writer_stop_requested.store(false, std::memory_order_release);
    g_writer_exited.store(false, std::memory_order_release);
    g_healthy.store(true, std::memory_order_release);
    g_active.store(true, std::memory_order_release);
    g_writer_running.store(true, std::memory_order_release);

    g_writer_task = vex::task(writer_task_entry, vex::task::taskPrioritylow);
    return true;
}

bool TelemetryBegin(const char* label)
{
    return TelemetryBegin("run", "default", label);
}

void TelemetryEnd()
{
    g_active.store(false, std::memory_order_release);

    if (g_writer_running.load(std::memory_order_acquire) ||
        !g_writer_exited.load(std::memory_order_acquire)) {
        g_writer_stop_requested.store(true, std::memory_order_release);

        uint32_t waited_ms = 0;
        while (!g_writer_exited.load(std::memory_order_acquire) &&
               waited_ms < kDrainTimeoutMs) {
            vex::task::sleep(10);
            waited_ms += 10;
        }

        if (!g_writer_exited.load(std::memory_order_acquire)) {
            g_writer_task.stop();
            vex::task::sleep(10);
            g_writer_running.store(false, std::memory_order_release);
            g_writer_exited.store(true, std::memory_order_release);
        }
    }

    // Drain any trailing samples directly if the writer task exited early or timed out.
    if (g_healthy.load(std::memory_order_acquire)) {
        drain_all_and_flush();
    }
}

bool TelemetryActive() { return g_active.load(std::memory_order_acquire); }
bool TelemetryHealthy() { return g_healthy.load(std::memory_order_acquire); }
const char* TelemetryFilename() { return g_filename; }
double TelemetryTime() { return g_run_clock.time(vex::sec); }
unsigned int TelemetryBeginSegment() { return ++g_segment; }
unsigned int TelemetryDroppedCount() { return g_ring.dropped(); }
std::size_t TelemetryQueuedCount() { return g_ring.size(); }

void TelemetryLog(const TelemetrySample& s)
{
    if (!g_active.load(std::memory_order_acquire) ||
        !g_healthy.load(std::memory_order_acquire)) {
        return;
    }
    if (!sample_is_finite(s)) {
        g_healthy.store(false, std::memory_order_release);
        g_active.store(false, std::memory_order_release);
        return;
    }

    TelemetrySample entry = s;
    if (entry.dropped_samples == 0u) {
        entry.dropped_samples = g_ring.dropped();
    }
    // Wait-free O(1) push; if full, increments dropped_samples counter instead of blocking.
    g_ring.push(entry);
}

void TelemetryLog(const TelemetrySample& sample,
                  double actual_dt_s,
                  double max_drive_temp_c,
                  double max_drive_current_a,
                  double lift_pos_deg,
                  double lift_target_deg,
                  double lift_voltage)
{
    TelemetrySample entry = sample;
    entry.actual_dt_s = actual_dt_s;
    entry.max_drive_temp_c = max_drive_temp_c;
    entry.max_drive_current_a = max_drive_current_a;
    entry.lift_pos_deg = lift_pos_deg;
    entry.lift_target_deg = lift_target_deg;
    entry.lift_voltage = lift_voltage;
    TelemetryLog(entry);
}
