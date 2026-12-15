/* Timestamps and loss detection for SDRs whose driver does not report lost
 * samples, on top of the queue in vrt-rx-queue.h.
 *
 * Both follow from when the blocks of samples arrive. A block can be late for
 * other reasons, but catches up unless samples are missing, so only the least
 * late block in a window of blocks counts. Being late by more than the sample
 * clock can drift means that samples were lost.
 *
 * A loss is noticed up to two windows after it happened. Until then timestamps
 * are early by its length.
 */

#ifndef _VRTRXCLOCK_H
#define _VRTRXCLOCK_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>

#include <time.h>

#include "vrt-rx-queue.h"
#include "vrt-tools.h"

#define VRT_NS_PER_SECOND 1000000000LL

struct vrt_rx_arrival {
    int64_t steady_ns;  // never set or slewed
    int64_t wall_ns;
};

inline int64_t vrt_clock_ns(clockid_t id)
{
    struct timespec ts{};
    clock_gettime(id, &ts);
    return (int64_t)ts.tv_sec * VRT_NS_PER_SECOND + ts.tv_nsec;
}

/* Read both clocks at the same moment. Call this first thing in the driver's
 * callback. */
inline vrt_rx_arrival vrt_rx_arrival_now()
{
#ifdef CLOCK_MONOTONIC_RAW
    // NTP may slew CLOCK_MONOTONIC by several percent, which looks like a loss.
    const clockid_t steady_clock = CLOCK_MONOTONIC_RAW;
#else
    const clockid_t steady_clock = CLOCK_MONOTONIC;
#endif

    vrt_rx_arrival best = {0, 0};
    int64_t best_span   = std::numeric_limits<int64_t>::max();

    // Being preempted between the two reads would pass for a step of the wall clock.
    for (int i = 0; i < 5 and best_span > 20000; i++) {
        const int64_t before = vrt_clock_ns(steady_clock);
        const int64_t wall   = vrt_clock_ns(CLOCK_REALTIME);
        const int64_t span   = vrt_clock_ns(steady_clock) - before;
        if (span < best_span) {
            best_span = span;
            best      = {before + span / 2, wall};
        }
    }
    return best;
}

/* Used by the callback thread only. */
struct vrt_rx_clock {
    // Sample clocks are within 100 ppm; the rest is for the steady clock.
    static constexpr int64_t max_drift_ppm = 200;
    static constexpr int64_t min_loss_ns   = 5000000;

    struct timing {
        int64_t late_ns;        // how late the block arrived
        int64_t shift_ns;       // change to the time of sample 0
        uint64_t lost_samples;  // ahead of this block
    };

    uint32_t rate;

    // All blocks that the driver can have pending must fit in a window, or a
    // stall that it absorbed passes for a loss.
    size_t window_blocks;

    bool started              = false;
    uint64_t samples          = 0;  // received and lost
    int64_t start_ns          = 0;  // steady time of sample 0
    int64_t wall_minus_steady = 0;

    size_t blocks         = 0;  // in this window
    uint64_t window_start = 0;
    int64_t min_late_ns   = std::numeric_limits<int64_t>::max();

    vrt_rx_clock(uint32_t rate, size_t window_blocks)
        : rate(rate)
        , window_blocks(window_blocks)
    {}

    int64_t duration_ns(uint64_t count) const
    {
        return (int64_t)((unsigned __int128)count * VRT_NS_PER_SECOND / rate);
    }

    timing update(const vrt_rx_arrival &arrival, uint64_t count)
    {
        const int64_t offset = arrival.wall_ns - arrival.steady_ns;

        samples += count;
        if (not started) {
            started           = true;
            start_ns          = arrival.steady_ns - duration_ns(samples);
            wall_minus_steady = offset;
        }

        timing t          = {arrival.steady_ns - start_ns - duration_ns(samples), offset - wall_minus_steady, 0};
        wall_minus_steady = offset;

        auto move_start = [&](int64_t ns) {
            start_ns += ns;
            t.late_ns -= ns;
            t.shift_ns += ns;
        };

        // A block cannot be early: the ones before it were later than assumed.
        if (t.late_ns < 0)
            move_start(t.late_ns);

        min_late_ns = std::min(min_late_ns, t.late_ns);
        if (++blocks < window_blocks)
            return t;

        if (min_late_ns >= min_loss_ns) {
            t.lost_samples = (uint64_t)((unsigned __int128)min_late_ns * rate / VRT_NS_PER_SECOND);
            samples += t.lost_samples;
            t.late_ns = arrival.steady_ns - start_ns - duration_ns(samples);
        } else {
            const int64_t max_drift_ns = duration_ns(samples - window_start) * max_drift_ppm / 1000000;
            move_start(std::min(min_late_ns, max_drift_ns));
        }

        blocks       = 0;
        window_start = samples;
        min_late_ns  = std::numeric_limits<int64_t>::max();
        return t;
    }
};

inline struct vrt_time_ps vrt_time_add_ns(struct vrt_time_ps t, int64_t ns)
{
    int64_t seconds = ns / VRT_NS_PER_SECOND;
    int64_t rest    = ns % VRT_NS_PER_SECOND;
    if (rest < 0) {
        seconds -= 1;
        rest += VRT_NS_PER_SECOND;
    }
    t.seconds += seconds;
    t.frac_ps += (uint64_t)rest * 1000;
    vrt_time_normalize(&t);
    return t;
}

/* Queue one block of samples, as vrt_rx_push() does. Call this for every block,
 * also while the queue is not enabled: the clock settles in the meantime. */
inline void vrt_rx_push_clocked(vrt_rx_queue *rx, vrt_rx_clock *clock, const vrt_rx_arrival &arrival,
                                const int16_t *samples, uint64_t count)
{
    const vrt_rx_clock::timing t = clock->update(arrival, count);

    if (rx->started and t.shift_ns != 0) {
        std::lock_guard<std::mutex> lock(rx->mutex);
        rx->time_first_sample = vrt_time_add_ns(rx->time_first_sample, t.shift_ns);
    }

    vrt_rx_push(rx, vrt_time_add_ns({0, 0}, arrival.wall_ns - t.late_ns), samples, count, t.lost_samples);
}

#endif
