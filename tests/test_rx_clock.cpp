//
// SPDX-License-Identifier: MIT
//

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <thread>
#include <vector>

#include "vrt-rx-clock.h"

namespace {

constexpr uint32_t RATE         = 2048000;
constexpr uint64_t BLOCK_SAMPS  = 32768;
constexpr size_t WINDOW_BLOCKS  = 64;
constexpr int64_t NS_PER_SECOND = 1000000000;
constexpr int64_t NS_PER_MS     = 1000000;
constexpr int64_t START_WALL    = 1700000000LL * NS_PER_SECOND + 250 * NS_PER_MS;

int64_t to_ns(const struct vrt_time_ps &t)
{
    return t.seconds * NS_PER_SECOND + (int64_t)(t.frac_ps / 1000);
}

/* A receiver with a sample clock that is off by `ppm`, feeding the queue. */
struct simulated_receiver {
    vrt_rx_queue queue;
    vrt_rx_clock clock{RATE, WINDOW_BLOCKS};
    double ppm                   = 0;
    double steady_ns             = 5e9;
    int64_t wall_offset          = START_WALL;
    std::vector<int16_t> samples = std::vector<int16_t>(2 * BLOCK_SAMPS);

    // Of the block that was queued last.
    uint64_t first_sample = 0;
    int64_t error_ns      = 0;

    simulated_receiver()
    {
        queue.rate    = RATE;
        queue.enabled = true;
    }

    double duration(double samps) const
    {
        return samps * 1e9 / (RATE * (1 + ppm * 1e-6));
    }

    void lose(uint64_t samps)
    {
        steady_ns += duration(samps);
    }

    /* Receive one block, whose callback runs `late_ns` after its last sample.
     * Returns whether it was queued. */
    bool receive(int64_t late_ns = 0)
    {
        const double taken = steady_ns;
        steady_ns += duration(BLOCK_SAMPS);
        const int64_t called = std::llround(steady_ns) + late_ns;
        vrt_rx_push_clocked(&queue, &clock, {called, called + wall_offset}, samples.data(), BLOCK_SAMPS);

        vrt_rx_block block;
        struct vrt_time_ps time_first_sample;
        if (not vrt_rx_pop(&queue, &block, &time_first_sample, std::chrono::milliseconds(0)))
            return false;
        first_sample = block.first_sample;
        error_ns =
            to_ns(vrt_time_add_samples(time_first_sample, first_sample, RATE)) - (std::llround(taken) + wall_offset);
        vrt_rx_recycle(&queue, &block);
        return true;
    }
};

}  // namespace

TEST_CASE("Blocks are timestamped with the time of their first sample", "[rx-clock]")
{
    simulated_receiver rx;

    for (uint64_t i = 0; i < 1000; i++) {
        REQUIRE(rx.receive());
        REQUIRE(rx.first_sample == i * BLOCK_SAMPS);
        REQUIRE(std::abs(rx.error_ns) < 1000);
    }
    REQUIRE(rx.queue.dropped_driver == 0);
}

TEST_CASE("A stall that loses nothing is not reported as lost samples", "[rx-clock]")
{
    // Wherever the stall falls relative to the clock's window.
    for (size_t before = 1; before <= WINDOW_BLOCKS; before++) {
        simulated_receiver rx;
        for (size_t i = 0; i < before; i++)
            rx.receive();

        // 480 ms, after which the blocks that piled up arrive all at once
        for (int i = 30; i > 0; i--)
            rx.receive(i * 16 * NS_PER_MS);
        for (size_t i = 0; i < 2 * WINDOW_BLOCKS; i++)
            rx.receive();

        REQUIRE(rx.queue.dropped_driver == 0);
        REQUIRE(std::abs(rx.error_ns) < 1000);
    }
}

TEST_CASE("Lost samples show up as a gap of the same length", "[rx-clock]")
{
    const uint64_t lost = 30000;

    for (size_t before = 1; before <= WINDOW_BLOCKS; before++) {
        simulated_receiver rx;
        for (size_t i = 0; i < before; i++)
            rx.receive();

        rx.lose(lost);
        for (size_t i = 0; i < 2 * WINDOW_BLOCKS; i++)
            rx.receive();

        REQUIRE(rx.queue.dropped_driver >= lost - 500);
        REQUIRE(rx.queue.dropped_driver <= lost);
        REQUIRE(rx.first_sample == (before + 2 * WINDOW_BLOCKS - 1) * BLOCK_SAMPS + rx.queue.dropped_driver);
        REQUIRE(std::abs(rx.error_ns) < 1000);
    }
}

TEST_CASE("Frequent small losses add up to gaps", "[rx-clock]")
{
    simulated_receiver rx;

    // 1%, far too little per block to stand out on its own
    const uint64_t lost_per_block = BLOCK_SAMPS / 100;
    const uint64_t blocks         = 60 * WINDOW_BLOCKS;
    for (uint64_t i = 0; i < blocks; i++) {
        rx.lose(lost_per_block);
        rx.receive();
        REQUIRE(std::abs(rx.error_ns) < 25 * NS_PER_MS);
    }

    REQUIRE(rx.queue.dropped_driver > 0.95 * blocks * lost_per_block);
    REQUIRE(rx.queue.dropped_driver <= blocks * lost_per_block);
}

TEST_CASE("Timestamps follow the wall clock when the sample clock is off", "[rx-clock]")
{
    for (const double ppm : {-100.0, -1.0, 1.0, 100.0}) {
        simulated_receiver rx;
        rx.ppm = ppm;

        // an hour
        for (int i = 0; i < 225000; i++)
            rx.receive((i % 7) * 100000);

        REQUIRE(rx.queue.dropped_driver == 0);
        REQUIRE(std::abs(rx.error_ns) < NS_PER_MS);
    }
}

TEST_CASE("A late first block does not leave the timestamps late", "[rx-clock]")
{
    simulated_receiver rx;

    rx.receive(50 * NS_PER_MS);
    rx.receive();

    REQUIRE(std::abs(rx.error_ns) < 1000);
}

TEST_CASE("Setting the wall clock moves the timestamps and is not a loss", "[rx-clock]")
{
    for (const int64_t step : {400 * 86400 * NS_PER_SECOND, -400 * 86400 * NS_PER_SECOND, 50 * NS_PER_MS}) {
        simulated_receiver rx;
        for (int i = 0; i < 100; i++)
            rx.receive();

        rx.wall_offset += step;
        for (int i = 0; i < 200; i++) {
            rx.receive();
            REQUIRE(std::abs(rx.error_ns) < 1000);
        }

        REQUIRE(rx.queue.dropped_driver == 0);
    }
}

TEST_CASE("Nothing is queued or counted before the queue is enabled", "[rx-clock]")
{
    simulated_receiver rx;
    rx.queue.enabled = false;

    for (size_t i = 0; i < 2 * WINDOW_BLOCKS; i++) {
        rx.lose(1000);
        REQUIRE_FALSE(rx.receive());
    }
    for (size_t i = 0; i < 2 * WINDOW_BLOCKS; i++)
        rx.receive();

    rx.queue.enabled = true;
    REQUIRE(rx.receive(20 * NS_PER_MS));
    REQUIRE(rx.first_sample == 0);
    REQUIRE(std::abs(rx.error_ns) < 1000);
    REQUIRE(rx.queue.dropped_driver == 0);
}

TEST_CASE("With int_second the stream starts on an integer second", "[rx-clock]")
{
    simulated_receiver rx;
    rx.queue.int_second = true;

    vrt_rx_block block;
    struct vrt_time_ps time_first_sample = {0, 0};
    bool queued                          = false;

    for (int i = 0; i < 70 and not queued; i++) {
        rx.steady_ns += rx.duration(BLOCK_SAMPS);
        const int64_t called = std::llround(rx.steady_ns);
        vrt_rx_push_clocked(&rx.queue, &rx.clock, {called, called + rx.wall_offset}, rx.samples.data(), BLOCK_SAMPS);
        queued = vrt_rx_pop(&rx.queue, &block, &time_first_sample, std::chrono::milliseconds(0));
    }

    REQUIRE(queued);
    REQUIRE(block.first_sample == 0);
    REQUIRE(time_first_sample.frac_ps == 0);
}

TEST_CASE("The arrival clocks advance together", "[rx-clock]")
{
    const vrt_rx_arrival a = vrt_rx_arrival_now();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const vrt_rx_arrival b = vrt_rx_arrival_now();

    REQUIRE(b.steady_ns - a.steady_ns >= 19 * NS_PER_MS);
    REQUIRE(std::abs((b.wall_ns - b.steady_ns) - (a.wall_ns - a.steady_ns)) < NS_PER_MS);
    REQUIRE(std::abs(b.wall_ns - to_ns(vrt_time_now())) < NS_PER_SECOND);
}
