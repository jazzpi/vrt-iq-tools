//
// Copyright 2025 by Thomas Telkamp
//
// SPDX-License-Identifier: MIT
//

#include <boost/format.hpp>
#include <boost/lexical_cast.hpp>
#include <boost/program_options.hpp>
#include <boost/filesystem.hpp>
#include <boost/algorithm/string.hpp>

#include <atomic>
#include <chrono>
#include <complex>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include <zmq.h>
#include <assert.h>

// VRT
#include <vrt/vrt_init.h>
#include <vrt/vrt_string.h>
#include <vrt/vrt_types.h>
#include <vrt/vrt_util.h>
#include <vrt/vrt_write.h>
#include <vrt/vrt_read.h>

#include <boost/thread/thread.hpp>

#include <inttypes.h>

#include "rtl-sdr.h"
#include "convenience.h"

// VRT tools functions
#include "vrt-tools.h"
#include "vrt-rx-clock.h"
#include "vrt-rx-queue.h"

#define DEFAULT_SAMPLE_RATE     1000000

// 32 transfers of 16 ms at 2.048 Msps: the dongle itself buffers next to
// nothing, so this is how long the callback can be held up without losing
// samples. librtlsdr ignores a length that is not a multiple of 512 bytes.
#define NUM_TRANSFERS           32
#define TRANSFER_LENGTH         (64 * 1024)

static rtlsdr_dev_t *dev = NULL;

unsigned long long num_total_samps = 0;

namespace po = boost::program_options;

struct rtl_rx_state {
    vrt_rx_queue queue;
    vrt_rx_clock clock;

    // Used by the callback thread only.
    std::vector<int16_t> converted;

    std::atomic<bool> finished{false};

    explicit rtl_rx_state(uint32_t rate) : clock(rate, 2*NUM_TRANSFERS)
    {
        queue.rate = rate;
    }
};

static bool stop_signal_called = false;
void sig_int_handler(int)
{
    stop_signal_called = true;
}

template <typename samp_type> inline float get_abs_val(samp_type t)
{
    return std::fabs(t);
}

inline float get_abs_val(std::complex<int16_t> t)
{
    return std::fabs(t.real());
}

inline float get_abs_val(std::complex<int8_t> t)
{
    return std::fabs(t.real());
}

void rx_callback(unsigned char* buf, uint32_t len, void* ctx)
{
    const vrt_rx_arrival arrival = vrt_rx_arrival_now();

    rtl_rx_state* rx = (rtl_rx_state*)ctx;

    rx->converted.resize(len);
    for (uint32_t i = 0; i < len; i++)
        rx->converted[i] = (int16_t)buf[i] - 127;

    vrt_rx_push_clocked(&rx->queue, &rx->clock, arrival, rx->converted.data(), len/2);
}

int main(int argc, char* argv[])
{
    // variables to be set by po
    std::string merge_address, dev_given;
    size_t total_num_samps = 0;
    uint16_t instance, port, merge_port;
    uint32_t stream_id;
    int hwm, gain;
    double rate, freq, total_time, setup_time, if_freq;
    bool context_changed;
    bool merge;

    // setup the program options
    po::options_description desc("Allowed options");
    // clang-format off
    desc.add_options()
        ("help", "help message")
        ("rate", po::value<double>(&rate)->default_value(1e6), "rate of incoming samples")
        ("freq", po::value<double>(&freq)->default_value(0.0), "RF center frequency in Hz")
        ("device", po::value<std::string>(&dev_given), "device name or index")
        ("if-freq", po::value<double>(&if_freq)->default_value(0.0), "IF center frequency in Hz")
        ("gain", po::value<int>(&gain)->default_value(0), "gain for the RF chain (default AGC)")
        ("setup", po::value<double>(&setup_time)->default_value(1.0), "seconds of setup time")
        ("progress", "periodically display short-term bandwidth")
        ("stats", "show average bandwidth on exit")
        ("int-second", "align start of reception to integer second")
        ("null", "run without streaming")
        ("continue", "don't abort on a bad packet")
        ("bias-tee", "Enable Bias Tee power")
        ("instance", po::value<uint16_t>(&instance)->default_value(0), "VRT ZMQ instance")
        ("port", po::value<uint16_t>(&port), "VRT ZMQ port")
        ("merge", po::value<bool>(&merge)->default_value(true), "Merge another VRT ZMQ stream (SUB connect)")
        ("merge-port", po::value<uint16_t>(&merge_port)->default_value(50011), "VRT ZMQ merge port")
        ("merge-address", po::value<std::string>(&merge_address)->default_value("localhost"), "VRT ZMQ merg address")

        ("hwm", po::value<int>(&hwm)->default_value(10000), "VRT ZMQ HWM")
    ;
    // clang-format on
    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);
    po::notify(vm);

    // print the help message
    if (vm.count("help")) {
        std::cout << boost::format("RTL-SDR RX samples to VRT. %s") % desc << std::endl;
        std::cout << std::endl
                  << "This application streams data from a single channel of an RTL-SDR "
                     "device to VRT.\n"
                  << std::endl;
        return ~0;
    }

    bool bw_summary             = vm.count("progress") > 0;
    bool stats                  = vm.count("stats") > 0;
    bool null                   = vm.count("null") > 0;
    bool continue_on_bad_packet = vm.count("continue") > 0;
    bool bias_tee               = vm.count("bias-tee") > 0;

    /* VRT init */
    struct vrt_packet p;
    vrt_init_packet(&p);
    vrt_init_data_packet(&p);

    p.fields.stream_id = 1;

    uint16_t main_port;

    if (vm.count("port") > 0) {
        main_port = port;
    } else {
        main_port = DEFAULT_MAIN_PORT + MAX_CHANNELS*instance;
    }

    // ZMQ
    void *zmq_server;
    void *zmq_control;

    void *context = zmq_ctx_new();
    void *responder = zmq_socket(context, ZMQ_PUB);
    int rc = zmq_setsockopt (responder, ZMQ_SNDHWM, &hwm, sizeof hwm);
    assert(rc == 0);

    std::string connect_string = "tcp://*:" + std::to_string(main_port);
    rc = zmq_bind(responder, connect_string.c_str());
    assert (rc == 0);
    zmq_server = responder;

    // Merge
    void *merge_zmq = zmq_socket(context, ZMQ_SUB);
    if (merge) {
        connect_string = "tcp://" + merge_address + ":" + std::to_string(merge_port);
        rc = zmq_connect(merge_zmq, connect_string.c_str());
        assert(rc == 0);
        zmq_setsockopt(merge_zmq, ZMQ_SUBSCRIBE, "", 0);
    }

    responder = zmq_socket(context, ZMQ_SUB);
    std::string control_string = "tcp://*:" + std::to_string(main_port+200);
    rc = zmq_bind(responder, control_string.c_str());
    assert (rc == 0);
    zmq_control = responder;
    zmq_setsockopt(zmq_control, ZMQ_SUBSCRIBE, "", 0);

    // create an rtlsdr device

    int r;
    int ppm_error = 0;
    int dev_index = 0;

    if (vm.count("device") > 0) {
        dev_index = verbose_device_search(dev_given.c_str());
    }

    if (dev_index < 0) {
        exit(1);
    }

    r = rtlsdr_open(&dev, (uint32_t)dev_index);
    if (r < 0) {
        fprintf(stderr, "Failed to open rtlsdr device #%d.\n", dev_index);
        exit(1);
    }

    /* Set the sample rate */
    verbose_set_sample_rate(dev, (uint32_t)rate);

    rate = (double)rtlsdr_get_sample_rate(dev);
    if (rate == 0) {
        rtlsdr_close(dev);
        exit(1);
    }

    /* Set the frequency */
    verbose_set_frequency(dev, (uint32_t)freq);

    freq =  (double)rtlsdr_get_center_freq(dev);

    if (0 == gain) {
         /* Enable automatic gain */
        verbose_auto_gain(dev);
    } else {
        /* Enable manual gain */
        gain = nearest_gain(dev, gain*10);
        verbose_gain_set(dev, gain);
        gain = gain/10;
    }

    verbose_ppm_set(dev, ppm_error);

    /* Bias Tee */
    rtlsdr_set_bias_tee(dev, bias_tee);

    /* Reset endpoint before we start reading from it (mandatory) */
    verbose_reset_buffer(dev);

    // Samples received during setup are discarded: the queue is enabled just
    // before the main loop.
    rtl_rx_state rx((uint32_t)rate);
    rx.queue.max_blocks = 128;

    std::thread rx_thread([&rx] {
        rtlsdr_read_async(dev, rx_callback, &rx, NUM_TRANSFERS, TRANSFER_LENGTH);
        rx.finished = true;
    });

    // Sleep setup time
    std::this_thread::sleep_for(std::chrono::milliseconds(int64_t(1000 * setup_time)));

    struct vrt_time_ps time_now = vrt_time_now();

    // seed random generator with the current time
    srand((unsigned)(time_now.frac_ps/1000000 + time_now.seconds));

    // Receive

    if (total_num_samps == 0) {
        std::signal(SIGINT, &sig_int_handler);
        std::cout << "Press Ctrl + C to stop streaming..." << std::endl;
    }

    size_t samps_per_buff = VRT_SAMPLES_PER_PACKET;

    unsigned long long num_requested_samples = total_num_samps;
    double time_requested = total_time;
    bool int_second = (bool)vm.count("int-second");

    uint32_t buffer[SIZE];

    bool first_frame = true;

    /* Warn if not standards compliant */
    if (vrt_is_platform_little_endian()) {
        printf("Warning: little endian support is work in progress.\n");
    }

    // time keeping
    auto start_time = std::chrono::steady_clock::now();
    auto stop_time =
        start_time + std::chrono::milliseconds(int64_t(1000 * time_requested));

    // Track time and samps between updating the BW summary
    auto last_update                     = start_time;
    auto last_context                    = start_time;
    unsigned long long last_update_samps = 0;


    // Run this loop until either time expired (if a duration was given), until
    // the requested number of samples were collected (if such a number was
    // given), or until Ctrl-C was pressed.

    uint32_t frame_count = 0;

    vrt_rx_packetizer packetizer(samps_per_buff);
    std::vector<int16_t>& bodydata = packetizer.body;

    struct vrt_time_ps time_first_sample = {0, 0};

    uint64_t dropped_reported = 0;
    auto last_drop_report = start_time;
    bool stream_failed = false;

    // flush merge queue
    if (merge)
        while ( zmq_recv(merge_zmq, buffer, 100000, ZMQ_NOBLOCK) > 0 ) { }

    rx.queue.int_second = int_second;
    rx.queue.enabled = true;

    while (not stop_signal_called) {

        const auto now = std::chrono::steady_clock::now();

        if (rx.finished) {
            fprintf(stderr, "Error: RTL-SDR stopped streaming.\n");
            stream_failed = true;
            break;
        }

        const auto on_packet = [&](uint64_t packet_first_sample, bool after_gap) {

            // Skip a packet count, so that consumers see a lost frame.
            if (after_gap)
                frame_count++;

            time_now = vrt_time_add_samples(time_first_sample, packet_first_sample, rate);

            if (first_frame) {
                std::cout << boost::format(
                                 "First frame: %u full secs, %.09f frac secs")
                                 % time_now.seconds
                                 % ((double)time_now.frac_ps/1e12)
                          << std::endl;
                first_frame = false;
            }

            num_total_samps += samps_per_buff;

            p.body = bodydata.data();
            p.header.packet_count = (uint8_t)frame_count%16;
            p.fields.integer_seconds_timestamp = time_now.seconds;
            p.fields.fractional_seconds_timestamp = time_now.frac_ps;

            zmq_msg_t msg;
            int rc = zmq_msg_init_size (&msg, SIZE*4);

            int32_t rv = vrt_write_packet(&p, zmq_msg_data(&msg), SIZE, true);

            frame_count++;

            // VRT
            zmq_msg_send(&msg, zmq_server, 0);
            zmq_msg_close(&msg);

            const auto time_since_last_context = now - last_context;
            if (time_since_last_context > std::chrono::milliseconds(200)) {

                last_context = now;

                // VITA 49.2
                /* Initialize to reasonable values */
                struct vrt_packet pc;
                vrt_init_packet(&pc);

                /* VRT Configure. Note that context packets cannot have a trailer word. */
                vrt_init_context_packet(&pc);

                pc.fields.integer_seconds_timestamp = time_now.seconds;
                pc.fields.fractional_seconds_timestamp = time_now.frac_ps;

                pc.fields.stream_id = p.fields.stream_id;

                pc.if_context.bandwidth                         = rate;
                pc.if_context.sample_rate                       = rate;
                pc.if_context.rf_reference_frequency            = freq+if_freq;
                pc.if_context.rf_reference_frequency_offset     = 0;
                pc.if_context.if_reference_frequency            = if_freq; // 0 for Zero-IF
                pc.if_context.gain.stage1                       = gain;
                pc.if_context.gain.stage2                       = 0;

                pc.if_context.state_and_event_indicators.reference_lock = false;

                pc.if_context.state_and_event_indicators.calibrated_time = false;

                pc.header.packet_count = vrt_next_context_count(pc.fields.stream_id);
                int32_t rv = vrt_write_packet(&pc, buffer, SIZE, true);
                if (rv < 0) {
                    fprintf(stderr, "Failed to write packet: %s\n", vrt_string_error(rv));
                }

                // ZMQ
                zmq_send (zmq_server, buffer, rv*4, 0);

            }

            // Control
            int len = zmq_recv(zmq_control, buffer, 100000, ZMQ_NOBLOCK);
            if (len > 0) {
                printf("-> Control context received\n");

                struct vrt_header h;
                struct vrt_fields f;

                int32_t offset = 0;
                int32_t size = ZMQ_BUFFER_SIZE;
                int32_t rv = vrt_read_header(buffer + offset, size - offset, &h, true);

                /* Parse header */
                if (rv < 0) {
                    fprintf(stderr, "Failed to parse header: %s\n", vrt_string_error(rv));
                    return;
                }
                offset += rv;

                if (h.packet_type == VRT_PT_IF_CONTEXT) {
                    // Context

                    /* Parse fields */
                    rv = vrt_read_fields(&h, buffer + offset, size - offset, &f, true);
                    if (rv < 0) {
                        fprintf(stderr, "Failed to parse fields section: %s\n", vrt_string_error(rv));
                        return;
                    }
                    offset += rv;

                    struct vrt_if_context c;
                    rv = vrt_read_if_context(buffer + offset, ZMQ_BUFFER_SIZE - offset, &c, true);
                    if (rv < 0) {
                        fprintf(stderr, "Failed to parse IF context section: %s\n", vrt_string_error(rv));
                        return;
                    }

                    if (c.has.rf_reference_frequency || c.has.if_band_offset) {
                        if (c.has.rf_reference_frequency)
                            freq = (double)round(c.rf_reference_frequency);

                        std::cout << boost::format("    Setting RX Freq: %f MHz...") % (freq / 1e6)
                                  << std::endl;

                        verbose_set_frequency(dev, (uint32_t)freq);

                        std::cout << boost::format("    Actual RX Freq: %f MHz...")
                                          % ((double)rtlsdr_get_center_freq(dev) / 1e6)
                                  << std::endl;
                    }
                    if (c.has.gain) {
                        double gain = c.gain.stage1;
                        std::cout << boost::format("    Setting RX Gain: %f dB...") % gain << std::endl;

                        if (0 == c.gain.stage1) {
                            /* Enable automatic gain */
                            verbose_auto_gain(dev);
                        } else {
                            /* Enable manual gain */
                            gain = nearest_gain(dev, c.gain.stage1*10);
                            verbose_gain_set(dev, gain);
                            gain = gain/10;
                        }
                        std::cout << boost::format("    Actual RX Gain: %f dB...")
                                          % gain
                                  << std::endl;
                    }

                    last_context = start_time - std::chrono::milliseconds(2*VRT_CONTEXT_INTERVAL); // Trigger context update (next)

                    context_changed = true;
                }
            }

            if (bw_summary) {
                last_update_samps += samps_per_buff;
                const auto time_since_last_update = now - last_update;
                if (time_since_last_update > std::chrono::seconds(1)) {
                    const double time_since_last_update_s =
                        std::chrono::duration<double>(time_since_last_update).count();
                    const double rate = double(last_update_samps) / time_since_last_update_s;
                    std::cout << "\t" << (rate / 1e6) << " Msps, ";

                    last_update_samps = 0;
                    last_update       = now;

                    float sum_i = 0;
                    uint32_t clip_i = 0;

                    double datatype_max = 128.;

                    for (int i=0; i<10000; i++ ) {
                        auto sample_i = get_abs_val(bodydata[2*i]);
                        sum_i += sample_i;
                        if (sample_i > datatype_max*0.99)
                            clip_i++;
                    }
                    sum_i = sum_i/10000;
                    std::cout << boost::format("%.0f") % (100.0*log2(sum_i)/log2(datatype_max)) << "% I (";
                    std::cout << boost::format("%.0f") % ceil(log2(sum_i)+1) << " of ";
                    std::cout << (int)ceil(log2(datatype_max)+1) << " bits), ";
                    std::cout << "" << boost::format("%.0f") % (100.0*clip_i/10000) << "% I clip.";
                    std::cout << std::endl;
                }
            }
        };

        vrt_rx_block block;
        if (vrt_rx_pop(&rx.queue, &block, &time_first_sample, std::chrono::milliseconds(1))) {
            packetizer.feed(block, on_packet);
            vrt_rx_recycle(&rx.queue, &block);
        }

        const uint64_t dropped_total = rx.queue.dropped_driver + rx.queue.dropped_queue + packetizer.dropped_partial;
        if (dropped_total != dropped_reported and now - last_drop_report > std::chrono::seconds(1)) {
            fprintf(stderr, "Warning: lost %llu samples (%llu in total).\n",
                (unsigned long long)(dropped_total - dropped_reported),
                (unsigned long long)dropped_total);
            dropped_reported = dropped_total;
            last_drop_report = now;
        }

        // Merge
        if (merge) {
            int mergelen;
            while ( (mergelen = zmq_recv(merge_zmq, buffer, 100000, ZMQ_NOBLOCK)) > 0  ) {
                // zmq_send (zmq_server, buffer, mergelen, 0);
                zmq_msg_t msg;
                zmq_msg_init_size (&msg, mergelen);
                memcpy (zmq_msg_data(&msg), buffer, mergelen);
                zmq_msg_send(&msg, zmq_server, 0);
                zmq_msg_close(&msg);
            }
        }
    }

    const auto actual_stop_time = std::chrono::steady_clock::now();

    if (stats) {
        std::cout << std::endl;
        const double actual_duration_seconds =
            std::chrono::duration<float>(actual_stop_time - start_time).count();

        std::cout << boost::format("Received %d samples in %f seconds.") % num_total_samps
                         % actual_duration_seconds
                  << std::endl;
        const double rate = (double)num_total_samps / actual_duration_seconds;
        std::cout << (rate / 1e6) << " Msps." << std::endl;

        const uint64_t dropped_driver = rx.queue.dropped_driver;
        const uint64_t dropped_queue  = rx.queue.dropped_queue;
        std::cout << boost::format("Lost %d samples (%d in the device or driver, %d in the queue, %d in cut packets).")
                         % (dropped_driver + dropped_queue + packetizer.dropped_partial)
                         % dropped_driver % dropped_queue % packetizer.dropped_partial
                  << std::endl;
    }

    /* clean up */
    // Cancelling has no effect until rtlsdr_read_async() is up and running.
    while (not rx.finished) {
        rtlsdr_cancel_async(dev);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    rx_thread.join();

    rtlsdr_set_bias_tee(dev, false);
    rtlsdr_close(dev);

    // finished
    std::cout << std::endl << "Done!" << std::endl << std::endl;

    return stream_failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
