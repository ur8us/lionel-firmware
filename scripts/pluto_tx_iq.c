// SPDX-License-Identifier: MIT
// Send an I/Q file with libiio 0.x and restore the radio on exit.
#include <errno.h>
#include <iio.h>
#include <signal.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>

static volatile sig_atomic_t stop;

static void interrupt_handler(int signal_number) {
    (void)signal_number;
    stop = 1;
}

static bool set(struct iio_channel *channel, const char *name, long long value) {
    int rc = iio_channel_attr_write_longlong(channel, name, value);
    if (rc < 0) fprintf(stderr, "%s=%lld: %s\n", name, value, strerror(-rc));
    return rc >= 0;
}

static int tx_pll_locked(struct iio_device *phy) {
    // AD936x TX_CP_OVERRANGE_VCO_LOCK, VCO_LOCK bit.
    uint32_t status;
    int rc = iio_device_reg_read(phy, 0x287, &status);
    return rc < 0 ? rc : (status & 0x02) != 0;
}

static bool load_block(struct iio_buffer *buffer, FILE *input, size_t samples, size_t before_wrap) {
    size_t bytes = samples * 4;
    char *destination = iio_buffer_start(buffer);
    size_t after_wrap = samples - before_wrap;
    if ((char *)iio_buffer_end(buffer) - destination < (ptrdiff_t)bytes
        || fread(destination, 4, before_wrap, input) != before_wrap
        || (after_wrap && (fseeko(input, 0, SEEK_SET)
            || fread(destination + before_wrap * 4, 4, after_wrap, input) != after_wrap))) {
        fprintf(stderr, "Could not read the I/Q block\n");
        return false;
    }
    return true;
}

static double monotonic_seconds(void) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return now.tv_sec + now.tv_nsec * 1e-9;
}

static bool stream_iq(FILE *input, struct iio_buffer *buffer, struct iio_device *tx,
                      struct iio_device *phy, bool monitor_lock, size_t samples,
                      long long rate, size_t block, bool repeat) {
    const uint32_t dac_status = 0x88, underflow = 1;
    bool monitor_dma = iio_device_reg_write(tx, dac_status, underflow) >= 0;
    if (!monitor_dma) fprintf(stderr, "Pluto TX underflow status unavailable\n");
    uint64_t sent = 0;
    size_t position = 0;
    unsigned blocks = 0;
    double start = 0;
    while (!stop && (repeat || position < samples)) {
        size_t remaining = samples - position;
        size_t before_wrap = remaining < block ? remaining : block;
        size_t count = repeat ? block : before_wrap;
        if (!load_block(buffer, input, count, before_wrap)) return false;
        ssize_t pushed = count == block ? iio_buffer_push(buffer) : iio_buffer_push_partial(buffer, count);
        if (pushed != (ssize_t)(count * 4)) {
            if (stop) return true;
            fprintf(stderr, "Pluto TX push: %zd\n", pushed);
            return false;
        }
        sent += count;
        position = count > remaining ? count - remaining : position + count;
        if (++blocks == 1) start = monotonic_seconds();
        if (blocks == 3 && monitor_dma) {
            // Ignore the idle indication from starting the uncued DMA.
            monitor_dma = iio_device_reg_write(tx, dac_status, underflow) >= 0;
        } else if (blocks > 3 && (blocks % 4 == 0 || (!repeat && samples - position <= block))) {
            uint32_t status;
            if (monitor_dma && (iio_device_reg_read(tx, dac_status, &status) < 0 || (status & underflow))) {
                fprintf(stderr, "Pluto TX underflow after %.3f s of I/Q\n", (double)sent / rate);
                return false;
            }
            if (monitor_lock && tx_pll_locked(phy) != 1) {
                fprintf(stderr, "Pluto TX PLL lost lock during streaming\n");
                return false;
            }
        }
    }
    // The last queued buffers may still be playing. Keep the LO enabled
    // until the transmit clock has had time to deliver the complete file.
    const struct timespec tick = {.tv_nsec = 10000000};
    const double end = start + (double)sent / rate + 0.05;
    while (!stop && monotonic_seconds() < end) nanosleep(&tick, NULL);
    if (repeat) {
        printf("Stopped after %.3f s of I/Q\n", (double)sent / rate);
    } else {
        printf("Sent %zu of %zu samples (%.3f s)\n", (size_t)sent, samples, (double)sent / rate);
    }
    return true;
}

int main(int argc, char **argv) {
    const bool stream = argc == 9 && strcmp(argv[8], "--stream") == 0;
    if (argc != 8 && !stream) {
        fprintf(stderr, "usage: %s URI TX-HZ RATE-HZ INPUT-S16LE-IQ GAIN-DB SECONDS BW-HZ [--stream]\n", argv[0]);
        return 2;
    }
    long long frequency = strtoll(argv[2], NULL, 10);
    long long rate = strtoll(argv[3], NULL, 10);
    if (frequency <= 0 || rate <= 0) return 2;
    FILE *input = fopen(argv[4], "rb");
    if (input == NULL) { perror(argv[4]); return 1; }
    double gain = strtod(argv[5], NULL);
    long seconds = strtol(argv[6], NULL, 10);
    long bw = strtol(argv[7], NULL, 10);
    if (bw < 200000 || bw > 40000000) { fclose(input); return 2; }
    if (!(gain >= -89.75 && gain <= 0.0) || seconds < 0 || seconds > 3600) { fclose(input); return 2; }
    const bool repeat = seconds == 0;
    if (fseeko(input, 0, SEEK_END)) { fclose(input); return 2; }
    off_t length = ftello(input);
    if (length <= 0 || length % 4 || (uint64_t)(length / 4) > SIZE_MAX
        || (!stream && length > 64 * 1024 * 1024) || fseeko(input, 0, SEEK_SET)) {
        fclose(input); return 2;
    }
    size_t samples = (size_t)(length / 4);
    struct iio_context *ctx = iio_create_context_from_uri(argv[1]);
    if (ctx == NULL) { perror("Pluto"); fclose(input); return 1; }
    iio_context_set_timeout(ctx, 8000);

    struct iio_device *phy = iio_context_find_device(ctx, "ad9361-phy");
    struct iio_device *tx = iio_context_find_device(ctx, "cf-ad9361-dds-core-lpc");
    struct iio_channel *lo = phy ? iio_device_find_channel(phy, "altvoltage1", true) : NULL;
    struct iio_channel *radio = phy ? iio_device_find_channel(phy, "voltage0", true) : NULL;
    struct iio_channel *i = tx ? iio_device_find_channel(tx, "voltage0", true) : NULL;
    struct iio_channel *q = tx ? iio_device_find_channel(tx, "voltage1", true) : NULL;
    struct iio_buffer *buffer = NULL;
    int result = 1;
    long long tx_was_off, old_frequency, old_rate, old_bandwidth;
    double old_gain;
    if (!lo || !radio || !i || !q) { fprintf(stderr, "Pluto transmit channels absent\n"); goto done; }
    if (iio_channel_attr_read_longlong(lo, "powerdown", &tx_was_off) < 0 || tx_was_off != 1) {
        fprintf(stderr, "Pluto TX must start powered down\n");
        goto done;
    }
    bool saved = iio_channel_attr_read_longlong(lo, "frequency", &old_frequency) >= 0
        && iio_channel_attr_read_longlong(radio, "sampling_frequency", &old_rate) >= 0
        && iio_channel_attr_read_longlong(radio, "rf_bandwidth", &old_bandwidth) >= 0
        && iio_channel_attr_read_double(radio, "hardwaregain", &old_gain) >= 0;
    if (!saved) { fprintf(stderr, "could not save Pluto configuration\n"); goto done; }
    struct sigaction handler = {0};
    handler.sa_handler = interrupt_handler;
    sigaction(SIGINT, &handler, NULL);
    sigaction(SIGTERM, &handler, NULL);
    if (stop) goto restore;
    if (!set(lo, "frequency", frequency) || !set(radio, "sampling_frequency", rate)
        || !set(radio, "rf_bandwidth", bw)
        || iio_channel_attr_write_double(radio, "hardwaregain", gain) < 0) goto restore;

    long long readback;
    if (iio_channel_attr_read_longlong(radio, "sampling_frequency", &readback) < 0) {
        fprintf(stderr, "Could not read the Pluto sample rate\n");
        goto restore;
    }
    if (llabs(readback - rate) > rate / 1000000) {
        fprintf(stderr, "Pluto selected %lld Hz for the requested %lld Hz rate\n", readback, rate);
        goto restore;
    }
    iio_channel_enable(i);
    iio_channel_enable(q);
    if (iio_device_get_sample_size(tx) != 4) {
        fprintf(stderr, "Pluto transmit stream is not two interleaved 16-bit channels\n");
        goto restore;
    }
    const size_t block = stream && samples > 262144 ? 262144 : samples;
    buffer = iio_device_create_buffer(tx, block, !stream);
    if (buffer == NULL) { perror("Pluto TX buffer"); goto restore; }
    if (!stream) {
        if (!load_block(buffer, input, samples, samples)) goto restore;
        ssize_t pushed = iio_buffer_push(buffer);
        if (pushed != length) { fprintf(stderr, "Pluto TX push: %zd\n", pushed); goto restore; }
    }
    if (stop || !set(lo, "powerdown", 0)) goto restore;
    int lock = tx_pll_locked(phy);
    bool monitor_lock = lock >= 0;
    if (monitor_lock) {
        const struct timespec settle = { .tv_nsec = 50000000 };
        unsigned locked = 0;
        for (unsigned sample = 0; !stop && sample < 10; ++sample) {
            if (lock < 0) { fprintf(stderr, "Pluto TX PLL status: %s\n", strerror(-lock)); goto restore; }
            locked = lock == 1 ? locked + 1 : 0;
            if (locked == 3) break;
            nanosleep(&settle, NULL);
            lock = tx_pll_locked(phy);
        }
        if (stop) goto restore;
        if (locked != 3) {
            fprintf(stderr, "Pluto TX PLL did not lock consistently at %lld Hz\n", frequency);
            goto restore;
        }
    } else {
        fprintf(stderr, "Pluto TX PLL status unavailable: %s\n", strerror(-lock));
    }
    printf("%s %zu samples at %lld Hz, LO %lld Hz, gain %.1f dB%s\n",
           stream ? (repeat ? "Looping" : "Streaming") : "Repeating", samples, readback, frequency, gain,
           repeat ? " until Ctrl-C" : "");
    fflush(stdout);
    if (stream) {
        result = stream_iq(input, buffer, tx, phy, monitor_lock, samples, readback, block, repeat) ? 0 : 1;
        goto restore;
    }
    const struct timespec interval = { .tv_nsec = 250000000 };
    const double end = monotonic_seconds() + seconds;
    while (!stop && (repeat || monotonic_seconds() < end)) {
        nanosleep(&interval, NULL);
        if (monitor_lock && !stop && tx_pll_locked(phy) != 1) {
            fprintf(stderr, "Pluto TX PLL lock could not be confirmed during playback at %lld Hz\n", frequency);
            goto restore;
        }
    }
    result = 0;

restore:
    if (!set(lo, "powerdown", 1)) result = 1;
    if (buffer != NULL) iio_buffer_destroy(buffer);
    if (!set(radio, "sampling_frequency", old_rate)) result = 1;
    if (!set(radio, "rf_bandwidth", old_bandwidth)) result = 1;
    if (!set(lo, "frequency", old_frequency)) result = 1;
    if (iio_channel_attr_write_double(radio, "hardwaregain", old_gain) < 0) {
        fprintf(stderr, "could not restore Pluto TX gain\n");
        result = 1;
    }
done:
    iio_context_destroy(ctx);
    fclose(input);
    return result;
}
