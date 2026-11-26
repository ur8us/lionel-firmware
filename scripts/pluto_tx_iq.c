// SPDX-License-Identifier: MIT
// Send a cyclic I/Q buffer with libiio 0.x and restore the radio on exit.
#include <errno.h>
#include <iio.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

int main(int argc, char **argv) {
    if (argc != 8) {
        fprintf(stderr, "usage: %s URI TX-HZ RATE-HZ INPUT-S16LE-IQ GAIN-DB SECONDS BW-HZ\n", argv[0]);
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
    if (!(gain >= -89.75 && gain <= 0.0) || seconds < 1 || seconds > 3600) { fclose(input); return 2; }
    if (fseek(input, 0, SEEK_END)) { fclose(input); return 2; }
    long length = ftell(input);
    if (length <= 0 || length % 4 || length > 64 * 1024 * 1024 || fseek(input, 0, SEEK_SET)) {
        fclose(input); return 2;
    }
    size_t samples = (size_t)length / 4;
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
    buffer = iio_device_create_buffer(tx, samples, true);
    if (buffer == NULL) { perror("Pluto cyclic TX buffer"); goto restore; }
    if ((char *)iio_buffer_end(buffer) - (char *)iio_buffer_start(buffer) != length
        || fread(iio_buffer_start(buffer), 4, samples, input) != samples) goto restore;
    ssize_t pushed = iio_buffer_push(buffer);
    if (pushed != length) { fprintf(stderr, "Pluto TX push: %zd\n", pushed); goto restore; }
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
    printf("Repeating %zu samples at %lld Hz, LO %lld Hz, gain %.1f dB\n",
           samples, readback, frequency, gain);
    fflush(stdout);
    const struct timespec interval = { .tv_nsec = 250000000 };
    for (long period = 0; !stop && period < seconds * 4; ++period) {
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
