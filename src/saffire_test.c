/*
 * Standalone diagnostic & audio streaming tester for Focusrite Saffire 6 USB 1.1.
 * Allows verifying hardware communication BEFORE installing the Core Audio HAL plugin.
 */

#include "saffire_usb.h"

#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t g_keep_running = 1;

static void handle_sigint(int sig) {
    (void)sig;
    g_keep_running = 0;
}

static void print_usage(const char *prog) {
    printf("Uso: %s <comando> [frecuencia] [segundos]\n", prog);
    printf("  probe                           Inspecciona descriptores USB, pipes y SET_CUR\n");
    printf("  tone [48000|44100] [segundos]   Envía tono 440 Hz (salidas 1-4) y mide entradas 1-2\n");
    printf("  loopback [48000|44100] [seg]    Envía las entradas 1-2 directo a las salidas 1-4\n");
}

static void print_meter(const char *label, float peak) {
    int bars = (int)(peak * 20.0f);
    if (bars > 20) bars = 20;
    printf("%s [", label);
    for (int i = 0; i < 20; i++) {
        putchar(i < bars ? '#' : '.');
    }
    printf("] %.2f  ", peak);
}

static int run_tone(uint32_t sample_rate, uint32_t duration_sec) {
    int err = 0;
    SaffireUSBDevice *dev = saffire_usb_open(&err);
    if (!dev) {
        fprintf(stderr, "Error abriendo Saffire 6 USB: 0x%08x\n", err);
        return 1;
    }

    err = saffire_usb_start(dev, sample_rate);
    if (err != 0) {
        fprintf(stderr, "Error iniciando streaming a %u Hz: 0x%08x\n", sample_rate, err);
        saffire_usb_close(dev);
        return 1;
    }

    printf("Reproduciendo tono 440 Hz a %u Hz (salidas 1-4)%s\n", sample_rate,
           duration_sec ? "..." : ". Presiona Ctrl+C para detener.");
    printf("Nota: verifica que la perilla 'Mixer' esté hacia Playback y sube volumen gradualmente.\n");

    const uint32_t chunk_frames = 256;
    float out_buf[256 * SAFFIRE6_OUT_CHANNELS];
    float in_buf[256 * SAFFIRE6_IN_CHANNELS];
    double phase = 0.0;
    const double phase_inc = (2.0 * M_PI * 440.0) / (double)sample_rate;
    uint64_t total_frames_target = duration_sec ? ((uint64_t)sample_rate * duration_sec) : 0;
    uint64_t total_frames_sent = 0;
    int ticks = 0;

    while (g_keep_running && (total_frames_target == 0 || total_frames_sent < total_frames_target)) {
        for (uint32_t i = 0; i < chunk_frames; i++) {
            float s = (float)(0.20 * sin(phase)); /* -14 dBFS gentle test tone */
            phase += phase_inc;
            if (phase >= 2.0 * M_PI) phase -= 2.0 * M_PI;
            out_buf[i * 4 + 0] = s;
            out_buf[i * 4 + 1] = s;
            out_buf[i * 4 + 2] = s;
            out_buf[i * 4 + 3] = s;
        }

        uint32_t pushed = 0;
        while (pushed < chunk_frames && g_keep_running) {
            uint32_t w = saffire_usb_write_output(dev, out_buf + pushed * 4, chunk_frames - pushed);
            pushed += w;
            /* Drain input buffer so we don't overrun */
            saffire_usb_read_input(dev, in_buf, chunk_frames);
            if (w == 0) {
                usleep(2000);
            }
        }
        total_frames_sent += pushed;

        if (++ticks % 50 == 0) {
            SaffireUSBStats st;
            saffire_usb_get_stats(dev, &st);
            saffire_usb_reset_peaks(dev);
            printf("\rTX=%llu (err=%llu und=%llu) RX=%llu (err=%llu) | ",
                   (unsigned long long)st.out_packets_sent,
                   (unsigned long long)st.out_usb_errors,
                   (unsigned long long)st.out_underruns,
                   (unsigned long long)st.in_packets_received,
                   (unsigned long long)st.in_usb_errors);
            print_meter("IN1", st.in_peak[0]);
            print_meter("IN2", st.in_peak[1]);
            fflush(stdout);
        }
    }

    SaffireUSBStats final_st;
    saffire_usb_get_stats(dev, &final_st);
    printf("\nResumen final: TX=%llu (err=%llu und=%llu) RX=%llu (err=%llu ovr=%llu)\n",
           (unsigned long long)final_st.out_packets_sent,
           (unsigned long long)final_st.out_usb_errors,
           (unsigned long long)final_st.out_underruns,
           (unsigned long long)final_st.in_packets_received,
           (unsigned long long)final_st.in_usb_errors,
           (unsigned long long)final_st.in_overruns);
    saffire_usb_close(dev);
    return 0;
}

static int run_loopback(uint32_t sample_rate) {
    int err = 0;
    SaffireUSBDevice *dev = saffire_usb_open(&err);
    if (!dev) {
        fprintf(stderr, "Error abriendo Saffire 6 USB: 0x%08x\n", err);
        return 1;
    }

    err = saffire_usb_start(dev, sample_rate);
    if (err != 0) {
        fprintf(stderr, "Error iniciando streaming a %u Hz: 0x%08x\n", sample_rate, err);
        saffire_usb_close(dev);
        return 1;
    }

    printf("Loopback activo (%u Hz): Entradas 1-2 -> Salidas 1-4. Presiona Ctrl+C para detener.\n", sample_rate);

    float in_buf[256 * SAFFIRE6_IN_CHANNELS];
    float out_buf[256 * SAFFIRE6_OUT_CHANNELS];
    int ticks = 0;

    while (g_keep_running) {
        uint32_t got = saffire_usb_read_input(dev, in_buf, 256);
        if (got > 0) {
            for (uint32_t i = 0; i < got; i++) {
                float l = in_buf[i * 2 + 0];
                float r = in_buf[i * 2 + 1];
                out_buf[i * 4 + 0] = l;
                out_buf[i * 4 + 1] = r;
                out_buf[i * 4 + 2] = l;
                out_buf[i * 4 + 3] = r;
            }
            saffire_usb_write_output(dev, out_buf, got);
        } else {
            usleep(1000);
        }

        if (++ticks % 200 == 0) {
            SaffireUSBStats st;
            saffire_usb_get_stats(dev, &st);
            saffire_usb_reset_peaks(dev);
            printf("\rTX=%llu RX=%llu (err=%llu/%llu) | ",
                   (unsigned long long)st.out_packets_sent,
                   (unsigned long long)st.in_packets_received,
                   (unsigned long long)st.out_usb_errors,
                   (unsigned long long)st.in_usb_errors);
            print_meter("IN1", st.in_peak[0]);
            print_meter("IN2", st.in_peak[1]);
            fflush(stdout);
        }
    }

    printf("\nDeteniendo...\n");
    saffire_usb_close(dev);
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);

    uint32_t sr = SAFFIRE6_SR_48000;
    if (argc >= 3) {
        sr = (uint32_t)atoi(argv[2]);
        if (sr != SAFFIRE6_SR_44100 && sr != SAFFIRE6_SR_48000) {
            fprintf(stderr, "Frecuencia no soportada: %u (usa 44100 o 48000)\n", sr);
            return 1;
        }
    }

    uint32_t duration_sec = 0;
    if (argc >= 4) {
        int d = atoi(argv[3]);
        if (d > 0) duration_sec = (uint32_t)d;
    }

    if (strcmp(argv[1], "probe") == 0) {
        return saffire_usb_probe() == 0 ? 0 : 1;
    } else if (strcmp(argv[1], "tone") == 0) {
        return run_tone(sr, duration_sec);
    } else if (strcmp(argv[1], "loopback") == 0) {
        return run_loopback(sr);
    }

    print_usage(argv[0]);
    return 1;
}
