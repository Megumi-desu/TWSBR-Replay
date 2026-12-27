/*
 * TWSBR-Replay - U10 stages 2 and 3 (proposal 3.7)
 *
 * For every file in replay_data.h: read <name>.BIN from the card, run the shift and delta
 * predictors in single precision over the PRBS window, write <name>.RPL with both outputs,
 * and count the processor cycles of each step. A summary goes to REPLAY.TXT.
 * The motor pins are held LOW; no motor, encoder or IMU driver is started.
 *
 * .RPL layout (little-endian): "RPL1", uint32 n, uint32 k0, float ts, then n rows of
 * { uint32 k; float y_shift[3]; float y_delta[3]; }.
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "esp_cpu.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "replay_data.h"
#include "sdkconfig.h"
#include "twsbr_config.h"
#include "twsbr_logger.h"
#include "twsbr_safe_io.h"

#define BLOCK_RECORDS   64

typedef struct {
    uint32_t k;
    float y_shift[3];
    float y_delta[3];
} out_row_t;

_Static_assert(sizeof(out_row_t) == 28, "output row must be 28 bytes");

typedef struct {
    uint64_t sum;
    uint32_t max;
} cycles_t;

static char s_header[TWSBR_HEADER_BYTES + 1U];
static twsbr_record_t s_in[BLOCK_RECORDS];
static out_row_t s_out[BLOCK_RECORDS];
static pred_coeff_t s_coeff;            /* copy in RAM, so timing does not include flash reads */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static void add_cycles(cycles_t *c, uint32_t n)
{
    c->sum += n;
    if (n > c->max) {
        c->max = n;
    }
}

/* Cycles of an empty measurement, reported next to the results (not subtracted) */
static uint32_t timing_overhead(void)
{
    uint32_t best = UINT32_MAX;
    for (int i = 0; i < 1000; i++) {
        portENTER_CRITICAL(&s_mux);
        const uint32_t c0 = esp_cpu_get_cycle_count();
        const uint32_t c1 = esp_cpu_get_cycle_count();
        portEXIT_CRITICAL(&s_mux);
        if (c1 - c0 < best) {
            best = c1 - c0;
        }
    }
    return best;
}

static bool write_all(int fd, const void *data, size_t len)
{
    const char *p = data;
    size_t done = 0;
    while (done < len) {
        const ssize_t w = write(fd, p + done, len - done);
        if (w <= 0) {
            return false;
        }
        done += (size_t)w;
    }
    return true;
}

static bool check_header(int fd, const replay_file_t *f)
{
    if (read(fd, s_header, TWSBR_HEADER_BYTES) != (ssize_t)TWSBR_HEADER_BYTES) {
        return false;
    }
    s_header[TWSBR_HEADER_BYTES] = '\0';
    const char *ts = strstr(s_header, "\nts_s: ");
    if (strncmp(s_header, "TWSBR " TWSBR_RECORD_FORMAT, 14) != 0 || ts == NULL) {
        return false;
    }
    return (uint32_t)(strtof(ts + 7, NULL) * 1000.0f + 0.5f) == f->ts_ms;
}

/* Runs both predictors over one recording. Returns NULL on success, else the reason. */
static const char *replay(int fin, int fout, const replay_file_t *f, cycles_t *cs, cycles_t *cd)
{
    const uint32_t n = f->k1 - f->k0;
    struct {
        char magic[4];
        uint32_t n;
        uint32_t k0;
        float ts;
    } head = { .magic = { 'R', 'P', 'L', '1' }, .n = n, .k0 = f->k0, .ts = s_coeff.ts };
    if (!write_all(fout, &head, sizeof(head))) {
        return "cannot write the output file";
    }

    float xs[4] = { 0 };
    float xd[4] = { 0 };
    uint32_t done = 0;
    uint32_t n_out = 0;
    while (done < n) {
        const ssize_t got = read(fin, s_in, sizeof(s_in));
        if (got <= 0) {
            return "file ends before the end of the window";
        }
        const size_t count = (size_t)got / sizeof(twsbr_record_t);
        for (size_t i = 0; i < count && done < n; i++) {
            const twsbr_record_t *r = &s_in[i];
            if (r->k < f->k0) {
                continue;
            }
            if (r->k != f->k0 + done) {
                return "gap in k";
            }
            const float u = 0.5f * (r->va_l + r->va_r) - f->u0;
            const float y[3] = { r->x - f->y0[0], r->phi_hat - f->y0[1], r->omega - f->y0[2] };
            if (done == 0U) {
                xs[0] = y[0];
                xs[2] = y[1];
                xs[3] = y[2];
                memcpy(xd, xs, sizeof(xd));
            }
            out_row_t *o = &s_out[n_out++];
            o->k = r->k;
            o->y_shift[0] = xs[0];
            o->y_shift[1] = xs[2];
            o->y_shift[2] = xs[3];
            o->y_delta[0] = xd[0];
            o->y_delta[1] = xd[2];
            o->y_delta[2] = xd[3];

            portENTER_CRITICAL(&s_mux);
            const uint32_t c0 = esp_cpu_get_cycle_count();
            pred_step_shift(&s_coeff, xs, u, y);
            const uint32_t c1 = esp_cpu_get_cycle_count();
            portEXIT_CRITICAL(&s_mux);
            add_cycles(cs, c1 - c0);

            portENTER_CRITICAL(&s_mux);
            const uint32_t c2 = esp_cpu_get_cycle_count();
            pred_step_delta(&s_coeff, xd, u, y);
            const uint32_t c3 = esp_cpu_get_cycle_count();
            portEXIT_CRITICAL(&s_mux);
            add_cycles(cd, c3 - c2);

            done++;
            if (n_out == BLOCK_RECORDS) {
                if (!write_all(fout, s_out, sizeof(s_out))) {
                    return "cannot write the output file";
                }
                n_out = 0;
            }
        }
        vTaskDelay(1);      /* let the idle task run (task watchdog) */
    }
    if (n_out > 0U && !write_all(fout, s_out, n_out * sizeof(out_row_t))) {
        return "cannot write the output file";
    }
    return (fsync(fout) == 0) ? NULL : "cannot write the output file";
}

static bool run_file(const replay_file_t *f, FILE *txt)
{
    char in[80];
    char out[80];
    (void)snprintf(in, sizeof(in), SD_MOUNT_POINT "/%s.BIN", f->name);
    (void)snprintf(out, sizeof(out), SD_MOUNT_POINT "/%s.RPL", f->name);

    const char *why = NULL;
    cycles_t cs = { 0 };
    cycles_t cd = { 0 };
    s_coeff = (f->ts_ms == 5U) ? COEFF_T05 : COEFF_T10;

    const int fin = open(in, O_RDONLY);
    int fout = -1;
    if (fin < 0) {
        why = "input file not found";
    } else if (!check_header(fin, f)) {
        why = "header does not match (format or sampling period)";
    } else {
        fout = open(out, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        why = (fout < 0) ? "cannot create the output file" : replay(fin, fout, f, &cs, &cd);
    }
    if (fin >= 0) {
        (void)close(fin);
    }
    if (fout >= 0) {
        if (close(fout) != 0 && why == NULL) {
            why = "cannot close the output file";
        }
        if (why != NULL) {
            (void)unlink(out);      /* never leave a partial result */
        }
    }

    char line[200];
    if (why != NULL) {
        (void)snprintf(line, sizeof(line), "%s: FAILED, %s\n", f->name, why);
    } else {
        const uint32_t n = f->k1 - f->k0;
        (void)snprintf(line, sizeof(line),
                       "%s: ts_ms %" PRIu32 " n %" PRIu32 " | shift cycles mean %" PRIu32 " max %" PRIu32
                       " | delta cycles mean %" PRIu32 " max %" PRIu32 "\n",
                       f->name, f->ts_ms, n, (uint32_t)(cs.sum / n), cs.max, (uint32_t)(cd.sum / n), cd.max);
    }
    (void)fputs(line, stdout);
    if (txt != NULL) {
        (void)fputs(line, txt);
        (void)fflush(txt);
    }
    return why == NULL;
}

void app_main(void)
{
    safe_outputs_init();    /* first: motor pins LOW */
    printf("\nTWSBR-Replay: U10 stages 2 and 3, %u files. Motors are not driven.\n", (unsigned)REPLAY_FILE_COUNT);

    const esp_err_t err = logger_mount();
    if (err != ESP_OK) {
        printf("SD mount failed: %s. Check the card and reset.\n", esp_err_to_name(err));
        return;
    }

    FILE *txt = fopen(SD_MOUNT_POINT "/REPLAY.TXT", "w");
    if (txt == NULL) {
        printf("cannot create REPLAY.TXT\n");
    } else {
        (void)fprintf(txt, "cpu_mhz %d, -O2, timing overhead %" PRIu32 " cycles (not subtracted), built %s %s\n",
                      CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, timing_overhead(), __DATE__, __TIME__);
    }

    unsigned ok = 0;
    for (size_t i = 0; i < REPLAY_FILE_COUNT; i++) {
        ok += run_file(&REPLAY_FILES[i], txt) ? 1U : 0U;
    }
    if (txt != NULL) {
        (void)fclose(txt);
    }
    printf("DONE: %u of %u files. Copy the .RPL files and REPLAY.TXT from the card.\n",
           ok, (unsigned)REPLAY_FILE_COUNT);
}
