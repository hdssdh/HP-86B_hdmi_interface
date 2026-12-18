// HP-86B -> HDMI
//
// Core 0: capture (PIO + DMA ring) and conversion of the picture into the RGB565 frame buffer.
// Core 1: HDMI/DVI output 640x480@60 via the pico_hdmi library (HSTX).
//
// Operation:
//  - The PIO state machine free-runs on the MCLK clock (784 clocks per line) and delivers
//    7 status words + 21 data words per line (see hp86b_capture.pio).
//  - Four DMA channels write one frame (261 lines) each, in turn, into four buffers.
//  - At every HDMI vsync the newest complete frame (together with the frame before it) is
//    converted into the frame buffer. The conversion starts before the monitor's scan-out
//    and is faster than it, so there is no tearing.
//  - The frame buffer is handed out by the video callback as a pointer (every line twice).

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"

#include "pico_hdmi/video_output.h"
#include "pico_hdmi/hstx_pins.h"
#include "pico_hdmi/hstx_data_island_queue.h"

#include "hp86b_capture.pio.h"

// ============================================================================
// Configuration
// ============================================================================

// Capture pins: four consecutive GPIOs, fixed order (see PIO file)
#define PIN_QH     2    // pixel data  (U26 pin 13)
#define PIN_MCLK   3    // pixel clock (U26 pin 7)
#define PIN_HORIZ  4    // Horiz       (U40 pin 1)
#define PIN_VERT   5    // Vert        (U39 pin 2)

// Display colour (RGB565). Alternatives:
//   green 0x07E0, phosphor green 0x4FE9, amber 0xFD40, white 0xFFFF
#define FG_COLOR   0x07E0
#define BG_COLOR   0x0000

// Capture format (must match the PIO program)
#define LINES            261
#define STATUS_WORDS     7                           // status word s at clock 16*(s+1)
#define DATA_WORDS       21                          // 672 pixels per line
#define WORDS_PER_LINE   (STATUS_WORDS + DATA_WORDS) // 28
#define NBUF             4                           // ring of 4 frame buffers
#define VERT_PHASE       2                           // status word used to find the start of the frame

// Position of the picture in the capture (measured with stage 1c)
#define ACTIVE_COL0      29                          // first column of the picture (column 0 = clock 112)
#define ACTIVE_ROW0      20                          // first line of the picture, counted from the first Vert=1
#define ACTIVE_COLS      640
#define ACTIVE_ROWS      240

#define VERT_BIT         (1u << 3)
#define HORIZ_BIT        (1u << 2)

_Static_assert(ACTIVE_COL0 > 0 && ACTIVE_COL0 < 32, "ACTIVE_COL0 muss 1..31 sein");
_Static_assert(ACTIVE_COLS == 640, "Ausgabe ist fest 640 Pixel breit");
_Static_assert(ACTIVE_ROW0 + ACTIVE_ROWS <= LINES, "Bild passt nicht in ein Bild der Aufnahme");

// Output: 640x480, every captured line is output twice
#define FRAME_WIDTH      640
#define FRAME_HEIGHT     480

// ============================================================================
// Memory
// ============================================================================

static uint16_t fb[ACTIVE_ROWS][ACTIVE_COLS] __attribute__((aligned(4)));  // 307200 bytes
static uint32_t raw[NBUF][LINES * WORDS_PER_LINE];                         // 4 x 29232 bytes
static uint32_t lut[256][4];                                               // byte -> 8 RGB565 pixels

// ============================================================================
// HDMI side (core 1)
// ============================================================================

// Called by the library during blanking: returns only a pointer, no copy.
static const uint32_t *__not_in_flash_func(line_cb)(uint32_t v_scanline, uint32_t active_line)
{
    (void)v_scanline;
    return (const uint32_t *)fb[active_line >> 1];
}

// Adafruit DVI Sock (GP12..GP19), see learn.adafruit.com/adafruit-dvi-sock-for-pico
static const pico_hdmi_hstx_pinout_t dvi_sock_pinout = {
    .clock = { .positive_gpio = 14, .negative_gpio = 15 },
    .data = {
        { .positive_gpio = 12, .negative_gpio = 13 },   // TMDS D0
        { .positive_gpio = 18, .negative_gpio = 19 },   // TMDS D1
        { .positive_gpio = 16, .negative_gpio = 17 },   // TMDS D2
    },
};

// ============================================================================
// Capture
// ============================================================================

static PIO  cap_pio = pio0;
static uint cap_sm;
static uint cap_offset;
static int  dma_ch[NBUF];

static int      next_expect;      // channel whose completion is expected next
static uint32_t frames_done;      // completed frames since capture_start()
static int      ready_cur = -1;   // most recently completed buffer
static uint32_t ready_serial;     // counts completed frames (never reset)
static uint32_t resync_count;

static void capture_arm(int k)
{
    dma_channel_set_write_addr(dma_ch[k], raw[k], false);
    dma_channel_set_trans_count(dma_ch[k], LINES * WORDS_PER_LINE, false);
}

// Restarts the capture (and thereby re-synchronises to Horiz).
static void capture_start(void)
{
    pio_sm_set_enabled(cap_pio, cap_sm, false);

    uint32_t mask = 0;
    for (int k = 0; k < NBUF; k++) mask |= 1u << dma_ch[k];
    dma_hw->abort = mask;
    while (dma_hw->abort & mask) tight_loop_contents();

    pio_sm_clear_fifos(cap_pio, cap_sm);
    pio_sm_restart(cap_pio, cap_sm);
    pio_sm_exec(cap_pio, cap_sm, pio_encode_jmp(cap_offset));   // back to the start of the program

    for (int k = 0; k < NBUF; k++) {
        dma_channel_config c = dma_channel_get_default_config(dma_ch[k]);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
        channel_config_set_read_increment(&c, false);
        channel_config_set_write_increment(&c, true);
        channel_config_set_dreq(&c, pio_get_dreq(cap_pio, cap_sm, false));
        channel_config_set_chain_to(&c, dma_ch[(k + 1) % NBUF]);
        dma_channel_configure(dma_ch[k], &c, raw[k], &cap_pio->rxf[cap_sm],
                              LINES * WORDS_PER_LINE, false);
    }

    next_expect = 0;
    frames_done = 0;
    ready_cur = -1;

    dma_channel_start(dma_ch[0]);
    pio_sm_set_enabled(cap_pio, cap_sm, true);
}

static void capture_init(void)
{
    cap_offset = pio_add_program(cap_pio, &hp86b_capture_program);
    cap_sm = pio_claim_unused_sm(cap_pio, true);

    for (int p = PIN_QH; p <= PIN_VERT; p++) pio_gpio_init(cap_pio, p);
    pio_sm_set_consecutive_pindirs(cap_pio, cap_sm, PIN_QH, 4, false);   // all four as inputs

    pio_sm_config c = hp86b_capture_program_get_default_config(cap_offset);
    sm_config_set_in_pins(&c, PIN_QH);
    sm_config_set_in_shift(&c, false, true, 32);        // shift left, autopush at 32 bits
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, 1.0f);
    pio_sm_init(cap_pio, cap_sm, cap_offset, &c);

    // Important: only call after video_output_init(); the library uses DMA channels 0 and 1.
    for (int k = 0; k < NBUF; k++) dma_ch[k] = dma_claim_unused_channel(true);

    capture_start();
}

static inline bool channel_finished(int k)
{
    return (dma_channel_hw_addr(dma_ch[k])->transfer_count & 0x0FFFFFFFu) == 0;
}

// Checks which buffers are complete and re-arms their channels for the next pass.
static void capture_poll(void)
{
    while (channel_finished(next_expect)) {
        int k = next_expect;
        capture_arm(k);                    // the ring only comes back here after 3 frame times
        ready_cur = k;
        ready_serial++;
        frames_done++;
        next_expect = (k + 1) % NBUF;
    }
}

// ============================================================================
// Conversion 1 bit -> RGB565 and alignment
// ============================================================================

static void build_lut(void)
{
    for (int b = 0; b < 256; b++) {
        uint16_t px[8];
        for (int p = 0; p < 8; p++) px[p] = ((b >> (7 - p)) & 1) ? FG_COLOR : BG_COLOR;
        for (int j = 0; j < 4; j++) lut[b][j] = (uint32_t)px[2 * j] | ((uint32_t)px[2 * j + 1] << 16);
    }
}

// Line i (0 .. 2*LINES-1) of the combined double frame (prev, then cur)
static inline const uint32_t *line_of(int prev, int cur, int i)
{
    return (i < LINES) ? &raw[prev][i * WORDS_PER_LINE]
                       : &raw[cur][(i - LINES) * WORDS_PER_LINE];
}

static inline void expand_byte(uint32_t *out, uint32_t b)
{
    const uint32_t *t = lut[b & 0xFF];
    out[0] = t[0]; out[1] = t[1]; out[2] = t[2]; out[3] = t[3];
}

typedef struct {
    int rise;          // line of the first Vert=1 in the double frame, -1 if not found
    int horiz_bad;     // lines in which Horiz was high in the status words (must be 0)
    int vert_high;     // lines with Vert=1 in the double frame (for checking, expected about 24)
} frame_info_t;

static frame_info_t convert_frame(int prev, int cur)
{
    frame_info_t fi = { -1, 0, 0 };

    for (int i = 0; i < 2 * LINES; i++) {
        const uint32_t *ln = line_of(prev, cur, i);
        for (int s = 0; s < STATUS_WORDS; s++)
            if (ln[s] & HORIZ_BIT) { fi.horiz_bad++; break; }
        if (ln[VERT_PHASE] & VERT_BIT) fi.vert_high++;
    }

    // Search the first rising Vert edge in lines 1 .. LINES: then the whole frame
    // (261 lines) is guaranteed to lie within the double frame.
    for (int i = 1; i <= LINES; i++) {
        bool v  = line_of(prev, cur, i)[VERT_PHASE] & VERT_BIT;
        bool vp = line_of(prev, cur, i - 1)[VERT_PHASE] & VERT_BIT;
        if (v && !vp) { fi.rise = i; break; }
    }
    if (fi.rise < 0) return fi;

    const int SH = ACTIVE_COL0;                       // 1..31
    for (int y = 0; y < ACTIVE_ROWS; y++) {
        const uint32_t *d = line_of(prev, cur, fi.rise + ACTIVE_ROW0 + y) + STATUS_WORDS;
        uint32_t *out = (uint32_t *)fb[y];            // 320 words = 640 pixels
        for (int i = 0; i < ACTIVE_COLS / 32; i++) {  // 20 words of 32 pixels
            uint32_t w = (d[i] << SH) | (d[i + 1] >> (32 - SH));
            expand_byte(out +  0, w >> 24);
            expand_byte(out +  4, w >> 16);
            expand_byte(out +  8, w >> 8);
            expand_byte(out + 12, w);
            out += 16;
        }
    }
    return fi;
}

// Test pattern until the first captured frame: border and vertical stripes.
static void draw_test_pattern(void)
{
    for (int y = 0; y < ACTIVE_ROWS; y++) {
        for (int x = 0; x < ACTIVE_COLS; x++) {
            bool on = (y < 2) || (y >= ACTIVE_ROWS - 2) || (x < 2) || (x >= ACTIVE_COLS - 2)
                      || (y > 100 && y < 140 && ((x / 16) & 1));
            fb[y][x] = on ? FG_COLOR : BG_COLOR;
        }
    }
}

// ============================================================================
// Main program (core 0)
// ============================================================================

int main(void)
{
    // 126 MHz: system clock from which the library derives the 25.2 MHz pixel clock for 640x480@60.
    set_sys_clock_khz(126000, true);
    stdio_init_all();

    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    build_lut();
    draw_test_pattern();

    // --- HDMI (plain DVI signals, no audio) ---
    hstx_di_queue_init();
    video_output_init(FRAME_WIDTH, FRAME_HEIGHT);
    if (!video_output_set_hstx_pinout(&dvi_sock_pinout)) {
        printf("FEHLER: HSTX-Pinout abgelehnt\n");
    }
    video_output_set_dvi_mode(true);
    video_output_set_scanline_pointer_callback(line_cb);
    multicore_launch_core1(video_output_core1_run);
    sleep_ms(100);

    // --- Capture ---
    capture_init();

    printf("HP-86B HDMI gestartet\n");

    uint32_t last_vsync      = video_frame_count;
    uint32_t converted       = 0;     // ready_serial of the most recently converted frame
    uint32_t conv_count      = 0;
    uint32_t err_horiz       = 0;
    uint32_t err_rise        = 0;
    uint32_t last_poll_us    = time_us_32();
    uint32_t last_stat_ms    = to_ms_since_boot(get_absolute_time());
    uint32_t last_stat_conv  = 0;
    uint32_t last_stat_ready = 0;
    frame_info_t last_fi     = { -1, 0, 0 };

    while (true) {
        // If the loop was blocked for too long (e.g. by USB output), the DMA ring may have
        // run dry and the line count is lost: re-synchronise.
        uint32_t now_us = time_us_32();
        if (now_us - last_poll_us > 35000u) {
            resync_count++;
            capture_start();
            converted = ready_serial;
        }
        last_poll_us = now_us;

        capture_poll();

        // New HDMI frame: convert the newest captured frame now (before the scan-out).
        uint32_t vf = video_frame_count;
        if (vf != last_vsync) {
            last_vsync = vf;
            if (frames_done >= 2 && ready_serial != converted) {
                converted = ready_serial;
                int cur  = ready_cur;
                int prev = (cur + NBUF - 1) % NBUF;
                last_fi = convert_frame(prev, cur);
                if (last_fi.horiz_bad > 0) {
                    err_horiz++;
                    resync_count++;
                    capture_start();
                    converted = ready_serial;
                } else if (last_fi.rise < 0) {
                    err_rise++;
                } else {
                    conv_count++;
                    if ((conv_count % 30) == 0) gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
                }
            }
        }

        // A status line every 2 s (only if a terminal is open, otherwise discarded)
        uint32_t ms = to_ms_since_boot(get_absolute_time());
        if (ms - last_stat_ms >= 2000) {
            float dt = (ms - last_stat_ms) / 1000.0f;
            printf("aufgenommen %.1f/s, angezeigt %.1f/s, Vert-Zeilen %d, Aufnahme-Bildanfang %d, "
                   "Horiz-Fehler %lu, Vert-Fehler %lu, Neusync %lu\n",
                   (ready_serial - last_stat_ready) / dt, (conv_count - last_stat_conv) / dt,
                   last_fi.vert_high, last_fi.rise,
                   (unsigned long)err_horiz, (unsigned long)err_rise, (unsigned long)resync_count);
            last_stat_ms = ms;
            last_stat_ready = ready_serial;
            last_stat_conv = conv_count;
            // last_poll_us is intentionally not reset: if the output blocks for longer
            // than 35 ms (terminal open but not read), a re-synchronisation is required.
        }
    }
}
