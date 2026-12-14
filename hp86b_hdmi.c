// HP-86B -> HDMI, Stufe 2 (NICHT auf Hardware getestet)
//
// Core 0: Aufnahme (PIO + DMA-Ring) und Umwandlung des Bildes in den RGB565-Bildspeicher.
// Core 1: HDMI/DVI-Ausgabe 640x480@60 über die Bibliothek pico_hdmi (HSTX).
//
// Ablauf:
//  - Die PIO-Zustandsmaschine läuft frei im MCLK-Takt (784 Takte pro Zeile) und liefert
//    pro Zeile 7 Statusworte + 21 Datenworte (siehe hp86b_capture.pio).
//  - Vier DMA-Kanäle schreiben reihum je ein Bild (261 Zeilen) in vier Puffer.
//  - Bei jedem HDMI-Vsync wird das jeweils neueste vollständige Bild (zusammen mit dem
//    Bild davor) in den Bildspeicher umgewandelt. Die Umwandlung beginnt vor dem Bildlauf
//    des Monitors und ist schneller als dieser, deshalb gibt es kein Tearing.
//  - Der Bildspeicher wird vom Video-Callback als Zeiger ausgeliefert (jede Zeile 2x).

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
// Konfiguration
// ============================================================================

// Aufnahme-Pins: vier aufeinanderfolgende GPIOs, Reihenfolge fest (siehe PIO-Datei)
#define PIN_QH     2    // Pixeldaten  (U26 Pin 13)
#define PIN_MCLK   3    // Pixeltakt   (U26 Pin 7)
#define PIN_HORIZ  4    // Horiz       (U40 Pin 1)
#define PIN_VERT   5    // Vert        (U39 Pin 2)

// Darstellung (RGB565): Weiss. Alternativen:
//   Gruen 0x07E0, Phosphorgruen 0x4FE9, Bernstein 0xFD40
#define FG_COLOR   0xFFFF
#define BG_COLOR   0x0000

// Aufnahmeformat (muss zum PIO-Programm passen)
#define LINES            261
#define STATUS_WORDS     7                           // Statuswort s bei Takt 16*(s+1)
#define DATA_WORDS       21                          // 672 Pixel pro Zeile
#define WORDS_PER_LINE   (STATUS_WORDS + DATA_WORDS) // 28
#define NBUF             4                           // Ring aus 4 Bildpuffern
#define VERT_PHASE       2                           // Statuswort, aus dem der Bildanfang bestimmt wird

// Lage des Bildes in der Aufnahme (gemessen mit Stufe 1c)
#define ACTIVE_COL0      29                          // erste Spalte des Bildes (Spalte 0 = Takt 112)
#define ACTIVE_ROW0      20                          // erste Zeile des Bildes, gezählt ab erstem Vert=1
#define ACTIVE_COLS      640
#define ACTIVE_ROWS      240

#define VERT_BIT         (1u << 3)
#define HORIZ_BIT        (1u << 2)

_Static_assert(ACTIVE_COL0 > 0 && ACTIVE_COL0 < 32, "ACTIVE_COL0 muss 1..31 sein");
_Static_assert(ACTIVE_COLS == 640, "Ausgabe ist fest 640 Pixel breit");
_Static_assert(ACTIVE_ROW0 + ACTIVE_ROWS <= LINES, "Bild passt nicht in ein Bild der Aufnahme");

// Ausgabe: 640x480, jede Aufnahmezeile wird zweimal ausgegeben
#define FRAME_WIDTH      640
#define FRAME_HEIGHT     480

// ============================================================================
// Speicher
// ============================================================================

static uint16_t fb[ACTIVE_ROWS][ACTIVE_COLS] __attribute__((aligned(4)));  // 307200 Bytes
static uint32_t raw[NBUF][LINES * WORDS_PER_LINE];                         // 4 x 29232 Bytes
static uint32_t lut[256][4];                                               // Byte -> 8 Pixel RGB565

// ============================================================================
// HDMI-Seite (Core 1)
// ============================================================================

// Wird von der Bibliothek in der Austastlücke aufgerufen: nur ein Zeiger, keine Kopie.
static const uint32_t *__not_in_flash_func(line_cb)(uint32_t v_scanline, uint32_t active_line)
{
    (void)v_scanline;
    return (const uint32_t *)fb[active_line >> 1];
}

// DVI Sock von Adafruit (GP12..GP19), siehe learn.adafruit.com/adafruit-dvi-sock-for-pico
static const pico_hdmi_hstx_pinout_t dvi_sock_pinout = {
    .clock = { .positive_gpio = 14, .negative_gpio = 15 },
    .data = {
        { .positive_gpio = 12, .negative_gpio = 13 },   // TMDS D0
        { .positive_gpio = 18, .negative_gpio = 19 },   // TMDS D1
        { .positive_gpio = 16, .negative_gpio = 17 },   // TMDS D2
    },
};

// ============================================================================
// Aufnahme
// ============================================================================

static PIO  cap_pio = pio0;
static uint cap_sm;
static uint cap_offset;
static int  dma_ch[NBUF];

static int      next_expect;      // Kanal, dessen Fertigstellung als nächste erwartet wird
static uint32_t frames_done;      // fertige Bilder seit capture_start()
static int      ready_cur = -1;   // zuletzt fertiger Puffer
static uint32_t ready_serial;     // zählt fertige Bilder (wird nie zurückgesetzt)
static uint32_t resync_count;

static void capture_arm(int k)
{
    dma_channel_set_write_addr(dma_ch[k], raw[k], false);
    dma_channel_set_trans_count(dma_ch[k], LINES * WORDS_PER_LINE, false);
}

// Startet die Aufnahme neu (und synchronisiert sich dabei wieder auf Horiz).
static void capture_start(void)
{
    pio_sm_set_enabled(cap_pio, cap_sm, false);

    uint32_t mask = 0;
    for (int k = 0; k < NBUF; k++) mask |= 1u << dma_ch[k];
    dma_hw->abort = mask;
    while (dma_hw->abort & mask) tight_loop_contents();

    pio_sm_clear_fifos(cap_pio, cap_sm);
    pio_sm_restart(cap_pio, cap_sm);
    pio_sm_exec(cap_pio, cap_sm, pio_encode_jmp(cap_offset));   // zurück zum Programmanfang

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
    pio_sm_set_consecutive_pindirs(cap_pio, cap_sm, PIN_QH, 4, false);   // alle vier Eingang

    pio_sm_config c = hp86b_capture_program_get_default_config(cap_offset);
    sm_config_set_in_pins(&c, PIN_QH);
    sm_config_set_in_shift(&c, false, true, 32);        // nach links, Autopush bei 32 Bit
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, 1.0f);
    pio_sm_init(cap_pio, cap_sm, cap_offset, &c);

    // Wichtig: erst nach video_output_init() aufrufen, die Bibliothek belegt DMA-Kanal 0 und 1.
    for (int k = 0; k < NBUF; k++) dma_ch[k] = dma_claim_unused_channel(true);

    capture_start();
}

static inline bool channel_finished(int k)
{
    return (dma_channel_hw_addr(dma_ch[k])->transfer_count & 0x0FFFFFFFu) == 0;
}

// Prüft, welche Puffer fertig sind, und gibt ihre Kanäle für den nächsten Durchlauf frei.
static void capture_poll(void)
{
    while (channel_finished(next_expect)) {
        int k = next_expect;
        capture_arm(k);                    // der Ring kommt erst in 3 Bildzeiten wieder hierher
        ready_cur = k;
        ready_serial++;
        frames_done++;
        next_expect = (k + 1) % NBUF;
    }
}

// ============================================================================
// Umwandlung 1 Bit -> RGB565 und Ausrichtung
// ============================================================================

static void build_lut(void)
{
    for (int b = 0; b < 256; b++) {
        uint16_t px[8];
        for (int p = 0; p < 8; p++) px[p] = ((b >> (7 - p)) & 1) ? FG_COLOR : BG_COLOR;
        for (int j = 0; j < 4; j++) lut[b][j] = (uint32_t)px[2 * j] | ((uint32_t)px[2 * j + 1] << 16);
    }
}

// Zeile i (0 .. 2*LINES-1) des zusammengesetzten Doppelbildes (prev, dann cur)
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
    int rise;          // Zeile des ersten Vert=1 im Doppelbild, -1 wenn nicht gefunden
    int horiz_bad;     // Zeilen, in denen Horiz in den Statusworten high war (muss 0 sein)
    int vert_high;     // Zeilen mit Vert=1 im Doppelbild (zur Kontrolle, erwartet ca. 24)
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

    // Erste steigende Vert-Flanke in Zeile 1 .. LINES suchen: dann liegt das ganze Bild
    // (261 Zeilen) sicher im Doppelbild.
    for (int i = 1; i <= LINES; i++) {
        bool v  = line_of(prev, cur, i)[VERT_PHASE] & VERT_BIT;
        bool vp = line_of(prev, cur, i - 1)[VERT_PHASE] & VERT_BIT;
        if (v && !vp) { fi.rise = i; break; }
    }
    if (fi.rise < 0) return fi;

    const int SH = ACTIVE_COL0;                       // 1..31
    for (int y = 0; y < ACTIVE_ROWS; y++) {
        const uint32_t *d = line_of(prev, cur, fi.rise + ACTIVE_ROW0 + y) + STATUS_WORDS;
        uint32_t *out = (uint32_t *)fb[y];            // 320 Worte = 640 Pixel
        for (int i = 0; i < ACTIVE_COLS / 32; i++) {  // 20 Worte zu 32 Pixeln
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

// Testbild bis zum ersten Bild der Aufnahme: Rahmen und senkrechte Streifen.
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
// Hauptprogramm (Core 0)
// ============================================================================

int main(void)
{
    // 126 MHz: Systemtakt, aus dem die Bibliothek den 25,2-MHz-Pixeltakt für 640x480@60 ableitet.
    set_sys_clock_khz(126000, true);
    stdio_init_all();

    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    build_lut();
    draw_test_pattern();

    // --- HDMI (reine DVI-Signale, kein Ton) ---
    hstx_di_queue_init();
    video_output_init(FRAME_WIDTH, FRAME_HEIGHT);
    if (!video_output_set_hstx_pinout(&dvi_sock_pinout)) {
        printf("FEHLER: HSTX-Pinout abgelehnt\n");
    }
    video_output_set_dvi_mode(true);
    video_output_set_scanline_pointer_callback(line_cb);
    multicore_launch_core1(video_output_core1_run);
    sleep_ms(100);

    // --- Aufnahme ---
    capture_init();

    printf("HP-86B HDMI gestartet\n");

    uint32_t last_vsync      = video_frame_count;
    uint32_t converted       = 0;     // ready_serial des zuletzt umgewandelten Bildes
    uint32_t conv_count      = 0;
    uint32_t err_horiz       = 0;
    uint32_t err_rise        = 0;
    uint32_t last_poll_us    = time_us_32();
    uint32_t last_stat_ms    = to_ms_since_boot(get_absolute_time());
    uint32_t last_stat_conv  = 0;
    uint32_t last_stat_ready = 0;
    frame_info_t last_fi     = { -1, 0, 0 };

    while (true) {
        // Wenn die Schleife zu lange blockiert war (z. B. USB-Ausgabe), kann der DMA-Ring
        // leergelaufen sein und die Zeilenzählung ist verloren: neu synchronisieren.
        uint32_t now_us = time_us_32();
        if (now_us - last_poll_us > 35000u) {
            resync_count++;
            capture_start();
            converted = ready_serial;
        }
        last_poll_us = now_us;

        capture_poll();

        // Neues HDMI-Bild: jetzt (vor dem Bildlauf) das neueste Aufnahmebild umwandeln.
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

        // Alle 2 s eine Statuszeile (nur wenn ein Terminal geöffnet ist, sonst verworfen)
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
            // last_poll_us wird absichtlich nicht zurückgesetzt: blockiert die Ausgabe länger
            // als 35 ms (Terminal offen, aber nicht gelesen), muss neu synchronisiert werden.
        }
    }
}
