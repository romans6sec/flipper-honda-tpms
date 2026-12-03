/* Honda TRW TPMS (315 MHz, 2-FSK, 50 us chips) receiver using the CC1101 in
 * packet (FIFO) mode instead of async mode. The CC1101 does bit timing at
 * 20 kBaud and syncs on part of the 23-bit Honda marker; we then run the
 * Manchester + CRC decoder from honda_trw_core.h on the chips. */
#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <storage/storage.h>
#include <datetime/datetime.h>
#include "honda_trw_core.h"

#define FREQ 315000000
#define SYNC_HI 0xAE /* marker bits 4..19 = 1010 1110 0011 0101 */
#define SYNC_LO 0x35
#define PKT_LEN 17   /* 3 marker bits + 128 Manchester chips = 131 chips -> 17 bytes */

static const uint8_t regs[] = {
    0x02, 0x06, // IOCFG0: sync word / end of packet
    0x03, 0x47, // FIFOTHR
    0x04, SYNC_HI, 0x05, SYNC_LO,
    0x06, PKT_LEN, // PKTLEN
    0x07, 0x00, // PKTCTRL1: no PQT, no status append, no address
    0x08, 0x00, // PKTCTRL0: normal FIFO, CRC off, fixed length
    0x0B, 0x06, // FSCTRL1: IF 152 kHz
    0x10, 0x89, // MDMCFG4: RX BW 203 kHz, DRATE_E 9
    0x11, 0x93, // MDMCFG3: DRATE 20.0 kBaud (= 50 us chips)
    0x12, 0x01, // MDMCFG2: 2-FSK, DC filter on, no Manchester, sync 15/16
    0x13, 0x02, // MDMCFG1
    0x14, 0xF8, // MDMCFG0
    0x15, 0x40, // DEVIATN 25.4 kHz
    0x17, 0x30, // MCSM1: RXOFF -> IDLE after packet
    0x18, 0x18, // MCSM0: autocal idle->rx
    0x19, 0x16, // FOCCFG: offset comp off
    0x1A, 0x6C, // BSCFG
    0x1B, 0x07, 0x1C, 0x00, 0x1D, 0x91, // AGC (ProtoView TPMS)
    0x20, 0xFB, 0x21, 0x56, 0x22, 0x10,
    0x00, 0x00,
    0xC0, 0, 0, 0, 0, 0, 0, 0, // PA table
};

#define MAX_IDS 12
typedef struct {
    uint32_t id;
    float psi;
    int temp_c;
    uint32_t count, last_tick;
} Seen;

typedef struct {
    FuriMutex* mutex;
    uint32_t syncs, good, logged;
    Seen seen[MAX_IDS];
    uint8_t n_seen, scroll;
    bool log_err;
    float rssi;
} State;

#define LOG_PATH APP_DATA_PATH("log.csv")

static bool log_line(Storage* st, const HondaFrame* fr) {
    DateTime dt;
    furi_hal_rtc_get_datetime(&dt);
    File* f = storage_file_alloc(st);
    bool ok = storage_file_open(f, LOG_PATH, FSAM_WRITE, FSOM_OPEN_APPEND);
    if(ok) {
        char line[96];
        if(storage_file_size(f) == 0) {
            const char* hdr = "date,time,id,psi,temp_c,flags\n";
            storage_file_write(f, hdr, strlen(hdr));
        }
        int n = snprintf(
            line, sizeof line, "%04u-%02u-%02u,%02u:%02u:%02u,%08lX,%.1f,%d,%02X\n",
            dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second,
            (unsigned long)fr->id, (double)fr->psi, fr->temp_c, fr->flags);
        ok = storage_file_write(f, line, n) == (size_t)n;
    }
    storage_file_close(f);
    storage_file_free(f);
    return ok;
}

/* returns true if this is a new burst for this ID (not a repeat within 2 s) */
static bool remember(State* s, const HondaFrame* fr) {
    uint32_t now = furi_get_tick();
    for(int i = 0; i < s->n_seen; i++) {
        if(s->seen[i].id == fr->id) {
            bool fresh = (now - s->seen[i].last_tick) > 2000;
            s->seen[i].psi = fr->psi;
            s->seen[i].temp_c = fr->temp_c;
            s->seen[i].last_tick = now;
            if(fresh) s->seen[i].count++;
            return fresh;
        }
    }
    if(s->n_seen < MAX_IDS) {
        Seen* n = &s->seen[s->n_seen++];
        n->id = fr->id;
        n->psi = fr->psi;
        n->temp_c = fr->temp_c;
        n->count = 1;
        n->last_tick = now;
    }
    return true;
}

static void cc_wait(void) {
    uint32_t t = 0;
    while(furi_hal_gpio_read(furi_hal_spi_bus_handle_subghz.miso) && t++ < 100000) {
    }
}
static uint8_t cc_status(uint8_t reg) {
    uint8_t tx[2] = {(uint8_t)(reg | 0xC0), 0}, rx[2] = {0};
    furi_hal_spi_acquire(&furi_hal_spi_bus_handle_subghz);
    cc_wait();
    furi_hal_spi_bus_trx(&furi_hal_spi_bus_handle_subghz, tx, rx, 2, 100);
    furi_hal_spi_release(&furi_hal_spi_bus_handle_subghz);
    return rx[1];
}
static void cc_read_fifo(uint8_t* buf, uint8_t n) {
    uint8_t hdr = 0xFF; /* FIFO, read, burst */
    furi_hal_spi_acquire(&furi_hal_spi_bus_handle_subghz);
    cc_wait();
    furi_hal_spi_bus_tx(&furi_hal_spi_bus_handle_subghz, &hdr, 1, 100);
    furi_hal_spi_bus_rx(&furi_hal_spi_bus_handle_subghz, buf, n, 100);
    furi_hal_spi_release(&furi_hal_spi_bus_handle_subghz);
}
static uint8_t rx_bytes(void) { /* read twice per CC1101 errata */
    uint8_t a, b;
    do {
        a = cc_status(0x3B);
        b = cc_status(0x3B);
    } while(a != b);
    return b;
}
static void rx_restart(void) {
    furi_hal_subghz_idle();
    furi_hal_subghz_flush_rx();
    furi_hal_subghz_rx();
}

static bool decode(const uint8_t* p, HondaFrame* fr) {
    HondaCore c;
    honda_core_reset(&c);
    const uint32_t head = 0xDAE35u; /* marker bits 0..19 (first 4 + sync 16) */
    for(int i = 19; i >= 0; i--) honda_push(&c, (head >> i) & 1);
    for(int i = 0; i < PKT_LEN * 8; i++) honda_push(&c, (p[i >> 3] >> (7 - (i & 7))) & 1);
    return honda_try(&c, false, fr);
}

static void draw_cb(Canvas* canvas, void* ctx) {
    State* s = ctx;
    furi_mutex_acquire(s->mutex, FuriWaitForever);
    char line[64];
    uint32_t now = furi_get_tick();
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    snprintf(line, sizeof line, "Honda TPMS  %u IDs", s->n_seen);
    canvas_draw_str(canvas, 0, 9, line);
    canvas_set_font(canvas, FontSecondary);
    if(s->n_seen == 0) canvas_draw_str(canvas, 0, 30, "Listening 315.00 MHz...");
    for(int r = 0; r < 4; r++) {
        int i = s->scroll + r;
        if(i >= s->n_seen) break;
        Seen* e = &s->seen[i];
        uint32_t ago = (now - e->last_tick) / 1000;
        snprintf(line, sizeof line, "%08lX %4.1fpsi %3dC x%lu %lus",
            (unsigned long)e->id, (double)e->psi, e->temp_c, e->count, ago);
        canvas_draw_str(canvas, 0, 20 + r * 10, line);
    }
    snprintf(line, sizeof line, "%s %lu  sync %lu  rssi %.0f",
        s->log_err ? "LOG ERR" : "saved", s->logged, s->syncs, (double)s->rssi);
    canvas_draw_str(canvas, 0, 63, line);
    furi_mutex_release(s->mutex);
}
static void input_cb(InputEvent* e, void* ctx) {
    furi_message_queue_put((FuriMessageQueue*)ctx, e, 0);
}

int32_t honda_tpms_app(void* p) {
    UNUSED(p);
    State* s = malloc(sizeof(State));
    memset(s, 0, sizeof(State));
    s->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    FuriMessageQueue* q = furi_message_queue_alloc(8, sizeof(InputEvent));
    ViewPort* vp = view_port_alloc();
    view_port_draw_callback_set(vp, draw_cb, s);
    view_port_input_callback_set(vp, input_cb, q);
    Gui* gui = furi_record_open(RECORD_GUI);
    Storage* st = furi_record_open(RECORD_STORAGE);
    gui_add_view_port(gui, vp, GuiLayerFullscreen);

    furi_hal_subghz_reset();
    furi_hal_subghz_idle();
    furi_hal_subghz_load_custom_preset(regs);
    furi_hal_subghz_set_frequency_and_path(FREQ);
    rx_restart();

    InputEvent ev;
    uint32_t tick = 0;
    bool run = true;
    while(run) {
        if(furi_message_queue_get(q, &ev, 5) == FuriStatusOk) {
            if(ev.type == InputTypeShort && ev.key == InputKeyBack) run = false;
            if(ev.type == InputTypeShort || ev.type == InputTypeRepeat) {
                furi_mutex_acquire(s->mutex, FuriWaitForever);
                if(ev.key == InputKeyDown && s->scroll + 4 < s->n_seen) s->scroll++;
                if(ev.key == InputKeyUp && s->scroll > 0) s->scroll--;
                furi_mutex_release(s->mutex);
                view_port_update(vp);
            }
        }
        uint8_t nb = rx_bytes();
        if(nb & 0x80) { /* overflow */
            rx_restart();
        } else if((nb & 0x7F) >= PKT_LEN) {
            uint8_t buf[PKT_LEN];
            cc_read_fifo(buf, PKT_LEN);
            HondaFrame fr;
            bool ok = decode(buf, &fr);
            furi_mutex_acquire(s->mutex, FuriWaitForever);
            s->syncs++;
            bool fresh = false;
            if(ok) {
                s->good++;
                fresh = remember(s, &fr);
            }
            furi_mutex_release(s->mutex);
            if(fresh) {
                bool w = log_line(st, &fr);
                furi_mutex_acquire(s->mutex, FuriWaitForever);
                if(w) s->logged++; else s->log_err = true;
                furi_mutex_release(s->mutex);
                view_port_update(vp);
            }
            rx_restart();
        } else if(cc_status(0x35) == 0x01) { /* MARCSTATE IDLE: restart */
            rx_restart();
        }
        if(++tick % 40 == 0) {
            furi_mutex_acquire(s->mutex, FuriWaitForever);
            s->rssi = furi_hal_subghz_get_rssi();
            furi_mutex_release(s->mutex);
            view_port_update(vp);
        }
    }

    furi_hal_subghz_idle();
    furi_hal_subghz_sleep();
    gui_remove_view_port(gui, vp);
    view_port_free(vp);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_STORAGE);
    furi_message_queue_free(q);
    furi_mutex_free(s->mutex);
    free(s);
    return 0;
}
