#include "store.h"
#include "hal.h"
#include "params.h"
#include <stddef.h>
#include <string.h>

// Sectors 0-1 hold settings, alternating. Sectors 2-5 hold the log, one
// record per page. The newest valid record has the highest seq.
#define PARAM_VERSION 1
#define MAGIC_PARAM 0x474e5031u
#define MAGIC_LOG 0x474e4c31u
#define LOG_FIRST (2 * FLASH_SECTOR / FLASH_PAGE)
#define PAGES (FLASH_SECTORS * FLASH_SECTOR / FLASH_PAGE)
#define PER_SECTOR (FLASH_SECTOR / FLASH_PAGE)

typedef struct {
    uint32_t magic, seq, version;
    float data[P_COUNT];
    uint32_t crc;
} rec_t; // the log uses data[0] = parked, data[1] = azimuth
_Static_assert(sizeof(rec_t) <= FLASH_PAGE, "record must fit one page");

static uint32_t crc32(const void *p, size_t n) {
    const uint8_t *b = p;
    uint32_t c = ~0u;
    while (n--) {
        c ^= *b++;
        for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xedb88320u & -(c & 1));
    }
    return ~c;
}

static bool get(int page, uint32_t magic, rec_t *r) {
    memcpy(r, hal_flash() + page * FLASH_PAGE, sizeof *r);
    return r->magic == magic && r->crc == crc32(r, offsetof(rec_t, crc));
}

static void put(int page, uint32_t magic, uint32_t seq, uint32_t version, const float *d, int n) {
    uint8_t buf[FLASH_PAGE];
    memset(buf, 0xff, sizeof buf);
    rec_t r = {.magic = magic, .seq = seq, .version = version};
    memcpy(r.data, d, n * sizeof *d);
    r.crc = crc32(&r, offsetof(rec_t, crc));
    memcpy(buf, &r, sizeof r);
    hal_flash_program(page * FLASH_PAGE, buf);
}

static int newest(int first, int last, int stride, uint32_t magic, rec_t *best) {
    int at = -1;
    rec_t r;
    for (int p = first; p < last; p += stride)
        if (get(p, magic, &r) && (at < 0 || r.seq > best->seq)) {
            *best = r;
            at = p;
        }
    return at;
}

bool store_load_params(void) {
    rec_t r;
    if (newest(0, LOG_FIRST, PER_SECTOR, MAGIC_PARAM, &r) < 0 || r.version != PARAM_VERSION)
        return false;
    for (int i = 0; i < P_COUNT; i++) param_set(i, r.data[i]);
    return true;
}

bool store_save_params(void) {
    rec_t r = {0};
    int at = newest(0, LOG_FIRST, PER_SECTOR, MAGIC_PARAM, &r);
    int page = at == 0 ? PER_SECTOR : 0;
    hal_flash_erase(page / PER_SECTOR);
    uint32_t seq = r.seq + 1;
    put(page, MAGIC_PARAM, seq, PARAM_VERSION, params, P_COUNT);
    return get(page, MAGIC_PARAM, &r) && r.seq == seq;
}

bool store_parked(float *az) {
    rec_t r = {0};
    if (newest(LOG_FIRST, PAGES, 1, MAGIC_LOG, &r) < 0 || r.data[0] != 1) return false;
    *az = r.data[1];
    return true;
}

static bool blank(int page) {
    const uint8_t *p = hal_flash() + page * FLASH_PAGE;
    for (int i = 0; i < FLASH_PAGE; i++)
        if (p[i] != 0xff) return false;
    return true;
}

void store_log(bool parked, float az) {
    rec_t r = {0};
    int at = newest(LOG_FIRST, PAGES, 1, MAGIC_LOG, &r);
    int page = at < 0 || at + 1 >= PAGES ? LOG_FIRST : at + 1;
    // A half-written page is skipped by moving to the next sector.
    if (page % PER_SECTOR && !blank(page)) page = page / PER_SECTOR * PER_SECTOR + PER_SECTOR;
    if (page >= PAGES) page = LOG_FIRST;
    if (page % PER_SECTOR == 0) hal_flash_erase(page / PER_SECTOR);
    put(page, MAGIC_LOG, r.seq + 1, 0, (float[]){parked, az}, 2);
}
