/* FunSDR - lock-free single-producer/single-consumer sample ring for the
 * polled LoRa receive path.
 *
 * Replaces the FreeRTOS task/queue machinery of LORA32 "INFO19"
 * main/common/modem_ring.c (GPL-3.0-or-later; FunSDR overall is
 * AGPL-3.0-or-later). Keep attribution.
 *
 * INFO19's modem_ring.c drove the ESP32-S3 dump-engine banks directly
 * (SRAM owner registers, sentinel probing, ADC bank rotation) and bridged
 * to the DSP through a FreeRTOS decode task plus an event queue. In FunSDR
 * the hardware capture half lives in the sdr_* layer and the glue is
 * polled, so the only piece the modem still needs is the sample hand-off:
 * a single-producer/single-consumer ring of planar int16 I/Q pairs with
 * monotonic head/tail counters and __atomic acquire/release ordering.
 *
 * Semantics:
 *  - storage is a static pool (no malloc; capacity is fixed at build time
 *    by LORA_RING_POOL_SAMPLES), so exactly one ring instance exists;
 *  - lora_ring_create() refuses a capacity of 0 or larger than the pool
 *    and rounds the request up to a power of two (mask indexing);
 *  - push() is all-or-nothing: it returns FUNSDR_EFULL without writing
 *    anything when the free space is smaller than n;
 *  - pop() copies min(want, available) pairs, *got receives the count,
 *    FUNSDR_EEMPTY is returned only when the ring holds nothing;
 *  - indices are monotonic uint32; head-tail arithmetic is wrap-safe
 *    because capacity <= 2^31.
 */
#include "lora_modem.h"
#include <string.h>

struct lora_ring {
    int16_t *buf;            /* planar storage: I at [0..cap), Q at [cap..2*cap) */
    uint32_t capacity;       /* I/Q pairs, power of two */
    uint32_t mask;
    volatile uint32_t head;  /* written by producer only */
    volatile uint32_t tail;  /* written by consumer only */
    bool in_use;
};

/* 2 * LORA_RING_POOL_SAMPLES int16 = 4 KiB at the default 1024 pairs. */
static int16_t lora_ring_pool[2u * LORA_RING_POOL_SAMPLES];
static struct lora_ring lora_ring_instance;

static void ring_copy_out(int16_t *dst, const int16_t *src, uint32_t n) { memcpy(dst, src, n * sizeof(int16_t)); }

lora_ring_t *lora_ring_create(uint32_t sample_capacity)
{
    struct lora_ring *r = &lora_ring_instance;
    if (r->in_use) return NULL;
    if (sample_capacity == 0u || sample_capacity > LORA_RING_POOL_SAMPLES) return NULL;
    uint32_t cap = 1u;
    while (cap < sample_capacity) cap <<= 1;
    r->buf = lora_ring_pool;
    r->capacity = cap;
    r->mask = cap - 1u;
    __atomic_store_n(&r->head, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&r->tail, 0u, __ATOMIC_RELAXED);
    r->in_use = true;
    return r;
}

void lora_ring_destroy(lora_ring_t *ring)
{
    struct lora_ring *r = ring;
    if (r != &lora_ring_instance) return;
    /* Reset the indices so a re-create() starts empty. The caller must
     * guarantee the producer/consumer are quiesced, as in INFO19. */
    __atomic_store_n(&r->head, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&r->tail, 0u, __ATOMIC_RELAXED);
    r->in_use = false;
}

int lora_ring_push(lora_ring_t *ring, const int16_t *i, const int16_t *q, uint32_t n)
{
    struct lora_ring *r = ring;
    if (!r || r != &lora_ring_instance || !i || !q) return FUNSDR_EINVAL;
    if (n == 0u) return FUNSDR_OK;
    uint32_t head = __atomic_load_n(&r->head, __ATOMIC_RELAXED);
    uint32_t tail = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    if (n > r->capacity - (head - tail)) return FUNSDR_EFULL;
    uint32_t at = head & r->mask;
    uint32_t first = r->capacity - at;
    if (first > n) first = n;
    ring_copy_out(r->buf + at, i, first);
    ring_copy_out(r->buf + r->capacity + at, q, first);
    if (n > first) {
        ring_copy_out(r->buf, i + first, n - first);
        ring_copy_out(r->buf + r->capacity, q + first, n - first);
    }
    __atomic_store_n(&r->head, head + n, __ATOMIC_RELEASE);
    return FUNSDR_OK;
}

uint32_t lora_ring_available(const lora_ring_t *ring)
{
    const struct lora_ring *r = ring;
    if (!r || r != &lora_ring_instance) return 0;
    uint32_t head = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    return head - tail;
}

int lora_ring_pop(lora_ring_t *ring, int16_t *i, int16_t *q, uint32_t want, uint32_t *got)
{
    struct lora_ring *r = ring;
    if (!r || r != &lora_ring_instance || !i || !q || !got) return FUNSDR_EINVAL;
    uint32_t head = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    uint32_t avail = head - tail;
    if (avail == 0u) {
        *got = 0u;
        return FUNSDR_EEMPTY;
    }
    uint32_t n = want < avail ? want : avail;
    uint32_t at = tail & r->mask;
    uint32_t first = r->capacity - at;
    if (first > n) first = n;
    ring_copy_out(i, r->buf + at, first);
    ring_copy_out(q, r->buf + r->capacity + at, first);
    if (n > first) {
        ring_copy_out(i + first, r->buf, n - first);
        ring_copy_out(q + first, r->buf + r->capacity, n - first);
    }
    __atomic_store_n(&r->tail, tail + n, __ATOMIC_RELEASE);
    *got = n;
    return FUNSDR_OK;
}
