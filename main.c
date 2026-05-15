#include <string.h>
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "gc9a01.h"
#include "qmi8658.h"


#define max(a,b)    (((a) > (b)) ? (a) : (b))
#define min(a,b)    (((a) < (b)) ? (a) : (b))

// ── Fixed-point arithmetic (Q16.16) ─────────────────────────────────────────
// Positions and velocities are int32_t with 16 fractional bits.
// 1 pixel = 65536 units.  Representable range: ±32767.9999 px.

typedef int32_t fixed;
#define FSCALE    16
#define FP(x)     ((fixed)((x) * 65536.0f))               // compile-time float → Q16.16
#define FMUL(a,b) ((fixed)(((int64_t)(a) * (b)) >> FSCALE)) // Q16.16 × Q16.16 → Q16.16
#define FTOF(x)   ((float)(x) * (1.0f / 65536.0f))        // Q16.16 → float
#define FTFIX(x)  ((fixed)((x) * 65536.0f))                // float (runtime) → Q16.16

// ── Simulation parameters ────────────────────────────────────────────────────

#define NUM_PARTICLES  100
#define MAX_STATIC     40    // upper bound; actual count filled at init
#define PARTICLE_R     4     // draw radius (px), kept as integer for draw loop

#define FX_CENTER_X       FP(120.0f)
#define FX_CENTER_Y       FP(120.0f)
#define FX_DAMPING        FP(0.995f)
#define FX_BOUNCE_RETAIN  FP(0.72f)
#define FX_GRAVITY_SCALE  FP(2.0f / 4096.0f)   // IMU LSB → px/frame²  (= 64)
#define FX_MAX_SPEED      FP(12.0f)
#define FX_MAX_SPEED_SQ   FP(144.0f)            // MAX_SPEED²
#define FX_CDIAM          FP(6.0f)              // collision diameter = 2*PARTICLE_R
#define FX_CDIAM2         FP(36.0f)             // collision diameter²
#define FX_1P_REST_H      FP(0.95f)             // (1 + COLLISION_REST) / 2 = 0.95
#define FX_WALL_MAX_R     FP(113.0f)            // WALL_R - PARTICLE_R
#define FX_WALL_MAX_R2    FP(12769.0f)          // (WALL_R - PARTICLE_R)²

// Spatial hash grid (integer pixel coordinates).
#define COLLISION_DIAM   (2 * PARTICLE_R)       // = 6, used for grid cell size
#define CELL_SIZE        COLLISION_DIAM
#define GRID_W           (LCD_W / CELL_SIZE)    // 40
#define GRID_H           (LCD_H / CELL_SIZE)    // 40
#define GRID_CELLS       (GRID_W * GRID_H)      // 1600
#define MAX_PER_CELL     8

#define FRAME_USEC (1000 * 1000 / 60)

// ── Types ────────────────────────────────────────────────────────────────────

typedef struct {
    fixed    x, y;
    fixed    vx, vy;
    uint16_t color;   // big-endian RGB565 (ready for DMA)
} Particle;

typedef struct {
    fixed    x, y;
    uint16_t color;
} StaticParticle;

// ── Globals ──────────────────────────────────────────────────────────────────

static Particle       particles[2][NUM_PARTICLES];
static int            cur_buf = 0;
static StaticParticle statics[MAX_STATIC];
static int            num_static = 0;
static uint16_t       framebuffer[LCD_W * LCD_H];   // ~112 KB in SRAM

static uint8_t   grid[GRID_CELLS][MAX_PER_CELL]; // particle indices per cell
static uint8_t   grid_cnt[GRID_CELLS];           // particle count per cell

// ── Multicore synchronization ─────────────────────────────────────────────────
// Core 0 writes g_* then sem_release(&g_start).
// Core 1 reads g_* after sem_acquire(&g_start), then sem_release(&g_done).
// sem_release/acquire include memory barriers, so volatile on g_* prevents
// compiler reordering across the sem call.

#define HALF (NUM_PARTICLES / 2)

typedef enum { CMD_VELOCITY, CMD_POS, CMD_STATIC_WALL } Core1Cmd;

static volatile Core1Cmd   g_cmd;
static Particle * volatile  g_prev;
static Particle * volatile  g_next;
static volatile fixed       g_gx, g_gy;
static semaphore_t          g_start, g_done;

// ── Helpers ──────────────────────────────────────────────────────────────────

static uint32_t rng = 0xDEADBEEF;
static uint32_t rand32(void) {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}
static float randf(void) { return (float)(rand32() >> 1) * (1.0f / 0x7FFFFFFFu); }

// Hue (0-255) → big-endian RGB565 for the framebuffer.
static uint16_t hue565(uint8_t hue) {
    uint8_t reg = hue / 43;
    uint8_t f   = (hue - reg * 43) * 6;
    uint8_t r, g, b;
    switch (reg) {
        case 0:  r=255; g=f;   b=0;   break;
        case 1:  r=255-f; g=255; b=0; break;
        case 2:  r=0; g=255; b=f;     break;
        case 3:  r=0; g=255-f; b=255; break;
        case 4:  r=f; g=0; b=255;     break;
        default: r=255; g=0; b=255-f; break;
    }
    r = (uint16_t)r * 3 / 4;
    g = (uint16_t)g * 3 / 4;
    b = (uint16_t)b * 3 / 4;
    uint16_t c = ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
    return __builtin_bswap16(c);
}

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
    return __builtin_bswap16(c);
}

// Fast inverse square root (Quake III trick).
// Returns ~1/sqrt(x) with ~0.175% error after one Newton-Raphson step.
static inline float fast_rsqrt(float x) {
    union { float f; uint32_t u; } c = { .f = x };
    c.u = 0x5f3759df - (c.u >> 1);
    c.f *= 1.5f - (x * 0.5f * c.f * c.f);
    return c.f;
}

// Fixed-point inverse sqrt: input/output both Q16.16.
// Input x represents an actual value (pixels² etc.); returns 1/sqrt(x) in Q16.16.
static inline fixed fx_rsqrt(fixed x) {
    return FTFIX(fast_rsqrt(FTOF(x)));
}

// Draw a filled circle of radius PARTICLE_R into the framebuffer.
static void draw_particle(int cx, int cy, uint16_t color) {
    uint16_t tmp = __builtin_bswap16(color);
    // uint16_t tmp = color;
    uint8_t r1 = (tmp >> 8) & 0xf8;
    uint8_t g1 = (tmp >> 3) & 0xfc;
    uint8_t b1 = (tmp << 3) & 0xf8;
    r1 = min(255, (uint16_t)r1 * 2 / 3);
    g1 = min(255, (uint16_t)g1 * 2 / 3);
    b1 = min(255, (uint16_t)b1 * 2 / 3);
    uint16_t c1 = rgb565(r1, g1, b1);
    for (int dy = -PARTICLE_R; dy <= PARTICLE_R; dy++) {
        for (int dx = -PARTICLE_R; dx <= PARTICLE_R; dx++) {
            if (dx*dx + dy*dy <= PARTICLE_R * PARTICLE_R) {
                int x = cx + dx, y = cy + dy;
                if ((unsigned)x < LCD_W && (unsigned)y < LCD_H)
                    framebuffer[y * LCD_W + x] = c1;
            }
        }
    }

    for (int dy = -(PARTICLE_R - 1); dy <= (PARTICLE_R - 1); dy++) {
        for (int dx = -(PARTICLE_R - 1); dx <= (PARTICLE_R - 1); dx++) {
            if (dx*dx + dy*dy <= (PARTICLE_R - 1) * (PARTICLE_R - 1)) {
                int x = cx + dx, y = cy + dy;
                if ((unsigned)x < LCD_W && (unsigned)y < LCD_H)
                    framebuffer[y * LCD_W + x] = color;
            }
        }
    }


    uint8_t r2 = (tmp >> 8) & 0xf8;
    uint8_t g2 = (tmp >> 3) & 0xfc;
    uint8_t b2 = (tmp << 3) & 0xf8;
    r2 = min(255, (uint16_t)r2 * 4 / 3);
    g2 = min(255, (uint16_t)g2 * 4 / 3);
    b2 = min(255, (uint16_t)b2 * 4 / 3);
    uint16_t c2 = rgb565(r2, g2, b2);
    int x = cx, y = cy;
    if ((unsigned)x < LCD_W && (unsigned)y < LCD_H)
        framebuffer[y * LCD_W + x] = c2;

}

// ── Particle-particle collision ───────────────────────────────────────────────
// Runs on Core 0 only — pairs modify both p[i] and p[j], so splitting would
// cause data races on adjacent particles.

static void resolve_collisions(Particle *p) {
    // ── Build grid ────────────────────────────────────────────────────────────
    memset(grid_cnt, 0, sizeof(grid_cnt));
    for (int i = 0; i < NUM_PARTICLES; i++) {
        int cx = (int)(p[i].x >> FSCALE) / CELL_SIZE;
        int cy = (int)(p[i].y >> FSCALE) / CELL_SIZE;
        if ((unsigned)cx >= GRID_W || (unsigned)cy >= GRID_H) continue;
        int cell = cy * GRID_W + cx;
        if (grid_cnt[cell] < MAX_PER_CELL)
            grid[cell][grid_cnt[cell]++] = (uint8_t)i;
    }

    // ── Check collisions ─────────────────────────────────────────────────────
    // For each particle i, search only its 3x3 neighboring cells.
    // j > i guard ensures each pair is resolved exactly once.
    for (int i = 0; i < NUM_PARTICLES; i++) {
        int cx = (int)(p[i].x >> FSCALE) / CELL_SIZE;
        int cy = (int)(p[i].y >> FSCALE) / CELL_SIZE;
        if ((unsigned)cx >= GRID_W || (unsigned)cy >= GRID_H) continue;

        for (int oy = -1; oy <= 1; oy++) {
            int ncy = cy + oy;
            if ((unsigned)ncy >= GRID_H) continue;
            for (int ox = -1; ox <= 1; ox++) {
                int ncx = cx + ox;
                if ((unsigned)ncx >= GRID_W) continue;

                int cell = ncy * GRID_W + ncx;
                for (int k = 0; k < grid_cnt[cell]; k++) {
                    int j = grid[cell][k];
                    if (j <= i) continue;

                    fixed dx    = p[j].x - p[i].x;
                    fixed dy    = p[j].y - p[i].y;
                    fixed dist2 = FMUL(dx, dx) + FMUL(dy, dy);
                    if (dist2 >= FX_CDIAM2 || dist2 < 6) continue; // 6 ≈ FP(0.0001f)

                    fixed inv  = fx_rsqrt(dist2);
                    fixed dist = FMUL(dist2, inv);  // = sqrt(dist2) in Q16.16
                    fixed nx   = FMUL(dx, inv);
                    fixed ny   = FMUL(dy, inv);

                    fixed dvx = p[i].vx - p[j].vx;
                    fixed dvy = p[i].vy - p[j].vy;
                    fixed dot = FMUL(dvx, nx) + FMUL(dvy, ny);
                    if (dot > 0) {
                        fixed impulse = FMUL(FX_1P_REST_H, dot);
                        p[i].vx -= FMUL(impulse, nx);
                        p[i].vy -= FMUL(impulse, ny);
                        p[j].vx += FMUL(impulse, nx);
                        p[j].vy += FMUL(impulse, ny);
                    }

                    fixed overlap = (FX_CDIAM - dist) >> 1;
                    p[i].x -= FMUL(overlap, nx);
                    p[i].y -= FMUL(overlap, ny);
                    p[j].x += FMUL(overlap, nx);
                    p[j].y += FMUL(overlap, ny);
                }
            }
        }
    }
}

// ── Range-based physics helpers ───────────────────────────────────────────────
// Each function operates only on particles[lo..hi).  Disjoint ranges are safe
// to execute on both cores simultaneously.

static void do_velocity(Particle *prev, Particle *next, fixed gx, fixed gy, int lo, int hi) {
    for (int i = lo; i < hi; i++) {
        next[i].color = prev[i].color;
        next[i].x     = prev[i].x;
        next[i].y     = prev[i].y;
        next[i].vx    = FMUL(prev[i].vx, FX_DAMPING) + gx;
        next[i].vy    = FMUL(prev[i].vy, FX_DAMPING) + gy;
        fixed spd2 = FMUL(next[i].vx, next[i].vx) + FMUL(next[i].vy, next[i].vy);
        if (spd2 > FX_MAX_SPEED_SQ) {
            fixed inv = FMUL(FX_MAX_SPEED, fx_rsqrt(spd2));
            next[i].vx = FMUL(next[i].vx, inv);
            next[i].vy = FMUL(next[i].vy, inv);
        }
    }
}

static void do_position(Particle *next, int lo, int hi) {
    for (int i = lo; i < hi; i++) {
        // vx / 4 == vx >> 2 in Q16.16; avoids int64_t multiply.
        next[i].x += next[i].vx >> 2;
        next[i].y += next[i].vy >> 2;
    }
}

// Static obstacle collision + circular wall for particles[lo..hi).
// Each particle only reads/writes its own fields → safe to parallelize.
static void do_static_wall(Particle *next, int lo, int hi) {
    for (int i = lo; i < hi; i++) {
        Particle *p = &next[i];

        for (int j = 0; j < num_static; j++) {
            fixed dx    = p->x - statics[j].x;
            fixed dy    = p->y - statics[j].y;
            fixed dist2 = FMUL(dx, dx) + FMUL(dy, dy);
            if (dist2 >= FX_CDIAM2 || dist2 < 6) continue;

            fixed inv    = fx_rsqrt(dist2);
            fixed nx     = FMUL(dx, inv);
            fixed ny     = FMUL(dy, inv);
            fixed vdotn  = FMUL(p->vx, nx) + FMUL(p->vy, ny);
            if (vdotn < 0) {
                // reflect: new_v = v - (1+e)*vdotn*n, e ≈ 0.72
                fixed factor = FP(1.72f);
                p->vx -= FMUL(FMUL(factor, vdotn), nx);
                p->vy -= FMUL(FMUL(factor, vdotn), ny);
            }
            fixed dist    = FMUL(dist2, inv);
            fixed overlap = FX_CDIAM - dist;
            p->x += FMUL(overlap, nx);
            p->y += FMUL(overlap, ny);
        }

        fixed dx    = p->x - FX_CENTER_X;
        fixed dy    = p->y - FX_CENTER_Y;
        fixed dist2 = FMUL(dx, dx) + FMUL(dy, dy);
        if (dist2 > FX_WALL_MAX_R2) {
            fixed inv = fx_rsqrt(dist2);
            fixed nx  = FMUL(dx, inv);
            fixed ny  = FMUL(dy, inv);
            fixed dot = FMUL(p->vx, nx) + FMUL(p->vy, ny);
            if (dot > 0) {
                p->vx = FMUL(p->vx - (FMUL(dot, nx) << 1), FX_BOUNCE_RETAIN);
                p->vy = FMUL(p->vy - (FMUL(dot, ny) << 1), FX_BOUNCE_RETAIN);
            }
            p->x = FX_CENTER_X + FMUL(nx, FX_WALL_MAX_R);
            p->y = FX_CENTER_Y + FMUL(ny, FX_WALL_MAX_R);
        }
    }
}

// ── Core 1 entry ─────────────────────────────────────────────────────────────
// Loops forever: wait for g_start → read work descriptor → process [HALF, N) → signal g_done.

static void core1_entry(void) {
    for (;;) {
        sem_acquire_blocking(&g_start);

        // Read volatile globals into locals after the memory barrier in sem_acquire.
        Core1Cmd  cmd  = g_cmd;
        Particle *prev = (Particle *)g_prev;
        Particle *next = (Particle *)g_next;
        fixed     gx   = g_gx;
        fixed     gy   = g_gy;

        switch (cmd) {
        case CMD_VELOCITY:
            do_velocity(prev, next, gx, gy, HALF, NUM_PARTICLES);
            break;
        case CMD_POS:
            do_position(next, HALF, NUM_PARTICLES);
            break;
        case CMD_STATIC_WALL:
            do_static_wall(next, HALF, NUM_PARTICLES);
            break;
        }

        sem_release(&g_done);
    }
}

// ── Initialisation ───────────────────────────────────────────────────────────

static void init_particles(void) {
    float max_r = 116.0f - PARTICLE_R - 1.0f;
    for (int i = 0; i < NUM_PARTICLES; i++) {
        float angle = randf() * 6.28318f;
        float r     = sqrtf(randf()) * max_r;
        particles[0][i].x  = FTFIX(120.0f + r * cosf(angle));
        particles[0][i].y  = FTFIX(120.0f + r * sinf(angle));
        particles[0][i].vx = 0;
        particles[0][i].vy = 0;
        particles[0][i].color = hue565((uint8_t)(i * 255 / NUM_PARTICLES));
    }
}

static void init_statics(void) {
    // Triangular lattice: vertices of equilateral-triangle tiling.
    // spacing=35px → dy=35*sqrt(3)/2≈30.31px; filter radius 95px → ~31 points.
    const float spacing = 22.0f;
    const float dy      = spacing * 0.866025f;  // sqrt(3)/2
    const float max_r   = 60.0f;

    num_static = 0;
    for (int row = -4; row <= 4 && num_static < MAX_STATIC; row++) {
        float y = row * dy;
        if (y < -max_r || y > max_r) continue;
        float x_max = sqrtf(max_r * max_r - y * y);
        float x_off = (row & 1) ? spacing * 0.5f : 0.0f;
        int col_min = (int)ceilf((-x_max - x_off) / spacing);
        int col_max = (int)floorf((x_max - x_off) / spacing);
        for (int col = col_min; col <= col_max && num_static < MAX_STATIC; col++) {
            float x = col * spacing + x_off;
            statics[num_static].x     = FTFIX(120.0f + x);
            statics[num_static].y     = FTFIX(120.0f + y);
            // statics[num_static].color = 0xFFFF;  // white
            statics[num_static].color = 0xef7b;
            num_static++;
        }
    }
}

// ── Main loop ────────────────────────────────────────────────────────────────

int main(void) {
    stdio_init_all();
    gc9a01_init();
    qmi8658_init();
    init_particles();
    init_statics();

    sem_init(&g_start, 0, 1);
    sem_init(&g_done,  0, 1);
    multicore_launch_core1(core1_entry);

    // rotation = 90°: cos_r = 0, sin_r = 1  →  gx = -raw_ay * GS, gy = raw_ax * GS

    memset(framebuffer, 0, sizeof(framebuffer));
    gc9a01_flush(framebuffer);

#define TIMING_FRAMES 60
    uint32_t t_dma = 0, t_physics = 0, t_render = 0;
    uint32_t frame_count = 0;
    uint32_t t_frame_start = time_us_32();

    for (;;) {
        // ── Physics — runs while DMA sends the previous frame ─────────────────
        uint32_t t1 = time_us_32();

        int16_t raw_ax, raw_ay;
        qmi8658_read_accel(&raw_ax, &raw_ay, NULL);
        // FX_GRAVITY_SCALE = 64; plain 32-bit multiply avoids int64_t here.
        fixed gx = -(fixed)raw_ay * FX_GRAVITY_SCALE;
        fixed gy =  (fixed)raw_ax * FX_GRAVITY_SCALE;

        int nxt_buf = 1 - cur_buf;
        Particle *prev = particles[cur_buf];
        Particle *next = particles[nxt_buf];

        // ── Phase 1: velocity integration ─────────────────────────────────────
        // Core 1 → [HALF, NUM_PARTICLES),  Core 0 → [0, HALF),  both in parallel.
        g_prev = prev; g_next = next; g_gx = gx; g_gy = gy; g_cmd = CMD_VELOCITY;
        sem_release(&g_start);
        do_velocity(prev, next, gx, gy, 0, HALF);
        sem_acquire_blocking(&g_done);

        // ── Phase 2: sub-steps ────────────────────────────────────────────────
        for (int step = 0; step < 4; step++) {

            // Position integration — both cores in parallel
            g_next = next; g_cmd = CMD_POS;
            sem_release(&g_start);
            do_position(next, 0, HALF);
            sem_acquire_blocking(&g_done);

            // Particle-particle collision — Core 0 only (Core 1 idle).
            // Each pair modifies both p[i] and p[j]; splitting would cause data races.
            resolve_collisions(next);

            // Static obstacle + wall — both cores in parallel (disjoint particle ranges)
            g_next = next; g_cmd = CMD_STATIC_WALL;
            sem_release(&g_start);
            do_static_wall(next, 0, HALF);
            sem_acquire_blocking(&g_done);
        }

        cur_buf = nxt_buf;
        t_physics += time_us_32() - t1;

        // ── Wait for DMA, then render into the now-free framebuffer ──────────
        uint32_t t0 = time_us_32();
        gc9a01_wait();
        t_dma += time_us_32() - t0;

        uint32_t t2 = time_us_32();
        Particle *cur = particles[cur_buf];
        memset(framebuffer, 0, sizeof(framebuffer));
        for (int i = 0; i < num_static; i++) {
            draw_particle((int)(statics[i].x >> FSCALE),
                          (int)(statics[i].y >> FSCALE),
                          statics[i].color);
        }
        for (int i = 0; i < NUM_PARTICLES; i++) {
            draw_particle((int)(cur[i].x >> FSCALE),
                          (int)(cur[i].y >> FSCALE),
                          cur[i].color);
        }
        t_render += time_us_32() - t2;

        // ── Start DMA for this frame ──────────────────────────────────────────
        gc9a01_flush(framebuffer);

        // ── Timing report ─────────────────────────────────────────────────────
        if (++frame_count >= TIMING_FRAMES) {
            uint32_t total_us = time_us_32() - t_frame_start;
            printf("fps=%lu dma=%lums physics=%lums render=%lums\n",
                (uint32_t)(TIMING_FRAMES * 1000000UL / total_us),
                t_dma     / TIMING_FRAMES / 1000,
                t_physics / TIMING_FRAMES / 1000,
                t_render  / TIMING_FRAMES / 1000);
            t_dma = t_physics = t_render = 0;
            frame_count = 0;
            t_frame_start = time_us_32();
        }

        // wait
        uint32_t rest_frame_time = FRAME_USEC - (time_us_32() - t1);
        if (rest_frame_time < FRAME_USEC) {
            sleep_us(rest_frame_time);
        }


    }
}
