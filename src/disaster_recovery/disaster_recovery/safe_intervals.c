/* C versions of safe_intervals, _time_to_goal, _departure and search of safe_interval_search.py, loaded by
 * safe_intervals_c.py: past moving obstacles the plan has to be found within a control tick of the Raspberry Pi (#150).
 *
 * They return what the Python versions return, bit for bit (test_safe_intervals_identical.py): the same operations on
 * doubles in the same order, no fused multiply-add (-ffp-contract=off in setup.py), separate calls of sin and cos,
 * Python's round(x, 2), and heaps with a total order. No global state; whatever is allocated is checked and freed. */

#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SI_OK       0
#define SI_NO_PLAN  1
#define SI_ERR_CAP  2
#define SI_ERR_MEM -1
#define SI_ERR_ARG -2

static const double SI_PI = 3.14159265358979323846;

/* Keep sin() and cos() as separate libm calls so gcc -O2 does not fuse them
 * into sincos(), which in glibc can differ by 1 ulp from separate sin/cos. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static double exact_sin(double a)
{
    return sin(a);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static double exact_cos(double a)
{
    return cos(a);
}

static double exact_wrap(double a)
{
    double s = exact_sin(a);
    double c = exact_cos(a);
    return atan2(s, c);
}

/* Match Python's round(x, 2) (exact binary-to-decimal round-half-to-even). */
static double round2(double x)
{
    if (!isfinite(x))
        return x;
    double y = x * 100.0;
    if (isfinite(y) && fabs(y) < 4.5e15) {
        double frac = y - floor(y);
        if (fabs(frac - 0.5) > 1e-6)
            return rint(y) / 100.0;
    }
    char buf[64];
    int n = snprintf(buf, sizeof buf, "%.2f", x);
    if (n > 0 && n < (int)sizeof buf)
        return strtod(buf, NULL);
    return rint(y) / 100.0;
}

/* ---------------- safe_intervals ---------------- */

/* Computes safe intervals for each of n_pts fine points (px[p], py[p]) against
 * n_movers moving obstacles (each with steps samples of segment a->b and reach).
 *
 * Output table representation in caller-owned arrays:
 *   touched[p] == 0: point p is never touched (omitted from Python dict -> always safe)
 *   touched[p] == 1: point p is in Python dict; its intervals are
 *                    [offsets[p], offsets[p + 1]) in (iv_a, iv_b) (may be empty).
 *
 * Returns SI_OK on success, SI_ERR_CAP if total intervals > iv_cap (writing
 * exact required count to *out_n_iv), SI_ERR_MEM on OOM, SI_ERR_ARG on bad args.
 */
int32_t si_safe_intervals(
    const double *px, const double *py, int32_t n_pts,
    const double *mov_a, const double *mov_b, const double *mov_reach,
    int32_t n_movers, int32_t steps, double dt, double early_s, double late_s,
    uint8_t *touched, int32_t *offsets,
    double *iv_a, double *iv_b, int32_t iv_cap,
    int32_t *out_n_iv)
{
    int32_t rc = SI_OK;
    double *lo_x = NULL, *hi_x = NULL, *lo_y = NULL, *hi_y = NULL;
    double *ax = NULL, *ay = NULL, *dx = NULL, *dy = NULL, *len2 = NULL, *reach2 = NULL;
    uint8_t *is_point = NULL;
    uint8_t *mask = NULL;
    int32_t *total = NULL;

    if (!out_n_iv || !offsets || n_pts < 0 || n_pts > INT32_MAX - 1 ||
        n_movers < 0 || steps < 1 || steps > INT32_MAX / 4 ||
        iv_cap < 0 || !(dt > 0.0) || !isfinite(dt) ||
        !(early_s >= 0.0) || !isfinite(early_s) || !(late_s >= 0.0) || !isfinite(late_s))
        return SI_ERR_ARG;
    if (n_pts > 0 && (!px || !py || !touched))
        return SI_ERR_ARG;
    if (n_movers > 0 && (!mov_a || !mov_b || !mov_reach))
        return SI_ERR_ARG;
    if (iv_cap > 0 && (!iv_a || !iv_b))
        return SI_ERR_ARG;

    *out_n_iv = 0;
    if (n_pts == 0) {
        offsets[0] = 0;
        return SI_OK;
    }
    if (n_movers == 0) {
        memset(touched, 0, (size_t)n_pts);
        memset(offsets, 0, (size_t)(n_pts + 1) * sizeof *offsets);
        return SI_OK;
    }

    double early_d = ceil(early_s / dt - 1e-9), late_d = ceil(late_s / dt - 1e-9);
    int32_t early = (early_d >= (double)steps) ? steps : (int32_t)early_d;
    int32_t late = (late_d >= (double)steps) ? steps : (int32_t)late_d;
    if (early < 0 || late < 0)
        return SI_ERR_ARG;

    if ((size_t)n_movers > SIZE_MAX / (size_t)steps)
        return SI_ERR_MEM;
    size_t ms = (size_t)n_movers * (size_t)steps;
    if (ms > SIZE_MAX / sizeof(double))
        return SI_ERR_MEM;

    lo_x = malloc((size_t)n_movers * sizeof *lo_x);
    hi_x = malloc((size_t)n_movers * sizeof *hi_x);
    lo_y = malloc((size_t)n_movers * sizeof *lo_y);
    hi_y = malloc((size_t)n_movers * sizeof *hi_y);
    is_point = malloc((size_t)n_movers * sizeof *is_point);
    ax = malloc(ms * sizeof *ax);
    ay = malloc(ms * sizeof *ay);
    dx = malloc(ms * sizeof *dx);
    dy = malloc(ms * sizeof *dy);
    len2 = malloc(ms * sizeof *len2);
    reach2 = malloc(ms * sizeof *reach2);
    mask = malloc((size_t)steps * sizeof *mask);
    total = malloc(((size_t)steps + 1) * sizeof *total);
    if (!lo_x || !hi_x || !lo_y || !hi_y || !is_point ||
        !ax || !ay || !dx || !dy || !len2 || !reach2 || !mask || !total) {
        rc = SI_ERR_MEM;
        goto cleanup;
    }

    for (int32_t m = 0; m < n_movers; m++) {
        size_t base = (size_t)m * (size_t)steps;
        const double *ma = mov_a + base * 2;
        const double *mb = mov_b + base * 2;
        const double *mr = mov_reach + base;

        double r = mr[0];
        double min_x = (ma[0] < mb[0] || isnan(ma[0])) ? ma[0] : mb[0];
        double max_x = (ma[0] > mb[0] || isnan(ma[0])) ? ma[0] : mb[0];
        double min_y = (ma[1] < mb[1] || isnan(ma[1])) ? ma[1] : mb[1];
        double max_y = (ma[1] > mb[1] || isnan(ma[1])) ? ma[1] : mb[1];
        uint8_t pt = 1;

        for (int32_t t = 0; t < steps; t++) {
            double ax_t = ma[2 * (size_t)t];
            double ay_t = ma[2 * (size_t)t + 1];
            double bx_t = mb[2 * (size_t)t];
            double by_t = mb[2 * (size_t)t + 1];
            double rt = mr[t];

            if (isnan(rt) || rt > r)
                r = rt;
            double lo0 = (ax_t < bx_t || isnan(ax_t)) ? ax_t : bx_t;
            double hi0 = (ax_t > bx_t || isnan(ax_t)) ? ax_t : bx_t;
            double lo1 = (ay_t < by_t || isnan(ay_t)) ? ay_t : by_t;
            double hi1 = (ay_t > by_t || isnan(ay_t)) ? ay_t : by_t;
            if (isnan(lo0) || lo0 < min_x) min_x = lo0;
            if (isnan(hi0) || hi0 > max_x) max_x = hi0;
            if (isnan(lo1) || lo1 < min_y) min_y = lo1;
            if (isnan(hi1) || hi1 > max_y) max_y = hi1;

            double dxt = bx_t - ax_t;
            double dyt = by_t - ay_t;
            double d2 = dxt * dxt + dyt * dyt;
            ax[base + (size_t)t] = ax_t;
            ay[base + (size_t)t] = ay_t;
            dx[base + (size_t)t] = dxt;
            dy[base + (size_t)t] = dyt;
            len2[base + (size_t)t] = !(d2 < 1e-12) ? d2 : 1e-12;
            reach2[base + (size_t)t] = rt * rt;
            if (!(dxt == 0.0 && dyt == 0.0 && isfinite(ax_t) && isfinite(ay_t)))
                pt = 0;
        }
        lo_x[m] = min_x - r;
        hi_x[m] = max_x + r;
        lo_y[m] = min_y - r;
        hi_y[m] = max_y + r;
        is_point[m] = pt;
    }

    int32_t n_iv = 0;
    offsets[0] = 0;

    for (int32_t p = 0; p < n_pts; p++) {
        double px_p = px[p];
        double py_p = py[p];
        int in_any_bbox = 0;
        for (int32_t m = 0; m < n_movers; m++) {
            if (px_p >= lo_x[m] && px_p <= hi_x[m] && py_p >= lo_y[m] && py_p <= hi_y[m]) {
                in_any_bbox = 1;
                break;
            }
        }
        if (!in_any_bbox) {
            touched[p] = 0;
            offsets[p + 1] = n_iv;
            continue;
        }

        memset(mask, 0, (size_t)steps);
        int any_near = 0;
        int p_fin = isfinite(px_p) && isfinite(py_p);

        for (int32_t m = 0; m < n_movers; m++) {
            if (!(px_p >= lo_x[m] && px_p <= hi_x[m] && py_p >= lo_y[m] && py_p <= hi_y[m]))
                continue;
            size_t base = (size_t)m * (size_t)steps;
            const double *ax_m = ax + base;
            const double *ay_m = ay + base;
            const double *r2_m = reach2 + base;
            if (is_point[m] && p_fin) {
                uint8_t hit = 0;
                for (int32_t t = 0; t < steps; t++) {
                    double qx = px_p - ax_m[t];
                    double qy = py_p - ay_m[t];
                    uint8_t near = (qx * qx + qy * qy < r2_m[t]) ? 1u : 0u;
                    mask[t] |= near;
                    hit |= near;
                }
                any_near |= hit;
            } else {
                const double *dx_m = dx + base;
                const double *dy_m = dy + base;
                const double *l2_m = len2 + base;
                uint8_t hit = 0;
                for (int32_t t = 0; t < steps; t++) {
                    double qx = px_p - ax_m[t];
                    double qy = py_p - ay_m[t];
                    double dxt = dx_m[t];
                    double dyt = dy_m[t];
                    double s = (qx * dxt + qy * dyt) / l2_m[t];
                    if (s < 0.0) s = 0.0;
                    else if (s > 1.0) s = 1.0;
                    double ex = qx - s * dxt;
                    double ey = qy - s * dyt;
                    uint8_t near = (ex * ex + ey * ey < r2_m[t]) ? 1u : 0u;
                    mask[t] |= near;
                    hit |= near;
                }
                any_near |= hit;
            }
        }

        if (!any_near) {
            touched[p] = 0;
            offsets[p + 1] = n_iv;
            continue;
        }

        touched[p] = 1;
        total[0] = 0;
        for (int32_t t = 0; t < steps; t++)
            total[t + 1] = total[t] + mask[t];

        int prev_free = 0;
        int32_t run_start = 0;
        for (int32_t k = 0; k <= steps; k++) {
            int cur_free = 0;
            if (k < steps) {
                int32_t hi = k + late + 1;
                if (hi > steps) hi = steps;
                int32_t lo = k - early;
                if (lo < 0) lo = 0;
                cur_free = (total[hi] == total[lo]);
            }
            if (cur_free && !prev_free) {
                run_start = k;
            } else if (!cur_free && prev_free) {
                if (n_iv == INT32_MAX) {
                    rc = SI_ERR_MEM;
                    goto cleanup;
                }
                if (n_iv < iv_cap) {
                    iv_a[n_iv] = (double)run_start * dt;
                    iv_b[n_iv] = (double)(k - 1) * dt;
                }
                n_iv++;
            }
            prev_free = cur_free;
        }
        offsets[p + 1] = n_iv;
    }

    *out_n_iv = n_iv;
    if (n_iv > iv_cap)
        rc = SI_ERR_CAP;

cleanup:
    free(lo_x);
    free(hi_x);
    free(lo_y);
    free(hi_y);
    free(is_point);
    free(ax);
    free(ay);
    free(dx);
    free(dy);
    free(len2);
    free(reach2);
    free(mask);
    free(total);
    return rc;
}

/* ---------------- _time_to_goal ---------------- */

typedef struct {
    double d;
    int32_t c;
} djk_entry;

static inline int djk_before(const djk_entry *a, const djk_entry *b)
{
    if (a->d != b->d)
        return a->d < b->d;
    return a->c < b->c;
}

static void djk_push(djk_entry *heap, int32_t size, djk_entry e)
{
    int32_t k = size;
    while (k > 0 && djk_before(&e, &heap[(k - 1) / 2])) {
        heap[k] = heap[(k - 1) / 2];
        k = (k - 1) / 2;
    }
    heap[k] = e;
}

static void djk_drop_top(djk_entry *heap, int32_t size)
{
    djk_entry last = heap[size];
    int32_t k = 0;
    for (;;) {
        int32_t child = 2 * k + 1;
        if (child >= size)
            break;
        if (child + 1 < size && djk_before(&heap[child + 1], &heap[child]))
            child++;
        if (!djk_before(&heap[child], &last))
            break;
        heap[k] = heap[child];
        k = child;
    }
    heap[k] = last;
}

int32_t si_time_to_goal(
    const uint8_t *free_grid, int32_t n, int32_t goal_x, int32_t goal_y,
    double res_m, double v, double *out)
{
    static const int32_t DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static const int32_t DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};

    if (!free_grid || !out || n < 1 || n > 4096 ||
        goal_x < 0 || goal_x >= n || goal_y < 0 || goal_y >= n ||
        !(res_m >= 0.0) || !isfinite(res_m) || !(v > 0.0) || !isfinite(v))
        return SI_ERR_ARG;

    const int32_t nn = n * n;
    for (int32_t i = 0; i < nn; i++)
        out[i] = INFINITY;

    const int32_t start = goal_x * n + goal_y;
    if (!free_grid[start])
        return SI_OK;

    int32_t cap = 256;
    int32_t sz = 0;
    djk_entry *heap = malloc((size_t)cap * sizeof *heap);
    if (!heap)
        return SI_ERR_MEM;

    double step_dt[8];
    int32_t step_off[8];
    for (int dir = 0; dir < 8; dir++) {
        step_off[dir] = DX[dir] * n + DY[dir];
        step_dt[dir] = res_m * hypot((double)DX[dir], (double)DY[dir]) / v;
    }

    out[start] = 0.0;
    heap[sz++] = (djk_entry){0.0, start};

    int32_t rc = SI_OK;
    while (sz > 0) {
        djk_entry top = heap[0];
        djk_drop_top(heap, --sz);
        double d = top.d;
        int32_t c = top.c;
        if (d > out[c])
            continue;
        int32_t cx = c / n;
        int32_t cy = c % n;
        for (int dir = 0; dir < 8; dir++) {
            int32_t nx = cx + DX[dir];
            int32_t ny = cy + DY[dir];
            if (nx >= 0 && nx < n && ny >= 0 && ny < n) {
                int32_t nb = c + step_off[dir];
                double nd = d + step_dt[dir];
                if (free_grid[nb] && nd < out[nb]) {
                    out[nb] = nd;
                    if (sz == cap) {
                        if (cap > INT32_MAX / 2 || (size_t)cap > SIZE_MAX / 2 / sizeof *heap) {
                            rc = SI_ERR_MEM;
                            goto cleanup;
                        }
                        int32_t new_cap = cap * 2;
                        djk_entry *more = realloc(heap, (size_t)new_cap * sizeof *heap);
                        if (!more) {
                            rc = SI_ERR_MEM;
                            goto cleanup;
                        }
                        heap = more;
                        cap = new_cap;
                    }
                    djk_push(heap, sz++, (djk_entry){nd, nb});
                }
            }
        }
    }

cleanup:
    free(heap);
    return rc;
}

/* ---------------- _departure ---------------- */

static int departure_core(
    const uint8_t *touched, const int32_t *offsets,
    const double *iv_a, const double *iv_b, int32_t nf,
    int32_t base,
    const int32_t *touch_i, const int32_t *touch_j,
    const double *touch_first, const double *touch_last,
    int32_t t_beg, int32_t t_end,
    double t, double latest, double *out_t)
{
    int moved = 1;
    while (moved) {
        moved = 0;
        for (int32_t ti = t_beg; ti < t_end; ti++) {
            int32_t idx = base + touch_i[ti] * nf + touch_j[ti];
            if (!touched[idx])
                continue;
            int32_t s0 = offsets[idx];
            int32_t s1 = offsets[idx + 1];
            double first = touch_first[ti];
            double last = touch_last[ti];
            int ok = 0;
            for (int32_t s = s0; s < s1; s++) {
                double a = iv_a[s];
                double b = iv_b[s];
                if (b >= t + last - 1e-9) {
                    if (a > t + first + 1e-9) {
                        t = a - first;
                        moved = 1;
                    }
                    ok = 1;
                    break;
                }
            }
            if (!ok)
                return 0;
        }
        if (t > latest + 1e-9)
            return 0;
    }
    *out_t = t;
    return 1;
}

int32_t si_departure(
    const uint8_t *touched, const int32_t *offsets,
    const double *iv_a, const double *iv_b, int32_t n_iv,
    int32_t nf, int32_t base,
    const int32_t *touch_i, const int32_t *touch_j,
    const double *touch_first, const double *touch_last,
    int32_t n_touches,
    double t, double latest,
    double *out_t)
{
    if (!touched || !offsets || !out_t || nf < 1 || nf > 8191 ||
        n_iv < 0 || n_touches < 0 || isnan(t) || isnan(latest))
        return SI_ERR_ARG;
    if (n_iv > 0 && (!iv_a || !iv_b))
        return SI_ERR_ARG;
    if (n_touches > 0 && (!touch_i || !touch_j || !touch_first || !touch_last))
        return SI_ERR_ARG;

    int32_t n_pts = nf * nf;
    if (offsets[0] != 0)
        return SI_ERR_ARG;
    for (int32_t ti = 0; ti < n_touches; ti++) {
        int64_t idx = (int64_t)base + (int64_t)touch_i[ti] * (int64_t)nf + (int64_t)touch_j[ti];
        if (idx < 0 || idx >= n_pts)
            return SI_ERR_ARG;
        if (touched[idx]) {
            int32_t s0 = offsets[idx], s1 = offsets[idx + 1];
            if (s0 < 0 || s1 < s0 || s1 > n_iv)
                return SI_ERR_ARG;
        }
    }

    if (departure_core(touched, offsets, iv_a, iv_b, nf, base,
                       touch_i, touch_j, touch_first, touch_last,
                       0, n_touches, t, latest, out_t))
        return SI_OK;
    return SI_NO_PLAN;
}

/* ---------------- search ---------------- */

typedef struct {
    int32_t cell;
    int32_t h;
    int32_t k;
    int32_t parent;
    int32_t mot_idx; /* -1 for root (None) */
    double t;
    double g;
    double start;
} search_node;

typedef struct {
    double f;
    double t;
    int32_t node;
} heap_entry;

static inline int heap_before(const heap_entry *a, const heap_entry *b)
{
    if (a->f != b->f)
        return a->f < b->f;
    if (a->t != b->t)
        return a->t < b->t;
    return a->node < b->node;
}

static void heap_push(heap_entry *heap, int32_t size, heap_entry e)
{
    int32_t k = size;
    while (k > 0 && heap_before(&e, &heap[(k - 1) / 2])) {
        heap[k] = heap[(k - 1) / 2];
        k = (k - 1) / 2;
    }
    heap[k] = e;
}

static void heap_drop_top(heap_entry *heap, int32_t size)
{
    heap_entry last = heap[size];
    int32_t k = 0;
    for (;;) {
        int32_t child = 2 * k + 1;
        if (child >= size)
            break;
        if (child + 1 < size && heap_before(&heap[child + 1], &heap[child]))
            child++;
        if (!heap_before(&heap[child], &last))
            break;
        heap[k] = heap[child];
        k = child;
    }
    heap[k] = last;
}

static int push_node(
    search_node **nodes_p, int32_t *n_nodes_p, int32_t *nodes_cap_p,
    heap_entry **heap_p, int32_t *heap_sz_p, int32_t *heap_cap_p,
    const double *done, const int32_t *cell_iv_off,
    const double *to_goal, double greed,
    int32_t cell, int32_t h, int32_t k, double t, double g,
    int32_t parent, int32_t mot_idx, double start)
{
    size_t didx = ((size_t)cell_iv_off[cell] + (size_t)k) * 8u + (size_t)h;
    double old = done[didx];
    if (!isnan(old) && !(t < old - 1e-9))
        return SI_OK;

    if (*n_nodes_p == *nodes_cap_p) {
        if (*nodes_cap_p > INT32_MAX / 2 || (size_t)(*nodes_cap_p) > SIZE_MAX / 2 / sizeof(search_node))
            return SI_ERR_MEM;
        int32_t new_cap = (*nodes_cap_p) * 2;
        search_node *more = realloc(*nodes_p, (size_t)new_cap * sizeof(search_node));
        if (!more)
            return SI_ERR_MEM;
        *nodes_p = more;
        *nodes_cap_p = new_cap;
    }
    if (*heap_sz_p == *heap_cap_p) {
        if (*heap_cap_p > INT32_MAX / 2 || (size_t)(*heap_cap_p) > SIZE_MAX / 2 / sizeof(heap_entry))
            return SI_ERR_MEM;
        int32_t new_cap = (*heap_cap_p) * 2;
        heap_entry *more = realloc(*heap_p, (size_t)new_cap * sizeof(heap_entry));
        if (!more)
            return SI_ERR_MEM;
        *heap_p = more;
        *heap_cap_p = new_cap;
    }

    int32_t nid = (*n_nodes_p)++;
    (*nodes_p)[nid] = (search_node){cell, h, k, parent, mot_idx, t, g, start};
    heap_push(*heap_p, (*heap_sz_p)++, (heap_entry){g + greed * to_goal[cell], t, nid});
    return SI_OK;
}

int32_t si_search(
    const int32_t *mot_off,
    const uint8_t *mot_is_turn,
    const int32_t *mot_h1,
    const int32_t *mot_di,
    const int32_t *mot_dj,
    const double  *mot_dur,
    const double  *mot_cost,
    const int32_t *touch_off,
    const int32_t *touch_i,
    const int32_t *touch_j,
    const double  *touch_first,
    const double  *touch_last,
    const int32_t *wall_off,
    const int32_t *wall_i,
    const int32_t *wall_j,
    const double  *clear,
    const uint8_t *close_by,
    const uint8_t *touched,
    const int32_t *offsets,
    const double  *iv_a,
    const double  *iv_b,
    int32_t        n_iv,
    int32_t        n,
    double         heading,
    int32_t        goal_x,
    int32_t        goal_y,
    double         v,
    double         w,
    double         wall_m,
    double         res_m,
    double         slack_m,
    double         wall_comfort_m,
    double         wall_cost,
    double         greed,
    double         turn_extra_s,
    double         horizon_s,
    int32_t        max_expansions,
    double        *out_step_start,
    int32_t       *out_step_mot,
    int32_t       *out_step_cell,
    int32_t        steps_cap,
    int32_t       *out_n_steps,
    int32_t       *out_reached,
    double        *out_end,
    int32_t       *out_expansions)
{
    int32_t rc = SI_OK;
    uint8_t *free_grid = NULL;
    uint8_t *wall_ok = NULL;
    double *to_goal = NULL;
    double *rate = NULL;
    int32_t *cell_iv_off = NULL;
    double *done = NULL;
    search_node *nodes = NULL;
    heap_entry *heap = NULL;

    if (!mot_off || !touch_off || !wall_off || !clear || !close_by || !touched || !offsets ||
        !out_n_steps || !out_reached || !out_end || !out_expansions ||
        n < 1 || n > 4096 || (n & 1) == 0 ||
        goal_x < 0 || goal_x >= n || goal_y < 0 || goal_y >= n ||
        n_iv < 0 || steps_cap < 0 || max_expansions < 0 ||
        !isfinite(heading) || !(v > 0.0) || !isfinite(v) ||
        !(w > 0.0) || !isfinite(w) ||
        !isfinite(wall_m) || !isfinite(slack_m) ||
        !(res_m >= 0.0) || !isfinite(res_m) ||
        !isfinite(wall_comfort_m) || wall_comfort_m <= wall_m ||
        !isfinite(wall_cost) || !isfinite(greed) ||
        !isfinite(turn_extra_s) || !isfinite(horizon_s))
        return SI_ERR_ARG;

    if (n_iv > 0 && (!iv_a || !iv_b))
        return SI_ERR_ARG;
    if (steps_cap > 0 && (!out_step_start || !out_step_mot || !out_step_cell))
        return SI_ERR_ARG;

    if (mot_off[0] != 0)
        return SI_ERR_ARG;
    for (int h = 0; h < 8; h++) {
        if (mot_off[h + 1] < mot_off[h])
            return SI_ERR_ARG;
    }
    int32_t n_mot = mot_off[8];
    if (n_mot > 0 && (!mot_is_turn || !mot_h1 || !mot_di || !mot_dj || !mot_dur || !mot_cost))
        return SI_ERR_ARG;
    if (touch_off[0] != 0 || wall_off[0] != 0)
        return SI_ERR_ARG;
    for (int32_t m = 0; m < n_mot; m++) {
        if (mot_h1[m] < 0 || mot_h1[m] >= 8 || touch_off[m + 1] < touch_off[m] || wall_off[m + 1] < wall_off[m])
            return SI_ERR_ARG;
    }
    int32_t n_touches = touch_off[n_mot];
    if (n_touches > 0 && (!touch_i || !touch_j || !touch_first || !touch_last))
        return SI_ERR_ARG;
    if (wall_off[n_mot] > 0 && (!wall_i || !wall_j))
        return SI_ERR_ARG;

    const int32_t half_n = (n - 1) / 2;
    const int32_t nf = 2 * n - 1;
    const int32_t nn = n * n;
    const int32_t n_fine = nf * nf;
    const int32_t nw = 4 * (n - 1) + 1;     /* wall points along a side */
    const int32_t n_wall = nw * nw;

    if (offsets[0] != 0)
        return SI_ERR_ARG;
    for (int32_t p = 0; p < n_fine; p++) {
        if (offsets[p + 1] < offsets[p] || offsets[p + 1] > n_iv)
            return SI_ERR_ARG;
    }

    *out_n_steps = 0;
    *out_reached = 0;
    *out_end = 0.0;
    *out_expansions = 0;

    free_grid = malloc((size_t)nn);
    wall_ok = malloc((size_t)n_wall);
    to_goal = malloc((size_t)nn * sizeof *to_goal);
    rate = malloc((size_t)nn * sizeof *rate);
    cell_iv_off = malloc((size_t)nn * sizeof *cell_iv_off);
    if (!free_grid || !wall_ok || !to_goal || !rate || !cell_iv_off) {
        rc = SI_ERR_MEM;
        goto cleanup;
    }

    const double comfort_span = wall_comfort_m - wall_m;
    for (int32_t ix = 0; ix < n; ix++) {
        int32_t row_w = 4 * ix * nw;
        int32_t row_c = ix * n;
        for (int32_t iy = 0; iy < n; iy++) {
            double lat = clear[row_w + 4 * iy];
            int32_t c = row_c + iy;
            free_grid[c] = (lat >= wall_m - slack_m) ? 1 : 0;
            double r = (wall_comfort_m - lat) / comfort_span;
            if (r < 0.0) r = 0.0;
            else if (r > 1.0) r = 1.0;
            rate[c] = 1.0 + wall_cost * r;
        }
    }
    for (int32_t p = 0; p < n_wall; p++)
        wall_ok[p] = (clear[p] >= wall_m) ? 1 : 0;

    rc = si_time_to_goal(free_grid, n, goal_x, goal_y, res_m, v, to_goal);
    if (rc != SI_OK)
        goto cleanup;

    const int32_t centre = half_n * n + half_n;
    const int walled = !isfinite(to_goal[centre]);
    if (walled) {
        for (int32_t ix = 0; ix < n; ix++) {
            int32_t row_c = ix * n;
            double gx = (double)(ix - goal_x);
            for (int32_t iy = 0; iy < n; iy++) {
                double gy = (double)(iy - goal_y);
                to_goal[row_c + iy] = hypot(gx, gy) * res_m / v;
            }
        }
    }

    const int32_t centre_fine = 2 * half_n * nf + 2 * half_n;
    double first_b = INFINITY;
    if (touched[centre_fine]) {
        int32_t s0 = offsets[centre_fine];
        int32_t s1 = offsets[centre_fine + 1];
        if (s0 >= s1 || iv_a[s0] > 0.0) {
            rc = SI_NO_PLAN;
            goto cleanup;
        }
        first_b = iv_b[s0];
    }

    int32_t total_cell_iv = 0;
    for (int32_t ix = 0; ix < n; ix++) {
        int32_t row_f = 2 * ix * nf;
        int32_t row_c = ix * n;
        for (int32_t iy = 0; iy < n; iy++) {
            int32_t fine = row_f + 2 * iy;
            int32_t cnt = touched[fine] ? (offsets[fine + 1] - offsets[fine]) : 1;
            cell_iv_off[row_c + iy] = total_cell_iv;
            if (cnt < 0 || total_cell_iv > INT32_MAX - cnt) {
                rc = SI_ERR_ARG;
                goto cleanup;
            }
            total_cell_iv += cnt;
        }
    }

    if ((size_t)total_cell_iv > SIZE_MAX / 8u / sizeof *done) {
        rc = SI_ERR_MEM;
        goto cleanup;
    }
    size_t n_done = (size_t)total_cell_iv * 8u;
    done = malloc((n_done > 0 ? n_done : 1u) * sizeof *done);
    int32_t nodes_cap = 1024;
    int32_t heap_cap = 1024;
    int32_t n_nodes = 0;
    int32_t heap_sz = 0;
    nodes = malloc((size_t)nodes_cap * sizeof *nodes);
    heap = malloc((size_t)heap_cap * sizeof *heap);
    if (!done || !nodes || !heap) {
        rc = SI_ERR_MEM;
        goto cleanup;
    }
    for (size_t i = 0; i < n_done; i++)
        done[i] = NAN;

    const int32_t centre_wall = 4 * half_n * nw + 4 * half_n;
    (void)horizon_s;
    int32_t h0 = 0;
    double best_off = fabs(exact_wrap(0.0 - heading));
    for (int32_t h = 1; h < 8; h++) {
        double off = fabs(exact_wrap((double)h * SI_PI / 4.0 - heading));
        if (off < best_off) {
            best_off = off;
            h0 = h;
        }
    }
    for (int32_t h = 0; h < 8; h++) {
        double off = fabs(exact_wrap((double)h * SI_PI / 4.0 - heading));
        double t = (off <= 0.12) ? 0.0 : (off / w + turn_extra_s);
        if (t > first_b)
            continue;
        if (h != h0 && off > 0.12) {
            int ok_root = 1;
            for (int32_t m = mot_off[h0]; m < mot_off[h0 + 1]; m++) {
                if (mot_is_turn[m] && mot_h1[m] == h) {
                    for (int32_t wi = wall_off[m]; ok_root && wi < wall_off[m + 1]; wi++) {
                        int64_t wx_i = 4 * (int64_t)half_n + (int64_t)wall_i[wi];
                        int64_t wy_i = 4 * (int64_t)half_n + (int64_t)wall_j[wi];
                        if (wx_i < 0 || wx_i >= nw || wy_i < 0 || wy_i >= nw)
                            ok_root = 0;
                        else
                            ok_root = wall_ok[centre_wall + wall_i[wi] * nw + wall_j[wi]];
                    }
                    break;
                }
            }
            if (!ok_root)
                continue;
        }
        rc = push_node(&nodes, &n_nodes, &nodes_cap, &heap, &heap_sz, &heap_cap,
                       done, cell_iv_off, to_goal, greed,
                       centre, h, 0, t, t * rate[centre], -1, -1, 0.0);
        if (rc != SI_OK)
            goto cleanup;
    }

    double best_r0 = 0.0, best_r1 = 0.0, best_r2 = 0.0;
    int32_t best_node = -1;
    int32_t expansions = 0;
    int32_t found = -1;

    while (heap_sz > 0 && expansions < max_expansions) {
        int32_t node = heap[0].node;
        heap_drop_top(heap, --heap_sz);

        const int32_t cell = nodes[node].cell;
        const int32_t h = nodes[node].h;
        const int32_t k = nodes[node].k;
        const double t = nodes[node].t;
        const double g = nodes[node].g;
        const int32_t came = nodes[node].mot_idx;

        size_t didx = ((size_t)cell_iv_off[cell] + (size_t)k) * 8u + (size_t)h;
        double old = done[didx];
        if (!isnan(old) && t >= old - 1e-9)
            continue;
        done[didx] = t;
        expansions++;

        const int32_t cx = cell / n;
        const int32_t cy = cell % n;
        const int32_t base = 2 * cx * nf + 2 * cy;
        const int32_t wall = 4 * cx * nw + 4 * cy;
        const double end = touched[base] ? iv_b[offsets[base] + k] : INFINITY;

        const int lasting = isinf(end);
        if (lasting && abs(cx - goal_x) <= 1 && abs(cy - goal_y) <= 1) {
            found = node;
            break;
        }

        const double r0 = lasting ? (close_by[cell] ? 1.0 : 0.0) : 2.0;
        const double r1 = lasting ? round2(to_goal[cell]) : -end;
        const double r2 = g;
        if (best_node < 0 ||
            r0 < best_r0 ||
            (r0 == best_r0 && (r1 < best_r1 || (r1 == best_r1 && r2 < best_r2)))) {
            best_r0 = r0;
            best_r1 = r1;
            best_r2 = r2;
            best_node = node;
        }

        const int32_t m_beg = mot_off[h];
        const int32_t m_end = mot_off[h + 1];
        const int came_is_turn = (came >= 0 && mot_is_turn[came]);
        const double rate_cell = rate[cell];

        for (int32_t m = m_beg; m < m_end; m++) {
            const double dur = mot_dur[m];
            if (mot_is_turn[m]) {
                int ok_turn = (!came_is_turn && t + dur <= end + 1e-9);
                for (int32_t wi = wall_off[m]; ok_turn && wi < wall_off[m + 1]; wi++) {
                    int64_t wx_i = 4 * (int64_t)cx + (int64_t)wall_i[wi];
                    int64_t wy_i = 4 * (int64_t)cy + (int64_t)wall_j[wi];
                    if (wx_i < 0 || wx_i >= nw || wy_i < 0 || wy_i >= nw)
                        ok_turn = 0;
                    else
                        ok_turn = wall_ok[wall + wall_i[wi] * nw + wall_j[wi]];
                }
                if (ok_turn) {
                    rc = push_node(&nodes, &n_nodes, &nodes_cap, &heap, &heap_sz, &heap_cap,
                                   done, cell_iv_off, to_goal, greed,
                                   cell, mot_h1[m], k, t + dur, g + dur * rate_cell, node, m, t);
                    if (rc != SI_OK)
                        goto cleanup;
                }
                continue;
            }

            const int32_t nx = cx + mot_di[m];
            const int32_t ny = cy + mot_dj[m];
            if (nx < 1 || nx >= n - 1 || ny < 1 || ny >= n - 1)
                continue;
            const int32_t cell1 = nx * n + ny;
            if (!isfinite(to_goal[cell1]))
                continue;

            const int32_t tb = touch_off[m];
            const int32_t te = touch_off[m + 1];
            int ok_drive = 1;
            for (int32_t wi = wall_off[m]; ok_drive && wi < wall_off[m + 1]; wi++) {
                int64_t wx_i = 4 * (int64_t)cx + (int64_t)wall_i[wi];
                int64_t wy_i = 4 * (int64_t)cy + (int64_t)wall_j[wi];
                if (wx_i < 0 || wx_i >= nw || wy_i < 0 || wy_i >= nw)
                    ok_drive = 0;
                else
                    ok_drive = wall_ok[wall + wall_i[wi] * nw + wall_j[wi]];
            }
            for (int32_t ti = tb; ti < te; ti++) {
                int64_t tx_i = 2 * (int64_t)cx + (int64_t)touch_i[ti];
                int64_t ty_i = 2 * (int64_t)cy + (int64_t)touch_j[ti];
                if (tx_i < 0 || tx_i >= nf || ty_i < 0 || ty_i >= nf) {
                    rc = SI_ERR_ARG;
                    goto cleanup;
                }
            }
            if (!ok_drive)
                continue;

            const double cost = mot_cost[m] * dur * 0.5 * (rate_cell + rate[cell1]);
            const int32_t dest_fine = 2 * nx * nf + 2 * ny;
            const int dest_touched = touched[dest_fine];
            const int32_t d_off = dest_touched ? offsets[dest_fine] : 0;
            const int32_t n_k1 = dest_touched ? (offsets[dest_fine + 1] - d_off) : 1;

            for (int32_t k1 = 0; k1 < n_k1; k1++) {
                const double a = dest_touched ? iv_a[d_off + k1] : 0.0;
                const double b = dest_touched ? iv_b[d_off + k1] : INFINITY;
                if (b < t + dur - 1e-9)
                    continue;
                if (a > end + dur + 1e-9)
                    break;
                double t0 = a - dur;
                if (t > t0) t0 = t;
                double latest = b - dur;
                if (end < latest) latest = end;
                double start = 0.0;
                if (departure_core(touched, offsets, iv_a, iv_b, nf, base,
                                   touch_i, touch_j, touch_first, touch_last,
                                   tb, te, t0, latest, &start)) {
                    rc = push_node(&nodes, &n_nodes, &nodes_cap, &heap, &heap_sz, &heap_cap,
                                   done, cell_iv_off, to_goal, greed,
                                   cell1, mot_h1[m], k1, start + dur,
                                   g + (start - t) * rate_cell + cost, node, m, start);
                    if (rc != SI_OK)
                        goto cleanup;
                }
            }
        }
    }

    if (found < 0) {
        if (best_node < 0) {
            rc = SI_NO_PLAN;
            goto cleanup;
        }
        found = best_node;
    }

    {
        const int32_t fcell = nodes[found].cell;
        const int32_t fx = fcell / n;
        const int32_t fy = fcell % n;
        const int32_t ffine = 2 * fx * nf + 2 * fy;
        *out_end = touched[ffine] ? iv_b[offsets[ffine] + nodes[found].k] : INFINITY;
        *out_reached = (isinf(*out_end) && abs(fx - goal_x) <= 1 && abs(fy - goal_y) <= 1) ? 1 : 0;
        *out_reached |= walled ? 2 : 0;     /* walls alone bar the way */
        *out_expansions = expansions;
    }

    int32_t path_len = 0;
    for (int32_t cur = found; cur >= 0; cur = nodes[cur].parent)
        path_len++;
    *out_n_steps = path_len;
    if (path_len > steps_cap) {
        rc = SI_ERR_CAP;
        goto cleanup;
    }
    int32_t pos = path_len - 1;
    for (int32_t cur = found; cur >= 0; cur = nodes[cur].parent) {
        int32_t parent = nodes[cur].parent;
        out_step_start[pos] = nodes[cur].start;
        out_step_mot[pos] = nodes[cur].mot_idx;
        out_step_cell[pos] = (parent >= 0) ? nodes[parent].cell : nodes[cur].h;
        pos--;
    }

cleanup:
    free(free_grid);
    free(wall_ok);
    free(to_goal);
    free(rate);
    free(cell_iv_off);
    free(done);
    free(nodes);
    free(heap);
    return rc;
}

/* ---------------- between_cells ---------------- */

/* Value of an n x n map (rows along x) at m world points, linear between the middles of the cells of size res; 0 outside.
 * ox, oy: number of the first cell. */
int32_t si_between_cells(const float *map, int32_t n, double res, int32_t ox, int32_t oy, const double *px,
                         const double *py, int32_t m, double *out)
{
    if (!map || !px || !py || !out || n < 2 || n > 32768 || m < 0 || !(res > 0.0) || !isfinite(res))
        return SI_ERR_ARG;
    for (int32_t i = 0; i < m; i++) {
        double fx = px[i] / res - 0.5 - (double)ox, fy = py[i] / res - 0.5 - (double)oy;
        double kx = floor(fx), ky = floor(fy);
        if (!(kx >= 0.0 && kx < (double)(n - 1) && ky >= 0.0 && ky < (double)(n - 1))) {
            out[i] = 0.0;
            continue;
        }
        const float *at = map + (size_t)kx * (size_t)n + (size_t)ky;
        double a = fx - kx, b = fy - ky;
        out[i] = (1.0 - a) * ((1.0 - b) * at[0] + b * at[1]) + a * ((1.0 - b) * at[n] + b * at[n + 1]);
    }
    return SI_OK;
}

/* ---------------- dist_grid ---------------- */

/* Truncated Euclidean distance transform of an n x n occupancy grid (uint8_t, row-major),
 * matching dist_grid() in safe_interval_search.py bit for bit. */
int32_t si_dist_grid(const uint8_t *occ, int32_t n, double res, double edge, double max_d, float *out)
{
    if (!occ || !out || n < 1 || n > 32768 || !(res > 0.0) || !isfinite(res) ||
        !isfinite(edge) || !(max_d >= 0.0) || !isfinite(max_d))
        return SI_ERR_ARG;

    double reach_d = ceil(max_d / res) + 1.0;
    if (reach_d > (double)n)
        reach_d = (double)n;
    int32_t reach = (int32_t)reach_d;
    size_t nn = (size_t)n * (size_t)n;
    float *src = malloc(nn * sizeof *src);
    float *add_k = malloc((size_t)reach * sizeof *add_k);
    if (!src || !add_k) {
        free(src);
        free(add_k);
        return SI_ERR_MEM;
    }

    for (int32_t k = 1; k < reach; k++) {
        double kd = (double)k - edge;
        add_k[k] = (float)(kd * kd);
    }
    for (size_t i = 0; i < nn; i++)
        out[i] = occ[i] ? 0.0f : 1e6f;

    /* Axis 0: only occupied cells (0.0f) can improve neighbors (< 1e6f). */
    const int32_t kmax = reach - 1;
    for (int32_t ix = 0; ix < n; ix++) {
        const uint8_t *row = occ + (size_t)ix * (size_t)n;
        for (int32_t iy = 0; iy < n; iy++) {
            if (!row[iy])
                continue;
            int32_t hi = (ix + kmax < n) ? kmax : (n - 1 - ix);
            for (int32_t k = 1; k <= hi; k++) {
                float add = add_k[k];
                float *dst = out + (size_t)(ix + k) * (size_t)n + iy;
                if (add < *dst)
                    *dst = add;
            }
            int32_t lo = (ix - kmax >= 0) ? kmax : ix;
            for (int32_t k = 1; k <= lo; k++) {
                float add = add_k[k];
                float *dst = out + (size_t)(ix - k) * (size_t)n + iy;
                if (add < *dst)
                    *dst = add;
            }
        }
    }

    memcpy(src, out, nn * sizeof *src);

    /* Axis 1: skip empty source entries (>= 1e6f). */
    for (int32_t ix = 0; ix < n; ix++) {
        const float *sr = src + (size_t)ix * (size_t)n;
        float *dr = out + (size_t)ix * (size_t)n;
        for (int32_t iy = 0; iy < n; iy++) {
            float s = sr[iy];
            if (s >= 1e6f)
                continue;
            int32_t hi = (iy + kmax < n) ? kmax : (n - 1 - iy);
            for (int32_t k = 1; k <= hi; k++) {
                float p = s + add_k[k];
                if (p < dr[iy + k])
                    dr[iy + k] = p;
            }
            int32_t lo = (iy - kmax >= 0) ? kmax : iy;
            for (int32_t k = 1; k <= lo; k++) {
                float p = s + add_k[k];
                if (p < dr[iy - k])
                    dr[iy - k] = p;
            }
        }
    }

    float res_f = (float)res;
    float max_f = (float)max_d;
    for (size_t i = 0; i < nn; i++) {
        float v = out[i];
        if (v >= 1e6f) {
            out[i] = max_f;
        } else {
            float d = sqrtf(v) * res_f;
            out[i] = (d < max_f) ? d : max_f;
        }
    }

    free(add_k);
    free(src);
    return SI_OK;
}
