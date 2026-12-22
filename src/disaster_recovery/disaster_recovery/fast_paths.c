/* C versions of the two loops that take most of a control tick on the Raspberry Pi: the A* search of
 * local_grid_planner.py and the nearest-point search of scan_matching.py. Loaded by recovery_math.py.
 *
 * They must return exactly what the Python versions return, bit for bit: same operations on doubles in the same
 * order, and no fused multiply-add (-ffp-contract=off in setup.py). test_fast_paths_identical.py checks this. */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <time.h>

typedef struct {
    double f, neg_g;
    int32_t cell;
} entry;

/* Order of the Python tuples (f, -g, cell). It is total, so every binary heap pops the same sequence. */
static inline int before(const entry *a, const entry *b)
{
    if (a->f != b->f)
        return a->f < b->f;
    if (a->neg_g != b->neg_g)
        return a->neg_g < b->neg_g;
    return a->cell < b->cell;
}

static void push(entry *heap, int size, entry e)
{
    int k = size;
    while (k > 0 && before(&e, &heap[(k - 1) / 2])) {
        heap[k] = heap[(k - 1) / 2];
        k = (k - 1) / 2;
    }
    heap[k] = e;
}

/* Removes heap[0]; size is the number of entries left. */
static void drop_top(entry *heap, int size)
{
    entry last = heap[size];
    int k = 0;
    for (;;) {
        int child = 2 * k + 1;
        if (child >= size)
            break;
        if (child + 1 < size && before(&heap[child + 1], &heap[child]))
            child++;
        if (!before(&heap[child], &last))
            break;
        heap[k] = heap[child];
        k = child;
    }
    heap[k] = last;
}

static double octile(int dx, int dy, double weight)
{
    int a = abs(dx), b = abs(dy);
    return weight * ((a > b ? a : b) + 0.41421356 * (a > b ? b : a));
}

static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t); /* the clock of time.perf_counter() on Linux */
    return (double)t.tv_sec + 1e-9 * (double)t.tv_nsec;
}

/* 8-connected A* on an nx x ny grid, cells numbered ix * ny + iy. deadline in s of CLOCK_MONOTONIC, inf for none.
 * path (room for nx * ny cells) is written from the goal back to the start; *path_len stays 0 without a path.
 * Returns the number of expanded cells, -1 without memory. */
int64_t fp_astar(const uint8_t *hard, const double *soft, int32_t nx, int32_t ny, int32_t start, int32_t goal,
                 int64_t max_expansions, double deadline, double weight, int32_t *path, int32_t *path_len,
                 double *path_cost)
{
    static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const int n = nx * ny, gx = goal / ny, gy = goal % ny;
    int size = 0, room = 256; /* a search of the whole map had 769 open entries */
    int64_t expansions = 0, pops = 0;
    double *g = malloc((size_t)n * sizeof *g);
    int32_t *parent = malloc((size_t)n * sizeof *parent);
    uint8_t *closed = malloc((size_t)n);
    entry *heap = malloc((size_t)room * sizeof *heap);

    *path_len = 0;
    *path_cost = INFINITY;
    if (!g || !parent || !closed || !heap) {
        expansions = -1;
        goto done;
    }
    for (int i = 0; i < n; i++) {
        g[i] = INFINITY;
        parent[i] = -1;
        closed[i] = hard[i] != 0; /* a hard cell is never entered */
    }
    closed[start] = 0; /* the robot's own cell is expanded whatever is on it */
    g[start] = 0.0;
    heap[size++] = (entry){octile(gx - start / ny, gy - start % ny, weight), 0.0, start};

    while (size > 0 && expansions < max_expansions) {
        if ((pops & 31) == 0 && isfinite(deadline) && now_s() > deadline)
            break;
        pops++;
        const entry top = heap[0];
        const int cell = top.cell;
        drop_top(heap, --size);
        if (closed[cell])
            continue;
        if (cell == goal) {
            for (int c = goal; c != -1; c = parent[c])
                path[(*path_len)++] = c;
            *path_cost = -top.neg_g;
            break;
        }
        closed[cell] = 1;
        expansions++;
        const int cx = cell / ny, cy = cell % ny;
        for (int d = 0; d < 8; d++) {
            const int x = cx + DX[d], y = cy + DY[d], next = x * ny + y;
            if (x < 0 || x >= nx || y < 0 || y >= ny || closed[next])
                continue;
            /* no diagonal step past a blocked edge cell */
            if (d >= 4 && (hard[x * ny + cy] || hard[cx * ny + y]))
                continue;
            const double cost = -top.neg_g + (d >= 4 ? 1.41421356 : 1.0) + soft[next];
            if (!(cost < g[next]))
                continue;
            g[next] = cost;
            parent[next] = cell;
            if (size == room) {
                entry *more = realloc(heap, 2 * (size_t)room * sizeof *heap);
                if (!more) {
                    expansions = -1;
                    goto done;
                }
                heap = more;
                room *= 2;
            }
            push(heap, size++, (entry){cost + octile(gx - x, gy - y, weight), -cost, next});
        }
    }
done:
    free(g);
    free(parent);
    free(closed);
    free(heap);
    return expansions;
}

/* For each of nq finite query points: index of the nearest of nr reference points (the first of equal ones), distance. */
void fp_nearest(const double *qx, const double *qy, int64_t nq, const double *rx, const double *ry, int64_t nr,
                int64_t *index, double *distance)
{
    for (int64_t i = 0; i < nq; i++) {
        double best = INFINITY;
        int64_t at = 0;
        for (int64_t k = 0; k < nr; k++) {
            const double dx = qx[i] - rx[k], dy = qy[i] - ry[k], d2 = dx * dx + dy * dy;
            if (d2 < best) {
                best = d2;
                at = k;
            }
        }
        index[i] = at;
        distance[i] = sqrt(best);
    }
}
