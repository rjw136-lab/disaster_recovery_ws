/* C versions of the loops over points and cells that take most of a scan in route_localizer.py. Loaded by
 * route_kernels.py (#158).
 *
 * They return exactly what the NumPy code there returns, bit for bit: the same operations on doubles in the same order
 * and no fused multiply-add (-ffp-contract=off in setup.py). What cannot be repeated that way stays in NumPy: products
 * of matrices, eigh(), solve(), arctan2() and every sum whose order NumPy chooses. test_route_kernels_identical.py
 * checks both.
 *
 * No function keeps anything between two calls. Each checks its indices and sizes, and REFUSED means that the caller
 * has to compute this one in Python. Arrays are C-contiguous; route_kernels.py checks that and their lengths. */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { REFUSED = -1, DONE = 0 };
enum { BLOCK = 8 };             /* points in a row that share a box: they come in beam order and lie side by side */

static double smaller(double a, double b) { return a < b ? a : b; }
static double larger(double a, double b) { return a > b ? a : b; }

/* ---------------------------------------------------------------- Surfaces: the table of the nearest point */

/* for shift in shifts: table[flat + shift] = every        (the last one to write stays, as in NumPy) */
int rk_paint(int64_t n, const int64_t *flat, const int64_t *every, int64_t cells, int64_t *table, int64_t shifts,
             const int64_t *shift)
{
    for (int64_t k = 0; k < shifts; k++) {
        if (shift[k] <= -cells || shift[k] >= cells)
            return REFUSED;
        for (int64_t i = 0; i < n; i++) {
            if (flat[i] < 0 || flat[i] >= cells || flat[i] + shift[k] < 0 || flat[i] + shift[k] >= cells)
                return REFUSED;
            table[flat[i] + shift[k]] = every[i];
        }
    }
    return DONE;
}

/* ---------------------------------------------------------------- _lay_over: one step of the match */

/* The box (lowest and highest x, lowest and highest y) of every BLOCK points. */
void rk_boxes(int64_t m, const double *ref, double *box)
{
    for (int64_t k = 0; k < m; k++) {
        double *b = box + 4 * (k / BLOCK);
        if (k % BLOCK == 0)
            b[0] = b[2] = INFINITY, b[1] = b[3] = -INFINITY;
        b[0] = smaller(b[0], ref[2 * k]), b[1] = larger(b[1], ref[2 * k]);
        b[2] = smaller(b[2], ref[2 * k + 1]), b[3] = larger(b[3], ref[2 * k + 1]);
    }
}

/* Nearest point of ref, the first of equally near ones, and the square of its distance: _nearest_points() of
 * scan_matching.py. A box that is no nearer than the best point so far holds no nearer one, also after rounding: rounding
 * keeps the order. -1 when no distance is a number. */
static int64_t nearest(double x, double y, int64_t m, const double *ref, const double *box, double *best)
{
    int64_t at = -1;
    *best = INFINITY;
    for (int64_t start = 0; start < m; start += BLOCK) {
        const double *b = box + 4 * (start / BLOCK);
        const double bx = x < b[0] ? x - b[0] : x > b[1] ? x - b[1] : 0.0;
        const double by = y < b[2] ? y - b[2] : y > b[3] ? y - b[3] : 0.0;
        if (bx * bx + by * by >= *best)
            continue;
        for (int64_t k = start; k < m && k < start + BLOCK; k++) {
            const double dx = x - ref[2 * k], dy = y - ref[2 * k + 1], d2 = dx * dx + dy * dy;
            if (d2 < *best)
                *best = d2, at = k;
        }
    }
    return at;
}

/* _pairs(): the points that have a partner from the pose (x, y) turned by (c, s), in beam order. How far each is off e,
 * its weight w, how many points it stands for, and the rows J and J * w. The partner comes from the table of squares, or
 * with exact from the search. Returns how many there are. */
int64_t rk_pairs(int64_t n, const double *pts, const double *nor, const double *weight, int64_t m, const double *ref,
                 const double *ref_nor, const double *trust, const double *box, int64_t rows, int64_t cols,
                 const int64_t *table, double low_x, double low_y, double size, double x, double y, double c, double s,
                 double reach, double kappa, int exact, double *e, double *w, double *count, double *J, double *Jw)
{
    int64_t found = 0;
    for (int64_t i = 0; i < n; i++) {
        const double ax = c * pts[2 * i] - s * pts[2 * i + 1], ay = s * pts[2 * i] + c * pts[2 * i + 1];
        const double px = ax + x, py = ay + y;
        double dist;
        int64_t k = -1;
        if (exact) {
            k = nearest(px, py, m, ref, box, &dist);
            if (k < 0)
                return REFUSED;
            dist = sqrt(dist);
        } else {
            const double cx = (px - low_x) / size, cy = (py - low_y) / size;
            /* astype(int64) cuts towards zero, so a square starts at -1, not at 0. NaN and what is far away: outside */
            if (cx > -1.0 && cx < (double)rows && cy > -1.0 && cy < (double)cols)
                k = table[(int64_t)cx * cols + (int64_t)cy];
            if (k < -1 || k >= m)
                return REFUSED;
            if (k < 0)
                continue;
            dist = hypot(px - ref[2 * k], py - ref[2 * k + 1]);
        }
        if (!(dist <= reach))
            continue;
        const double nx = c * nor[2 * i] - s * nor[2 * i + 1], ny = s * nor[2 * i] + c * nor[2 * i + 1];
        const double mx = ref_nor[2 * k], my = ref_nor[2 * k + 1];
        if (!(nx * mx + ny * my > 0.8))
            continue;
        const double off = (px - ref[2 * k]) * mx + (py - ref[2 * k + 1]) * my;
        const double r = off / kappa, soft = 1.0 + r * r, heavy = weight[i] * trust[k] / (soft * soft);
        double *row = J + 3 * found, *weighted = Jw + 3 * found;
        e[found] = off, w[found] = heavy, count[found] = weight[i];
        row[0] = mx, row[1] = my, row[2] = my * ax - mx * ay;
        for (int q = 0; q < 3; q++)
            weighted[q] = row[q] * heavy;
        found++;
    }
    return found;
}

/* ---------------------------------------------------------------- _around: which anchors are in view */

/* cone[k, i] = |remainder(bearing[i] - towards[k] + pi, 2 pi) - pi| < 0.06. Both are angles of atan2, so that the
 * remainder takes at most one turn off or puts one on, and both are exactly what fmod() and NumPy make of them. */
int rk_cones(int64_t n, const double *bearing, int64_t anchors, const double *towards, uint8_t *cone)
{
    for (int64_t k = 0; k < anchors; k++)
        for (int64_t i = 0; i < n; i++) {
            double a = bearing[i] - towards[k] + M_PI;
            if (!(a > -2.0 * M_PI && a < 4.0 * M_PI))
                return REFUSED;
            a = a >= 2.0 * M_PI ? a - 2.0 * M_PI : a < 0.0 ? a + 2.0 * M_PI : a;
            cone[k * n + i] = fabs(a - M_PI) < 0.06;
        }
    return DONE;
}

/* view[k] = away[k] < 0.30 or nothing in the cone or median(rng[cone[k]]) > away[k] - 0.10. For the last one it is
 * enough to count both sides; only when they are even do the two values in the middle matter. single: rng was float32,
 * and NumPy takes their mean in float32. */
int rk_in_view(int64_t n, const double *rng, int64_t anchors, const uint8_t *cone, const double *away, int single,
               uint8_t *view)
{
    for (int64_t k = 0; k < anchors; k++) {
        const double limit = away[k] - 0.10;
        double low = -INFINITY, high = INFINITY; /* the last one below the middle, the first one above it */
        int64_t above = 0, below = 0;
        for (int64_t i = 0; i < n; i++) {
            if (!cone[k * n + i])
                continue;
            if (!isfinite(rng[i]))
                return REFUSED;
            if (rng[i] > limit)
                above++, high = smaller(high, rng[i]);
            else
                below++, low = larger(low, rng[i]);
        }
        if (away[k] < 0.30 || (!above && !below))
            view[k] = 1;
        else if (above != below)
            view[k] = above > below;
        else if (single)
            view[k] = (float)(((float)low + (float)high) * 0.5f) > limit;
        else
            view[k] = (low + high) * 0.5 > limit;
    }
    return DONE;
}

/* ---------------------------------------------------------------- _search: the coarse map */

/* 1 in the cells with a point and 0.4 in the eight around them, in a field of zeros. */
int rk_field(int64_t n, const int64_t *cell, int64_t rows, int64_t cols, float *field)
{
    for (int64_t i = 0; i < n; i++) {
        const int64_t row = cell[2 * i], col = cell[2 * i + 1];
        if (row < 1 || col < 1 || row >= rows - 1 || col >= cols - 1)
            return REFUSED;
        for (int64_t r = row - 1; r <= row + 1; r++)
            for (int64_t k = r * cols + col - 1; k <= r * cols + col + 1; k++)
                if (field[k] < 0.4f)
                    field[k] = 0.4f;
        field[row * cols + col] = 1.0f;
    }
    return DONE;
}

/* score[t, k] = field[spot[k] + beam[t]].mean() in float32. NumPy adds up 8 to 128 numbers in eight sums side by side. */
int rk_score(int64_t cells, const float *field, int64_t spots, const int64_t *spot, int64_t turns, int64_t beams,
             const int64_t *beam, float *score)
{
    if (beams < 8 || beams > 128)
        return REFUSED;
    int64_t low = 0, high = 0;
    for (int64_t i = 0; i < turns * beams; i++) {
        if (beam[i] <= -cells || beam[i] >= cells)
            return REFUSED;
        low = beam[i] < low ? beam[i] : low;
        high = beam[i] > high ? beam[i] : high;
    }
    for (int64_t k = 0; k < spots; k++)
        if (spot[k] < 0 || spot[k] >= cells || spot[k] + low < 0 || spot[k] + high >= cells)
            return REFUSED;
    for (int64_t t = 0; t < turns; t++)
        for (int64_t k = 0; k < spots; k++) {
            const int64_t *b = beam + t * beams;
            const float *f = field + spot[k];
            float r[8], sum;
            int64_t i;
            for (i = 0; i < 8; i++)
                r[i] = f[b[i]];
            for (; i < beams - beams % 8; i += 8)
                for (int q = 0; q < 8; q++)
                    r[q] += f[b[i + q]];
            sum = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
            for (; i < beams; i++)
                sum += f[b[i]];
            score[t * spots + k] = sum / (float)beams;
        }
    return DONE;
}

/* ---------------------------------------------------------------- surface_normals */

/* p (n, 2) in beam order and q, the same about its mean. Writes the points that lie on a smooth surface and the normals
 * there, and returns how many. The names are those of surface_normals(). */
int64_t rk_normals(int64_t n, const double *p, const double *q, double sensor_x, double sensor_y, double most_spread,
                   int64_t beside, double *pts, double *nor)
{
    enum { M, X, Y, XX, YY, XY };
    if (n < 5 || n > 4096)
        return REFUSED;
    double *room = malloc((size_t)(4 * n + 6 * (3 * n + 1)) * sizeof *room);
    int64_t *beams = malloc((size_t)(2 * n) * sizeof *beams), found = 0;
    if (!room || !beams) {
        free(room);
        free(beams);
        return REFUSED;
    }
    double *step = room, *spacing = room + n, *radius2 = room + 2 * n, *joined = room + 3 * n;
    double(*run)[6] = (void *)(room + 4 * n);
    for (int64_t i = 0; i < n; i++) {
        const int64_t next = i + 1 < n ? i + 1 : 0;
        step[i] = hypot(p[2 * next] - p[2 * i], p[2 * next + 1] - p[2 * i + 1]);
    }
    for (int64_t i = 0; i < n; i++)
        spacing[i] = smaller(step[i], step[i ? i - 1 : n - 1]);
    for (int64_t i = 0; i < n; i++) {
        const double radius = smaller(larger(3.5 * spacing[i], 0.15), 0.50);
        radius2[i] = radius * radius;
        joined[i] = step[i] <= smaller(larger(4.0 * smaller(spacing[i], spacing[i + 1 < n ? i + 1 : 0]), 0.10), 0.30);
    }
    /* How many beams ahead of each one, and behind it, belong to the same surface */
    for (int64_t i = 0; i < n; i++)
        for (int back = 0; back < 2; back++) {
            int64_t k = 0, at = i;
            while (k < beside) {
                const int64_t to = back ? (at ? at - 1 : n - 1) : at + 1 < n ? at + 1 : 0;
                const double dx = p[2 * to] - p[2 * i], dy = p[2 * to + 1] - p[2 * i + 1];
                if (!(joined[back ? to : at] != 0.0 && dx * dx + dy * dy <= radius2[i]))
                    break;
                at = to;
                k++;
            }
            beams[2 * i + back] = k < (n - 1) / 2 ? k : (n - 1) / 2;
        }
    /* Running sums over three rounds, from which the moments of any stretch of beams follow */
    memset(run[0], 0, sizeof run[0]);
    for (int64_t i = 0; i < 3 * n; i++) {
        const double x = q[2 * (i % n)], y = q[2 * (i % n) + 1], add[6] = {1.0, x, y, x * x, y * y, x * y};
        for (int k = 0; k < 6; k++)
            run[i + 1][k] = i ? run[i][k] + add[k] : add[k];
    }
    for (int64_t i = 0; i < n; i++) {
        double best = INFINITY, nx = 0.0, ny = 0.0;
        for (int kind = 0; kind < 3; kind++) { /* both sides, ahead only, behind only */
            const double *to = run[n + i + (kind == 2 ? 0 : beams[2 * i]) + 1];
            const double *from = run[n + i - (kind == 1 ? 0 : beams[2 * i + 1])];
            const double m = to[M] - from[M], x = (to[X] - from[X]) / m, y = (to[Y] - from[Y]) / m;
            const double xx = (to[XX] - from[XX]) / m - x * x, yy = (to[YY] - from[YY]) / m - y * y;
            const double xy = (to[XY] - from[XY]) / m - x * y;
            const double root = sqrt(0.25 * ((xx - yy) * (xx - yy)) + xy * xy);
            const double thin = larger(0.5 * (xx + yy) - root, 0.0), wide = 0.5 * (xx + yy) + root;
            const double spread = thin * m / larger(m - 2.0, 1.0);
            if (!(m >= 4.0 && spread <= most_spread && wide >= 6.0 * larger(thin, 1e-6)))
                continue;
            const double score = larger(spread, 1e-5) * (1.0 + 6.0 / m);
            const double ax = xy, ay = thin - xx, bx = thin - yy, by = xy;
            const int first = fabs(ax) + fabs(ay) >= fabs(bx) + fabs(by);
            const double wx = first ? ax : bx, wy = first ? ay : by, size = hypot(wx, wy);
            if (size > 1e-12 && score < (kind ? 0.9 : 1.0) * best)
                nx = wx / size, ny = wy / size, best = score;
        }
        if (!isfinite(best))
            continue;
        if ((sensor_x - p[2 * i]) * nx + (sensor_y - p[2 * i + 1]) * ny < 0.0)
            nx *= -1.0, ny *= -1.0;
        pts[2 * found] = p[2 * i], pts[2 * found + 1] = p[2 * i + 1];
        nor[2 * found] = nx, nor[2 * found + 1] = ny;
        found++;
    }
    free(room);
    free(beams);
    return found;
}
