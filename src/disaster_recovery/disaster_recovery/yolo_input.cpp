// Optional CPython input conversions for the general detector and the calibrated box camera.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <array>
#include <cstring>
#include <limits>

namespace {
constexpr int side = 416;
constexpr int plane = side * side;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "IEEE float32 required");

const auto lut = [] {
    std::array<float, 256> a{};
    for (int i = 0; i < 256; ++i) a[i] = static_cast<float>(i) / 255.f;
    return a;
}();

// The output is private until this call returns. memcpy avoids alignment requirements.
PyObject* pack(PyObject*, PyObject* args) {
    PyObject* src = nullptr;
    int dx = 0, dy = 0;
    if (!PyArg_ParseTuple(args, "Oii:pack", &src, &dx, &dy)) return nullptr;
    Py_buffer buf{};
    if (PyObject_GetBuffer(src, &buf, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT) < 0) return nullptr;
    if (buf.ndim != 3 || !buf.shape || !buf.buf || !buf.format ||
        std::strcmp(buf.format, "B") != 0 || buf.itemsize != 1 || buf.shape[2] != 3 ||
        buf.shape[0] < 1 || buf.shape[0] > side || buf.shape[1] < 1 || buf.shape[1] > side ||
        buf.len != buf.shape[0] * buf.shape[1] * 3 ||
        dx < 0 || dy < 0 || dx > side - buf.shape[1] || dy > side - buf.shape[0]) {
        PyBuffer_Release(&buf);
        PyErr_SetString(PyExc_ValueError, "expected a contiguous uint8 BGR image fitting a 416 square");
        return nullptr;
    }
    const int w = static_cast<int>(buf.shape[1]), h = static_cast<int>(buf.shape[0]);
    PyObject* result = PyByteArray_FromStringAndSize(nullptr, 3 * plane * sizeof(float));
    if (result) {
        const auto* pixels = static_cast<const unsigned char*>(buf.buf);
        auto* out = PyByteArray_AS_STRING(result);
        Py_BEGIN_ALLOW_THREADS
        for (int y = 0; y < side; ++y) {
            const bool inside = y >= dy && y < dy + h;
            for (int x = 0; x < side; ++x) {
                const bool use = inside && x >= dx && x < dx + w;
                for (int c = 0; c < 3; ++c) {
                    const int v = use ? pixels[((y - dy) * w + x - dx) * 3 + (2 - c)] : 114;
                    std::memcpy(out + (c * plane + y * side + x) * sizeof(float), &lut[v], sizeof(float));
                }
            }
        }
        Py_END_ALLOW_THREADS
    }
    PyBuffer_Release(&buf);
    return result;
}

// Exact 640x480 to 256x192 INTER_AREA followed by a counterclockwise
// quarter turn. Each 5-pixel interval makes two pixels, with area weights
// (2,2,1)/5 and (1,2,2)/5. A denominator of 25 cannot produce a 0.5 tie.
PyObject* pack_box(PyObject*, PyObject* src) {
    Py_buffer buf{};
    if (PyObject_GetBuffer(src, &buf, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT) < 0) return nullptr;
    if (buf.ndim != 3 || !buf.shape || !buf.buf || !buf.format ||
        std::strcmp(buf.format, "B") != 0 || buf.itemsize != 1 || buf.shape[0] != 480 ||
        buf.shape[1] != 640 || buf.shape[2] != 3 || buf.len != 480 * 640 * 3) {
        PyBuffer_Release(&buf);
        PyErr_SetString(PyExc_ValueError, "expected a contiguous 640x480 uint8 BGR camera image");
        return nullptr;
    }
    constexpr int width = 192, height = 256;
    PyObject* result = PyByteArray_FromStringAndSize(nullptr, 3 * width * height * sizeof(float));
    if (result) {
        const auto* pixels = static_cast<const unsigned char*>(buf.buf);
        auto* out = PyByteArray_AS_STRING(result);
        Py_BEGIN_ALLOW_THREADS
        for (int y = 0; y < width; ++y) {
            const int row = (y * 5) / 2;
            const int a = y % 2 ? 1 : 2, b = 3 - a;
            for (int x = 0; x < height; ++x) {
                const int col = (x * 5) / 2;
                const int l = x % 2 ? 1 : 2, r = 3 - l;
                const auto* p = pixels + (row * 640 + col) * 3;
                for (int c = 0; c < 3; ++c) {
                    auto horizontal = [=](int dy) {
                        const auto* q = p + dy * 640 * 3 + (2 - c);
                        return l*q[0] + 2*q[3] + r*q[6];
                    };
                    const int sum = a*horizontal(0) + 2*horizontal(1) + b*horizontal(2);
                    const int index = (c * height + height - 1 - x) * width + y;
                    std::memcpy(out + index * sizeof(float), &lut[(sum + 12) / 25], sizeof(float));
                }
            }
        }
        Py_END_ALLOW_THREADS
    }
    PyBuffer_Release(&buf);
    return result;
}

PyMethodDef methods[] = {
    {"pack_box", pack_box, METH_O, "Pack a sideways 640x480 BGR image into a normalized 3x256x192 RGB buffer."},
    {"pack", pack, METH_VARARGS, "Convert resized BGR to a padded, normalized 3x416x416 RGB byte buffer."},
    {nullptr, nullptr, 0, nullptr}
};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_yolo_input", nullptr, -1, methods,
                      nullptr, nullptr, nullptr, nullptr};
}  // namespace

PyMODINIT_FUNC PyInit__yolo_input() { return PyModule_Create(&module); }
