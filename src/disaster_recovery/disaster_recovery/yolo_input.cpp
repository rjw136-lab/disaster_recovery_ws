// Optional CPython extension. OpenCV still performs the original INTER_LINEAR resize.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <array>
#include <cstring>
#include <limits>

namespace {
constexpr int side = 416;
constexpr int plane = side * side;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "IEEE float32 required");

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
        static const auto lut = [] {
            std::array<float, 256> a{};
            for (int i = 0; i < 256; ++i) a[i] = static_cast<float>(i) / 255.f;
            return a;
        }();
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

PyMethodDef methods[] = {
    {"pack", pack, METH_VARARGS, "Convert resized BGR to a padded, normalized 3x416x416 RGB byte buffer."},
    {nullptr, nullptr, 0, nullptr}
};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_yolo_input", nullptr, -1, methods,
                      nullptr, nullptr, nullptr, nullptr};
}  // namespace

PyMODINIT_FUNC PyInit__yolo_input() { return PyModule_Create(&module); }
