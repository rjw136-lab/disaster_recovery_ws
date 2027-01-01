// C++17 HTTP transport for the ROS HUD and V100 inference endpoints.
// Python callbacks own ROS state and inference. Blocking I/O never holds the GIL.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <boost/beast/http.hpp>
#include <boost/asio/buffer.hpp>
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <future>
#include <map>
#include <mutex>
#include <string>
#include <system_error>
#include "picture_wire.hpp"

namespace py = pybind11;
namespace http = boost::beast::http;
using namespace std::chrono_literals;
using Headers = std::map<std::string, std::string>;
using Request = http::request<http::string_body>;

namespace {
double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool send_all(int fd, std::string_view data) {
    while (!data.empty()) {
        auto n = send(fd, data.data(), data.size(), MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        data.remove_prefix(n);
    }
    return true;
}

std::string response(int status, const Headers& headers, bool keep, long length = -1) {
    std::string out = "HTTP/1.1 " + std::to_string(status) + " " +
        std::string(http::obsolete_reason(static_cast<http::status>(status))) + "\r\n";
    for (const auto& kv : headers) {
        if (kv.first.find_first_of(":\r\n") != std::string::npos ||
            kv.second.find_first_of("\r\n") != std::string::npos)
            throw std::invalid_argument("invalid response header");
        out += kv.first + ": " + kv.second + "\r\n";
    }
    if (length >= 0 && status != 204) out += "Content-Length: " + std::to_string(length) + "\r\n";
    if (status != 101 && !keep) out += "Connection: close\r\n";
    return out + "\r\n";
}

bool reject(int fd, int status) {
    send_all(fd, response(status, {}, false, 0));
    return false;
}

std::string_view bytes_view(py::handle b) {
    if (!PyBytes_Check(b.ptr())) throw std::invalid_argument("expected bytes");
    return {PyBytes_AS_STRING(b.ptr()), static_cast<size_t>(PyBytes_GET_SIZE(b.ptr()))};
}

class Server {
    int listener = -1;
    std::atomic<bool> stopped{false};
    std::mutex serving;
    py::object callback;
    const size_t limit;
    const double timeout;
    const size_t body_limit;
    std::map<int, std::future<void>> active;

    bool read_request(int fd, std::string& buf, Request& req, double& received) const {
        http::request_parser<http::string_body> parser;
        parser.header_limit(65536);
        parser.body_limit(body_limit);
        parser.eager(true);
        const double deadline = now() + timeout;
        char incoming[16384];
        bool headers = false;
        while (!parser.is_done() && !stopped) {
            if (!buf.empty()) {
                boost::system::error_code ec;
                auto used = parser.put(boost::asio::buffer(buf), ec);
                buf.erase(0, used);
                if (ec && ec != http::error::need_more) return reject(fd, 400);
                if (parser.is_header_done() && !headers) {
                    headers = true;
                    received = now();
                    if (parser.chunked() || parser.get().count(http::field::transfer_encoding))
                        return reject(fd, 400);
                }
                if (parser.is_done()) break;
            }
            int ms = static_cast<int>((deadline - now()) * 1000);
            pollfd wait{fd, POLLIN, 0};
            if (ms <= 0 || poll(&wait, 1, ms) <= 0) return false;
            auto n = recv(fd, incoming, sizeof incoming, 0);
            if (n <= 0) return false;
            buf.append(incoming, n);
        }
        if (stopped) return false;
        req = parser.release();
        return true;
    }

    // Keep immutable Python bytes alive across send(). No second JPEG allocation.
    void stream(int fd, py::handle source, bool ws, bool mjpeg) {
        py::object it = py::iter(source);
        while (!stopped) {
            py::object item = py::reinterpret_steal<py::object>(PyIter_Next(it.ptr()));
            if (!item) {
                if (PyErr_Occurred()) throw py::error_already_set();
                break;
            }
            std::string prefix;
            std::string_view data;
            if (ws) {
                auto pair = item.cast<py::tuple>();
                if (!pair[0].is_none()) {
                    auto meta = pair[0].cast<std::string>();
                    prefix = tb3web::frame_header(meta.size(), true) + meta;
                }
                data = bytes_view(pair[1]);
                if (!data.empty()) prefix += tb3web::frame_header(data.size(), false);
            } else {
                data = bytes_view(item);
                if (mjpeg && !data.empty()) prefix = tb3web::mjpeg_header(data.size());
            }
            py::gil_scoped_release unlock;
            pollfd check{fd, POLLIN, 0};
            if (poll(&check, 1, 0) != 0) break;
            if (data.empty()) continue;
            if (!send_all(fd, prefix) || !send_all(fd, data) || (mjpeg && !send_all(fd, "\r\n"))) break;
        }
    }

    bool dispatch(int fd, const Request& request, double received) {
        Headers in;
        for (const auto& field : request) {
            std::string key(field.name_string());
            for (char& c : key) c = tb3web::detail::ascii_lower(c);
            if (!in.emplace(key, std::string(field.value())).second &&
                (key == "x-auth-token" || key == "content-length" || key == "host" ||
                 key == "origin" || key == "sec-websocket-key")) return reject(fd, 400);
        }
        const std::string path(request.target());
        const bool ws = request.method() == http::verb::get &&
            (path.substr(0, path.find('?')) == "/video/drive" || (path == "/video/yolo" && in.count("upgrade")));
        if (ws) {
            int code = tb3web::refusal(in["upgrade"], in["sec-websocket-version"],
                                       in["sec-websocket-key"], in["origin"], in["host"]);
            if (code) return reject(fd, code);
        }
        py::gil_scoped_acquire lock;
        try {
            py::tuple answer = callback(std::string(request.method_string()), path, in,
                                        py::bytes(request.body()), received);
            int status = answer[0].cast<int>();
            auto headers = answer[1].cast<Headers>();
            py::object body = answer[2];
            bool streaming = !PyBytes_Check(body.ptr());
            bool keep = request.keep_alive() && !streaming && status < 400;
            if (status == 101) {
                if (!ws || !streaming) return reject(fd, 400);
                headers["Upgrade"] = "websocket";
                headers["Connection"] = "Upgrade";
                headers["Sec-WebSocket-Accept"] = tb3web::accept_key(in["sec-websocket-key"]);
                if (headers["Sec-WebSocket-Accept"].empty()) return reject(fd, 500);
            }
            std::string_view bytes = streaming ? std::string_view{} : bytes_view(body);
            auto head = response(status, headers, keep, streaming ? -1L : static_cast<long>(bytes.size()));
            {
                py::gil_scoped_release unlock;
                if (!send_all(fd, head) || !send_all(fd, bytes)) return false;
            }
            if (streaming) stream(fd, body, status == 101, path == "/video/yolo" && status == 200);
            return keep;
        } catch (py::error_already_set& error) {
            error.discard_as_unraisable("HTTP callback");
            return false;
        }
    }

    void connection(int fd) {
        try {
            timeval write_timeout{5, 0};
            int one = 1, size = 256 * 1024;
            setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &write_timeout, sizeof write_timeout);
            setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &size, sizeof size);
            setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
            std::string buf;
            Request req;
            double received = 0;
            while (!stopped && read_request(fd, buf, req, received) && dispatch(fd, req, received)) {}
        } catch (const std::exception&) {
            reject(fd, 500);
        }
        ::shutdown(fd, SHUT_RDWR);
    }

    void reap(bool all) {
        for (auto it = active.begin(); it != active.end();) {
            if (all || it->second.wait_for(0s) == std::future_status::ready) {
                it->second.wait();
                close(it->first);
                it = active.erase(it);
            } else ++it;
        }
    }

public:
    uint16_t server_port;
    Server(std::string host, uint16_t port, py::object handler, size_t max_clients, double seconds, size_t bytes)
        : callback(std::move(handler)), limit(max_clients), timeout(seconds), body_limit(bytes) {
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        if (host == "localhost") host = "127.0.0.1";
        if (host.empty()) host = "0.0.0.0";
        if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1)
            throw std::invalid_argument("expected IPv4 listen address");
        listener = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        int one = 1;
        socklen_t length = sizeof addr;
        if (listener < 0 || setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one) ||
            bind(listener, reinterpret_cast<sockaddr*>(&addr), length) || listen(listener, 64) ||
            getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &length)) {
            int error = errno;
            if (listener >= 0) close(listener);
            throw std::system_error(error, std::generic_category(), "HTTP listener");
        }
        server_port = ntohs(addr.sin_port);
    }

    void serve_forever() {
        py::gil_scoped_release unlock;
        std::lock_guard<std::mutex> guard(serving);
        bool interrupted = false;
        while (!stopped) {
            pollfd wait{listener, POLLIN, 0};
            int ready = poll(&wait, 1, 50);
            {
                py::gil_scoped_acquire lock;
                if (PyErr_CheckSignals() < 0) { interrupted = true; break; }
            }
            reap(false);
            if (ready <= 0 || stopped) continue;
            int fd = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
            if (fd < 0) continue;
            if (active.size() >= limit) { close(fd); continue; }
            try {
                active.emplace(fd, std::async(std::launch::async, &Server::connection, this, fd));
            } catch (const std::exception&) { close(fd); }
        }
        stopped = true;
        for (auto& worker : active) ::shutdown(worker.first, SHUT_RDWR);
        reap(true);
        if (interrupted) {
            py::gil_scoped_acquire lock;
            throw py::error_already_set();
        }
    }

    void shutdown() { stopped = true; }

    void server_close() {
        shutdown();
        py::gil_scoped_release unlock;
        std::lock_guard<std::mutex> guard(serving);
        if (listener >= 0) { close(listener); listener = -1; }
    }
    ~Server() { if (listener >= 0) close(listener); }
};

void bind_server(py::module_ m) {
    // The ROS package and the standalone viewer can import the same binary under two names.
    if (auto existing = py::detail::get_type_handle(typeid(Server), false)) {
        m.attr("Server") = existing;
        return;
    }
    py::class_<Server>(m, "Server")
        .def(py::init<std::string, uint16_t, py::object, size_t, double, size_t>(),
             py::arg("address"), py::arg("port"), py::arg("handler"), py::arg("max_clients") = 32,
             py::arg("read_timeout") = 10., py::arg("body_limit") = 1024)
        .def_readonly("server_port", &Server::server_port)
        .def("serve_forever", &Server::serve_forever)
        .def("shutdown", &Server::shutdown)
        .def("server_close", &Server::server_close);
}

int init_http(PyObject* module) {
    try {
        bind_server(py::reinterpret_borrow<py::module_>(module));
        return 0;
    } catch (py::error_already_set& error) {
        error.restore();
    } catch (const std::exception& error) {
        PyErr_SetString(PyExc_ImportError, error.what());
    }
    return -1;
}
}  // namespace

PyMODINIT_FUNC PyInit__tb3_http() {
    // pybind11 2.x's PYBIND11_MODULE resets a live PyModuleDef on a second import.
    // Let CPython create each alias from one persistent definition instead.
    static PyModuleDef_Slot slots[] = {
        {Py_mod_exec, reinterpret_cast<void*>(init_http)}, {0, nullptr}
    };
    static PyModuleDef definition = {
        PyModuleDef_HEAD_INIT, "_tb3_http", nullptr, 0, nullptr, slots, nullptr, nullptr, nullptr
    };
    return PyModuleDef_Init(&definition);
}
