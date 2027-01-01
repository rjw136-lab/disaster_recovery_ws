#include "picture_wire.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <string>

namespace {

std::string bytes(std::initializer_list<uint8_t> vals) {
    std::string out;
    out.reserve(vals.size());
    for (uint8_t v : vals) {
        out.push_back(static_cast<char>(v));
    }
    return out;
}

void test_refusal() {
    const std::string rfc_key = "dGhlIHNhbXBsZSBub25jZQ==";
    const std::string valid_host = "localhost:8080";

    // Valid handshakes
    assert(tb3web::refusal("websocket", "13", rfc_key, "", valid_host) == 0);
    assert(tb3web::refusal("WebSocket", "13", rfc_key, "", "") == 0);
    assert(tb3web::refusal("WEBSOCKET", "13", rfc_key, "http://localhost:8080", valid_host) == 0);
    assert(tb3web::refusal("websocket", "13", rfc_key, "HTTP://LOCALHOST:8080", valid_host) == 0);
    assert(tb3web::refusal("websocket", "13", rfc_key, "https://localhost:8080/live", "LOCALHOST:8080") == 0);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://[::1]:8080", "[::1]:8080") == 0);
    assert(tb3web::refusal("websocket", "13", "AAAAAAAAAAAAAAAAAAAAAB==", "", valid_host) == 0);

    // Invalid Upgrade / Version -> 400
    assert(tb3web::refusal("", "13", rfc_key, "", valid_host) == 400);
    assert(tb3web::refusal("http", "13", rfc_key, "", valid_host) == 400);
    assert(tb3web::refusal("websockets", "13", rfc_key, "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "", rfc_key, "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "12", rfc_key, "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13 ", rfc_key, "", valid_host) == 400);

    // Invalid Sec-WebSocket-Key -> 400
    assert(tb3web::refusal("websocket", "13", "", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "AAAA", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "dGhlIHNhbXBsZSBub25jZQ=", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "dGhlIHNhbXBsZSBub25jZQ===", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "dGhlIHNhbXBsZSBub25jZQAA", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "dGhlIHNhbXBsZSBub25jZQ== ", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", " dGhlIHNhbXBsZSBub25jZQ==", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "dGhlIHNhbXBsZSBub25jZ-==", "", valid_host) == 400);
    assert(tb3web::refusal("websocket", "13", "dGhlIHNhbXBsZSBub25jZ_==", "", valid_host) == 400);

    // 400 takes precedence over bad Origin
    assert(tb3web::refusal("http", "13", rfc_key, "http://evil.example", valid_host) == 400);

    // Invalid / mismatched Origin -> 403
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://evil.example", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://localhost:9090", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://localhost:8080", "") == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "null", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "null", "") == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://", "") == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http:///path", "") == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "//localhost:8080", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "://localhost:8080", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "1http://localhost:8080", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "localhost:8080", valid_host) == 403);
    assert(tb3web::refusal("websocket", "13", rfc_key, "http://localhost:8080@evil.example", valid_host) == 403);
}

void test_accept_key() {
    // RFC 6455 Section 1.3 standard example
    assert(tb3web::accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
    // Cross-checked against picture_socket.py
    assert(tb3web::accept_key("AAAAAAAAAAAAAAAAAAAAAA==") == "ICX+Yqv66kxgM0FcWaLWlFLwTAI=");
}

void test_frame_header() {
    // 7-bit length boundaries: 0 and 125
    assert(tb3web::frame_header(0, true) == bytes({0x81, 0x00}));
    assert(tb3web::frame_header(0, false) == bytes({0x82, 0x00}));
    assert(tb3web::frame_header(125, true) == bytes({0x81, 0x7d}));
    assert(tb3web::frame_header(125, false) == bytes({0x82, 0x7d}));

    // 16-bit extended length boundaries: 126 and 65535
    assert(tb3web::frame_header(126, true) == bytes({0x81, 0x7e, 0x00, 0x7e}));
    assert(tb3web::frame_header(126, false) == bytes({0x82, 0x7e, 0x00, 0x7e}));
    assert(tb3web::frame_header(65535, true) == bytes({0x81, 0x7e, 0xff, 0xff}));
    assert(tb3web::frame_header(65535, false) == bytes({0x82, 0x7e, 0xff, 0xff}));

    // 64-bit extended length boundary: 65536
    assert(tb3web::frame_header(65536, true) ==
           bytes({0x81, 0x7f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00}));
    assert(tb3web::frame_header(65536, false) ==
           bytes({0x82, 0x7f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00}));

    if (sizeof(size_t) >= 8) {
        const size_t large = static_cast<size_t>(0x0102030405060708ULL);
        assert(tb3web::frame_header(large, false) ==
               bytes({0x82, 0x7f, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08}));
    }
}

void test_mjpeg_header() {
    assert(tb3web::mjpeg_header(0) ==
           "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 0\r\n\r\n");
    assert(tb3web::mjpeg_header(12345) ==
           "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 12345\r\n\r\n");
    assert(tb3web::mjpeg_header(1048576) ==
           "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 1048576\r\n\r\n");
}

}  // namespace

int main() {
    test_refusal();
    test_accept_key();
    test_frame_header();
    test_mjpeg_header();
    std::cout << "ALL WIRE TESTS PASSED\n";
    return 0;
}
