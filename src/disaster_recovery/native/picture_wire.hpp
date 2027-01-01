#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include <openssl/evp.h>

namespace tb3web {

namespace detail {

inline char ascii_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c;
}

inline bool iequals_ascii(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (ascii_lower(a[i]) != ascii_lower(b[i])) {
            return false;
        }
    }
    return true;
}

inline bool is_b64_char(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
           (c >= '0' && c <= '9') || c == '+' || c == '/';
}

inline bool key_is_good(std::string_view key) {
    // Base64 of a 16-byte nonce is strictly 22 alphabet chars plus "==".
    if (key.size() != 24 || key[22] != '=' || key[23] != '=') {
        return false;
    }
    for (size_t i = 0; i < 22; ++i) {
        if (!is_b64_char(key[i])) {
            return false;
        }
    }
    return true;
}

inline bool is_valid_scheme(std::string_view scheme) {
    if (scheme.empty()) {
        return false;
    }
    auto is_alpha = [](char c) {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
    };
    if (!is_alpha(scheme[0])) {
        return false;
    }
    for (size_t i = 1; i < scheme.size(); ++i) {
        const char c = scheme[i];
        if (!is_alpha(c) && !(c >= '0' && c <= '9') &&
            c != '+' && c != '-' && c != '.') {
            return false;
        }
    }
    return true;
}

inline bool origin_netloc(std::string_view origin, std::string_view& netloc) {
    const size_t sep = origin.find("://");
    if (sep == std::string_view::npos || !is_valid_scheme(origin.substr(0, sep))) {
        return false;
    }
    const size_t start = sep + 3;
    const size_t end = origin.find_first_of("/?#", start);
    netloc = (end == std::string_view::npos)
                 ? origin.substr(start)
                 : origin.substr(start, end - start);
    return !netloc.empty();
}

}  // namespace detail

inline int refusal(const std::string& upgrade, const std::string& version,
                   const std::string& key, const std::string& origin,
                   const std::string& host) {
    if (!detail::iequals_ascii(upgrade, "websocket") || version != "13" ||
        !detail::key_is_good(key)) {
        return 400;
    }
    if (origin.empty()) {
        return 0;
    }
    std::string_view netloc;
    if (!detail::origin_netloc(origin, netloc) || !detail::iequals_ascii(netloc, host)) {
        return 403;
    }
    return 0;
}

inline std::string accept_key(const std::string& key) {
    constexpr std::string_view kGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    std::string combined;
    combined.reserve(key.size() + kGuid.size());
    combined.append(key);
    combined.append(kGuid);

    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int digest_len = 0;
    if (EVP_Digest(combined.data(), combined.size(), digest, &digest_len,
                   EVP_sha1(), nullptr) != 1 || digest_len != 20) {
        return {};
    }

    unsigned char encoded[32];
    const int encoded_len = EVP_EncodeBlock(encoded, digest, static_cast<int>(digest_len));
    if (encoded_len < 0) {
        return {};
    }
    return std::string(reinterpret_cast<const char*>(encoded),
                       static_cast<size_t>(encoded_len));
}

inline std::string frame_header(size_t n, bool text) {
    std::string out;
    out.reserve(10);
    out.push_back(static_cast<char>(text ? 0x81 : 0x82));
    if (n < 126) {
        out.push_back(static_cast<char>(static_cast<uint8_t>(n)));
    } else if (n < 65536) {
        out.push_back(static_cast<char>(0x7e));
        out.push_back(static_cast<char>((n >> 8) & 0xff));
        out.push_back(static_cast<char>(n & 0xff));
    } else {
        out.push_back(static_cast<char>(0x7f));
        const uint64_t len = static_cast<uint64_t>(n);
        for (int shift = 56; shift >= 0; shift -= 8) {
            out.push_back(static_cast<char>((len >> shift) & 0xff));
        }
    }
    return out;
}

inline std::string mjpeg_header(size_t n) {
    return "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
           std::to_string(n) + "\r\n\r\n";
}

}  // namespace tb3web
