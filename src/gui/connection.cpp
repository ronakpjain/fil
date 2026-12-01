#include "connection.hpp"

#include "net/tcp_listener.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <unistd.h>

namespace fil::gui {
namespace {

using Clock = std::chrono::steady_clock;

int connectSocket(int fd, const addrinfo& address, Clock::time_point deadline) {
    if (!net::setNonBlocking(fd)) return errno;
    if (::connect(fd, address.ai_addr, address.ai_addrlen) == 0) return 0;
    if (errno != EINPROGRESS && errno != EINTR) return errno;

    pollfd connection{fd, POLLOUT, 0};
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
    if (remaining.count() <= 0) return ETIMEDOUT;
    const int ready = ::poll(&connection, 1, static_cast<int>(remaining.count()));
    if (ready <= 0) return ready == 0 ? ETIMEDOUT : errno;

    int error = 0;
    socklen_t size = sizeof(error);
    if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size) < 0) return errno;
    return error;
}

} // namespace

Connection::Connection(const char* host, const char* port) {
    addrinfo hints{};
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_NUMERICSERV;
    addrinfo* addresses = nullptr;
    const int resolved = ::getaddrinfo(host, port, &hints, &addresses);
    if (resolved != 0) throw std::runtime_error(::gai_strerror(resolved));
    const std::unique_ptr<addrinfo, decltype(&::freeaddrinfo)> guard(addresses, ::freeaddrinfo);

    std::string failure = "no usable address";
    const auto deadline = Clock::now() + std::chrono::seconds(3);
    for (;;) {
        bool refused = false;
        for (const auto* address = addresses; address != nullptr; address = address->ai_next) {
            const int fd = ::socket(address->ai_family, address->ai_socktype, address->ai_protocol);
            if (fd < 0) {
                failure = std::strerror(errno);
                continue;
            }
            const int error = connectSocket(fd, *address, deadline);
            if (error == 0) {
                net::setNoSigPipe(fd);
                const int enabled = 1;
                static_cast<void>(::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)));
                descriptor_ = fd;
                return;
            }
            failure = std::strerror(error);
            refused |= error == ECONNREFUSED;
            static_cast<void>(::close(fd));
        }
        // Launchers can start the client while fil is still loading firmware.
        if (!refused || Clock::now() >= deadline) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    throw std::runtime_error(std::string("connect to ") + host + ':' + port + ": " + failure);
}

Connection::~Connection() {
    close();
}

void Connection::close() noexcept {
    if (descriptor_ >= 0) static_cast<void>(::close(std::exchange(descriptor_, -1)));
}

void Connection::send(const cli::network_protocol::Frame& frame) {
    std::ostringstream output;
    const auto encoded = cli::network_protocol::writeFrame(output, frame);
    if (!encoded) throw std::runtime_error(encoded.error().message);
    auto bytes = std::move(output).str();
    if (bytes.size() + pending_.size() > 64U * 1024U) {
        throw std::runtime_error("Outgoing queue is full");
    }
    pending_ += bytes;
}

bool Connection::update(const std::function<void(const cli::network_protocol::Frame&)>& receive) {
    if (!pending_.empty()) {
        const auto sent = ::send(descriptor_, pending_.data(), pending_.size(), net::socketSendFlags());
        if (sent > 0) pending_.erase(0, static_cast<std::size_t>(sent));
        else if (sent < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            throw std::runtime_error(std::strerror(errno));
        }
    }

    std::array<std::uint8_t, 4096> bytes{};
    for (int reads = 0; reads < 64; ++reads) {
        const auto count = ::recv(descriptor_, bytes.data(), bytes.size(), 0);
        if (count < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) return true;
            throw std::runtime_error(std::strerror(errno));
        }
        if (count == 0) {
            const auto complete = decoder_.finish();
            if (!complete) throw std::runtime_error(complete.error().message);
            return false;
        }
        const auto appended = decoder_.append({bytes.data(), static_cast<std::size_t>(count)});
        if (!appended) throw std::runtime_error(appended.error().message);
        for (;;) {
            const auto frame = decoder_.next();
            if (!frame) throw std::runtime_error(frame.error().message);
            if (!frame.value()) break;
            receive(*frame.value());
        }
    }
    return true;
}

} // namespace fil::gui
