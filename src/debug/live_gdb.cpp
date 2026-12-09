#include "fil/debug/live_gdb.hpp"

#include "fil/debug/gdb_server.hpp"
#include "fil/sim/board.hpp"
#include "registers.hpp"
#include "net/tcp_listener.hpp"
#include "rsp.hpp"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace fil::debug {
namespace {

using detail::parseHex;

} // namespace

namespace detail {

/** @brief Shared GDB helpers defined in gdb_server.cpp for the primary session. */
[[nodiscard]] std::optional<std::string> readMemoryHexPacket(
    const sim::Board& board, std::string_view packet, bool refuse_unbacked);
[[nodiscard]] std::optional<std::string> sharedQueryReply(
    const sim::Board& board, std::string_view packet, std::string_view extra_supported);
[[nodiscard]] std::optional<bool> startNoAckMode(
    RspConnection& connection, std::string_view packet);

} // namespace detail

struct LiveGdbSession::Implementation {
    Implementation(sim::Board& board_value, RspTransport& transport_value)
        : board(board_value), connection(transport_value) {}

    sim::Board& board;
    detail::RspConnection connection;
    bool closed{false};

    void service(const bool running) {
        RspTransport& transport = connection.transport();
        while (!closed && transport.inputPending()) {
            const auto packet = connection.readPacket();
            if (!packet) {
                closed = true;
                return;
            }
            if (!handle(*packet, running)) closed = true;
        }
    }

    [[nodiscard]] bool reply(const std::string_view payload) {
        return connection.sendPacket(payload);
    }

    [[nodiscard]] bool handle(std::string_view packet, bool running);
    [[nodiscard]] bool handleQuery(std::string_view packet);
    [[nodiscard]] bool handleSet(std::string_view packet);
    [[nodiscard]] bool handleV(std::string_view packet);
    [[nodiscard]] bool handleMemoryRead(std::string_view packet, bool running);
};

bool LiveGdbSession::Implementation::handle(
    const std::string_view packet,
    const bool running
) {
    if (packet.empty()) return reply("");
    switch (packet.front()) {
    case '?': return reply("S05");
    case 'g': return reply(detail::readAllRegisters(board));
    case 'p': {
        const auto index = parseHex(packet.substr(1U));
        if (!index || *index >= detail::register_count) return reply("E01");
        const auto value = detail::readSingleRegister(
            board, static_cast<std::uint32_t>(*index)
        );
        if (!value) return reply("E01");
        return reply(*value);
    }
    case 'm': return handleMemoryRead(packet, running);
    case 'H':
    case 'T':
    case '!': return reply("OK");
    case 'q': return handleQuery(packet);
    case 'Q': return handleSet(packet);
    case 'v': return handleV(packet);
    case 'D':
        if (!reply("OK")) return false;
        closed = true;
        return true;
    default:
        // Writes, resumes, breakpoints, resets, and monitor commands are
        // refused: a live session may only observe.
        return reply("E01");
    }
}

bool LiveGdbSession::Implementation::handleQuery(const std::string_view packet) {
    const auto shared = detail::sharedQueryReply(board, packet, "");
    if (shared) return reply(*shared);
    return reply("");
}

bool LiveGdbSession::Implementation::handleSet(const std::string_view packet) {
    if (const auto started = detail::startNoAckMode(connection, packet)) return *started;
    return reply("");
}

bool LiveGdbSession::Implementation::handleV(const std::string_view packet) {
    // No resume actions: a live session cannot continue, step, or run.
    if (packet.starts_with("vCont;")) return reply("E01");
    return reply("");
}

bool LiveGdbSession::Implementation::handleMemoryRead(
    const std::string_view packet,
    const bool running
) {
    // While running, refuse unbacked (side-effecting MMIO) bytes untouched.
    const auto text = detail::readMemoryHexPacket(board, packet, running);
    return text ? reply(*text) : reply("E01");
}

namespace {

using net::setNoSigPipe;
using net::setNonBlocking;
using detail::SocketTransport;

/** @brief Accepts and serves read-only GDB clients on a borrowed listener. */
class LiveGdbServer final : public DebugEndpoint {
public:
    LiveGdbServer(sim::Board& board, const int listener_descriptor)
        : board_(board), listener_(listener_descriptor) {}

    void service(const bool running) override {
        acceptClients();
        for (Client& client : clients_) {
            if (client.session->closed()) continue;
            client.session->service(running);
        }
        clients_.erase(
            std::remove_if(
                clients_.begin(), clients_.end(),
                [](const Client& client) { return client.session->closed(); }
            ),
            clients_.end()
        );
    }

    [[nodiscard]] bool active() const noexcept override { return true; }

private:
    struct Client {
        std::unique_ptr<SocketTransport> transport;
        std::unique_ptr<LiveGdbSession> session;
    };

    void acceptClients() {
        for (;;) {
            const int descriptor = ::accept(listener_, nullptr, nullptr);
            if (descriptor < 0) return;
            if (!setNonBlocking(descriptor)) {
                static_cast<void>(::close(descriptor));
                continue;
            }
            setNoSigPipe(descriptor);
            auto transport = std::make_unique<SocketTransport>(descriptor);
            auto session = std::make_unique<LiveGdbSession>(board_, *transport);
            clients_.push_back(Client{std::move(transport), std::move(session)});
        }
    }

    sim::Board& board_;
    int listener_{-1};
    std::vector<Client> clients_;
};

} // namespace

LiveGdbSession::LiveGdbSession(sim::Board& board, RspTransport& transport)
    : implementation_(std::make_unique<Implementation>(board, transport)) {}

LiveGdbSession::~LiveGdbSession() = default;

void LiveGdbSession::service(const bool running) {
    implementation_->service(running);
}

bool LiveGdbSession::closed() const noexcept {
    return implementation_->closed;
}

std::unique_ptr<DebugEndpoint> createLiveGdbServer(
    sim::Board& board,
    const int listener_descriptor
) {
    return std::make_unique<LiveGdbServer>(board, listener_descriptor);
}

} // namespace fil::debug
