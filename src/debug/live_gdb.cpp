#include "fil/debug/live_gdb.hpp"

#include "fil/debug/gdb_server.hpp"
#include "fil/sim/board.hpp"
#include "net/tcp_listener.hpp"
#include "rsp.hpp"

#include <algorithm>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace fil::debug {
namespace {
using detail::SocketTransport;
using net::setNoSigPipe;
using net::setNonBlocking;

GdbServerOptions observeOptions() {
    GdbServerOptions options;
    options.read_only = true;
    return options;
}

/** @brief Accepts and serves read-only GDB clients on a borrowed listener. */
class LiveGdbServer final : public DebugEndpoint {
public:
    LiveGdbServer(sim::Board& board, const int listener_descriptor) : board_(board), listener_(listener_descriptor) {}

    void service(const bool running) override {
        acceptClients();
        for (Client& client : clients_) { if (client.session->closed()) continue; client.session->service(running); }
        clients_.erase(
            std::remove_if( clients_.begin(), clients_.end(), [](const Client& client) { return client.session->closed(); }
            ), clients_.end() );
    }

private:
    struct Client {
        std::unique_ptr<SocketTransport> transport;
        std::unique_ptr<LiveGdbSession> session;
    };

    void acceptClients() {
        for (;;) {
            const int descriptor = ::accept(listener_, nullptr, nullptr);
            if (descriptor < 0) return;
            if (!setNonBlocking(descriptor)) { static_cast<void>(::close(descriptor)); continue; }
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
    : session_(board, transport, observeOptions()) {}

LiveGdbSession::~LiveGdbSession() = default;

void LiveGdbSession::service(const bool running) { session_.servicePending(running); }

bool LiveGdbSession::closed() const noexcept { return session_.closed(); }

std::unique_ptr<DebugEndpoint> createLiveGdbServer(
    sim::Board& board, const int listener_descriptor ) {
    return std::make_unique<LiveGdbServer>(board, listener_descriptor);
}
} // namespace fil::debug
