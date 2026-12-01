#pragma once

#include "fil/cli/network_protocol.hpp"

#include <functional>
#include <string>

namespace fil::gui {

class Connection {
public:
    Connection(const char* host, const char* port);
    ~Connection();
    Connection(const Connection&) = delete;
    Connection& operator=(const Connection&) = delete;

    void close() noexcept;
    void send(const cli::network_protocol::Frame& frame);
    // Drain a bounded amount each video frame so trace floods cannot starve the UI.
    // Returns false at clean EOF. Errors are reported as exceptions.
    bool update(const std::function<void(const cli::network_protocol::Frame&)>& receive);

private:
    int descriptor_{-1};
    cli::network_protocol::FrameDecoder decoder_;
    std::string pending_;
};

} // namespace fil::gui
