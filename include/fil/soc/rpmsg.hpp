#pragma once

/** @file rpmsg.hpp
 *  @brief Shared-memory RPMsg transport and endpoint bus for heterogeneous cores.
 */

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::soc {
/** @brief RPMsg destination address of the name service. */
inline constexpr std::uint32_t rpmsg_name_service = 53U;
/** @brief First dynamically allocated endpoint address. */
inline constexpr std::uint32_t rpmsg_first_dynamic_address = 1024U;
/** @brief Size of a standard RPMsg header in bytes. */
inline constexpr std::size_t rpmsg_header_size = 16U;
/** @brief Fixed buffer size shared by RPMsg transports. */
inline constexpr std::size_t rpmsg_buffer_size = 512U;
/** @brief Maximum payload carried in one RPMsg buffer. */
inline constexpr std::size_t rpmsg_max_payload = rpmsg_buffer_size - rpmsg_header_size;
/** @brief Maximum name length (including terminator) in a name-service message. */
inline constexpr std::size_t rpmsg_name_size = 32U;
/** @brief Name-service message payload size: 32-byte name, address, flags. */
inline constexpr std::size_t rpmsg_ns_message_size = rpmsg_name_size + 8U;

/** @brief One RPMsg packet. */
struct RpmsgMessage {
    std::uint32_t src{0};
    std::uint32_t dst{0};
    std::uint16_t flags{0};
    std::vector<std::uint8_t> payload;
};

/** @brief Which side of a shared-memory RPMsg link a transport handle uses. */
enum class RpmsgSide : std::uint8_t {
    a_side,
    m_side,
};

/**
 * @brief Fixed-layout shared-memory RPMsg transport between two cores.
 *
 * The carveout holds a header, an A-to-M ring, and an M-to-A ring. Each ring is
 * single-producer/single-consumer with fixed 512-byte message slots. Layout:
 *   header: magic[8], version(u32), a_to_m_offset(u32), m_to_a_offset(u32),
 *           capacity(u32), reserved(u32) = 32 bytes
 *   ring:   producer(u32), consumer(u32), capacity(u32), reserved(u32),
 *           then capacity slots of 512 bytes.
 * Each slot starts with the Linux RPMsg header: src(u32), dst(u32),
 * reserved(u32), len(u16), flags(u16), followed by the payload bytes.
 * Positions are free-running 32-bit counters; slot index is position % capacity.
 * The transport is deterministic and not intended for concurrent host threads.
 */
class SharedMemoryRpmsg {
public:
    SharedMemoryRpmsg(std::span<std::uint8_t> carveout, std::size_t capacity, RpmsgSide side);
    SharedMemoryRpmsg(const SharedMemoryRpmsg&) = delete;
    SharedMemoryRpmsg& operator=(const SharedMemoryRpmsg&) = delete;

    /** @brief Minimum carveout bytes for a given ring capacity (power of two slots). */
    [[nodiscard]] static constexpr std::size_t carveoutBytes(const std::size_t capacity) noexcept {
        return layout_header_size + 2U * (ring_header_size + capacity * rpmsg_buffer_size);
    }
    /** @brief Ring slot capacity stored in a valid carveout. */
    [[nodiscard]] std::size_t capacity() const noexcept;
    /** @brief Number of queued packets waiting for this side to receive. */
    [[nodiscard]] std::size_t pending() const noexcept;

    /** @brief Enqueues one packet on this side's transmit ring. */
    [[nodiscard]] bool send(const RpmsgMessage& message);
    /** @brief Dequeues one packet from this side's receive ring. */
    [[nodiscard]] bool receive(RpmsgMessage& message);

private:
    static constexpr std::size_t layout_header_size = 32U;
    static constexpr std::size_t ring_header_size = 16U;

    [[nodiscard]] std::uint32_t load32(std::size_t offset) const noexcept;
    void store32(std::size_t offset, std::uint32_t value) noexcept;
    [[nodiscard]] std::size_t ringOffset(bool transmit) const noexcept;
    [[nodiscard]] bool enqueue(std::size_t ring, const RpmsgMessage& message);
    [[nodiscard]] bool dequeue(std::size_t ring, RpmsgMessage& message);

    std::span<std::uint8_t> region_;
    std::size_t ring_capacity_{0};
    std::size_t a_to_m_offset_{0};
    std::size_t m_to_a_offset_{0};
    bool side_a_{true};
};

/** @brief Callback invoked for a message delivered to a local endpoint. */
using RpmsgReceiveCallback = std::function<void(const RpmsgMessage&)>;

/**
 * @brief RPMsg endpoint and name-service protocol over a SharedMemoryRpmsg link.
 *
 * Each bus owns local endpoints with unique addresses >= rpmsg_first_dynamic_address.
 * Creating or destroying an endpoint announces it over the name service (endpoint
 * 53). poll() drains incoming traffic, applies name-service announcements to the
 * remote endpoint table, and dispatches user packets to local callbacks.
 */
class RpmsgBus {
public:
    /** @param address_base First local dynamic address; use disjoint ranges per side. */
    explicit RpmsgBus(SharedMemoryRpmsg& transport, std::uint32_t address_base = rpmsg_first_dynamic_address);
    RpmsgBus(const RpmsgBus&) = delete;
    RpmsgBus& operator=(const RpmsgBus&) = delete;

    /** @brief Creates a named local endpoint and announces it to the peer. */
    [[nodiscard]] std::uint32_t createEndpoint(std::string name, RpmsgReceiveCallback callback);
    /** @brief Removes a local endpoint and announces its destruction to the peer. */
    bool destroyEndpoint(std::uint32_t address);
    /** @brief Sends a payload from a local endpoint address to any destination address. */
    [[nodiscard]] bool send(std::uint32_t src, std::uint32_t dst, std::span<const std::uint8_t> payload);
    /** @brief Receives and dispatches queued messages, including name-service updates. */
    void poll();

    /** @brief Remote endpoints discovered from name-service announcements. */
    [[nodiscard]] const std::map<std::uint32_t, std::string>& remoteEndpoints() const noexcept {
        return remote_endpoints_;
    }
    /** @brief Finds a discovered remote endpoint address by name. */
    [[nodiscard]] std::optional<std::uint32_t> findRemoteEndpoint(std::string_view name) const;
    /** @brief Finds a local endpoint address by name. */
    [[nodiscard]] std::optional<std::uint32_t> findLocalEndpoint(std::string_view name) const;

private:
    struct LocalEndpoint {
        std::string name;
        RpmsgReceiveCallback callback;
    };

    [[nodiscard]] bool announce(std::uint32_t address, std::string_view name, std::uint32_t flags);
    void handleNameService(const RpmsgMessage& message);

    SharedMemoryRpmsg& transport_;
    std::uint32_t next_address_{rpmsg_first_dynamic_address};
    std::map<std::uint32_t, LocalEndpoint> local_;
    std::map<std::uint32_t, std::string> remote_endpoints_;
};
} // namespace fil::soc
