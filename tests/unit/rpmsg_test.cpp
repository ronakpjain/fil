#include "fil/config/config.hpp"
#include "fil/soc/heterogeneous_machine.hpp"
#include "fil/soc/rpmsg.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace fil::soc {
namespace {
TEST(RpmsgTest, SharedMemoryTransportCarriesMessagesAndWraps) {
    constexpr std::size_t capacity = 4U;
    std::vector<std::uint8_t> region(SharedMemoryRpmsg::carveoutBytes(capacity), 0U);
    SharedMemoryRpmsg a(region, capacity, RpmsgSide::a_side);
    SharedMemoryRpmsg m(region, capacity, RpmsgSide::m_side);
    EXPECT_EQ(a.capacity(), capacity);

    for (std::uint32_t i = 0; i < capacity; ++i) {
        const RpmsgMessage message{i, i + 100U, static_cast<std::uint16_t>(i & 1U), {std::uint8_t(i), 0xffU}};
        EXPECT_TRUE(a.send(message)) << i;
    }
    EXPECT_FALSE(a.send({0U, 0U, 0U, {}}));
    EXPECT_EQ(m.pending(), capacity);
    for (std::uint32_t i = 0; i < capacity; ++i) {
        RpmsgMessage received;
        ASSERT_TRUE(m.receive(received));
        EXPECT_EQ(received.src, i);
        EXPECT_EQ(received.dst, i + 100U);
        EXPECT_EQ(received.flags, static_cast<std::uint16_t>(i & 1U));
        EXPECT_EQ(received.payload, (std::vector<std::uint8_t>{std::uint8_t(i), 0xffU}));
    }
    RpmsgMessage none;
    EXPECT_FALSE(m.receive(none));
    EXPECT_EQ(m.pending(), 0U);

    for (std::uint32_t i = 0; i < capacity * 3U; ++i) {
        ASSERT_TRUE(m.send({7U, 8U, 2U, {std::uint8_t(i)}}));
        RpmsgMessage received;
        ASSERT_TRUE(a.receive(received));
        EXPECT_EQ(received.payload, (std::vector<std::uint8_t>{std::uint8_t(i)}));
    }
    std::vector<std::uint8_t> maximum(rpmsg_max_payload, 0x5aU);
    EXPECT_TRUE(a.send({1U, 2U, 0U, maximum}));
    RpmsgMessage received;
    ASSERT_TRUE(m.receive(received));
    EXPECT_EQ(received.payload, maximum);
    EXPECT_FALSE(a.send({1U, 2U, 0U, std::vector<std::uint8_t>(rpmsg_max_payload + 1U)}));
}

TEST(RpmsgTest, TransportValidatesCarveoutLayout) {
    std::vector<std::uint8_t> region(SharedMemoryRpmsg::carveoutBytes(4U), 0U);
    EXPECT_THROW(SharedMemoryRpmsg(region, 8U, RpmsgSide::a_side), std::invalid_argument);
    SharedMemoryRpmsg a(region, 4U, RpmsgSide::a_side);
    EXPECT_THROW(SharedMemoryRpmsg(region, 8U, RpmsgSide::m_side), std::invalid_argument);
    std::fill(region.begin(), region.end(), 0U);
    EXPECT_NO_THROW(SharedMemoryRpmsg(region, 4U, RpmsgSide::m_side)) << "zeroed region initializes header";
    region[0] = 0xffU;
    EXPECT_THROW(SharedMemoryRpmsg(region, 4U, RpmsgSide::m_side), std::invalid_argument);
    EXPECT_THROW(SharedMemoryRpmsg(region, 0U, RpmsgSide::a_side), std::invalid_argument);
}

TEST(RpmsgTest, NameServiceDiscoversEndpointsAndDeliversPayloads) {
    constexpr std::size_t capacity = 8U;
    std::vector<std::uint8_t> region(SharedMemoryRpmsg::carveoutBytes(capacity), 0U);
    SharedMemoryRpmsg a_link(region, capacity, RpmsgSide::a_side);
    SharedMemoryRpmsg m_link(region, capacity, RpmsgSide::m_side);
    constexpr std::uint32_t m_base = 2048U;
    RpmsgBus a_bus(a_link);
    RpmsgBus m_bus(m_link, m_base);

    std::vector<RpmsgMessage> to_a;
    std::vector<RpmsgMessage> to_m;
    const auto a_ping = a_bus.createEndpoint("ping", [&](const RpmsgMessage& message) { to_a.push_back(message); });
    const auto a_unused = a_bus.createEndpoint("heartbeat", [&](const RpmsgMessage&) {});
    const auto m_pong = m_bus.createEndpoint("pong", [&](const RpmsgMessage& message) { to_m.push_back(message); });
    ASSERT_GE(a_ping, rpmsg_first_dynamic_address);
    ASSERT_EQ(a_unused, a_ping + 1U);
    EXPECT_EQ(m_pong, m_base);
    EXPECT_EQ(a_bus.createEndpoint("ping", {}), 0U);
    EXPECT_EQ(a_bus.createEndpoint(std::string(32U, 'x'), {}), 0U);
    EXPECT_TRUE(a_bus.remoteEndpoints().empty());
    EXPECT_TRUE(m_bus.remoteEndpoints().empty());

    a_bus.poll();
    m_bus.poll();
    EXPECT_EQ(a_bus.findRemoteEndpoint("pong"), m_pong);
    EXPECT_EQ(m_bus.findRemoteEndpoint("ping"), a_ping);
    EXPECT_EQ(m_bus.findRemoteEndpoint("heartbeat"), a_unused);
    EXPECT_FALSE(a_bus.findLocalEndpoint("pong").has_value());

    const std::vector<std::uint8_t> payload{1U, 2U, 3U, 4U, 5U};
    ASSERT_TRUE(a_bus.send(a_ping, m_pong, payload));
    m_bus.poll();
    ASSERT_EQ(to_m.size(), 1U);
    EXPECT_EQ(to_m[0].src, a_ping);
    EXPECT_EQ(to_m[0].dst, m_pong);
    EXPECT_EQ(to_m[0].payload, payload);
    EXPECT_TRUE(to_a.empty());

    std::vector<std::uint8_t> maximum(rpmsg_max_payload, 0x33U);
    ASSERT_TRUE(m_bus.send(m_pong, a_ping, maximum));
    a_bus.poll();
    ASSERT_EQ(to_a.size(), 1U);
    EXPECT_EQ(to_a[0].payload, maximum);
    EXPECT_FALSE(a_bus.send(a_ping, m_pong, std::vector<std::uint8_t>(rpmsg_max_payload + 1U)));
    EXPECT_FALSE(a_bus.send(9999U, m_pong, payload));
    EXPECT_FALSE(a_bus.send(a_ping, 0U, payload));

    ASSERT_TRUE(m_bus.destroyEndpoint(m_pong));
    a_bus.poll();
    EXPECT_FALSE(a_bus.findRemoteEndpoint("pong").has_value());
    ASSERT_TRUE(a_bus.send(a_ping, m_pong, payload));
    m_bus.poll();
    EXPECT_EQ(to_m.size(), 1U);
}

TEST(RpmsgTest, BridgesAcrossImx93SharedMachineMemory) {
    const auto mcu = config::loadMcuConfig(std::filesystem::path(FIL_SOURCE_DIR) / "configs/mcus/nxp_imx93.json");
    ASSERT_TRUE(mcu) << (mcu ? "" : mcu.error().message);
    std::vector<std::uint8_t> ram(64U * 1024U, 0U);
    HeterogeneousMachine machine(ram, mcu.value().cpus);
    constexpr std::size_t capacity = 8U;
    auto carveout = machine.memory().subspan(0x4000U, SharedMemoryRpmsg::carveoutBytes(capacity));
    SharedMemoryRpmsg a_link(carveout, capacity, RpmsgSide::a_side);
    SharedMemoryRpmsg m_link(carveout, capacity, RpmsgSide::m_side);
    RpmsgBus linux(a_link);
    RpmsgBus remote(m_link, 2048U);
    std::vector<std::uint8_t> reply;
    const auto linux_ept = linux.createEndpoint("rpmsg-echo", [](const RpmsgMessage&) {});
    const auto remote_ept =
        remote.createEndpoint("echo", [&](const RpmsgMessage& message) { reply = message.payload; });
    linux.poll();
    remote.poll();
    ASSERT_TRUE(linux.findRemoteEndpoint("echo").has_value());
    ASSERT_EQ(remote.findRemoteEndpoint("rpmsg-echo"), linux_ept);
    const std::vector<std::uint8_t> request{'p', 'i', 'n', 'g'};
    ASSERT_TRUE(linux.send(linux_ept, remote_ept, request));
    remote.poll();
    EXPECT_EQ(reply, request);
}
} // namespace
} // namespace fil::soc
