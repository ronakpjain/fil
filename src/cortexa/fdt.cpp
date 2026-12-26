#include "fil/cortexa/fdt.hpp"
#include "fil/cortexa/devices.hpp"
#include "fil/cortexa/image.hpp"
#include "fil/cortexa/virtio_block.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>
#include <vector>

namespace fil::cortexa {
namespace {

constexpr std::uint32_t fdt_magic = 0xd00dfeedU;
constexpr std::uint32_t begin_node = 1U;
constexpr std::uint32_t end_node = 2U;
constexpr std::uint32_t property = 3U;
constexpr std::uint32_t end_tree = 9U;

class Builder {
public:
    void u32(const std::uint32_t value) { appendBe32(structure_, value); }

    void raw(const std::string_view bytes) { structure_.insert(structure_.end(), bytes.begin(), bytes.end()); }

    void align() {
        while (structure_.size() % 4U != 0U) { structure_.push_back(0U); }
    }

    void node(const std::string_view name) {
        u32(begin_node);
        raw(name);
        structure_.push_back(0U);
        align();
    }

    void finishNode() { u32(end_node); }

    void propertyHeader(const std::string_view name, std::size_t bytes) {
        u32(property);
        u32(static_cast<std::uint32_t>(bytes));
        u32(stringOffset(name));
    }

    void stringProp(const std::string_view name, const std::string_view value) {
        propertyHeader(name, value.size() + 1);
        raw(value);
        structure_.push_back(0);
        align();
    }

    void stringList(const std::string_view name, const std::string_view first, const std::string_view second) {
        propertyHeader(name, first.size() + second.size() + 2);
        raw(first);
        structure_.push_back(0);
        raw(second);
        structure_.push_back(0);
        align();
    }

    void cells(const std::string_view name, const std::initializer_list<std::uint32_t> values) {
        propertyHeader(name, values.size() * 4);
        for (const auto value : values) { u32(value); }
    }

    void u64Prop(const std::string_view name, const std::uint64_t value) {
        cells(name, {static_cast<std::uint32_t>(value >> 32U), static_cast<std::uint32_t>(value)});
    }

    std::vector<std::uint8_t> finish() const {
        constexpr std::uint32_t header_size = 40U;
        constexpr auto structure_offset = header_size + 16U;
        const auto strings_offset = structure_offset + static_cast<std::uint32_t>(structure_.size());
        std::vector<std::uint8_t> result;
        result.reserve(strings_offset + static_cast<std::uint32_t>(strings_.size()));
        appendBe32(result, fdt_magic);
        appendBe32(result, strings_offset + static_cast<std::uint32_t>(strings_.size()));
        appendBe32(result, structure_offset);
        appendBe32(result, strings_offset);
        appendBe32(result, header_size);
        appendBe32(result, 17U);
        appendBe32(result, 16U);
        appendBe32(result, 0U);
        appendBe32(result, static_cast<std::uint32_t>(strings_.size()));
        appendBe32(result, static_cast<std::uint32_t>(structure_.size()));
        result.resize(structure_offset); // Empty reservation map: address = size = 0.
        result.insert(result.end(), structure_.begin(), structure_.end());
        result.insert(result.end(), strings_.begin(), strings_.end());
        return result;
    }

private:
    std::uint32_t stringOffset(const std::string_view name) {
        for (std::size_t offset = 0U; offset < strings_.size();) {
            const std::string_view existing(reinterpret_cast<const char*>(strings_.data() + offset));
            if (existing == name) { return static_cast<std::uint32_t>(offset); }
            offset += existing.size() + 1U;
        }
        const auto offset = static_cast<std::uint32_t>(strings_.size());
        strings_.insert(strings_.end(), name.begin(), name.end());
        strings_.push_back(0U);
        return offset;
    }

    static void appendBe32(std::vector<std::uint8_t>& bytes, const std::uint32_t value) {
        bytes.push_back(static_cast<std::uint8_t>(value >> 24U));
        bytes.push_back(static_cast<std::uint8_t>(value >> 16U));
        bytes.push_back(static_cast<std::uint8_t>(value >> 8U));
        bytes.push_back(static_cast<std::uint8_t>(value));
    }

    std::vector<std::uint8_t> structure_;
    std::vector<std::uint8_t> strings_;
};

void addFdt(Builder& tree, const std::uint64_t ram_bytes, const std::string_view bootargs,
            const std::uint64_t initrd_start, const std::uint64_t initrd_end, const std::string_view cpu, bool disk) {
    tree.node("");
    tree.cells("#address-cells", {2U});
    tree.cells("#size-cells", {2U});
    tree.stringProp("compatible", "fil,arm64");
    tree.stringProp("model", "FIL AArch64");

    tree.node("chosen");
    tree.stringProp("bootargs", bootargs);
    tree.stringProp("stdout-path", "/pl011@9000000");
    if (initrd_start != 0U) {
        tree.u64Prop("linux,initrd-start", initrd_start);
        tree.u64Prop("linux,initrd-end", initrd_end);
    }
    tree.finishNode();

    tree.node("memory@40000000");
    tree.stringProp("device_type", "memory");
    tree.cells("reg", {
                          static_cast<std::uint32_t>(ram_base >> 32U),
                          static_cast<std::uint32_t>(ram_base),
                          static_cast<std::uint32_t>(ram_bytes >> 32U),
                          static_cast<std::uint32_t>(ram_bytes),
                      });
    tree.finishNode();

    tree.node("cpus");
    tree.cells("#address-cells", {1U});
    tree.cells("#size-cells", {0U});
    tree.cells("timebase-frequency", {Devices::timer_frequency});
    tree.node("cpu@0");
    tree.stringProp("device_type", "cpu");
    tree.stringList("compatible", cpu, "arm,armv8");
    tree.cells("reg", {0U});
    tree.stringProp("enable-method", "psci");
    tree.finishNode();
    tree.finishNode();

    tree.node("psci");
    tree.stringProp("compatible", "arm,psci-0.2");
    tree.stringProp("method", "hvc");
    tree.finishNode();

    tree.node("intc@8000000");
    tree.stringProp("compatible", "arm,cortex-a15-gic");
    tree.cells("#interrupt-cells", {3U});
    tree.cells("#address-cells", {0U});
    tree.cells("interrupt-controller", {});
    tree.cells("phandle", {1U});
    tree.cells("reg", {0U, Devices::gic_dist_base, 0U, 0x1000U, 0U, Devices::gic_cpu_base, 0U, 0x1000U});
    tree.finishNode();

    tree.node("timer");
    tree.stringProp("compatible", "arm,armv8-timer");
    tree.cells("interrupt-parent", {1U});
    tree.cells("interrupts", {1U, 13U, 0x8U, 1U, 14U, 0x8U, 1U, 11U, 0x8U, 1U, 10U, 0x8U});
    tree.finishNode();

    tree.node("clock");
    tree.stringProp("compatible", "fixed-clock");
    tree.cells("#clock-cells", {0U});
    tree.cells("clock-frequency", {Devices::timer_frequency});
    tree.cells("phandle", {2U});
    tree.finishNode();

    tree.node("pl011@9000000");
    tree.cells("clocks", {2U, 2U});
    tree.stringList("clock-names", "uartclk", "apb_pclk");
    tree.stringList("compatible", "arm,pl011", "arm,primecell");
    tree.cells("reg", {0U, Devices::uart_base, 0U, 0x1000U});
    tree.cells("interrupt-parent", {1U});
    tree.cells("interrupts", {0U, 1U, 4U});
    tree.cells("clock-frequency", {Devices::timer_frequency});
    tree.finishNode();
    if (disk) {
        tree.node("virtio_mmio@a000000");
        tree.stringProp("compatible", "virtio,mmio");
        tree.cells("reg", {0, VirtioBlock::base, 0, 4096});
        tree.cells("interrupt-parent", {1});
        tree.cells("interrupts", {0, VirtioBlock::spi, 4});
        tree.cells("dma-coherent", {});
        tree.finishNode();
    }
    tree.finishNode();
    tree.u32(end_tree);
}

} // namespace

std::vector<std::uint8_t> deviceTree(const std::uint64_t ram_bytes, const std::string_view bootargs,
                                     const std::uint64_t initrd_start, const std::uint64_t initrd_end,
                                     const std::string_view cpu, bool disk) {
    if (ram_bytes == 0U || ram_bytes > std::numeric_limits<std::uint64_t>::max() - ram_base ||
        (initrd_start == 0U) != (initrd_end == 0U) || (initrd_start != 0U && initrd_end <= initrd_start) ||
        (initrd_start && (initrd_start < ram_base || initrd_end > ram_base + ram_bytes)) || cpu.empty() ||
        cpu.find('\0') != std::string_view::npos || bootargs.find('\0') != std::string_view::npos) {
        return {};
    }

    Builder complete;
    addFdt(complete, ram_bytes, bootargs, initrd_start, initrd_end, cpu, disk);
    return complete.finish();
}

} // namespace fil::cortexa
