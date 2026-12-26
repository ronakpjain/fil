#include "fil/elf/elf_loader.hpp"

#include "fil/common/format.hpp"
#include "fil/common/little_endian.hpp"
#include "fil/common/numeric.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <string_view>
#include <utility>

namespace fil::elf {
namespace {
constexpr std::uint16_t elf_type_executable = 2;
constexpr std::uint16_t elf_machine_arm = 40;
constexpr std::uint32_t program_type_load = 1;
constexpr std::uint32_t section_type_symbol_table = 2;
constexpr std::uint32_t section_type_dynamic_symbols = 11;
constexpr std::uint8_t symbol_type_function = 2;

/// @brief Creates a source-associated ELF parse error.
Error elfError(const std::filesystem::path& path, std::string message) {
    return Error{ErrorCategory::parse, std::move(message), SourceContext{path, 0, 0}};
}

/// @brief Checks a target address range without 32-bit wraparound.
bool addressRangeFits(const std::uint32_t address, const std::uint32_t size) {
    return size == 0 || address <= std::numeric_limits<std::uint32_t>::max() - (size - 1U);
}

// Check each table and its minimum record size before decoding fields. Host
// alignment, endianness and struct padding are not part of the ELF format.
struct Record {
    std::span<const std::uint8_t> bytes;
    std::uint16_t u16(std::size_t offset) const { return readLittle<std::uint16_t>(bytes, offset); }
    std::uint32_t u32(std::size_t offset) const { return readLittle<std::uint32_t>(bytes, offset); }
};

struct Table {
    std::uint32_t offset;
    std::uint16_t stride;
    std::uint16_t count;

    bool fits(std::span<const std::uint8_t> file) const {
        return rangeFits(offset, std::uint64_t{stride} * count, file.size());
    }
    Record at(std::span<const std::uint8_t> file, std::size_t index) const {
        return {file.subspan(offset + index * stride, stride)};
    }
};

struct Section {
    std::uint32_t name_offset{0};
    std::uint32_t type{0};
    std::span<const std::uint8_t> data;
    std::uint32_t link{0};
    std::uint32_t entry_size{0};
    std::string name;
};

/// @brief Reads an entire ELF file into owned byte storage.
Result<std::vector<std::uint8_t>> readFile(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) { return Error{ErrorCategory::io, "unable to open ELF file", SourceContext{path, 0, 0}}; }
    input.seekg(0, std::ios::end);
    const std::streamoff end = input.tellg();
    if (end < 0) { return Error{ErrorCategory::io, "unable to determine ELF file size", SourceContext{path, 0, 0}}; }
    if (static_cast<std::uintmax_t>(end) > std::numeric_limits<std::size_t>::max()) {
        return Error{ErrorCategory::io, "ELF file is too large for this host", SourceContext{path, 0, 0}};
    }
    input.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(end));
    if (!bytes.empty()) { input.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size())); }
    if (!input) { return Error{ErrorCategory::io, "failed while reading ELF file", SourceContext{path, 0, 0}}; }
    return bytes;
}

/// @brief Reads a null-terminated string from an ELF string table.
Result<std::string> stringAt(
    const std::span<const std::uint8_t> table, const std::uint32_t offset, const std::filesystem::path& path, const std::string_view description ) {
    if (offset >= table.size()) { return elfError(path, std::string(description) + " string offset is outside its string table"); }
    std::size_t end = offset;
    while (end < table.size() && table[end] != 0) { ++end; }
    if (end == table.size()) { return elfError(path, std::string(description) + " string is not null terminated"); }
    return std::string(
        reinterpret_cast<const char*>(table.data() + offset), end - static_cast<std::size_t>(offset) );
}

/// @brief Parses and names all ELF32 section headers.
Result<std::vector<Section>> parseSections(
    std::span<const std::uint8_t> file, const std::filesystem::path& path, Table table, std::uint16_t names_index) {
    if (table.count == 0) return std::vector<Section>{};
    if (table.stride < 40) return elfError(path, "ELF section-header entry is smaller than ELF32 requires");
    if (!table.fits(file)) return elfError(path, "ELF section-header table is outside the file");
    if (names_index >= table.count) return elfError(path, "ELF section-name string-table index is out of range");

    std::vector<Section> sections;
    sections.reserve(table.count);
    for (std::uint16_t index = 0; index < table.count; ++index) {
        const auto header = table.at(file, index);
        const auto start = header.u32(16);
        const auto size = header.u32(20);
        if (!rangeFits(start, size, file.size())) {
            return elfError(path, "ELF section " + std::to_string(index) + " is outside the file");
        }
        sections.push_back({header.u32(0), header.u32(4), file.subspan(start, size),
                            header.u32(24), header.u32(36), {}});
    }

    const auto names = sections[names_index].data;
    for (Section& section : sections) {
        auto name = stringAt(names, section.name_offset, path, "section name");
        if (!name) { return name.error(); }
        section.name = std::move(name).value();
    }
    return sections;
}

/// @brief Parses linked symbol and string tables into sorted symbols.
Result<std::vector<ElfSymbol>> parseSymbols(
    const std::vector<Section>& sections, const std::filesystem::path& path ) {
    std::vector<ElfSymbol> symbols;
    for (const Section& section : sections) {
        if (section.type != section_type_symbol_table && section.type != section_type_dynamic_symbols) { continue; }
        if (section.entry_size < 16 || section.data.size() % section.entry_size != 0) {
            return elfError(path, "symbol table '" + section.name + "' has an invalid entry size");
        }
        if (section.link >= sections.size()) {
            return elfError(path, "symbol table '" + section.name + "' has an invalid string-table link");
        }
        const auto strings = sections[section.link].data;
        for (std::size_t offset = 0; offset < section.data.size(); offset += section.entry_size) {
            const Record symbol{section.data.subspan(offset, section.entry_size)};
            const auto name_offset = symbol.u32(0);
            if (name_offset == 0) continue;
            auto name = stringAt(strings, name_offset, path, "symbol name");
            if (!name) { return name.error(); }
            if (name.value().empty()) { continue; }
            if (name.value().size() >= 2U && name.value()[0] == '$' && (name.value()[1] == 'a' || name.value()[1] == 'd' || name.value()[1] == 't')
                && (name.value().size() == 2U || name.value()[2] == '.')) {
                continue; // ARM mapping symbols are disassembly metadata, not user diagnostics.
            }
            const bool function = (symbol.bytes[12] & 0x0fU) == symbol_type_function;
            const auto value = symbol.u32(4);
            symbols.push_back({function ? (value & ~1U) : value, symbol.u32(8), std::move(name).value(), function});
        }
    }

    std::sort(symbols.begin(), symbols.end(), [](const ElfSymbol& left, const ElfSymbol& right) {
        if (left.address != right.address) return left.address < right.address;
        if (left.function != right.function) return left.function > right.function;
        return left.name < right.name;
    });
    symbols.erase(
        std::unique(symbols.begin(), symbols.end(), [](const ElfSymbol& left, const ElfSymbol& right) {
            return left.address == right.address && left.name == right.name;
        }), symbols.end() );
    return symbols;
}

/// @brief Decodes one bounded unsigned LEB128 value and advances the cursor.
bool readUleb(
    const std::span<const std::uint8_t> bytes, std::size_t& cursor, const std::size_t end, std::uint32_t& result ) {
    result = 0;
    std::uint32_t shift = 0;
    while (cursor < end && shift < 35U) {
        const std::uint8_t byte = bytes[cursor++];
        result |= static_cast<std::uint32_t>(byte & 0x7fU) << shift;
        if ((byte & 0x80U) == 0) { return true; }
        shift += 7U;
    }
    return false;
}

/// @brief Advances past a bounded null-terminated string.
bool skipCString(const std::span<const std::uint8_t> bytes, std::size_t& cursor, const std::size_t end) {
    while (cursor < end) {
        if (bytes[cursor++] == 0) { return true; }
    }
    return false;
}

/// @brief Identifies ARM build attributes whose payload is a string.
bool isStringAttribute(const std::uint32_t tag) { return tag == 4 || tag == 5 || tag == 65 || tag == 67; }

/// @brief Records recognized numeric ARM attributes.
void recordAttribute(Aarch64Attributes& attributes, const std::uint32_t tag, const std::uint32_t value) {
    switch (tag) {
    case 6:
        attributes.cpu_arch = value;
        break;
    case 9:
        attributes.thumb_isa_use = value;
        break;
    case 10:
        attributes.fp_arch = value;
        break;
    case 27:
        attributes.hard_fp_use = value;
        break;
    case 28:
        attributes.vfp_args = value;
        break;
    case 34:
        attributes.unaligned_access = value;
        break;
    default:
        break;
    }
}

/**
 * @brief Parses recognized values from the nested `.ARM.attributes` format.
 *
 * Vendor sections contain tagged subsections, which contain ULEB128 tag/value
 * pairs. Unknown values are consumed but not exposed by the initial public API.
 */
void parseArmAttributes(
    const std::span<const std::uint8_t> bytes, Aarch64Attributes& attributes ) {
    if (bytes.empty() || bytes.front() != static_cast<std::uint8_t>('A')) { return; }
    std::size_t cursor = 1;
    while (rangeFits(cursor, 4, bytes.size())) {
        const std::size_t vendor_start = cursor;
        const std::uint32_t vendor_size = readLittle<std::uint32_t>(bytes, cursor);
        if (vendor_size < 5 || !rangeFits(vendor_start, vendor_size, bytes.size())) { return; }
        const std::size_t vendor_end = vendor_start + vendor_size;
        cursor += 4;
        const std::size_t vendor_name_start = cursor;
        if (!skipCString(bytes, cursor, vendor_end)) { return; }
        const std::string_view vendor(
            reinterpret_cast<const char*>(bytes.data() + vendor_name_start), cursor - vendor_name_start - 1 );
        if (vendor != "aeabi") { cursor = vendor_end; continue; }

        while (cursor < vendor_end) {
            const std::size_t subsection_start = cursor;
            std::uint32_t subsection_tag = 0;
            if (!readUleb(bytes, cursor, vendor_end, subsection_tag) || !rangeFits(cursor, 4, vendor_end)) { return; }
            const std::uint32_t subsection_size = readLittle<std::uint32_t>(bytes, cursor);
            if (subsection_size < cursor + 4 - subsection_start || !rangeFits(subsection_start, subsection_size, vendor_end)) { return; }
            const std::size_t subsection_end = subsection_start + subsection_size;
            cursor += 4;
            if (subsection_tag != 1) { cursor = subsection_end; continue; }

            while (cursor < subsection_end) {
                std::uint32_t tag = 0;
                if (!readUleb(bytes, cursor, subsection_end, tag)) { return; }
                if (isStringAttribute(tag)) {
                    const std::size_t string_start = cursor;
                    if (!skipCString(bytes, cursor, subsection_end)) { return; }
                    if (tag == 5) {
                        attributes.cpu_name = std::string(
                            reinterpret_cast<const char*>(bytes.data() + string_start), cursor - string_start - 1 );
                    }
                } else if (tag == 32) {
                    std::uint32_t compatibility = 0;
                    if (!readUleb(bytes, cursor, subsection_end, compatibility) || !skipCString(bytes, cursor, subsection_end)) { return; }
                } else {
                    std::uint32_t value = 0;
                    if (!readUleb(bytes, cursor, subsection_end, value)) { return; }
                    recordAttribute(attributes, tag, value);
                }
            }
        }
        cursor = vendor_end;
    }
}

/**
 * @brief Validates that overlapping PT_LOAD records contain identical bytes.
 *
 * Linkers may emit adjacent or overlapping records; differing bytes at the same
 * physical address would make the load image ambiguous and are rejected.
 */
Result<void> validateFileBackedOverlap(
    const ElfLoadSegment& candidate, const std::vector<ElfLoadSegment>& existing,
    const std::span<const std::uint8_t> file, const std::filesystem::path& path ) {
    const std::uint64_t candidate_end = static_cast<std::uint64_t>(candidate.physical_address)
        + candidate.file_size;
    for (std::size_t index = 0; index < existing.size(); ++index) {
        const ElfLoadSegment& other = existing[index];
        const std::uint64_t other_end = static_cast<std::uint64_t>(other.physical_address)
            + other.file_size;
        const std::uint64_t overlap_start = std::max<std::uint64_t>(candidate.physical_address, other.physical_address);
        const std::uint64_t overlap_end = std::min(candidate_end, other_end);
        if (overlap_start >= overlap_end) { continue; }
        for (std::uint64_t address = overlap_start; address < overlap_end; ++address) {
            const std::size_t candidate_offset = candidate.file_offset
                + static_cast<std::size_t>(address - candidate.physical_address);
            const std::size_t other_offset = other.file_offset
                + static_cast<std::size_t>(address - other.physical_address);
            if (file[candidate_offset] != file[other_offset]) {
                return elfError(
                    path, "PT_LOAD file ranges overlap with different bytes at load address "
                        + hexValue(address) + " (new segment and segment " + std::to_string(index) + ")" );
            }
        }
    }
    return {};
}

/// @brief Formats ELF segment permission flags as RWX text.
std::string permissions(const ElfLoadSegment& segment) {
    std::string result = "---";
    if (segment.readable) result[0] = 'R';
    if (segment.writable) result[1] = 'W';
    if (segment.executable) result[2] = 'X';
    return result;
}
} // namespace

Result<ElfImage> load(
    const std::filesystem::path& path, const std::optional<std::uint32_t> vector_base ) {
    auto bytes = readFile(path);
    if (!bytes) { return bytes.error(); }
    if (bytes.value().size() < 52) { return elfError(path, "file is smaller than an ELF32 header"); }

    ElfImage image;
    image.file_bytes_ = std::move(bytes).value();
    const std::span<const std::uint8_t> file = image.file_bytes_;
    const Record header{file.first(52)};
    if (file[0] != 0x7fU || file[1] != 'E' || file[2] != 'L' || file[3] != 'F') { return elfError(path, "invalid ELF magic"); }
    if (file[4] != 1) return elfError(path, "only ELF32 files are supported");
    if (file[5] != 1) return elfError(path, "only little-endian ELF files are supported");
    if (file[6] != 1) return elfError(path, "unsupported ELF identification version");

    if (header.u16(16) != elf_type_executable) return elfError(path, "ELF is not an executable image");
    if (header.u16(18) != elf_machine_arm) return elfError(path, "ELF machine is not ARM");
    if (header.u32(20) != 1) return elfError(path, "unsupported ELF header version");
    if (header.u16(40) < 52) return elfError(path, "ELF header size is smaller than ELF32 requires");
    const Table programs{header.u32(28), header.u16(42), header.u16(44)};
    const Table section_table{header.u32(32), header.u16(46), header.u16(48)};
    if (programs.count != 0 && programs.stride < 32) {
        return elfError(path, "ELF program-header entry is smaller than ELF32 requires");
    }
    if (!programs.fits(file)) return elfError(path, "ELF program-header table is outside the file");
    image.entry_point_ = header.u32(24);
    image.flags_ = header.u32(36);

    // Program headers are authoritative for loading. Sections are parsed later
    // only for names, symbols, and attributes; stripped ELFs remain loadable.
    for (std::uint16_t index = 0; index < programs.count; ++index) {
        const auto program = programs.at(file, index);
        if (program.u32(0) != program_type_load) continue;
        const auto file_offset = program.u32(4);
        const auto virtual_address = program.u32(8);
        const auto physical_address = program.u32(12);
        const auto file_size = program.u32(16);
        const auto memory_size = program.u32(20);
        const auto segment_flags = program.u32(24);
        if (file_size > memory_size) {
            return elfError(path, "PT_LOAD " + std::to_string(index) + " has p_filesz greater than p_memsz");
        }
        if (!rangeFits(file_offset, file_size, image.file_bytes_.size())) {
            return elfError(path, "PT_LOAD " + std::to_string(index) + " file range is outside the ELF");
        }
        if (!addressRangeFits(physical_address, file_size) || !addressRangeFits(virtual_address, memory_size)) {
            return elfError(path, "PT_LOAD " + std::to_string(index) + " address range wraps 32-bit space");
        }

        // Preserve p_paddr and p_vaddr separately. In a typical MCU image the
        // .data bytes are stored at p_paddr in flash and copied to p_vaddr SRAM
        // by reset code; pre-populating SRAM here would hide startup bugs.
        ElfLoadSegment segment{
            virtual_address, physical_address, memory_size, file_size,
            file_offset, (segment_flags & 4U) != 0, (segment_flags & 2U) != 0,
            (segment_flags & 1U) != 0,
        };
        auto overlap = validateFileBackedOverlap(segment, image.segments_, image.file_bytes_, path);
        if (!overlap) return overlap.error();
        image.segments_.push_back(segment);
    }
    if (image.segments_.empty()) { return elfError(path, "ELF contains no PT_LOAD segments"); }
    std::sort(image.segments_.begin(), image.segments_.end(), [](const auto& left, const auto& right) {
        if (left.physical_address != right.physical_address) { return left.physical_address < right.physical_address; }
        return left.virtual_address < right.virtual_address;
    });

    // Without an override, the first executable file-backed segment is the
    // least surprising vector-table candidate and supports offset applications.
    image.vector_base_ = vector_base.value_or([&image] {
        for (const ElfLoadSegment& segment : image.segments_) {
            if (segment.executable && segment.file_size >= 8) { return segment.physical_address; }
        }
        return image.segments_.front().physical_address;
    }());
    auto vectors = image.readLoadImage(image.vector_base_, 8);
    if (!vectors) { return elfError(path, "vector table is not contained in a file-backed PT_LOAD segment: " + vectors.error().message); }
    const auto vector_bytes = std::span<const std::uint8_t>(vectors.value());
    image.initial_msp_ = readLittle<std::uint32_t>(vector_bytes, 0);
    image.reset_handler_ = readLittle<std::uint32_t>(vector_bytes, 4);

    auto sections = parseSections(file, path, section_table, header.u16(50));
    if (!sections) return sections.error();
    auto symbols = parseSymbols(sections.value(), path);
    if (!symbols) return symbols.error();
    image.symbols_ = std::move(symbols).value();
    for (const Section& section : sections.value()) {
        if (section.name == ".ARM.attributes") parseArmAttributes(section.data, image.attributes_);
    }

    return image;
}

Result<std::vector<std::uint8_t>> ElfImage::readLoadImage(
    const std::uint32_t address, const std::uint32_t size ) const {
    if (!addressRangeFits(address, size)) { return argumentError("requested load-image range wraps 32-bit space"); }
    for (const ElfLoadSegment& segment : segments_) {
        const std::uint64_t segment_end = static_cast<std::uint64_t>(segment.physical_address)
            + segment.file_size;
        const std::uint64_t requested_end = static_cast<std::uint64_t>(address) + size;
        if (address < segment.physical_address || requested_end > segment_end) { continue; }
        const std::size_t offset = segment.file_offset
            + static_cast<std::size_t>(address - segment.physical_address);
        return std::vector<std::uint8_t>(
            file_bytes_.begin() + static_cast<std::ptrdiff_t>(offset), file_bytes_.begin() + static_cast<std::ptrdiff_t>(offset + size) );
    }
    return argumentError("requested range is not file-backed load memory");
}

const ElfSymbol* ElfImage::symbolAtOrBefore(const std::uint32_t address) const noexcept {
    const auto iterator = std::upper_bound(
        symbols_.begin(), symbols_.end(), address, [](const std::uint32_t value, const ElfSymbol& symbol) { return value < symbol.address; }
    );
    if (iterator == symbols_.begin()) { return nullptr; }
    return &*std::prev(iterator);
}

std::string inspect(const ElfImage& image, const std::filesystem::path& path) {
    std::ostringstream output;
    output << "ELF: " << path.string() << '\n' << "class: ELF32\n" << "endian: little\n" << "machine: ARM\n"
           << "entry: " << hex32(image.entryPoint()) << '\n' << "abi: EABI" << ((image.flags() >> 24U) & 0xffU)
           << (image.hardFloatAbi() ? " hard-float" : " soft-float-or-unspecified") << '\n' << "load segments:\n";
    for (const ElfLoadSegment& segment : image.segments()) {
        output << "  vaddr=" << hex32(segment.virtual_address) << " paddr=" << hex32(segment.physical_address)
               << " mem=" << segment.memory_size << " file=" << segment.file_size
               << " offset=" << hex32(segment.file_offset) << " " << permissions(segment) << '\n';
    }
    output << "vector table: " << hex32(image.vectorBase()) << '\n' << "initial MSP: " << hex32(image.initialMsp()) << '\n'
           << "reset handler: " << hex32(image.resetHandler()) << '\n' << "symbols: " << image.symbols().size() << '\n';

    const Aarch64Attributes& attributes = image.armAttributes();
    if (attributes.cpu_name.has_value()) output << "ARM CPU name: " << *attributes.cpu_name << '\n';
    if (attributes.cpu_arch.has_value()) output << "ARM CPU arch tag: " << *attributes.cpu_arch << '\n';
    if (attributes.thumb_isa_use.has_value()) output << "Thumb ISA tag: " << *attributes.thumb_isa_use << '\n';
    if (attributes.fp_arch.has_value()) output << "FP arch tag: " << *attributes.fp_arch << '\n';
    if (attributes.hard_fp_use.has_value()) output << "HardFP use tag: " << *attributes.hard_fp_use << '\n';
    if (attributes.vfp_args.has_value()) output << "VFP args tag: " << *attributes.vfp_args << '\n';
    if (attributes.unaligned_access.has_value()) output << "Unaligned access tag: " << *attributes.unaligned_access << '\n';
    return output.str();
}
} // namespace fil::elf
