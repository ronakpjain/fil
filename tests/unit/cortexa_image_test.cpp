#include "fil/cortexa/image.hpp"

#include <gtest/gtest.h>
#include <sstream>
#include <vector>

namespace fil::cortexa {
namespace {
TEST(CortexAImageTest, ReservesBssBeforeInitrdAndSeparatesDeviceTree) {
    std::string image(64, '\0');
    image.replace(56, 4, "ARMd");
    image[10] = 8;
    image[18] = 16;
    std::istringstream kernel(image), initrd("abc");
    std::vector<std::uint8_t> ram(4U << 20);
    BootLayout layout;
    ASSERT_TRUE(loadImage(kernel, &initrd, ram, layout));
    EXPECT_EQ(layout.entry, ram_base + 0x80000);
    EXPECT_EQ(layout.initrd_start, ram_base + 0x180000);
    EXPECT_EQ(layout.initrd_end, layout.initrd_start + 3);
    EXPECT_EQ(layout.dtb, ram_base + 0x200000);
    EXPECT_EQ(ram[0x80038], 'A');
    EXPECT_EQ(ram[0x180002], 'c');
}

TEST(CortexAImageTest, RejectsBadMagicAndOverflowingReservation) {
    std::string image(64, '\0');
    image[18] = 1;
    std::vector<std::uint8_t> ram(4U << 20);
    BootLayout layout;
    std::istringstream invalid(image);
    EXPECT_FALSE(loadImage(invalid, nullptr, ram, layout));
    image.replace(56, 4, "ARMd");
    image[23] = static_cast<char>(255);
    std::istringstream oversized(image);
    EXPECT_FALSE(loadImage(oversized, nullptr, ram, layout));
}
} // namespace
} // namespace fil::cortexa
