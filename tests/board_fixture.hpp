#pragma once

#include "fixture_support.hpp"
#include "fil/sim/board.hpp"

#include <gtest/gtest.h>
#include <memory>
#include <utility>

namespace fil::test {
inline std::unique_ptr<sim::Board> loadFixture() {
    auto board = sim::Board::load(fixtureBoardConfig());
    if (!board) return nullptr;
    return std::move(board.value());
}

class BoardFixture : public ::testing::Test {
protected:
    std::unique_ptr<sim::Board> board = loadFixture();
    void SetUp() override { ASSERT_NE(board, nullptr); }
};
} // namespace fil::test
