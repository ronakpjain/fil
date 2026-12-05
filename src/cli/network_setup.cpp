#include "network_setup.hpp"

#include "fil/sim/world.hpp"

#include <algorithm>
#include <cstddef>
#include <memory>
#include <ostream>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

namespace fil::cli::detail {

std::vector<std::string> expectationRecordTypes(
    const std::vector<sim::ExpectationCheck>& expectations
) {
    std::vector<std::string> types{
        "expectation_pending", "expectation_pass", "expectation_fail", "expectation_incomplete",
    };
    const auto add = [&](const std::string_view type) {
        if (std::find(types.begin(), types.end(), type) == types.end()) types.emplace_back(type);
    };
    for (const auto& check : expectations) {
        std::visit([&](const auto& specific) {
            using Specific = std::decay_t<decltype(specific)>;
            add(std::is_same_v<Specific, sim::CanExpectation> ? "can_tx" : "gpio_output");
        }, check.expectation);
    }
    return types;
}

Result<void> scheduleConfiguredStimuli(
    const config::NetworkConfig& network,
    sim::World& world,
    std::vector<sim::ExpectationCheck>& expectations
) {
    for (std::size_t stimulus_index = 0; stimulus_index < network.stimulus_paths.size(); ++stimulus_index) {
        const std::filesystem::path& path = network.stimulus_paths[stimulus_index];
        auto script = sim::loadStimulusScript(path);
        if (!script) return script.error();
        auto scheduled = sim::scheduleStimulusScript(script.value(), world);
        if (!scheduled) return scheduled.error();
        for (std::size_t index = 0; index < script.value().expect.size(); ++index) {
            expectations.push_back(sim::ExpectationCheck{
                script.value().name, index, script.value().expect[index], stimulus_index
            });
        }
    }
    return {};
}

NetworkSessionLoad loadNetworkSession(
    const config::NetworkConfig& network,
    const bool strict_mmio,
    std::ostream& err
) {
    NetworkSessionLoad load;
    auto world = sim::World::load(network, strict_mmio);
    if (!world) {
        err << "fil: " << formatError(world.error()) << '\n';
        load.exit_code = world.error().category == ErrorCategory::config
            ? ExitCode::config_error : ExitCode::runtime_error;
        return load;
    }

    std::vector<sim::ExpectationCheck> expectations;
    auto scheduled = scheduleConfiguredStimuli(network, *world.value(), expectations);
    if (!scheduled) {
        err << "fil: " << formatError(scheduled.error()) << '\n';
        load.exit_code = ExitCode::config_error;
        return load;
    }

    load.session.emplace(NetworkSession{
        std::move(world).value(), std::move(expectations)
    });
    return load;
}

Result<config::NetworkConfig> loadNetworkView(const std::filesystem::path& path) {
    auto network = config::loadNetworkConfig(path);
    if (network) return network;

    auto board = config::loadBoardConfig(path);
    if (!board) return network.error();

    config::NetworkConfig synthesized;
    synthesized.name = board.value().name;
    synthesized.source_path = board.value().source_path;
    for (const config::CanControllerConfig& controller : board.value().can) {
        const bool seen = std::any_of(
            synthesized.buses.begin(), synthesized.buses.end(),
            [&](const config::CanBusConfig& bus) { return bus.name == controller.bus; }
        );
        if (seen) continue;
        config::CanBusConfig bus;
        bus.name = controller.bus;
        synthesized.buses.push_back(std::move(bus));
    }
    synthesized.board_paths.push_back(board.value().source_path);
    return synthesized;
}

} // namespace fil::cli::detail
