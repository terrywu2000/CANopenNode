/**
 * @file Dynamically loaded CANopen slave with an external simulated motor.
 * @copyright 2026 CANopenNode contributors
 */
#include "../app/runner.hpp"
#include "simulator.hpp"

namespace {
void modsim_usage(std::ostream& out) {
    out << "Usage: xnet_canopen_modsim --lib <shared-library> --config <runner.json>"
           " [--motor <motor.json>] [--duration <positive-integer-seconds>] [--debug]\n"
           "External single-axis PP slave; master controls NMT and motion. Software only.\n"
           "--debug prints the status snapshot every 500 ms, even when unchanged.\n";
}

const char* pds_name(uint32_t state) {
    switch (state) {
        case XNET_CO_PDS_NOT_READY: return "NOT_READY";
        case XNET_CO_PDS_SWITCH_ON_DISABLED: return "SWITCH_ON_DISABLED";
        case XNET_CO_PDS_READY_TO_SWITCH_ON: return "READY_TO_SWITCH_ON";
        case XNET_CO_PDS_SWITCHED_ON: return "SWITCHED_ON";
        case XNET_CO_PDS_OPERATION_ENABLED: return "OPERATION_ENABLED";
        case XNET_CO_PDS_QUICK_STOP_ACTIVE: return "QUICK_STOP_ACTIVE";
        case XNET_CO_PDS_FAULT_REACTION_ACTIVE: return "FAULT_REACTION_ACTIVE";
        case XNET_CO_PDS_FAULT: return "FAULT";
        default: return "UNKNOWN";
    }
}
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        modsim_usage(std::cout);
        return EXIT_SUCCESS;
    }
    try {
        const auto options = parse_options(argc, argv, true);
        const auto config = read_config(options.config);
        const auto parameters = modsim::read_parameters(options.motor);
        std::ifstream model_file(config.model);
        if (!model_file) throw std::runtime_error("cannot open CANopen model");
        const auto model_json = nlohmann::json::parse(model_file);
        if (!model_json.contains("drive_402") || model_json.at("drive_402").at("model") != "external"
            || model_json.at("drive_402").at("profile") != "PP")
            throw std::runtime_error("modsim requires drive_402.model=external and profile=PP");
        if (std::signal(SIGINT, request_shutdown) == SIG_ERR || std::signal(SIGTERM, request_shutdown) == SIG_ERR)
            throw std::runtime_error("cannot install signal handlers");
#ifndef _WIN32
        if (std::signal(SIGPIPE, SIG_IGN) == SIG_ERR) throw std::runtime_error("cannot ignore SIGPIPE");
#endif
        Library library(options.library);
        const Api api(library);
        const auto get_system_status = library.resolve<decltype(&xnet_canopen_get_system_status_v1)>(
            "xnet_canopen_get_system_status_v1");
        const auto read_od = library.resolve<decltype(&xnet_canopen_read_od)>("xnet_canopen_read_od");
        const modsim::ExchangeApi exchange{
            library.resolve<decltype(&xnet_canopen_get_motor_drive_endpoint)>("xnet_canopen_get_motor_drive_endpoint"),
            library.resolve<decltype(&motor_drive_open_v1)>("motor_drive_open_v1"),
            library.resolve<decltype(&motor_drive_read_v1)>("motor_drive_read_v1"),
            library.resolve<decltype(&motor_drive_submit_v1)>("motor_drive_submit_v1"),
            library.resolve<decltype(&motor_drive_heartbeat_v1)>("motor_drive_heartbeat_v1"),
            library.resolve<decltype(&motor_drive_close_v1)>("motor_drive_close_v1"),
            api.stop, api.get_last_error};
        Device device(api, library);
        bool ok = false;
        try {
            bool has_error_code = false;
            for (const auto& object : model_json.at("objects")) {
                const auto& index = object.at("index");
                if (index.is_string() && std::stoul(index.get<std::string>(), nullptr, 0) == 0x603f) {
                    has_error_code = true;
                    break;
                }
            }
            if (!api.check(api.create(&device.handle), "create", device.handle))
                throw std::runtime_error("device creation failed");
            device.initialize_attempted = true;
            if (!api.check(api.initialize(device.handle, config.interface_name.c_str(), config.model.string().c_str(),
                    config.persistence.string().c_str()), "initialize", device.handle))
                throw std::runtime_error("device initialization failed");
            device.initialized = true;
            modsim::Simulator simulator(exchange, device.handle, parameters);
            if (!api.check(api.start(device.handle), "start", device.handle))
                throw std::runtime_error("device start failed");
            simulator.start();
            std::cerr << "External PP slave: interface=" << config.interface_name << " model=" << config.model
                      << " persistence=" << config.persistence << " period_us=" << parameters.period_us
                      << "\nSoftware simulation only; use exclusive interface/persistence access."
                      << "\nSaved LSS settings may override node/bitrate. Native log path is fixed at library build time.\n";
            const auto begin = Clock::now();
            auto next = begin;
            std::string previous_snapshot;
            while (!shutdown_signal && (!options.duration_seconds
                    || Clock::now() - begin < std::chrono::seconds(options.duration_seconds))) {
                if (simulator.failed()) throw std::runtime_error("external model thread failed");
                if (Clock::now() >= next) {
                    xnet_canopen_system_status_v1 system_status{};
                    if (!api.check(get_system_status(device.handle, &system_status, sizeof(system_status)),
                                   "get_system_status_v1", device.handle))
                        throw std::runtime_error("cannot read system status");
                    const auto& status = system_status.communication;
                    if (status.runtime_state != XNET_CO_RUNTIME_RUNNING)
                        throw std::runtime_error("native runtime is no longer running");
                    if (!system_status.drive_valid)
                        throw std::runtime_error("DS402 status is unavailable");

                    uint8_t controlword_bytes[2]{};
                    uint32_t controlword_size = 0;
                    if (!api.check(read_od(device.handle, 0x6040, 0, controlword_bytes,
                                           sizeof(controlword_bytes), &controlword_size),
                                   "read OD 0x6040:00", device.handle))
                        throw std::runtime_error("cannot read DS402 controlword");
                    if (controlword_size != sizeof(controlword_bytes))
                        throw std::runtime_error("unexpected DS402 controlword size");
                    const uint16_t controlword = static_cast<uint16_t>(
                        controlword_bytes[0] | (uint16_t(controlword_bytes[1]) << 8));

                    uint16_t error_code = 0;
                    if (has_error_code) {
                        uint8_t error_code_bytes[2]{};
                        uint32_t error_code_size = 0;
                        if (!api.check(read_od(device.handle, 0x603F, 0, error_code_bytes,
                                               sizeof(error_code_bytes), &error_code_size),
                                       "read OD 0x603F:00", device.handle))
                            throw std::runtime_error("cannot read DS402 error code");
                        if (error_code_size != sizeof(error_code_bytes))
                            throw std::runtime_error("unexpected DS402 error-code size");
                        error_code = static_cast<uint16_t>(
                            error_code_bytes[0] | (uint16_t(error_code_bytes[1]) << 8));
                    }

                    const auto state = simulator.snapshot();
                    std::ostringstream snapshot;
                    snapshot << "runtime_state=" << runtime_name(status.runtime_state) << '(' << status.runtime_state << ')'
                             << " nmt_state=" << nmt_name(status.nmt_state) << '(' << status.nmt_state << ')'
                             << " active_node_id=" << status.active_node_id << " pending_node_id=" << status.pending_node_id
                             << " active_bitrate_kbps=" << status.active_bitrate_kbps
                             << " pending_bitrate_kbps=" << status.pending_bitrate_kbps
                             << " can_error_status=0x" << std::hex << std::setfill('0') << std::setw(8)
                             << status.can_error_status << std::dec
                             << " node_guarding_timeout=" << status.node_guarding_timeout
                             << " reset_node_count=" << status.reset_node_count
                             << " reset_communication_count=" << status.reset_communication_count
                             << " can_state_raw=0x" << std::hex << std::setw(8) << status.can_state_raw << std::dec
                             << " can_state_valid=" << status.can_state_valid
                             << " ds402_state=" << pds_name(system_status.pds_state) << '(' << system_status.pds_state << ')'
                             << " controlword=0x" << std::hex << std::setw(4) << controlword
                             << " statusword=0x" << std::setw(4) << system_status.statusword
                             << " error_code=";
                    if (has_error_code) snapshot << "0x" << std::setw(4) << error_code;
                    else snapshot << "not_configured";
                    snapshot << std::dec << std::setfill(' ')
                             << " epoch=" << state.command.token.epoch
                             << " action=" << state.command.action
                             << " action_seq=" << state.command.token.action_seq
                             << " demand_rad=" << state.command.demand_position_rad
                             << " actual_rad=" << state.feedback.actual_position_rad
                             << " velocity_rad_s=" << state.feedback.actual_velocity_rad_s
                             << " fault_class=" << state.feedback.fault_class
                             << " rejected=" << state.rejected
                             << " overruns=" << state.overruns;
                    if (options.debug) {
                         snapshot << " accepted=" << state.accepted;
                    }
                    const auto current_snapshot = snapshot.str();
                    if (options.debug || current_snapshot != previous_snapshot) {
                        std::cout << timestamp() << " modsim " << current_snapshot << std::endl;
                        if (!std::cout) throw std::runtime_error("cannot write model status");
                    }
                    previous_snapshot = current_snapshot;
                    next = Clock::now() + std::chrono::milliseconds(500);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            if (shutdown_signal) std::cerr << "Shutdown requested by signal " << shutdown_signal << ".\n";
            ok = simulator.stop();
            const auto state = simulator.snapshot();
            std::cerr << "Model stopped: accepted=" << state.accepted << " rejected=" << state.rejected
                      << " epochs=" << state.epochs << '\n';
            if (state.accepted == 0) {
                std::cerr << "No external feedback was accepted.\n";
                ok = false;
            }
        } catch (const std::exception& error) {
            std::cerr << "Error: " << error.what() << '\n';
            api.diagnostic(device.handle);
        }
        const bool clean = device.cleanup();
        const bool unloaded = library.close();
        return ok && clean && unloaded ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        modsim_usage(std::cerr);
        return EXIT_FAILURE;
    }
}
