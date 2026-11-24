#pragma once

// Deterministic SIL harness: the Sitara core, the micro core, the in-memory CAN
// bus, a fake algorithm and a motor model, all driven by one 1 ms tick. There
// is no wall-clock time anywhere. Module time = ticks + time_offset, so a
// scenario can start just before the 2^32 ms wrap.

#include "FakeAlgorithm.hpp"
#include "InMemoryCanBus.hpp"
#include "MicroApp.hpp"
#include "MotorModel.hpp"
#include "SitaraApp.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>

namespace omni::sil {

class SilRig {
public:
    static constexpr uint8_t MICRO_BOOT_ID = 1;

    explicit SilRig(uint32_t time_offset = 0)
        : now(time_offset), algo(model), micro(bus.port(sim::Node::Micro), MICRO_BOOT_ID)
    {
        restartSitara(1);
    }

    // A fresh Sitara (new boot ID, counters back to 0); the plant and the micro keep running.
    void restartSitara(uint8_t boot_id)
    {
        sitara.reset();
        sitara = std::make_unique<sitara::SitaraApp>(algo, bus.port(sim::Node::Sitara), boot_id);
    }

    // One millisecond: micro first (RX, sensor, tasks), then the Sitara cycle.
    void tick()
    {
        for (const can::Frame& f : bus.collect(sim::Node::Micro, now)) {
            micro.onCanFrame(f, now);
        }
        if (sensor_running) {
            micro.onSensorSample(now, model.measuredCurrentRms() * sensor_scale_current,
                                 model.speedRpm() * sensor_scale_speed, sensors_ok);
        }
        if (ticks % 10U == 0U) {
            micro.task10ms(now);
        }
        if (ticks % 100U == 0U) {
            micro.task100ms(now);
        }
        for (const can::Frame& f : bus.collect(sim::Node::Sitara, now)) {
            sitara->onCanFrame(f, now);
        }
        if (th_active && ticks % 100U == 0U) {
            sitara->onTargetCommand(th_command, now);
        }
        sitara->cycle(now);
        writeTraceRow();
        ++now;
        ++ticks;
    }

    // Opt-in CSV trace, one row per ms, for tools/plot_sil.py. Writes only when
    // OMNI_SIL_TRACE_DIR is set, so normal test runs produce no files.
    void traceTo(const char* scenario)
    {
        const char* dir = std::getenv("OMNI_SIL_TRACE_DIR");
        if (dir == nullptr) {
            return;
        }
        trace_ = std::make_unique<std::ofstream>(std::string(dir) + "/" + scenario + ".csv");
        *trace_ << "t_ms,sm_state,drive_iq_a,reported_rms_a,measured_rms_a,lamp,cur_monitor,disable_req,"
                   "output_disabled,process_data,latched_faults\n";
    }

    void run(uint32_t ms)
    {
        for (uint32_t i = 0; i < ms; ++i) {
            tick();
        }
    }

    // Runs until `pred` is true or `limit_ms` elapse; returns whether it became true.
    template <typename Pred>
    bool runUntil(Pred pred, uint32_t limit_ms)
    {
        for (uint32_t i = 0; i < limit_ms; ++i) {
            if (pred()) {
                return true;
            }
            tick();
        }
        return pred();
    }

    // Target Handler: repeats `cmd` every 100 ms (the real cadence).
    void startTargetHandler(const sitara::TargetCommand& cmd)
    {
        th_command = cmd;
        th_active = true;
    }
    void stopTargetHandler() { th_active = false; }
    void setTargetCommand(const sitara::TargetCommand& cmd) { th_command = cmd; }

    // ---- Scenario helpers -------------------------------------------------------------
    bool bootToStandby()
    {
        return runUntil([&] { return sitara->state() == can::SmState::Standby; }, 1000);
    }
    bool toRunningTorque(float amps)
    {
        if (!bootToStandby()) {
            return false;
        }
        startTargetHandler({static_cast<uint8_t>(can::OpMode::Torque), 1, static_cast<int16_t>(amps * 100.0F), 0});
        return runUntil([&] { return sitara->state() == can::SmState::Running && std::fabs(model.iq() - amps) < 0.05F; }, 3000);
    }
    bool toRunningSpeed(float rpm)
    {
        if (!bootToStandby()) {
            return false;
        }
        startTargetHandler({static_cast<uint8_t>(can::OpMode::Speed), 1, 0, static_cast<int16_t>(rpm)});
        return runUntil([&] { return sitara->state() == can::SmState::Running && std::fabs(model.speedRpm() - rpm) < rpm * 0.02F; },
                        5000);
    }
    bool faultLatched(sitara::FaultId f) const
    {
        return (sitara->stateMachine().latchedFaults() & sitara::faultBit(f)) != 0U;
    }

    uint32_t now = 0;
    uint32_t ticks = 0;
    bool sensors_ok = true;
    bool sensor_running = true;
    float sensor_scale_current = 1.0F;
    float sensor_scale_speed = 1.0F;

    sim::MotorModel model;
    sim::FakeAlgorithm algo;
    sim::InMemoryCanBus bus;
    std::unique_ptr<sitara::SitaraApp> sitara;
    micro::MicroApp micro;

private:
    void writeTraceRow()
    {
        if (!trace_) {
            return;
        }
        const auto& sm = sitara->lastSmOutputs();
        *trace_ << ticks << ',' << static_cast<int>(sitara->state()) << ',' << model.iq() << ','
                << model.measuredCurrentRms() << ',' << model.measuredCurrentRms() * sensor_scale_current << ','
                << (micro.lampRequested() ? 1 : 0) << ',' << static_cast<int>(micro.currentMonitor().state()) << ','
                << ((sm.algo_cmd.flags & sitara::ALGO_FLAG_DISABLE) != 0U ? 1 : 0) << ','
                << ((sitara->lastAlgoOutputs().actuals.flags & sitara::DRIVE_FLAG_OUTPUT_DISABLED) != 0U ? 1 : 0)
                << ',' << (algo.processDataEnabled() ? 1 : 0) << ',' << sitara->stateMachine().latchedFaults() << '\n';
    }

    std::unique_ptr<std::ofstream> trace_;
    bool th_active = false;
    sitara::TargetCommand th_command{0, 0, 0, 0};
};

} // namespace omni::sil
