#include "matter_door.h"

#include <cinttypes>

#include <app-common/zap-generated/attributes/Accessors.h>
#include <app-common/zap-generated/callback.h>
#include <app/clusters/window-covering-server/window-covering-server.h>
#include <esp_err.h>
#include <esp_log.h>
#include <platform/CHIPDeviceLayer.h>

#include "core/door_mapping.h"
#include "hcp_transport.h"

using namespace esp_matter;
using namespace chip::app::Clusters;
namespace Cover = WindowCovering::Attributes;

static const char TAG[] = "door";
static constexpr chip::System::Clock::Milliseconds32 kReportInterval(100);
// Google Home sends a target for every step while a slider is dragged, up to 0.7 s apart. Following
// each of them would stop and reverse the door several times a second.
static constexpr chip::System::Clock::Milliseconds32 kSettleTime(1000);

// Everything here runs with the CHIP stack locked, which guards these. with_hcp() is only taken
// inside that lock, never the other way round.
static uint16_t cover_id = chip::kInvalidEndpointId;
static uint16_t light_id = chip::kInvalidEndpointId;
static door::Reported reported;
static uint16_t wanted_100ths; // last target from a controller

static void move_to_wanted(chip::System::Layer *, void *)
{
    ESP_LOGI(TAG, "command: go to %d %%", door::percentOpen(wanted_100ths));
    with_hcp([](hcp::Engine &engine, uint32_t now_ms) {
        door::noteControllerTarget(reported, wanted_100ths, now_ms);
        engine.setPosition(door::percentOpen(wanted_100ths), now_ms);
    });
}

// The SDK calls these for commands only, not for attribute changes.
class DoorDelegate : public WindowCovering::Delegate {
    CHIP_ERROR HandleMovement(WindowCovering::WindowCoveringType) override
    {
        chip::app::DataModel::Nullable<uint16_t> target; // set by the SDK just before
        Cover::TargetPositionLiftPercent100ths::Get(cover_id, target);
        VerifyOrReturnError(!target.IsNull(), CHIP_ERROR_INCORRECT_STATE);
        wanted_100ths = target.Value();
        chip::System::Layer &layer = chip::DeviceLayer::SystemLayer();
        if (wanted_100ths == WC_PERCENT100THS_MIN_OPEN ||
            wanted_100ths == WC_PERCENT100THS_MAX_CLOSED) {
            layer.CancelTimer(move_to_wanted, nullptr);
            move_to_wanted(nullptr, nullptr);
            return CHIP_NO_ERROR;
        }
        with_hcp([](hcp::Engine &, uint32_t now_ms) {
            door::noteControllerTarget(reported, wanted_100ths, now_ms);
        });
        return layer.StartTimer(kSettleTime, move_to_wanted, nullptr); // restarts a running timer
    }

    CHIP_ERROR HandleStopMotion() override
    {
        ESP_LOGI(TAG, "command: stop");
        chip::DeviceLayer::SystemLayer().CancelTimer(move_to_wanted, nullptr);
        with_hcp([](hcp::Engine &engine, uint32_t now_ms) {
            engine.stop(now_ms);
            // The SDK sets the target to the current position after this.
            door::noteControllerTarget(reported, reported.current, now_ms);
        });
        return CHIP_NO_ERROR;
    }
};

// Replaces the SDK's weak default, which would derive OperationalStatus from target and position.
// Only the drive knows whether the door moves.
void MatterWindowCoveringClusterServerAttributeChangedCallback(const chip::app::ConcreteAttributePath &path)
{
    if (path.mAttributeId == Cover::Mode::Id) {
        WindowCovering::PostAttributeChange(path.mEndpointId, path.mAttributeId);
    }
}

esp_err_t matter_door_on_attribute(attribute::callback_type_t type, uint16_t endpoint_id, uint32_t cluster_id,
                                   uint32_t attribute_id, esp_matter_attr_val_t *val, void *)
{
    if (type == attribute::PRE_UPDATE && endpoint_id == light_id && cluster_id == OnOff::Id &&
        attribute_id == OnOff::Attributes::OnOff::Id) {
        ESP_LOGI(TAG, "command: light %s", val->val.b ? "on" : "off");
        with_hcp([&](hcp::Engine &engine, uint32_t now_ms) {
            door::noteControllerLight(reported, val->val.b, now_ms);
            engine.setLight(val->val.b, now_ms);
        });
    }
    return ESP_OK;
}

// attribute::report() is attribute::update() without the attribute callback, so a reported lamp
// state cannot come back as a command.
static void report(uint16_t endpoint_id, uint32_t cluster_id, uint32_t attribute_id, esp_matter_attr_val_t val)
{
    attribute::report(endpoint_id, cluster_id, attribute_id, &val); // logs errors itself
}

static void report_changes(chip::System::Layer *layer, void *)
{
    static uint32_t foreign_stops = 0;
    uint32_t stops = 0;
    uint32_t report_gap_ms = 0;
    const door::Updates updates = with_hcp([&](hcp::Engine &engine, uint32_t now_ms) {
        stops = engine.status().foreignStops;
        report_gap_ms = engine.status().reportGapMs;
        return door::diff(engine.status(), reported, now_ms);
    });
    if (stops != foreign_stops) { // somebody at the door: a target still waiting must not start it again
        foreign_stops = stops;
        ESP_LOGI(TAG, "stopped by a button or remote");
        layer->CancelTimer(move_to_wanted, nullptr);
    }
    if (updates.current) {
        report(cover_id, WindowCovering::Id, Cover::CurrentPositionLiftPercent100ths::Id,
               esp_matter_nullable_uint16(*updates.current));
    }
    if (updates.target) {
        report(cover_id, WindowCovering::Id, Cover::TargetPositionLiftPercent100ths::Id,
               esp_matter_nullable_uint16(*updates.target));
    }
    if (updates.opStatus) {
        const int percent = door::percentOpen(reported.current.value_or(0));
        if (*updates.opStatus == 0) {
            ESP_LOGI(TAG, "stands at %d %%, reports were up to %" PRIu32 " ms apart", percent, report_gap_ms);
        } else {
            ESP_LOGI(TAG, "%s at %d %%", *updates.opStatus == 5 ? "opens" : "closes", percent);
        }
        report(cover_id, WindowCovering::Id, Cover::OperationalStatus::Id, esp_matter_bitmap8(*updates.opStatus));
    }
    if (updates.light) {
        ESP_LOGI(TAG, "light %s", *updates.light ? "on" : "off");
        report(light_id, OnOff::Id, OnOff::Attributes::OnOff::Id, esp_matter_bool(*updates.light));
    }
    SuccessOrDie(layer->StartTimer(kReportInterval, report_changes, nullptr));
}

void matter_door_init(uint16_t cover_endpoint, uint16_t light_endpoint)
{
    static DoorDelegate delegate;
    lock::ScopedChipStackLock lock(portMAX_DELAY);
    cover_id = cover_endpoint;
    light_id = light_endpoint;
    // A moving door would write every position to flash.
    ESP_ERROR_CHECK(attribute::set_deferred_persistence(
        attribute::get(cover_id, WindowCovering::Id, Cover::CurrentPositionLiftPercent100ths::Id)));
    WindowCovering::SetDefaultDelegate(cover_id, &delegate);
    report_changes(&chip::DeviceLayer::SystemLayer(), nullptr);
}
