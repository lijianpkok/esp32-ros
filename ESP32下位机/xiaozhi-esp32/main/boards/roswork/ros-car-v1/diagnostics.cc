#include "diagnostics.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>

#include <esp_log.h>
#include <esp_psram.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_wifi.h>

#include "application.h"
#include "config.h"
#include "device_state_machine.h"

namespace {

constexpr char Tag[] = "RosCarDiagnostics";

}  // namespace

Diagnostics::Diagnostics() : boot_id_(esp_random()) {}

void Diagnostics::RecordNetworkEvent(NetworkEvent event) {
    switch (event) {
        case NetworkEvent::Scanning:
            wifi_event_ = "scanning";
            break;
        case NetworkEvent::Connecting:
            wifi_event_ = "connecting";
            break;
        case NetworkEvent::Connected:
            wifi_event_ = "connected";
            break;
        case NetworkEvent::Disconnected:
            wifi_event_ = "disconnected";
            ++wifi_disconnects_;
            break;
        case NetworkEvent::WifiConfigModeEnter:
            wifi_event_ = "config_ap";
            break;
        case NetworkEvent::WifiConfigModeExit:
            wifi_event_ = "config_exited";
            break;
        default:
            break;
    }
}

void Diagnostics::StartServer() {
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
    const httpd_uri_t diagnostics = {
        .uri = "/diagnostics",
        .method = HTTP_GET,
        .handler = HandleRequest,
        .user_ctx = this,
    };
    const auto result = chat.Start(diagnostics, codec_ready, boot_id_);
#else
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = DiagnosticsHttpPort;
    config.ctrl_port = ESP_HTTPD_DEF_CTRL_PORT + 1;  // The provisioning server uses the default.
    config.max_open_sockets = 2;
    config.max_uri_handlers = 9;
    config.lru_purge_enable = true;

    httpd_handle_t server = nullptr;
    esp_err_t result = httpd_start(&server, &config);
    if (result == ESP_OK) {
        httpd_uri_t diagnostics = {};
        diagnostics.uri = "/diagnostics";
        diagnostics.method = HTTP_GET;
        diagnostics.handler = HandleRequest;
        diagnostics.user_ctx = this;
        result = httpd_register_uri_handler(server, &diagnostics);
        if (result != ESP_OK) {
            httpd_stop(server);
        } else {
            const auto audio_test_result =
                audio_test.Register(server, codec_ready, local_playback_tests);
            if (audio_test_result != ESP_OK) {
                ESP_LOGW(Tag, "Audio test failed to start: %s", esp_err_to_name(audio_test_result));
            }
        }
    }
#endif
    if (result != ESP_OK) {
        ESP_LOGW(Tag, "Diagnostics server failed: %s", esp_err_to_name(result));
    }
}

esp_err_t Diagnostics::HandleRequest(httpd_req_t* request) {
    auto& status = *static_cast<Diagnostics*>(request->user_ctx);
    const auto reset = esp_reset_reason();
    const auto state = Application::GetInstance().GetDeviceState();
    wifi_ap_record_t ap_info = {};
    char rssi[8] = "null";
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        snprintf(rssi, sizeof(rssi), "%d", ap_info.rssi);
    }

    char body[768];
    const int length = snprintf(
        body, sizeof(body),
        "{\"schema\":1,\"board\":\"ros-car-v1\",\"boot_id\":\"%08" PRIx32
        "\",\"uptime_ms\":%" PRId64
        ",\"reset_reason\":\"%s\",\"psram_bytes\":%zu,"
        "\"wifi_event\":\"%s\",\"wifi_disconnects\":%" PRIu32
        ",\"rssi_dbm\":%s,"
        "\"i2c_bus\":\"%s\",\"es8311\":\"%s\",\"es7210\":\"%s\",\"codec_ready\":%s,"
        "\"app_state\":\"%s\",\"boot_presses\":%" PRIu32 ",\"local_playback_tests\":%" PRIu32
        ",\"mic_calls\":%" PRIu32 ",\"mic_nonzero_blocks\":%" PRIu32 ",\"mic_peak\":%" PRIu32
        ",\"mic_reads_ok\":%" PRIu32 ",\"mic_read_errors\":%" PRIu32 ",\"mic_last_read_result\":%d"
        ",\"mic_slot_peaks\":[%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "]"
        ",\"playback_blocks\":%" PRIu32 ",\"audio_mode\":\"%s\",\"mclk_test_running\":%s,"
        "\"mclk_test_result\":\"%s\",\"mclk_target_hz\":%u,\"mic_capture_running\":%s}\n",
        status.boot_id_, esp_timer_get_time() / 1000, Board::ResetReasonName(reset),
        esp_psram_get_size(), status.wifi_event_.load(), status.wifi_disconnects_.load(), rssi,
        AudioMclkTest ? "skipped" : esp_err_to_name(status.i2c_result),
        AudioMclkTest ? "skipped" : esp_err_to_name(status.es8311_result),
        AudioMclkTest ? "skipped" : esp_err_to_name(status.es7210_result),
        status.codec_ready ? "true" : "false",
        DeviceStateMachine::GetStateName(state), status.boot_presses.load(),
        status.local_playback_tests.load(), status.mic_calls.load(),
        status.mic_nonzero_blocks.load(), status.mic_peak.load(), status.mic_reads_ok.load(),
        status.mic_read_errors.load(), status.mic_last_read_result.load(),
        status.mic_slot_peaks[0].load(), status.mic_slot_peaks[1].load(),
        status.mic_slot_peaks[2].load(), status.mic_slot_peaks[3].load(),
        status.playback_blocks.load(), AudioMclkTest ? "mclk_test" : AudioRxOnly ? "rx_only" : "duplex",
        status.mclk_test_running ? "true" : "false", esp_err_to_name(status.mclk_test_result.load()),
        AudioMclkTest ? AudioSampleRate * AudioMclkMultiplier : 0U,
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
        "false");
#else
        status.audio_test.IsCapturing() ? "true" : "false");
#endif
    if (length < 0 || static_cast<size_t>(length) >= sizeof(body)) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Diagnostics response overflow");
    }
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, body, length);
}

DiagnosticAudioCodec::DiagnosticAudioCodec(i2c_master_bus_handle_t i2c_bus,
                                           Diagnostics& diagnostics)
    : BoxAudioCodec(i2c_bus, AudioSampleRate, AudioSampleRate, AudioMclk, AudioBclk, AudioWs,
                    AudioDout, AudioDin, GPIO_NUM_NC, Es8311Address << 1, Es7210Address << 1,
                    false, 30.0f, -1, 0.0f, 5.0f, AudioRxOnly),
      diagnostics_(diagnostics) {}

bool DiagnosticAudioCodec::InputData(std::vector<int16_t>& data) {
    ++diagnostics_.mic_calls;
    const bool result = BoxAudioCodec::InputData(data);
#ifndef CONFIG_ROS_CAR_V1_INTEGRATED
    if (result) {
        diagnostics_.audio_test.OnSamples(data, interleaved_input_.data());
    }
#endif
    return result;
}

uint16_t DiagnosticAudioCodec::InputSlotMask() const {
    return 0x0f;  // Capture all four slots to separate slot selection from a silent bus.
}

int DiagnosticAudioCodec::Read(int16_t* dest, int samples) {
    constexpr size_t Slots = AudioTdmSlots;
    interleaved_input_.resize(samples * Slots);
    // The data adapter can supply zeros during a clock reconfiguration.
    std::fill(interleaved_input_.begin(), interleaved_input_.end(), 0);
    const int result = ReadInputSamples(interleaved_input_.data(), interleaved_input_.size());
    diagnostics_.mic_last_read_result = result;
    if (result != ESP_CODEC_DEV_OK) {
        ++diagnostics_.mic_read_errors;
        return 0;
    }
    ++diagnostics_.mic_reads_ok;

    std::array<uint32_t, Slots> peaks{};
    for (int i = 0; i < samples; ++i) {
        const int16_t* frame = interleaved_input_.data() + i * Slots;
        dest[i] = frame[0];
        for (size_t slot = 0; slot < Slots; ++slot) {
            const auto peak = static_cast<uint32_t>(std::abs(static_cast<int>(frame[slot])));
            peaks[slot] = std::max(peaks[slot], peak);
        }
    }
    for (size_t slot = 0; slot < Slots; ++slot) {
        auto& maximum = diagnostics_.mic_slot_peaks[slot];
        maximum = std::max(maximum.load(), peaks[slot]);
    }
    diagnostics_.mic_peak = peaks[0];
    if (peaks[0] != 0) {
        ++diagnostics_.mic_nonzero_blocks;
    }
    return samples;
}

void DiagnosticAudioCodec::OutputData(std::vector<int16_t>& data) {
    if (!AudioRxOnly && !data.empty()) {
        ++diagnostics_.playback_blocks;
    }
    BoxAudioCodec::OutputData(data);
}
