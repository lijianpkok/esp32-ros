#pragma once

#include <array>
#include <atomic>

#include <driver/i2c_master.h>
#include <esp_http_server.h>

#include "board.h"
#include "codecs/box_audio_codec.h"
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
#include "paired_chat.h"
#else
#include "audio_test.h"
#endif

class Diagnostics {
public:
    Diagnostics();

    esp_err_t i2c_result = ESP_ERR_INVALID_STATE;
    esp_err_t es8311_result = ESP_ERR_INVALID_STATE;
    esp_err_t es7210_result = ESP_ERR_INVALID_STATE;
    std::atomic<bool> codec_ready{false};
    std::atomic<uint32_t> boot_presses{0};
    std::atomic<uint32_t> local_playback_tests{0};
    std::atomic<uint32_t> mic_calls{0};
    std::atomic<uint32_t> mic_nonzero_blocks{0};
    std::atomic<uint32_t> mic_peak{0};
    std::atomic<uint32_t> mic_reads_ok{0};
    std::atomic<uint32_t> mic_read_errors{0};
    std::atomic<int> mic_last_read_result{0};
    std::array<std::atomic<uint32_t>, 4> mic_slot_peaks{};
    std::atomic<uint32_t> playback_blocks{0};
    std::atomic<bool> mclk_test_running{false};
    std::atomic<esp_err_t> mclk_test_result{ESP_OK};
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
    PairedChat chat;
#else
    AudioTest audio_test;
#endif

    void RecordNetworkEvent(NetworkEvent event);
    void StartServer();

private:
    static esp_err_t HandleRequest(httpd_req_t* request);

    const uint32_t boot_id_;
    std::atomic<const char*> wifi_event_{"not_started"};
    std::atomic<uint32_t> wifi_disconnects_{0};
};

class DiagnosticAudioCodec : public BoxAudioCodec {
public:
    DiagnosticAudioCodec(i2c_master_bus_handle_t i2c_bus, Diagnostics& diagnostics);
    bool InputData(std::vector<int16_t>& data) override;
    void OutputData(std::vector<int16_t>& data) override;

private:
    uint16_t InputSlotMask() const override;
    int Read(int16_t* dest, int samples) override;

    Diagnostics& diagnostics_;
    std::vector<int16_t> interleaved_input_;
};
