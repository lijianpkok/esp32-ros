#pragma once

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

#include <esp_http_server.h>
#include <esp_timer.h>

class AudioTest {
public:
    esp_err_t Register(httpd_handle_t server, const std::atomic<bool>& codec_ready,
                       std::atomic<uint32_t>& playback_tests);
    bool StartAutomaticRecording();
    bool IsCapturing() const;
    bool IsRecording() const;
    void OnSamples(const std::vector<int16_t>& data, const int16_t* tdm_frames);

private:
    enum class State { Idle, Queued, Recording, Ready, Busy, Failed };

    static esp_err_t Page(httpd_req_t* request);
    static esp_err_t Status(httpd_req_t* request);
    static esp_err_t Record(httpd_req_t* request);
    static esp_err_t RecordContinuous(httpd_req_t* request);
    static esp_err_t Stop(httpd_req_t* request);
    static esp_err_t Play(httpd_req_t* request);
    static esp_err_t Chat(httpd_req_t* request);
    static esp_err_t Wav(httpd_req_t* request);
    bool Authorize(httpd_req_t* request) const;
    esp_err_t QueueRecording(httpd_req_t* request, bool continuous);
    void StartRecording(bool continuous);
    void FinishRecording();

    std::string key_;
    const std::atomic<bool>* codec_ready_ = nullptr;
    std::atomic<uint32_t>* playback_tests_ = nullptr;
    esp_timer_handle_t record_timer_ = nullptr;
    std::atomic<State> state_{State::Idle};
    std::atomic<bool> stop_queued_{false};
    std::atomic<bool> chat_queued_{false};
    std::atomic<const char*> playback_status_{"idle"};
    std::mutex samples_mutex_;
    int16_t* samples_ = nullptr;
    int16_t* tdm_samples_ = nullptr;
    size_t sample_count_ = 0;
    size_t write_position_ = 0;
    uint32_t sample_peak_ = 0;
    int64_t timed_deadline_us_ = 0;  // Accessed on the application task.
};
