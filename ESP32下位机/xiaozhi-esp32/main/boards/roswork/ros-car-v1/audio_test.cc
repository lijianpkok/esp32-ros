#include "audio_test.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>

#include "application.h"
#include "assets/lang_config.h"
#include "config.h"
#include "settings.h"

extern const uint8_t audio_test_html_start[] asm("_binary_audio_test_html_start");
extern const uint8_t audio_test_html_end[] asm("_binary_audio_test_html_end");

namespace {

constexpr char Tag[] = "RosCarAudioTest";
constexpr char KeyHeader[] = "X-Audio-Test-Key";
constexpr size_t KeyLength = 32;
constexpr int RecordSeconds = 3;
constexpr size_t MaxSamples = RecordSeconds * AudioSampleRate;

bool CanTestAudio() {
    auto& app = Application::GetInstance();
    const auto state = app.GetDeviceState();
    const auto& audio = app.GetAudioService();
    return (state == kDeviceStateIdle || state == kDeviceStateWifiConfiguring ||
            state == kDeviceStateActivating ||
            ((AudioRxOnly || AudioPathTest) && state == kDeviceStateStarting)) &&
           !audio.IsWakeWordRunning() && !audio.IsAudioProcessorRunning();
}

esp_err_t Respond(httpd_req_t* request, const char* status, const char* body) {
    httpd_resp_set_status(request, status);
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_sendstr(request, body);
}

}  // namespace

esp_err_t AudioTest::Register(httpd_handle_t server, const std::atomic<bool>& codec_ready,
                              std::atomic<uint32_t>& playback_tests) {
    codec_ready_ = &codec_ready;
    playback_tests_ = &playback_tests;
    Settings settings("audio_test", true);
    key_ = settings.GetString("key");
    if (key_.size() != KeyLength) {
        uint8_t random[KeyLength / 2];
        esp_fill_random(random, sizeof(random));
        constexpr char hex[] = "0123456789abcdef";
        key_.clear();
        for (const auto byte : random) {
            key_ += hex[byte >> 4];
            key_ += hex[byte & 0xf];
        }
        settings.SetString("key", key_);
        // First boot only. Copy from the physical console and keep it private.
        ESP_LOGI(Tag, "Local audio test key: %s", key_.c_str());
    }

    esp_timer_create_args_t timer = {};
    timer.name = "web_audio_record";
    timer.arg = this;
    timer.callback = [](void* argument) {
        auto* test = static_cast<AudioTest*>(argument);
        Application::GetInstance().Schedule([test]() {
            if (test->timed_deadline_us_ && esp_timer_get_time() >= test->timed_deadline_us_) {
                test->FinishRecording();
            }
        });
    };
    const esp_err_t timer_result = esp_timer_create(&timer, &record_timer_);
    if (timer_result != ESP_OK) {
        return timer_result;
    }

    const httpd_uri_t handlers[] = {
        {.uri = "/audio-test", .method = HTTP_GET, .handler = Page, .user_ctx = this},
        {.uri = "/audio-test/status", .method = HTTP_GET, .handler = Status, .user_ctx = this},
        {.uri = "/audio-test/record", .method = HTTP_POST, .handler = Record, .user_ctx = this},
        {.uri = "/audio-test/record-continuous", .method = HTTP_POST, .handler = RecordContinuous, .user_ctx = this},
        {.uri = "/audio-test/stop", .method = HTTP_POST, .handler = Stop, .user_ctx = this},
        {.uri = "/audio-test/play", .method = HTTP_POST, .handler = Play, .user_ctx = this},
        {.uri = "/audio-test/chat", .method = HTTP_POST, .handler = Chat, .user_ctx = this},
        {.uri = "/audio-test/recording.wav", .method = HTTP_GET, .handler = Wav, .user_ctx = this},
    };
    for (size_t i = 0; i < sizeof(handlers) / sizeof(handlers[0]); ++i) {
        const esp_err_t result = httpd_register_uri_handler(server, &handlers[i]);
        if (result != ESP_OK) {
            for (size_t j = 0; j < i; ++j) {
                httpd_unregister_uri_handler(server, handlers[j].uri, handlers[j].method);
            }
            esp_timer_delete(record_timer_);
            record_timer_ = nullptr;
            return result;
        }
    }
    return ESP_OK;
}

bool AudioTest::IsRecording() const {
    const auto state = state_.load();
    return state == State::Queued || state == State::Recording;
}

bool AudioTest::IsCapturing() const {
    return state_ == State::Recording;
}

bool AudioTest::StartAutomaticRecording() {
    StartRecording(true);
    return IsCapturing();
}

bool AudioTest::Authorize(httpd_req_t* request) const {
    char value[KeyLength + 1];
    if (key_.size() == KeyLength &&
        httpd_req_get_hdr_value_str(request, KeyHeader, value, sizeof(value)) == ESP_OK &&
        std::strlen(value) == KeyLength) {
        unsigned difference = 0;
        for (size_t i = 0; i < KeyLength; ++i) {
            difference |= static_cast<unsigned char>(value[i] ^ key_[i]);
        }
        if (difference == 0) {
            return true;
        }
    }
    Respond(request, "401 Unauthorized", "{\"error\":\"invalid_key\"}");
    return false;
}

esp_err_t AudioTest::Page(httpd_req_t* request) {
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    httpd_resp_set_hdr(request, "X-Frame-Options", "DENY");
    return httpd_resp_send(request, reinterpret_cast<const char*>(audio_test_html_start),
                           audio_test_html_end - audio_test_html_start);
}

esp_err_t AudioTest::Status(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    if (!test.Authorize(request)) {
        return ESP_OK;
    }
    constexpr const char* names[] = {"idle", "queued", "recording", "ready", "busy", "failed"};
    char body[144];
    {
        std::lock_guard lock(test.samples_mutex_);
        snprintf(body, sizeof(body), "{\"record\":\"%s\",\"samples\":%zu,\"peak\":%u,\"play\":\"%s\",\"tdm\":%s}",
                 names[static_cast<size_t>(test.state_.load())], test.sample_count_,
                 static_cast<unsigned>(test.sample_peak_), test.playback_status_.load(),
                 AudioPathTest ? "true" : "false");
    }
    return Respond(request, "200 OK", body);
}

esp_err_t AudioTest::Record(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    return test.QueueRecording(request, false);
}

esp_err_t AudioTest::RecordContinuous(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    return test.QueueRecording(request, true);
}

esp_err_t AudioTest::QueueRecording(httpd_req_t* request, bool continuous) {
    if (!Authorize(request)) {
        return ESP_OK;
    }
    if (request->content_len != 0) {
        return Respond(request, "400 Bad Request", "{\"error\":\"unexpected_body\"}");
    }
    if (continuous && !AudioRxOnly && !AudioPathTest) {
        return Respond(request, "409 Conflict", "{\"error\":\"requires_rx_only\"}");
    }
    if (IsRecording() || stop_queued_ || !codec_ready_->load() || !CanTestAudio()) {
        return Respond(request, "409 Conflict", "{\"error\":\"audio_unavailable\"}");
    }
    state_ = State::Queued;
    Application::GetInstance().Schedule([this, continuous]() { StartRecording(continuous); });
    return Respond(request, "202 Accepted", "{\"record\":\"queued\"}");
}

esp_err_t AudioTest::Stop(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    if (!test.Authorize(request)) {
        return ESP_OK;
    }
    if (request->content_len != 0) {
        return Respond(request, "400 Bad Request", "{\"error\":\"unexpected_body\"}");
    }
    if (test.IsRecording() && !test.stop_queued_.exchange(true)) {
        Application::GetInstance().Schedule([&test]() {
            test.FinishRecording();
            test.stop_queued_ = false;
        });
    }
    return Respond(request, "202 Accepted", "{\"stop\":\"accepted\"}");
}

void AudioTest::StartRecording(bool continuous) {
    if (!CanTestAudio()) {
        state_ = State::Busy;
        return;
    }
    std::lock_guard lock(samples_mutex_);
    if (!samples_) {
        samples_ = static_cast<int16_t*>(
            heap_caps_malloc(MaxSamples * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    }
    if (AudioPathTest && !tdm_samples_) {
        tdm_samples_ = static_cast<int16_t*>(
            heap_caps_malloc(MaxSamples * AudioTdmSlots * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    }
    sample_count_ = 0;
    write_position_ = 0;
    sample_peak_ = 0;
    if (!samples_ || (AudioPathTest && !tdm_samples_)) {
        state_ = State::Failed;
        return;
    }
    if (!continuous) {
        constexpr int64_t DurationUs = RecordSeconds * 1000000LL;
        timed_deadline_us_ = esp_timer_get_time() + DurationUs;
        if (esp_timer_start_once(record_timer_, DurationUs) != ESP_OK) {
            timed_deadline_us_ = 0;
            state_ = State::Failed;
            return;
        }
    }
    state_ = State::Recording;
    Application::GetInstance().GetAudioService().EnableRawCapture(true);
}

void AudioTest::FinishRecording() {
    if (state_ != State::Recording) {
        return;
    }
    if (timed_deadline_us_) {
        esp_timer_stop(record_timer_);
        timed_deadline_us_ = 0;
    }
    Application::GetInstance().GetAudioService().EnableRawCapture(false);
    std::lock_guard lock(samples_mutex_);
    for (size_t i = 0; i < sample_count_; ++i) {
        const auto peak = static_cast<uint32_t>(std::abs(static_cast<int>(samples_[i])));
        sample_peak_ = std::max(sample_peak_, peak);
    }
    state_ = sample_count_ != 0 ? State::Ready : State::Failed;
}

void AudioTest::OnSamples(const std::vector<int16_t>& data, const int16_t* tdm_frames) {
    if (state_ != State::Recording || !CanTestAudio()) {
        return;
    }
    std::lock_guard lock(samples_mutex_);
    if (state_ == State::Recording) {
        const size_t count = std::min(data.size(), MaxSamples);
        const auto first = data.end() - count;
        const size_t tail = std::min(count, MaxSamples - write_position_);
        std::copy_n(first, tail, samples_ + write_position_);
        std::copy_n(first + tail, count - tail, samples_);
        if (AudioPathTest) {
            const auto* tdm_first = tdm_frames + (data.size() - count) * AudioTdmSlots;
            std::copy_n(tdm_first, tail * AudioTdmSlots,
                        tdm_samples_ + write_position_ * AudioTdmSlots);
            std::copy_n(tdm_first + tail * AudioTdmSlots, (count - tail) * AudioTdmSlots,
                        tdm_samples_);
        }
        write_position_ = (write_position_ + count) % MaxSamples;
        sample_count_ = std::min(sample_count_ + count, MaxSamples);
    }
}

esp_err_t AudioTest::Play(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    if (!test.Authorize(request)) {
        return ESP_OK;
    }
    if (request->content_len != 0) {
        return Respond(request, "400 Bad Request", "{\"error\":\"unexpected_body\"}");
    }
    if (AudioRxOnly) {
        return Respond(request, "409 Conflict", "{\"error\":\"rx_only\"}");
    }
    if ((!AudioPathTest && test.IsRecording()) || !test.codec_ready_->load() || !CanTestAudio() ||
        std::strcmp(test.playback_status_.load(), "queued") == 0) {
        return Respond(request, "409 Conflict", "{\"error\":\"audio_unavailable\"}");
    }
    test.playback_status_ = "queued";
    Application::GetInstance().Schedule([&test]() {
        auto& app = Application::GetInstance();
        if ((!AudioPathTest && test.IsRecording()) || !CanTestAudio() ||
            !app.GetAudioService().IsPlaybackIdle()) {
            test.playback_status_ = "busy";
            return;
        }
        ++(*test.playback_tests_);
        app.PlaySound(Lang::Sounds::OGG_POPUP);
        test.playback_status_ = "submitted";
    });
    return Respond(request, "202 Accepted", "{\"play\":\"queued\"}");
}

esp_err_t AudioTest::Chat(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    if (!test.Authorize(request)) {
        return ESP_OK;
    }
    if (request->content_len != 0) {
        return Respond(request, "400 Bad Request", "{\"error\":\"unexpected_body\"}");
    }
    if (AudioRxOnly || AudioMclkTest || !test.codec_ready_->load() ||
        Application::GetInstance().GetDeviceState() != kDeviceStateIdle ||
        test.chat_queued_.exchange(true)) {
        return Respond(request, "409 Conflict", "{\"error\":\"chat_unavailable\"}");
    }
    Application::GetInstance().Schedule([&test]() {
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() == kDeviceStateIdle) {
            test.FinishRecording();
            app.ToggleChatState();
        }
        test.chat_queued_ = false;
    });
    return Respond(request, "202 Accepted", "{\"chat\":\"queued\"}");
}

esp_err_t AudioTest::Wav(httpd_req_t* request) {
    auto& test = *static_cast<AudioTest*>(request->user_ctx);
    if (!test.Authorize(request)) {
        return ESP_OK;
    }
    if (test.state_ != State::Ready) {
        return Respond(request, "409 Conflict", "{\"error\":\"no_recording\"}");
    }

    // Every ESP32-S3 word is little-endian. HTTP handlers are serialized, so no new
    // recording can be queued while this handler sends the finalized sample buffer.
    char query[8] = {};
    const bool raw = AudioPathTest &&
                     httpd_req_get_url_query_str(request, query, sizeof(query)) == ESP_OK &&
                     std::strcmp(query, "tdm=1") == 0;
    const uint32_t channels = raw ? AudioTdmSlots : 1;
    const uint32_t block_align = channels * sizeof(int16_t);
    const int16_t* samples = raw ? test.tdm_samples_ : test.samples_;
    const uint32_t length = test.sample_count_ * block_align;
    const uint32_t header[] = {0x46464952, 36 + length, 0x45564157,      0x20746d66,
                               16,         (channels << 16) | 1, AudioSampleRate,
                               AudioSampleRate * block_align, (16U << 16) | block_align,
                               0x61746164, length};
    httpd_resp_set_type(request, "audio/wav");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    auto result =
        httpd_resp_send_chunk(request, reinterpret_cast<const char*>(header), sizeof(header));
    const size_t first = test.sample_count_ == MaxSamples ? test.write_position_ : 0;
    const size_t tail = std::min(test.sample_count_, MaxSamples - first);
    if (result == ESP_OK) {
        result = httpd_resp_send_chunk(request, reinterpret_cast<const char*>(samples + first * channels),
                                      tail * block_align);
    }
    if (result == ESP_OK && tail < test.sample_count_) {
        result = httpd_resp_send_chunk(request, reinterpret_cast<const char*>(samples),
                                      (test.sample_count_ - tail) * block_align);
    }
    if (result == ESP_OK) {
        result = httpd_resp_send_chunk(request, nullptr, 0);
    }
    return result;
}
