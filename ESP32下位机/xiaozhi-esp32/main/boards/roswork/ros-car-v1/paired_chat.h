#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

#include <esp_http_server.h>

class PairedChat {
public:
    esp_err_t Start(const httpd_uri_t& diagnostics, const std::atomic<bool>& codec_ready, uint32_t boot_id);
    void Append(bool from_user, const std::string& text);
    std::string RequestMotion(const std::string& action, const std::string& target);

private:
    struct Message {
        uint32_t seq;
        bool from_user;
        std::string text;
    };

    static esp_err_t GetStatus(httpd_req_t* request);
    static esp_err_t Begin(httpd_req_t* request);
    static esp_err_t CompleteMotion(httpd_req_t* request);

    const std::atomic<bool>* codec_ready_ = nullptr;
    std::atomic<bool> start_pending_{false};
    char boot_id_[9]{};
    std::mutex messages_mutex_;
    std::deque<Message> messages_;
    uint32_t last_seq_ = 0;
    std::string motion_id_;
    std::string motion_action_;
    std::string motion_target_;
    uint32_t next_motion_id_ = 0;
    int64_t motion_started_us_ = 0;
    bool motion_pending_ = false;
    bool motion_complete_ = false;
};
