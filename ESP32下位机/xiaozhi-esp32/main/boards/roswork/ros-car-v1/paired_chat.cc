#include "paired_chat.h"

#include <array>
#include <charconv>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string_view>
#include <vector>

#include <cJSON.h>
#include <esp_https_server.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs.h>
#include <psa/crypto.h>

#include "application.h"
#include "config.h"
#include "device_state_machine.h"

extern const uint8_t certificate_start[] asm("_binary_ros_chat_certificate_der_start");
extern const uint8_t certificate_end[] asm("_binary_ros_chat_certificate_der_end");
extern const uint8_t private_key_start[] asm("_binary_ros_chat_private_key_der_start");
extern const uint8_t private_key_end[] asm("_binary_ros_chat_private_key_der_end");
extern const uint8_t auth_digest_start[] asm("_binary_ros_chat_auth_digest_bin_start");
extern const uint8_t auth_digest_end[] asm("_binary_ros_chat_auth_digest_bin_end");

namespace {

constexpr char Tag[] = "RosCarChat";
constexpr size_t MaxMessages = 16;
constexpr size_t MaxTextBytes = 512;
constexpr size_t TokenLength = 64;
constexpr size_t DigestLength = 32;
constexpr std::string_view Bearer = "Bearer ";

esp_err_t JsonResponse(httpd_req_t* request, const char* status, const char* json) {
    httpd_resp_set_status(request, status);
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_sendstr(request, json);
}

bool IsAuthorized(httpd_req_t* request) {
    char value[Bearer.size() + TokenLength + 1];
    if (httpd_req_get_hdr_value_str(request, "Authorization", value, sizeof(value)) != ESP_OK ||
        std::strlen(value) != sizeof(value) - 1 || std::memcmp(value, Bearer.data(), Bearer.size()) != 0) {
        return false;
    }

    const auto* token = reinterpret_cast<const uint8_t*>(value + Bearer.size());
    std::array<uint8_t, DigestLength> digest;
    size_t written = 0;
    if (psa_hash_compute(PSA_ALG_SHA_256, token, TokenLength, digest.data(), digest.size(), &written) != PSA_SUCCESS ||
        written != digest.size()) {
        return false;
    }
    unsigned difference = 0;
    for (size_t i = 0; i < digest.size(); ++i) {
        difference |= digest[i] ^ auth_digest_start[i];
    }
    return difference == 0;
}

void RemoveLegacyAudioKey() {
    nvs_handle_t handle;
    auto result = nvs_open("audio_test", NVS_READWRITE, &handle);
    if (result == ESP_OK) {
        result = nvs_erase_key(handle, "key");
        if (result == ESP_OK) {
            result = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    if (result != ESP_OK && result != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(Tag, "Unable to erase the obsolete audio test key: %s", esp_err_to_name(result));
    }
}

bool ReadCursor(httpd_req_t* request, const char* boot_id, uint32_t& after) {
    if (httpd_req_get_url_query_len(request) == 0) {
        return true;
    }
    char query[48];
    char stream[9];
    char sequence[11];
    if (httpd_req_get_url_query_str(request, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "boot_id", stream, sizeof(stream)) != ESP_OK ||
        httpd_query_key_value(query, "after", sequence, sizeof(sequence)) != ESP_OK) {
        return false;
    }
    const auto end = sequence + std::strlen(sequence);
    const auto result = std::from_chars(sequence, end, after);
    if (result.ec != std::errc() || result.ptr != end) {
        return false;
    }
    if (std::strcmp(stream, boot_id) != 0) {
        after = 0;
    }
    return true;
}

}  // namespace

esp_err_t PairedChat::Start(const httpd_uri_t& diagnostics, const std::atomic<bool>& codec_ready, uint32_t boot_id) {
    RemoveLegacyAudioKey();
    if (auth_digest_end - auth_digest_start != DigestLength) {
        return ESP_ERR_INVALID_SIZE;
    }

    std::snprintf(boot_id_, sizeof(boot_id_), "%08" PRIx32, boot_id);
    codec_ready_ = &codec_ready;

    httpd_ssl_config_t config = HTTPD_SSL_CONFIG_DEFAULT();
    config.port_secure = DiagnosticsHttpPort;
    config.httpd.ctrl_port = ESP_HTTPD_DEF_CTRL_PORT + 1;
    config.httpd.max_open_sockets = 2;
    config.httpd.max_uri_handlers = 4;
    config.httpd.lru_purge_enable = true;
    config.httpd.recv_wait_timeout = 2;
    config.httpd.send_wait_timeout = 2;
    config.tls_handshake_timeout_ms = 2000;
    config.servercert = certificate_start;
    config.servercert_len = certificate_end - certificate_start;
    config.prvtkey_pem = private_key_start;
    config.prvtkey_len = private_key_end - private_key_start;

    httpd_handle_t server = nullptr;
    const auto start_result = httpd_ssl_start(&server, &config);
    if (start_result != ESP_OK) {
        return start_result;
    }

    const httpd_uri_t handlers[] = {
        diagnostics,
        {.uri = "/xiaozhi/status", .method = HTTP_GET, .handler = GetStatus, .user_ctx = this},
        {.uri = "/xiaozhi/chat", .method = HTTP_POST, .handler = Begin, .user_ctx = this},
        {.uri = "/xiaozhi/motion/result", .method = HTTP_POST, .handler = CompleteMotion, .user_ctx = this},
    };
    for (const auto& handler : handlers) {
        const auto result = httpd_register_uri_handler(server, &handler);
        if (result != ESP_OK) {
            httpd_ssl_stop(server);
            return result;
        }
    }
    return ESP_OK;
}

std::string PairedChat::RequestMotion(const std::string& action, const std::string& target) {
    std::lock_guard lock(messages_mutex_);
    if (motion_pending_) return "我正在处理上一条移动请求，请稍后再试。";
    motion_id_ = std::to_string(++next_motion_id_);
    motion_action_ = action;
    motion_target_ = target;
    motion_complete_ = false;
    motion_pending_ = true;
    motion_started_us_ = esp_timer_get_time();
    return "我已把动作请求交给 ROS 上位机，正在按安全条件执行。现在可以自然地告诉用户我开始行动了，不要声称已经到达。";
}

void PairedChat::Append(bool from_user, const std::string& text) {
    if (text.empty()) {
        return;
    }
    size_t length = text.size();
    if (length > MaxTextBytes) {
        length = MaxTextBytes;
        while (length > 0 && (static_cast<unsigned char>(text[length]) & 0xc0) == 0x80) {
            --length;
        }
    }
    std::lock_guard lock(messages_mutex_);
    messages_.push_back({++last_seq_, from_user, text.substr(0, length)});
    if (messages_.size() > MaxMessages) {
        messages_.pop_front();
    }
}

esp_err_t PairedChat::GetStatus(httpd_req_t* request) {
    if (!IsAuthorized(request)) {
        return JsonResponse(request, "401 Unauthorized", "{\"error\":\"pairing_required\"}");
    }

    auto& chat = *static_cast<PairedChat*>(request->user_ctx);
    uint32_t after = 0;
    if (!ReadCursor(request, chat.boot_id_, after)) {
        return JsonResponse(request, "400 Bad Request", "{\"error\":\"invalid_cursor\"}");
    }

    std::vector<Message> messages;
    {
        std::lock_guard lock(chat.messages_mutex_);
        for (const auto& message : chat.messages_) {
            if (message.seq > after) {
                messages.push_back(message);
            }
        }
    }

    std::unique_ptr<cJSON, decltype(&cJSON_Delete)> reply(cJSON_CreateObject(), cJSON_Delete);
    const auto state = Application::GetInstance().GetDeviceState();
    if (!reply || !cJSON_AddNumberToObject(reply.get(), "schema", 1) ||
        !cJSON_AddStringToObject(reply.get(), "boot_id", chat.boot_id_) ||
        !cJSON_AddStringToObject(reply.get(), "app_state", DeviceStateMachine::GetStateName(state)) ||
        !cJSON_AddBoolToObject(reply.get(), "codec_ready", chat.codec_ready_->load())) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to create chat status");
    }
    auto* entries = cJSON_AddArrayToObject(reply.get(), "messages");
    if (!entries) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to allocate messages");
    }
    for (const auto& message : messages) {
        auto* entry = cJSON_CreateObject();
        if (!entry || !cJSON_AddItemToArray(entries, entry)) {
            cJSON_Delete(entry);
            return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to allocate a message");
        }
        if (!cJSON_AddNumberToObject(entry, "seq", message.seq) ||
            !cJSON_AddStringToObject(entry, "role", message.from_user ? "user" : "assistant") ||
            !cJSON_AddStringToObject(entry, "text", message.text.c_str())) {
            return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to create a message");
        }
    }
    {
        std::lock_guard lock(chat.messages_mutex_);
        if (chat.motion_pending_ && esp_timer_get_time() - chat.motion_started_us_ > 30000000) {
            chat.motion_pending_ = false;
            chat.motion_complete_ = true;
        }
        if (chat.motion_pending_ && !chat.motion_complete_) {
            cJSON_AddStringToObject(reply.get(), "motion_id", chat.motion_id_.c_str());
            cJSON_AddStringToObject(reply.get(), "motion_action", chat.motion_action_.c_str());
            cJSON_AddStringToObject(reply.get(), "motion_target", chat.motion_target_.c_str());
        }
    }
    std::unique_ptr<char, decltype(&cJSON_free)> json(cJSON_PrintUnformatted(reply.get()), cJSON_free);
    if (!json) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to encode chat status");
    }
    return JsonResponse(request, "200 OK", json.get());
}

esp_err_t PairedChat::CompleteMotion(httpd_req_t* request) {
    if (!IsAuthorized(request)) return JsonResponse(request, "401 Unauthorized", "{\"error\":\"pairing_required\"}");
    if (request->content_len <= 0 || request->content_len > 1024)
        return JsonResponse(request, "400 Bad Request", "{\"error\":\"invalid_body\"}");
    std::string body(static_cast<size_t>(request->content_len), '\0');
    size_t received = 0;
    while (received < body.size()) {
        const int count = httpd_req_recv(request, body.data() + received, body.size() - received);
        if (count <= 0) return ESP_FAIL;
        received += static_cast<size_t>(count);
    }
    std::unique_ptr<cJSON, decltype(&cJSON_Delete)> json(cJSON_Parse(body.c_str()), cJSON_Delete);
    const auto* id = json ? cJSON_GetObjectItemCaseSensitive(json.get(), "id") : nullptr;
    const auto* result = json ? cJSON_GetObjectItemCaseSensitive(json.get(), "result") : nullptr;
    if (!cJSON_IsString(id) || !cJSON_IsString(result))
        return JsonResponse(request, "400 Bad Request", "{\"error\":\"invalid_result\"}");
    auto& chat = *static_cast<PairedChat*>(request->user_ctx);
    {
        std::lock_guard lock(chat.messages_mutex_);
        if (!chat.motion_pending_ || chat.motion_complete_ || chat.motion_id_ != id->valuestring)
            return JsonResponse(request, "409 Conflict", "{\"error\":\"stale_motion\"}");
        chat.motion_complete_ = true;
        chat.motion_pending_ = false;
    }
    chat.Append(false, result->valuestring);
    return JsonResponse(request, "200 OK", "{\"accepted\":true}");
}

esp_err_t PairedChat::Begin(httpd_req_t* request) {
    if (!IsAuthorized(request)) {
        return JsonResponse(request, "401 Unauthorized", "{\"error\":\"pairing_required\"}");
    }
    if (request->content_len != 0) {
        return JsonResponse(request, "400 Bad Request", "{\"error\":\"unexpected_body\"}");
    }

    auto& chat = *static_cast<PairedChat*>(request->user_ctx);
    auto& app = Application::GetInstance();
    if (!chat.codec_ready_->load() || app.GetDeviceState() != kDeviceStateIdle || chat.start_pending_.exchange(true)) {
        return JsonResponse(request, "409 Conflict", "{\"error\":\"chat_unavailable\"}");
    }

    app.Schedule([&chat]() {
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() == kDeviceStateIdle) {
            app.ToggleChatState();
        }
        chat.start_pending_ = false;
    });
    return JsonResponse(request, "202 Accepted", "{\"chat\":\"queued\"}");
}
