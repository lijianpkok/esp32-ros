#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "codecs/dummy_audio_codec.h"
#include "config.h"
#include "diagnostics.h"
#include "mcp_server.h"
#include "wifi_board.h"

#include <driver/i2c_master.h>
#include <driver/i2s_tdm.h>
#include <esp_err.h>
#include <esp_log.h>

#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
#include "ros_chassis.h"
#endif

#include <utility>

namespace {

constexpr char Tag[] = "RosCarV1Board";

#ifndef CONFIG_ROS_CAR_V1_INTEGRATED
void ConfigureOutputLow(gpio_num_t pin) {
    ESP_ERROR_CHECK(gpio_reset_pin(pin));
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    ESP_ERROR_CHECK(gpio_set_direction(pin, GPIO_MODE_OUTPUT));
}
#endif

class RosCarV1Board : public WifiBoard {
public:
    RosCarV1Board() : boot_button_(BootButtonPin, false, 1500) {
#ifndef CONFIG_ROS_CAR_V1_INTEGRATED
        for (gpio_num_t pin : MotorOutputPins) {
            ConfigureOutputLow(pin);
        }
        ConfigureOutputLow(LidarEnablePin);
#endif

        if (AudioMclkTest) {
            UpdateMclkTest();
        } else {
            InitializeCodecBus();
        }

        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            ++diagnostics_.boot_presses;
#ifndef CONFIG_ROS_CAR_V1_INTEGRATED
            if (diagnostics_.audio_test.IsRecording()) {
                return;
            }
#endif
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            if (diagnostics_.codec_ready) {
                app.ToggleChatState();
            }
        });
#ifndef CONFIG_ROS_CAR_V1_INTEGRATED
        boot_button_.OnLongPress([this]() {
            Application::GetInstance().Schedule([this]() {
                if (AudioMclkTest) {
                    UpdateMclkTest();
                    return;
                }
                auto& app = Application::GetInstance();
                const auto state = app.GetDeviceState();
                if (!AudioRxOnly && diagnostics_.codec_ready &&
                    !diagnostics_.audio_test.IsRecording() &&
                    (state == kDeviceStateIdle || state == kDeviceStateWifiConfiguring)) {
                    ++diagnostics_.local_playback_tests;
                    app.PlaySound(Lang::Sounds::OGG_POPUP);
                }
            });
        });
#endif
    }

    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback(
            [this, callback = std::move(callback)](NetworkEvent event, const std::string& data) {
                diagnostics_.RecordNetworkEvent(event);
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
                if (event == NetworkEvent::Connected) {
                    Application::GetInstance().Schedule([this]() {
                        SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
                    });
                }
#endif
                if (callback) {
                    callback(event, data);
                }
            });
    }

#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
    void OnConversationText(bool from_user, const std::string& text) override {
        diagnostics_.chat.Append(from_user, text);
    }

    void InitializeTools() override {
        auto& chat = diagnostics_.chat;
        auto& tools = McpServer::GetInstance();
        tools.AddTool("self.ros_car.move", "你是搭载在双轮差速 ROS 机器人的语音助手。用户要求机器人前进、后退、左转、右转或停止时，必须调用此工具。前进和后退按小步移动，转向约九十度。等待工具结果后如实告诉用户动作是否完成或为何未执行。不要声称无法移动。",
            PropertyList({Property("action", kPropertyTypeString)}),
            [&chat](const PropertyList& args) -> ReturnValue {
                const auto action = args["action"].value<std::string>();
                if (action != "forward" && action != "backward" && action != "left" &&
                    action != "right" && action != "stop") return std::string("动作不支持，请只使用前进、后退、左转、右转或停止。");
                return chat.RequestMotion(action, "");
            });
        tools.AddTool("self.ros_car.navigate", "让双轮 ROS 机器人导航到已保存的房间点位。仅接受厨房、客厅、卧室。调用后等待结果并如实告知用户。",
            PropertyList({Property("destination", kPropertyTypeString)}),
            [&chat](const PropertyList& args) -> ReturnValue {
                const auto destination = args["destination"].value<std::string>();
                if (destination != "厨房" && destination != "客厅" && destination != "卧室")
                    return std::string("目的地不明确，请询问用户选择厨房、客厅或卧室。");
                return chat.RequestMotion("navigate", destination);
            });
    }

    void SetPowerSaveLevel(PowerSaveLevel) override {
        // The chassis watchdog uses the same Wi-Fi link as voice.
        WifiBoard::SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    }
#endif

    void StartNetwork() override {
#ifndef CONFIG_ROS_CAR_V1_INTEGRATED
        // Application starts the audio service before this hook.
        if ((AudioRxOnly || AudioPathTest) && diagnostics_.codec_ready) {
            if (diagnostics_.es8311_result == ESP_OK) {
                const bool started = diagnostics_.audio_test.StartAutomaticRecording();
                ESP_LOGI(Tag, "Automatic microphone capture %s", started ? "started" : "failed");
            } else {
                ESP_LOGW(Tag, "Automatic microphone capture skipped: ES8311 probe failed");
            }
        }
#endif
        WifiBoard::StartNetwork();
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
        const auto result = ros_chassis_start();
        if (result != ESP_OK) {
            ESP_LOGE(Tag, "Unable to start ROS chassis: %s", esp_err_to_name(result));
        }
#endif
        diagnostics_.StartServer();
    }

    AudioCodec* GetAudioCodec() override {
        if (AudioMclkTest) {
            static DummyAudioCodec codec(AudioSampleRate, AudioSampleRate);
            return &codec;
        }
        if (diagnostics_.es7210_result != ESP_OK ||
            (!AudioRxOnly && diagnostics_.es8311_result != ESP_OK)) {
            ESP_LOGW(Tag, "Audio codecs unavailable, continuing with network diagnostics");
            static DummyAudioCodec codec(AudioSampleRate, AudioSampleRate);
            return &codec;
        }
        // esp_codec_dev uses addresses that include the R/W bit position.
        // The power amplifier control pin is pulled up on this board.
        static DiagnosticAudioCodec codec(i2c_bus_, diagnostics_);
        diagnostics_.codec_ready = true;
        return &codec;
    }

private:
    void InitializeCodecBus() {
        i2c_master_bus_config_t bus_config = {};
        bus_config.i2c_port = I2C_NUM_1;  // Match the upstream BoxAudioCodec port.
        bus_config.sda_io_num = AudioI2cSda;
        bus_config.scl_io_num = AudioI2cScl;
        bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_config.glitch_ignore_cnt = 7;
        diagnostics_.i2c_result = i2c_new_master_bus(&bus_config, &i2c_bus_);
        if (diagnostics_.i2c_result == ESP_OK) {
            diagnostics_.es8311_result = ProbeAudioDevice("ES8311", Es8311Address);
            diagnostics_.es7210_result = ProbeAudioDevice("ES7210", Es7210Address);
#ifdef CONFIG_ROS_CAR_V1_INTEGRATED
            // Register the device before audio and BMI270 tasks can use the shared bus.
            const auto result = ros_chassis_attach_imu(i2c_bus_);
            if (result != ESP_OK) {
                ESP_LOGW(Tag, "Unable to register BMI270: %s", esp_err_to_name(result));
            }
#endif
        }
    }

    void UpdateMclkTest() {
        const auto result = ToggleMclk();
        diagnostics_.mclk_test_result = result;
        ESP_LOGI(Tag, "MCLK GPIO%d %s (%u Hz target): %s", AudioMclk,
                 diagnostics_.mclk_test_running ? "running" : "stopped",
                 AudioSampleRate * AudioMclkMultiplier, esp_err_to_name(result));
    }

    esp_err_t ToggleMclk() {
        if (diagnostics_.mclk_test_running) {
            const auto result = i2s_channel_disable(mclk_channel_);
            if (result != ESP_OK) {
                return result;
            }
            diagnostics_.mclk_test_running = false;
            const auto deleted = i2s_del_channel(mclk_channel_);
            if (deleted != ESP_OK) {
                return deleted;
            }
            mclk_channel_ = nullptr;
            return gpio_reset_pin(AudioMclk);
        }

        if (!mclk_channel_) {
            const i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
            const auto result = i2s_new_channel(&channel, nullptr, &mclk_channel_);
            if (result != ESP_OK) {
                return result;
            }
            i2s_tdm_config_t tdm = {
                .clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(AudioSampleRate),
                .slot_cfg = I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(
                    I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, I2S_TDM_SLOT0),
                .gpio_cfg = {
                    .mclk = AudioMclk,
                    .bclk = I2S_GPIO_UNUSED,
                    .ws = I2S_GPIO_UNUSED,
                    .dout = I2S_GPIO_UNUSED,
                    .din = I2S_GPIO_UNUSED,
                },
            };
            tdm.slot_cfg.total_slot = 4;
            tdm.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
            const auto initialized = i2s_channel_init_tdm_mode(mclk_channel_, &tdm);
            if (initialized != ESP_OK) {
                i2s_del_channel(mclk_channel_);
                mclk_channel_ = nullptr;
                gpio_reset_pin(AudioMclk);
                return initialized;
            }
        }
        const auto enabled = i2s_channel_enable(mclk_channel_);
        diagnostics_.mclk_test_running = enabled == ESP_OK;
        return enabled;
    }

    esp_err_t ProbeAudioDevice(const char* name, uint8_t address) {
        const esp_err_t result = i2c_master_probe(i2c_bus_, address, 100);
        ESP_LOGI(Tag, "%s I2C address 0x%02x: %s", name, static_cast<unsigned>(address),
                 esp_err_to_name(result));
        return result;
    }

    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    i2s_chan_handle_t mclk_channel_ = nullptr;
    Diagnostics diagnostics_;
    Button boot_button_;
};

}  // namespace

DECLARE_BOARD(RosCarV1Board);
