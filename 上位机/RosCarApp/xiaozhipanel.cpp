#include "xiaozhipanel.h"

#include <QDir>
#include <QCheckBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QSettings>
#include <QUrlQuery>
#include <QVBoxLayout>

#include <windows.h>
#include <wincrypt.h>

#include <limits>
#include <cmath>

namespace {
constexpr int HttpsPort = 8080;
constexpr int PollIntervalMs = 1000;
constexpr int VoiceStatusMaxGapMs = 2500;
constexpr int ChatWaitMs = 12000;
constexpr int MaxPairingBytes = 8192;
constexpr int CurlPinMismatch = 90;
constexpr int PinMismatch = -2;
constexpr int CurlUnavailable = -1;
const auto AddressSetting = QStringLiteral("xiaozhi/address");
const auto PairingSetting = QStringLiteral("xiaozhi/pairing");
const QRegularExpression TokenPattern(QStringLiteral("\\A[0-9a-f]{64}\\z"));
const QRegularExpression PinPattern(QStringLiteral("\\A[A-Za-z0-9+/]{43}=\\z"));
const QRegularExpression BootIdPattern(QStringLiteral("\\A[0-9a-f]{8}\\z"));

QByteArray decryptPairing(const QByteArray &protectedPairing)
{
    if (protectedPairing.isEmpty() || protectedPairing.size() > MaxPairingBytes)
        return {};
    DATA_BLOB input{static_cast<DWORD>(protectedPairing.size()),
                    reinterpret_cast<BYTE *>(const_cast<char *>(protectedPairing.constData()))};
    DATA_BLOB output{};
    if (!CryptUnprotectData(&input, nullptr, nullptr, nullptr, nullptr, CRYPTPROTECT_UI_FORBIDDEN, &output))
        return {};
    const QByteArray plaintext(reinterpret_cast<const char *>(output.pbData), static_cast<int>(output.cbData));
    SecureZeroMemory(output.pbData, output.cbData);
    LocalFree(output.pbData);
    return plaintext;
}
}

XiaozhiPanel::XiaozhiPanel(QWidget *parent)
    : QGroupBox(tr("小智语音助手"), parent),
      m_address(new QLineEdit(this)),
      m_pairButton(new QPushButton(tr("导入配对文件"), this)),
      m_chatButton(new QPushButton(tr("开始对话"), this)),
      m_voiceControl(new QCheckBox(tr("启用语音控车"), this)),
      m_status(new QLabel(this)),
      m_feedback(new QLabel(this)),
      m_transcript(new QPlainTextEdit(this))
{
    setObjectName("xiaozhiPanel");
    m_address->setObjectName("xiaozhiAddress");
    m_pairButton->setObjectName("xiaozhiPair");
    m_chatButton->setObjectName("xiaozhiChat");
    m_voiceControl->setObjectName("voiceControl");
    m_voiceControl->setEnabled(false);
    m_status->setObjectName("xiaozhiStatus");
    m_feedback->setObjectName("xiaozhiFeedback");
    m_transcript->setObjectName("xiaozhiTranscript");

    QSettings settings("ROSWork", "RosCarApp");
    m_address->setText(settings.value(AddressSetting, "192.168.102.140").toString());
    m_address->setPlaceholderText("192.168.102.140");
    loadPairing(settings.value(PairingSetting).toByteArray());

    m_status->setTextFormat(Qt::PlainText);
    m_status->setWordWrap(true);
    QFont statusFont = m_status->font();
    statusFont.setBold(true);
    m_status->setFont(statusFont);
    m_feedback->setTextFormat(Qt::PlainText);
    m_feedback->setWordWrap(true);
    m_feedback->hide();
    m_transcript->setReadOnly(true);
    m_transcript->setMaximumBlockCount(64);
    m_transcript->setMinimumHeight(90);
    m_transcript->setPlaceholderText(tr("对话文字会显示在这里"));
    m_transcript->setAccessibleName(tr("对话记录"));

    auto *form = new QFormLayout;
    form->addRow(tr("ESP32 IP"), m_address);
    auto *buttons = new QHBoxLayout;
    buttons->addWidget(m_chatButton);
    buttons->addWidget(m_pairButton);
    buttons->addWidget(m_voiceControl);
    buttons->addStretch();
    auto *layout = new QVBoxLayout(this);
    layout->addWidget(m_status);
    layout->addLayout(form);
    layout->addLayout(buttons);
    layout->addWidget(m_feedback);
    layout->addWidget(m_transcript);

    m_pollTimer.setSingleShot(true);
    connect(&m_pollTimer, &QTimer::timeout, this, [this] { sendRequest(false); });
    connect(m_address, &QLineEdit::textChanged, this, &XiaozhiPanel::addressChanged);
    connect(m_address, &QLineEdit::editingFinished, this, [this] {
        const auto url = deviceUrl(false);
        if (!url.isEmpty())
            QSettings("ROSWork", "RosCarApp").setValue(AddressSetting, url.host());
    });
    connect(m_chatButton, &QPushButton::clicked, this, [this] { sendRequest(true); });
    connect(m_pairButton, &QPushButton::clicked, this, &XiaozhiPanel::importPairing);
    connect(m_voiceControl, &QCheckBox::toggled, this, [this](bool enabled) {
        m_lastVoiceStatus.invalidate();
        m_voicePoll = false;
        if (enabled && !m_request && !m_token.isEmpty() && !deviceUrl(false).isEmpty())
            m_pollTimer.start(0);
        emit voiceControlChanged(enabled);
    });
    addressChanged();
}

XiaozhiPanel::~XiaozhiPanel()
{
    cancelRequest();
}

void XiaozhiPanel::setVoiceControlAvailable(bool available)
{
    if (!available)
        m_voiceControl->setChecked(false);
    m_voiceControl->setEnabled(available);
}

bool XiaozhiPanel::voiceControlEnabled() const
{
    return m_voiceControl->isChecked();
}

bool XiaozhiPanel::loadPairing(const QByteArray &protectedPairing)
{
    auto plaintext = decryptPairing(protectedPairing);
    const auto data = QJsonDocument::fromJson(plaintext).object();
    SecureZeroMemory(plaintext.data(), plaintext.size());
    const auto token = data.value("token").toString();
    const auto pin = data.value("pin").toString();
    if (data.value("schema").toInt() != 1 || !TokenPattern.match(token).hasMatch() ||
        !PinPattern.match(pin).hasMatch()) {
        return false;
    }
    m_token = token.toLatin1();
    m_pin = pin;
    m_pairButton->setText(tr("重新配对"));
    return true;
}

void XiaozhiPanel::importPairing()
{
    const auto path = QFileDialog::getOpenFileName(this, tr("导入小智配对文件"), QString(),
                                                tr("小智配对文件 (*.xiaozhi-pair)"));
    if (path.isEmpty())
        return;
    QFile file(path);
    const auto protectedPairing = file.open(QIODevice::ReadOnly) && file.size() <= MaxPairingBytes
        ? file.read(MaxPairingBytes) : QByteArray();
    if (!loadPairing(protectedPairing)) {
        m_feedback->setText(tr("无法读取配对文件，请选择为当前 Windows 账户生成的文件"));
        m_feedback->show();
        return;
    }
    QSettings("ROSWork", "RosCarApp").setValue(PairingSetting, protectedPairing);
    addressChanged();
}

QUrl XiaozhiPanel::deviceUrl(bool chat) const
{
    const QHostAddress address(m_address->text().trimmed());
    if (address.protocol() != QAbstractSocket::IPv4Protocol || address == QHostAddress::AnyIPv4)
        return {};

    QUrl url;
    url.setScheme("https");
    url.setHost(address.toString());
    url.setPort(HttpsPort);
    url.setPath(chat ? "/xiaozhi/chat" : "/xiaozhi/status");
    if (!chat && !m_bootId.isEmpty()) {
        QUrlQuery query;
        query.addQueryItem("boot_id", m_bootId);
        query.addQueryItem("after", QString::number(m_lastSequence));
        url.setQuery(query);
    }
    return url;
}

void XiaozhiPanel::addressChanged()
{
    m_voiceControl->setChecked(false);
    m_pollTimer.stop();
    cancelRequest();
    m_chatWait.invalidate();
    m_readyToChat = false;
    m_feedback->hide();
    m_bootId.clear();
    m_lastSequence = 0;
    m_transcript->clear();
    updateChatButton();
    if (deviceUrl(false).isEmpty()) {
        m_status->setText(tr("请输入有效的 ESP32 IPv4 地址"));
    } else if (m_token.isEmpty()) {
        m_status->setText(tr("请导入小智配对文件"));
    } else {
        m_status->setText(tr("正在连接小智…"));
        m_pollTimer.start(350);
    }
}

void XiaozhiPanel::cancelRequest()
{
    auto *process = m_request;
    if (!process)
        return;
    m_request = nullptr;
    disconnect(process, nullptr, this, nullptr);
    if (process->state() == QProcess::NotRunning) {
        process->deleteLater();
    } else {
        connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
                process, &QObject::deleteLater);
        process->kill();
    }
}

void XiaozhiPanel::updateChatButton()
{
    m_chatButton->setEnabled(m_readyToChat && !m_token.isEmpty() && !m_chatWait.isValid());
}

void XiaozhiPanel::sendRequest(bool chat)
{
    const auto url = deviceUrl(chat);
    if (url.isEmpty() || m_token.isEmpty() || (chat && !m_chatButton->isEnabled()))
        return;

    if (chat) {
        m_pollTimer.stop();
        cancelRequest();
        m_readyToChat = false;
        updateChatButton();
        m_feedback->setText(tr("正在发送对话请求…"));
        m_feedback->show();
    }

    // Use Windows Schannel through the system curl. The pairing supplies the
    // pinned public key for this single device in place of a public CA name.
    QStringList args{"--disable", "--silent", "--noproxy", "*", "--proto", "=https",
                     "--http1.1", "--insecure", "--pinnedpubkey", "sha256//" + m_pin,
                     "--max-time", "4", "--connect-timeout", "3", "--max-filesize", "65536",
                     "--write-out", "\n%{response_code}", "--config", "-"};
    if (chat)
        args << "--request" << "POST" << "--header" << "Content-Length: 0";
    args << url.toString(QUrl::FullyEncoded);

    auto *process = new QProcess(this);
    m_request = process;
    m_voicePoll = !chat && m_voiceControl->isChecked();
    process->setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *arguments) {
        arguments->flags |= CREATE_NO_WINDOW;
    });
    connect(process, &QProcess::started, this, [this, process] {
        // Keep the paired credential off the command line and out of files/logs.
        process->write("header = \"Authorization: Bearer " + m_token + "\"\n");
        process->closeWriteChannel();
    });
    connect(process, &QProcess::errorOccurred, this, [this, process, chat](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart)
            requestFinished(process, chat, CurlUnavailable);
    });
    connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
            [this, process, chat](int code, QProcess::ExitStatus status) {
        requestFinished(process, chat, status == QProcess::NormalExit ? code : 1);
    });

    const auto curl = QDir(qEnvironmentVariable("SystemRoot")).filePath("System32/curl.exe");
    process->start(curl, args);
}

void XiaozhiPanel::requestFinished(QProcess *process, bool chat, int exitCode)
{
    if (process != m_request)
        return;
    m_request = nullptr;
    const auto response = process->readAllStandardOutput();
    process->deleteLater();

    const int separator = response.lastIndexOf('\n');
    int status = 0;
    if (exitCode == 0 && separator >= 0)
        status = response.mid(separator + 1).toInt();
    else if (exitCode == CurlPinMismatch)
        status = PinMismatch;
    else if (exitCode == CurlUnavailable)
        status = CurlUnavailable;

    const bool pairingRejected = status == 401 || status == PinMismatch || status == CurlUnavailable;
    if (pairingRejected) {
        m_voiceControl->setChecked(false);
        m_readyToChat = false;
        m_chatWait.invalidate();
        m_transcript->clear();
        m_feedback->hide();
        if (status == 401)
            m_status->setText(tr("设备拒绝配对凭据，请重新导入"));
        else if (status == PinMismatch)
            m_status->setText(tr("设备身份与配对文件不匹配，请核对 IP"));
        else
            m_status->setText(tr("无法启动 Windows HTTPS 客户端"));
    } else if (chat) {
        receiveChat(status, response.left(separator));
    } else {
        receiveStatus(status, response.left(separator), m_voicePoll);
    }
    updateChatButton();
    if (!pairingRejected)
        m_pollTimer.start(chat ? 0 : PollIntervalMs);
}

void XiaozhiPanel::receiveStatus(int status, const QByteArray &body, bool voicePoll)
{
    m_readyToChat = false;
    if (status != 200) {
        m_lastVoiceStatus.invalidate();
        m_status->setText(status == 0 ? tr("无法连接小智，请检查 ESP32 IP 和 Wi-Fi")
                                     : tr("读取小智状态失败（HTTP %1）").arg(status));
        return;
    }

    const auto data = QJsonDocument::fromJson(body).object();
    const auto state = data.value("app_state").toString();
    const auto codecReady = data.value("codec_ready");
    const auto bootId = data.value("boot_id").toString();
    const auto messages = data.value("messages");
    if (data.value("schema").toInt() != 1 || state.isEmpty() || !codecReady.isBool() ||
        !BootIdPattern.match(bootId).hasMatch() || !messages.isArray()) {
        m_lastVoiceStatus.invalidate();
        m_status->setText(tr("设备未提供兼容的小智对话接口"));
        return;
    }
    const auto motionId = data.value("motion_id").toString();
    if (!motionId.isEmpty() && motionId != m_lastMotionId) {
        m_lastMotionId = motionId;
        emit motionRequested(motionId, data.value("motion_action").toString(),
                             data.value("motion_target").toString());
    }

    const bool sameBoot = bootId == m_bootId;
    const bool voiceAvailable = voicePoll && m_voiceControl->isChecked() && codecReady.toBool();
    // Treat the first result after enabling, reboot, or a polling gap as history.
    const bool acceptVoice = voiceAvailable && sameBoot && m_lastVoiceStatus.isValid() &&
        !m_lastVoiceStatus.hasExpired(VoiceStatusMaxGapMs);
    if (voiceAvailable)
        m_lastVoiceStatus.start();
    else
        m_lastVoiceStatus.invalidate();

    if (!sameBoot) {
        m_bootId = bootId;
        m_lastSequence = 0;
        m_lastMotionId.clear();
        m_transcript->clear();
    }
    QString latestUtterance;
    for (const auto &value : messages.toArray()) {
        const auto message = value.toObject();
        const auto seq = message.value("seq").toDouble();
        const auto role = message.value("role").toString();
        const auto text = message.value("text").toString();
        if (!std::isfinite(seq) || seq <= m_lastSequence || seq > std::numeric_limits<quint32>::max() ||
            seq != static_cast<quint32>(seq) || (role != "user" && role != "assistant") || text.isEmpty()) {
            continue;
        }
        m_lastSequence = static_cast<quint32>(seq);
        m_transcript->appendPlainText((role == "user" ? tr("我：") : tr("小智：")) + text);
        if (role == "user")
            latestUtterance = text;
    }
    if (acceptVoice && !latestUtterance.isEmpty())
        emit userUtterance(latestUtterance);

    if (m_chatWait.isValid()) {
        if (state != "idle") {
            m_chatWait.invalidate();
            m_feedback->hide();
        } else if (m_chatWait.hasExpired(ChatWaitMs)) {
            m_chatWait.invalidate();
            m_feedback->setText(tr("未观察到小智进入对话，请再试一次"));
        }
    }

    if (!codecReady.toBool())
        m_status->setText(tr("小智在线，双向音频尚未就绪"));
    else if (state == "idle") {
        m_readyToChat = true;
        m_status->setText(m_chatWait.isValid() ? tr("正在等待小智开始对话…") : tr("小智待机"));
    } else if (state == "connecting")
        m_status->setText(tr("正在连接小智语音服务…"));
    else if (state == "listening")
        m_status->setText(tr("正在收听，请对着小车说话"));
    else if (state == "speaking")
        m_status->setText(tr("小车扬声器正在播报"));
    else if (state == "activating")
        m_status->setText(tr("小智正在激活"));
    else if (state == "wifi_configuring")
        m_status->setText(tr("小智正在配网"));
    else
        m_status->setText(tr("小智当前状态 %1").arg(state));
}

void XiaozhiPanel::receiveChat(int status, const QByteArray &body)
{
    const auto data = QJsonDocument::fromJson(body).object();
    if (status == 202 && data.value("chat").toString() == "queued") {
        m_chatWait.start();
        m_feedback->setText(tr("小智已接收请求，请等待收听提示"));
    } else if (status == 409) {
        m_feedback->setText(tr("小智暂时无法开始对话，请等待设备空闲"));
    } else if (status == 0 || status == 202) {
        m_chatWait.start();
        m_feedback->setText(tr("暂未确认请求结果，正在查看小智状态…"));
    } else {
        m_feedback->setText(tr("对话请求失败（HTTP %1）").arg(status));
    }
}

void XiaozhiPanel::completeMotion(const QString &id, const QString &result)
{
    if (id.isEmpty() || m_token.isEmpty()) return;
    QUrl url = deviceUrl(false);
    url.setPath("/xiaozhi/motion/result");
    if (url.isEmpty()) return;
    QJsonObject payload;
    payload.insert("id", id);
    payload.insert("result", result);
    QString config = "header = \"Authorization: Bearer " + QString::fromLatin1(m_token) + "\"\n";
    QString data = QString::fromUtf8(QJsonDocument(payload).toJson(QJsonDocument::Compact));
    data.replace("\\", "\\\\");
    data.replace("\"", "\\\"");
    config += "data-raw = \"" + data + "\"\n";
    auto *process = new QProcess(this);
    process->setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *arguments) {
        arguments->flags |= CREATE_NO_WINDOW;
    });
    connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
            process, &QObject::deleteLater);
    const auto curl = QDir(qEnvironmentVariable("SystemRoot")).filePath("System32/curl.exe");
    process->start(curl, {"--disable", "--silent", "--noproxy", "*", "--proto", "=https",
        "--http1.1", "--insecure", "--pinnedpubkey", "sha256//" + m_pin, "--max-time", "4",
        "--connect-timeout", "3", "--config", "-", "--request", "POST",
        url.toString(QUrl::FullyEncoded)});
    connect(process, &QProcess::started, this, [process, config] { process->write(config.toUtf8()); process->closeWriteChannel(); });
}
