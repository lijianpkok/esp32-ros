#ifndef XIAOZHIPANEL_H
#define XIAOZHIPANEL_H

#include <QElapsedTimer>
#include <QGroupBox>
#include <QTimer>
#include <QUrl>

class QLabel;
class QCheckBox;
class QLineEdit;
class QPlainTextEdit;
class QProcess;
class QPushButton;

class XiaozhiPanel : public QGroupBox
{
    Q_OBJECT

public:
    explicit XiaozhiPanel(QWidget *parent = nullptr);
    ~XiaozhiPanel() override;
    void setVoiceControlAvailable(bool available);
    bool voiceControlEnabled() const;
    void completeMotion(const QString &id, const QString &result);

signals:
    void voiceControlChanged(bool enabled);
    void userUtterance(const QString &text);
    void motionRequested(const QString &id, const QString &action, const QString &target);

private:
    QUrl deviceUrl(bool chat) const;
    void importPairing();
    bool loadPairing(const QByteArray &protectedPairing);
    void addressChanged();
    void cancelRequest();
    void updateChatButton();
    void sendRequest(bool chat);
    void requestFinished(QProcess *process, bool chat, int exitCode);
    void receiveStatus(int status, const QByteArray &body, bool voicePoll);
    void receiveChat(int status, const QByteArray &body);

    QLineEdit *m_address;
    QPushButton *m_pairButton;
    QPushButton *m_chatButton;
    QCheckBox *m_voiceControl;
    QLabel *m_status;
    QLabel *m_feedback;
    QPlainTextEdit *m_transcript;
    QProcess *m_request = nullptr;
    QTimer m_pollTimer;
    QElapsedTimer m_chatWait;
    QElapsedTimer m_lastVoiceStatus;
    QString m_pin;
    QByteArray m_token;
    QString m_bootId;
    quint32 m_lastSequence = 0;
    QString m_lastMotionId;
    bool m_readyToChat = false;
    bool m_voicePoll = false;
};

#endif
