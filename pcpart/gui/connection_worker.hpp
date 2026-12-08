#pragma once

#include "gui_types.hpp"
#include <QHash>
#include <QObject>
#include <QTimer>
#include <memory>
#include <ostream>
#include <streambuf>

namespace optical_link::gui {
class ObservedTransport;

class ConnectionWorker final : public QObject {
    Q_OBJECT
public:
    explicit ConnectionWorker(QObject* parent = nullptr);
    ~ConnectionWorker() override;
public slots:
    void openConnection(optical_link::gui::ConnectionSettings settings);
    void closeConnection();
    void sendText(quint64 request, QString text);
    void sendFile(quint64 request, QString path, bool image);
    void saveCopy(QString source, QString destination);
signals:
    void connectionChanged(bool open, QString detail);
    void transferChanged(optical_link::gui::TransferUpdate update);
    void statisticsChanged(optical_link::gui::GuiStatistics statistics);
    void submissionFinished(quint64 request, bool accepted);
    void logLine(QString level, QString message);
    void errorOccurred(QString message);
    void fileSaved(QString path);
private:
    class NullBuffer : public std::streambuf {
        int_type overflow(int_type ch) override { return traits_type::not_eof(ch); }
    } null_buffer_;
    std::ostream serial_log_sink_{&null_buffer_};
    QTimer* timer_;
    ConnectionSettings settings_;
    std::unique_ptr<ObservedTransport> transport_;
    std::unique_ptr<ReliableSession> session_;
    QHash<QString, TransferUpdate> active_;
    TransportTime last_stats_{};
    TransportTime last_local_ping_{};
    quint64 acknowledged_bytes_ = 0;
    quint64 received_bytes_ = 0;
    quint64 previous_tx_bytes_ = 0;
    quint64 previous_rx_bytes_ = 0;
    SessionStats previous_session_stats_;
    TxQueueStats previous_tx_queue_stats_;
    bool tx_stalled_ = false;
    std::uint32_t ping_id_ = 0x70000000U;
    void tick();
    void process(SessionEvent event);
    void submit(quint64 request, ContentType content, const QByteArray& bytes, const QString& name, const QString& path = {});
    QString saveReceived(const SessionEvent& event);
    static QImage preview(const QString& path);
    void failSubmission(quint64 request, const QString& reason);
    void disconnectWithReason(const QString& reason);
};
} // namespace optical_link::gui
