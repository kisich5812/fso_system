#include "connection_worker.hpp"
#include "optical_link/serial_transport.hpp"
#include "optical_link/udp_transport.hpp"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QImageReader>
#include <QSaveFile>
#include <algorithm>
#include <functional>
#include <optional>
#include <stdexcept>

namespace optical_link::gui {
namespace {
constexpr qint64 max_object_bytes = 64 * 1024 * 1024;
QString utf8(const std::string& value) { return QString::fromUtf8(value.data(), static_cast<int>(value.size())); }
QString preview_text(const std::vector<Byte>& bytes) {
    return QString::fromUtf8(reinterpret_cast<const char*>(bytes.data()), static_cast<int>(std::min<std::size_t>(bytes.size(), 24000)));
}
QString safe_name(QString name) {
    for (auto& ch : name) {
        if (ch.unicode() < 32 || QStringLiteral("/\\:*?\"<>|").contains(ch)) ch = QChar('_');
    }
    while (name.endsWith('.') || name.endsWith(' ')) name.chop(1);
    return name.isEmpty() || name == "." || name == ".." ? QStringLiteral("received.bin") : name;
}
} // namespace

class ObservedTransport final : public ITransport {
public:
    std::unique_ptr<ITransport> inner;
    std::function<void(const QString&)> logger;
    std::optional<TransportTime> last_pong;
    std::uint32_t pending_ping = 0;
    int free_slots = -1;
    OpticalState optical_state = OpticalState::unknown;
    TransportTime optical_state_at{};
    explicit ObservedTransport(std::unique_ptr<ITransport> value) : inner(std::move(value)) {}
    void send_packet(const Codeword& value) override { inner->send_packet(value); }
    void request_status(std::uint32_t id) override { inner->request_status(id); }
    void ping(std::uint32_t id) override { pending_ping = id; inner->ping(id); }
    void flush_tx() override { inner->flush_tx(); }
    std::vector<TransportEvent> poll(TransportTime now = TransportClock::now()) override {
        auto events = inner->poll(now);
        for (const auto& event : events) {
            if (event.type == TransportEventType::log && logger) logger(utf8(event.message));
            if (event.type == TransportEventType::pong && event.request_id == pending_ping) last_pong = now;
            if (event.type == TransportEventType::buffer_status && event.free_slots <= kDeviceSlots) free_slots = static_cast<int>(event.free_slots);
            if (event.type == TransportEventType::link_state) {
                optical_state = event.optical_state;
                optical_state_at = now;
            }
        }
        return events;
    }
    bool tx_idle() const noexcept override { return inner->tx_idle(); }
    const TransportStats& stats() const noexcept override { return inner->stats(); }
};

ConnectionWorker::ConnectionWorker(QObject* parent) : QObject(parent), timer_(new QTimer(this)) {
    timer_->setInterval(1);
    timer_->setTimerType(Qt::PreciseTimer);
    connect(timer_, &QTimer::timeout, this, &ConnectionWorker::tick);
}
ConnectionWorker::~ConnectionWorker() = default;

void ConnectionWorker::openConnection(ConnectionSettings settings) {
    if (session_) closeConnection();
    try {
        if (settings.receive_directory.trimmed().isEmpty()) throw std::invalid_argument("Не выбрана папка приёма");
        settings_ = std::move(settings);
        std::unique_ptr<ITransport> wire;
        QString detail;
        if (settings_.mode == TransportMode::udp) {
            if (settings_.local_port == settings_.peer_port) throw std::invalid_argument("Порты двух станций должны отличаться");
            UdpConfig config;
            config.local_port = settings_.local_port;
            config.peer_port = settings_.peer_port;
            config.loss_probability = settings_.loss / 100.0;
            config.corruption_probability = settings_.corruption / 100.0;
            config.corrupted_bytes = static_cast<std::size_t>(settings_.corrupted_bytes);
            config.random_seed = settings_.local_port;
            wire = std::make_unique<UdpTransport>(config);
            detail = QStringLiteral("UDP · 127.0.0.1:%1 → %2").arg(settings_.local_port).arg(settings_.peer_port);
        } else {
            if (settings_.serial_port.trimmed().isEmpty()) throw std::invalid_argument("Укажите последовательный порт");
            wire = std::make_unique<SerialTransport>(open_serial_port(settings_.serial_port.toStdString()), serial_log_sink_);
            detail = settings_.serial_port + QStringLiteral(" · 921600, 8N1");
        }
        transport_ = std::make_unique<ObservedTransport>(std::move(wire));
        transport_->logger = [this](const QString& message) { emit logLine(QStringLiteral("ESP"), message); };
        session_ = std::make_unique<ReliableSession>(*transport_);
        active_.clear();
        acknowledged_bytes_ = received_bytes_ = previous_tx_bytes_ = previous_rx_bytes_ = 0;
        previous_session_stats_ = {};
        previous_tx_queue_stats_ = {};
        tx_stalled_ = false;
        last_stats_ = last_local_ping_ = TransportClock::now();
        transport_->ping(++ping_id_);
        timer_->start();
        emit connectionChanged(true, detail);
        emit logLine(QStringLiteral("INFO"), QStringLiteral("Открыто соединение: ") + detail);
    } catch (const std::exception& error) {
        disconnectWithReason(QStringLiteral("Не удалось подключиться: ") + QString::fromUtf8(error.what()));
    }
}

void ConnectionWorker::disconnectWithReason(const QString& reason) {
    timer_->stop();
    for (auto update : active_) {
        update.state = TransferState::failed;
        update.error = reason;
        emit transferChanged(update);
    }
    active_.clear();
    session_.reset();
    transport_.reset();
    emit connectionChanged(false, {});
    emit logLine(QStringLiteral("ERROR"), reason);
    emit errorOccurred(reason);
}
void ConnectionWorker::closeConnection() {
    timer_->stop();
    for (auto update : active_) {
        update.state = TransferState::failed;
        update.error = QStringLiteral("Соединение закрыто");
        emit transferChanged(update);
    }
    active_.clear();
    session_.reset();
    transport_.reset();
    emit connectionChanged(false, {});
    emit logLine(QStringLiteral("INFO"), QStringLiteral("Соединение закрыто"));
}
void ConnectionWorker::failSubmission(quint64 request, const QString& reason) {
    emit errorOccurred(reason);
    emit logLine(QStringLiteral("ERROR"), reason);
    emit submissionFinished(request, false);
}
void ConnectionWorker::submit(quint64 request, ContentType content, const QByteArray& bytes, const QString& name, const QString& path) {
    if (!session_) { failSubmission(request, QStringLiteral("Сначала откройте соединение")); return; }
    try {
        const auto id = session_->send(content,
            {reinterpret_cast<const Byte*>(bytes.constData()), static_cast<std::size_t>(bytes.size())}, name.toUtf8().toStdString());
        TransferUpdate update;
        update.id = id;
        update.outgoing = true;
        update.key = transfer_key(true, id);
        update.content = content;
        update.name = name.isEmpty() ? QStringLiteral("Текстовое сообщение") : name;
        update.total = static_cast<quint64>(bytes.size());
        update.path = path;
        if (content == ContentType::text) update.text = QString::fromUtf8(bytes.left(24000));
        if (content == ContentType::image && !path.isEmpty()) update.preview = preview(path);
        active_.insert(update.key, update);
        emit transferChanged(update);
        emit submissionFinished(request, true);
    } catch (const std::exception& error) {
        failSubmission(request, QStringLiteral("Сообщение не добавлено в очередь: ") + QString::fromUtf8(error.what()));
    }
}
void ConnectionWorker::sendText(quint64 request, QString text) {
    if (text.trimmed().isEmpty()) { failSubmission(request, QStringLiteral("Введите текст сообщения")); return; }
    submit(request, ContentType::text, text.toUtf8(), {});
}
void ConnectionWorker::sendFile(quint64 request, QString path, bool image) {
    if (!session_) { failSubmission(request, QStringLiteral("Сначала откройте соединение")); return; }
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) { failSubmission(request, QStringLiteral("Не удалось открыть файл: ") + file.errorString()); return; }
    if (file.size() > max_object_bytes || file.size() < 0) { failSubmission(request, QStringLiteral("Размер файла должен быть не больше 64 МиБ")); return; }
    const auto name = QFileInfo(path).fileName();
    if (name.toUtf8().size() > static_cast<int>(kMaxMessageName)) { failSubmission(request, QStringLiteral("Имя файла слишком длинное: максимум 118 байт UTF-8")); return; }
    const auto expected = file.size();
    const auto bytes = file.read(max_object_bytes + 1);
    if (file.error() != QFileDevice::NoError || bytes.size() != expected || !file.atEnd()) {
        failSubmission(request, QStringLiteral("Файл изменился или не прочитан целиком")); return;
    }
    submit(request, image ? ContentType::image : ContentType::file, bytes, name, QFileInfo(path).absoluteFilePath());
}

QString ConnectionWorker::saveReceived(const SessionEvent& event) {
    QDir directory(settings_.receive_directory);
    if (!directory.exists() && !directory.mkpath(QStringLiteral("."))) throw std::runtime_error("Не удалось создать папку приёма");
    const auto name = safe_name(event.name.empty() ? (event.content == ContentType::text ? QStringLiteral("message.txt") : QStringLiteral("received.bin")) : utf8(event.name));
    QString path;
    for (unsigned suffix = 0;; ++suffix) {
        path = directory.filePath(QString::number(event.transfer_id) + '_' +
            (suffix == 0 ? QString{} : QString::number(suffix) + '_') + name);
        if (!QFileInfo::exists(path)) break;
    }
    QSaveFile file(path);
    file.setDirectWriteFallback(false);
    if (!file.open(QIODevice::WriteOnly)) throw std::runtime_error(file.errorString().toStdString());
    const auto count = static_cast<qint64>(event.data.size());
    if ((count != 0 && file.write(reinterpret_cast<const char*>(event.data.data()), count) != count) || !file.commit()) {
        throw std::runtime_error(file.errorString().toStdString());
    }
    return QFileInfo(path).absoluteFilePath();
}
QImage ConnectionWorker::preview(const QString& path) {
    QImageReader reader(path);
    reader.setAutoTransform(true);
    const auto format = reader.format().toLower();
    if (format != "png" && format != "jpeg" && format != "jpg" && format != "gif" && format != "bmp" && format != "webp") return {};
    const auto size = reader.size();
    if (!size.isValid() || static_cast<qint64>(size.width()) * size.height() > 16000000) return {};
    reader.setScaledSize(size.scaled(600, 320, Qt::KeepAspectRatio));
    return reader.read();
}

void ConnectionWorker::process(SessionEvent event) {
    if (event.type == SessionEventType::peer_up || event.type == SessionEventType::peer_down) {
        emit logLine(QStringLiteral("LINK"), event.type == SessionEventType::peer_up ? QStringLiteral("Удалённая станция на связи") : QStringLiteral("Удалённая станция не отвечает"));
        return;
    }
    const bool outgoing = event.type == SessionEventType::send_started || event.type == SessionEventType::send_progress ||
                          event.type == SessionEventType::send_complete || event.type == SessionEventType::send_failed;
    const auto key = transfer_key(outgoing, event.transfer_id);
    auto update = active_.value(key);
    update.key = key;
    update.id = event.transfer_id;
    update.outgoing = outgoing;
    update.content = event.content;
    update.name = event.name.empty() ? QStringLiteral("Текстовое сообщение") : utf8(event.name);
    const auto previous = update.bytes;
    update.bytes = event.bytes;
    update.total = event.total;
    if (update.bytes >= previous) {
        (outgoing ? acknowledged_bytes_ : received_bytes_) += update.bytes - previous;
    }
    update.state = update.total != 0 && update.bytes == update.total ? TransferState::verifying : TransferState::active;
    if (event.type == SessionEventType::send_complete) update.state = TransferState::complete;
    if (event.type == SessionEventType::message_received) {
        try {
            update.path = saveReceived(event);
            update.state = TransferState::complete;
            if (event.content == ContentType::text) update.text = preview_text(event.data);
            if (event.content == ContentType::image) update.preview = preview(update.path);
        } catch (const std::exception& error) {
            update.state = TransferState::failed;
            update.error = QStringLiteral("Принято и проверено, но не сохранено: ") + QString::fromUtf8(error.what());
            emit errorOccurred(update.error);
        }
    }
    if (event.type == SessionEventType::send_failed || event.type == SessionEventType::receive_failed) {
        update.state = TransferState::failed;
        update.error = utf8(event.error);
    }
    emit transferChanged(update);
    if (update.state == TransferState::complete || update.state == TransferState::failed) {
        active_.remove(key);
        emit logLine(update.state == TransferState::failed ? QStringLiteral("ERROR") : QStringLiteral("INFO"),
            QStringLiteral("%1 · %2 · %3 байт%4").arg(outgoing ? QStringLiteral("Отправка") : QStringLiteral("Приём"))
                .arg(update.name).arg(update.bytes).arg(update.error.isEmpty() ? QString{} : QStringLiteral(" · ") + update.error));
    } else active_.insert(key, update);
}

void ConnectionWorker::tick() {
    if (!session_) return;
    try {
        const auto now = TransportClock::now();
        if (now - last_local_ping_ >= std::chrono::seconds(2)) {
            transport_->ping(++ping_id_);
            last_local_ping_ = now;
        }
        for (auto& event : session_->poll(now)) process(std::move(event));
        if (now - last_stats_ >= std::chrono::milliseconds(200)) {
            GuiStatistics stats;
            stats.session = session_->stats();
            stats.tx = session_->tx_status();
            stats.transport = transport_->stats();
            stats.peer_alive = session_->peer_alive();
            stats.controller_responding = transport_->last_pong && now - *transport_->last_pong < std::chrono::seconds(5);
            stats.free_slots = transport_->free_slots;
            if (now - transport_->optical_state_at < std::chrono::seconds(3)) stats.optical_state = transport_->optical_state;
            if (const auto* serial = dynamic_cast<SerialTransport*>(transport_->inner.get())) stats.parser = serial->parser_stats();
            const auto seconds = std::chrono::duration<double>(now - last_stats_).count();
            const auto tx_bytes = acknowledged_bytes_ - previous_tx_bytes_;
            stats.tx_bytes_per_second = static_cast<double>(tx_bytes) / seconds;
            stats.rx_bytes_per_second = static_cast<double>(received_bytes_ - previous_rx_bytes_) / seconds;
            const bool stalled = session_->sending() && tx_bytes == 0;
            const auto retries = stats.session.retransmissions - previous_session_stats_.retransmissions;
            const auto timeouts = stats.tx.queue.status_timeouts - previous_tx_queue_stats_.status_timeouts;
            const auto empty_reports = stats.tx.queue.empty_buffer_reports - previous_tx_queue_stats_.empty_buffer_reports;
            if ((stalled && (!tx_stalled_ || empty_reports != 0)) || (tx_stalled_ && tx_bytes != 0) ||
                retries != 0 || timeouts != 0) {
                emit logLine(QStringLiteral("TX"), QStringLiteral(
                    "%1 Б/с за %2 мс · очередь ПК %3 · свободно в ESP %4 · ожидание ACK окна %5 · наведение %6"
                    " · за интервал TX %7, ACK %8, повторы %9, таймауты статуса %10, пустой буфер при очереди %11")
                    .arg(stats.tx_bytes_per_second, 0, 'f', 0).arg(seconds * 1000, 0, 'f', 0)
                    .arg(stats.tx.pending_packets)
                    .arg(stats.free_slots < 0 ? QStringLiteral("?") : QString::number(stats.free_slots))
                    .arg(stats.tx.waiting_for_window_ack ? QStringLiteral("да") : QStringLiteral("нет"))
                    .arg(stats.optical_state == OpticalState::searching ? QStringLiteral("да") : QStringLiteral("нет"))
                    .arg(stats.tx.queue.submitted_packets - previous_tx_queue_stats_.submitted_packets)
                    .arg(stats.session.acks_received - previous_session_stats_.acks_received)
                    .arg(retries).arg(timeouts).arg(empty_reports));
            }
            tx_stalled_ = stalled;
            previous_session_stats_ = stats.session;
            previous_tx_queue_stats_ = stats.tx.queue;
            previous_tx_bytes_ = acknowledged_bytes_;
            previous_rx_bytes_ = received_bytes_;
            last_stats_ = now;
            emit statisticsChanged(stats);
        }
    } catch (const std::exception& error) {
        disconnectWithReason(QStringLiteral("Соединение потеряно: ") + QString::fromUtf8(error.what()));
    }
}

void ConnectionWorker::saveCopy(QString source, QString destination) {
    try {
        if (QFileInfo(source).absoluteFilePath() == QFileInfo(destination).absoluteFilePath()) { emit fileSaved(destination); return; }
        QFile input(source);
        QSaveFile output(destination);
        output.setDirectWriteFallback(false);
        if (!input.open(QIODevice::ReadOnly) || !output.open(QIODevice::WriteOnly)) throw std::runtime_error("Не удалось открыть файл для сохранения");
        while (!input.atEnd()) {
            const auto block = input.read(65536);
            if (input.error() != QFileDevice::NoError || output.write(block) != block.size()) throw std::runtime_error("Ошибка копирования файла");
        }
        if (!output.commit()) throw std::runtime_error(output.errorString().toStdString());
        emit fileSaved(destination);
    } catch (const std::exception& error) {
        const auto message = QStringLiteral("Не удалось сохранить копию: ") + QString::fromUtf8(error.what());
        emit errorOccurred(message);
        emit logLine(QStringLiteral("ERROR"), message);
    }
}
} // namespace optical_link::gui
