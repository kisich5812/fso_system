#pragma once

#include "optical_link/framing.hpp"
#include "optical_link/session.hpp"
#include <QImage>
#include <QMetaType>
#include <QString>

namespace optical_link::gui {

enum class TransportMode { udp, serial };
enum class TransferState { queued, active, verifying, complete, failed };

struct ConnectionSettings {
    TransportMode mode = TransportMode::udp;
    QString serial_port;
    quint16 local_port = 9000;
    quint16 peer_port = 9001;
    double loss = 0;
    double corruption = 0;
    int corrupted_bytes = 10;
    QString receive_directory;
};
struct TransferUpdate {
    QString key;
    quint64 id = 0;
    bool outgoing = false;
    ContentType content = ContentType::text;
    TransferState state = TransferState::queued;
    QString name;
    quint64 bytes = 0;
    quint64 total = 0;
    QString path;
    QString text;
    QString error;
    QImage preview;
};
struct GuiStatistics {
    SessionStats session;
    SessionTxStatus tx;
    TransportStats transport;
    ParserStats parser;
    bool peer_alive = false;
    bool controller_responding = false;
    int free_slots = -1;
    OpticalState optical_state = OpticalState::unknown;
    double tx_bytes_per_second = 0;
    double rx_bytes_per_second = 0;
};

inline QString transfer_key(bool outgoing, quint64 id) {
    return (outgoing ? QStringLiteral("tx:") : QStringLiteral("rx:")) + QString::number(id);
}
} // namespace optical_link::gui

Q_DECLARE_METATYPE(optical_link::gui::ConnectionSettings)
Q_DECLARE_METATYPE(optical_link::gui::TransferUpdate)
Q_DECLARE_METATYPE(optical_link::gui::GuiStatistics)

namespace optical_link::gui {
inline void register_gui_types() {
    qRegisterMetaType<ConnectionSettings>();
    qRegisterMetaType<TransferUpdate>();
    qRegisterMetaType<GuiStatistics>();
}
}
