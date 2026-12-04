#pragma once

#include "connection_worker.hpp"
#include <QMainWindow>
#include <QHash>
#include <QThread>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QScrollArea;
class QSettings;
class QSpinBox;
class QStackedWidget;
class QTableWidget;
class QTabWidget;
class QVBoxLayout;

namespace optical_link::gui {
class MessageCard;

class MainWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(bool station_b = false, bool persist_settings = true, QWidget* parent = nullptr);
    ~MainWindow() override;
    [[nodiscard]] ConnectionSettings currentSettings() const;
    void applySettings(const ConnectionSettings& settings);
    [[nodiscard]] bool isConnected() const noexcept { return connected_; }
public slots:
    void queueFile(QString path, bool image);
signals:
    void connectionRequested(optical_link::gui::ConnectionSettings settings);
    void disconnectRequested();
    void textSubmitted(quint64 request, QString text);
    void fileSubmitted(quint64 request, QString path, bool image);
    void copyRequested(QString source, QString destination);
private:
    void buildUi();
    void loadPreferences();
    void savePreferences();
    void refreshPorts();
    void connectClicked();
    void sendClicked();
    void onConnection(bool open, const QString& detail);
    void onTransfer(const TransferUpdate& update);
    void onStatistics(const GuiStatistics& stats);
    void addLog(const QString& level, const QString& message);
    void showError(const QString& message);
    void openFolder(const QString& path);
    void saveAs(const QString& path);
    void updateProfile(bool station_b);
    int ensureRow(const TransferUpdate& update);
    bool station_b_;
    bool persist_;
    bool connected_ = false;
    bool opening_ = false;
    bool follow_chat_ = true;
    quint64 request_id_ = 0;
    quint64 pending_text_ = 0;
    QString submitted_draft_;
    QSettings* preferences_ = nullptr;
    QThread worker_thread_;
    ConnectionWorker* worker_;
    QComboBox* profile_;
    QComboBox* mode_;
    QComboBox* serial_port_;
    QPushButton* refresh_;
    QStackedWidget* transport_pages_;
    QSpinBox* local_port_;
    QSpinBox* peer_port_;
    QDoubleSpinBox* loss_;
    QDoubleSpinBox* corruption_;
    QSpinBox* error_bytes_;
    QLineEdit* directory_;
    QPushButton* directory_button_;
    QPushButton* connect_button_;
    QLabel* connection_detail_;
    QLabel* controller_status_;
    QLabel* peer_status_;
    QLabel* transport_badge_;
    QProgressBar* slots_;
    QLabel* rates_;
    QLabel* stats_packets_;
    QLabel* stats_retries_;
    QLabel* stats_corrected_;
    QLabel* stats_errors_;
    QLabel* error_banner_;
    QScrollArea* chat_scroll_;
    QVBoxLayout* chat_layout_;
    QWidget* empty_chat_;
    QPlainTextEdit* editor_;
    QPushButton* send_button_;
    QPushButton* file_button_;
    QPushButton* image_button_;
    QTabWidget* tabs_;
    QTableWidget* transfers_;
    QPlainTextEdit* log_;
    QHash<QString, int> rows_;
    QHash<QString, MessageCard*> cards_;
    QList<QString> card_order_;
};
} // namespace optical_link::gui
