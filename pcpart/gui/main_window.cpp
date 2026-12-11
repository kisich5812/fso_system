#include "main_window.hpp"
#include <QAbstractItemView>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSerialPortInfo>
#include <QSettings>
#include <QShortcut>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStackedWidget>
#include <QStatusBar>
#include <QStyle>
#include <QTableWidget>
#include <QTabWidget>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <functional>

namespace optical_link::gui {
namespace {
QString size_text(quint64 bytes) {
    if (bytes < 1024) return QString::number(bytes) + QStringLiteral(" Б");
    if (bytes < 1024 * 1024) return QString::number(static_cast<double>(bytes) / 1024, 'f', 1) + QStringLiteral(" КиБ");
    return QString::number(static_cast<double>(bytes) / (1024 * 1024), 'f', 1) + QStringLiteral(" МиБ");
}
QString state_text(TransferState state, bool outgoing) {
    switch (state) {
    case TransferState::queued: return QStringLiteral("В очереди");
    case TransferState::active: return outgoing ? QStringLiteral("Отправляется") : QStringLiteral("Принимается");
    case TransferState::verifying: return outgoing ? QStringLiteral("Ожидание подтверждения") : QStringLiteral("Проверка целостности");
    case TransferState::complete: return outgoing ? QStringLiteral("Доставлено") : QStringLiteral("Получено и проверено");
    case TransferState::failed: return QStringLiteral("Ошибка");
    }
    return {};
}
QString content_text(ContentType type) {
    return type == ContentType::text ? QStringLiteral("Текст") : type == ContentType::image ? QStringLiteral("Изображение") : QStringLiteral("Файл");
}
QLabel* label(const QString& text, const char* role = nullptr) {
    auto* result = new QLabel(text);
    result->setTextFormat(Qt::PlainText);
    if (role) result->setProperty("role", role);
    return result;
}
void repolish(QWidget* widget) { widget->style()->unpolish(widget); widget->style()->polish(widget); }
} // namespace

class MessageCard final : public QFrame {
public:
    bool finished = false;
    QWidget* row = nullptr;
    explicit MessageCard(const TransferUpdate& update, std::function<void(QString)> folder, std::function<void(QString)> save) {
        setObjectName(QStringLiteral("messageCard"));
        setProperty("outgoing", update.outgoing);
        setMaximumWidth(610);
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(16, 12, 16, 12);
        layout->setSpacing(7);
        auto* author = label((update.outgoing ? QStringLiteral("ВЫ") : QStringLiteral("СОБЕСЕДНИК")) +
                             QStringLiteral("   ·   ") + QDateTime::currentDateTime().toString(QStringLiteral("HH:mm")), "messageAuthor");
        layout->addWidget(author);
        name_ = label({}, "attachmentTitle");
        name_->setWordWrap(true);
        layout->addWidget(name_);
        image_ = label({});
        image_->setObjectName(QStringLiteral("imagePreview"));
        layout->addWidget(image_);
        body_ = label({});
        body_->setProperty("messageBody", true);
        body_->setWordWrap(true);
        body_->setTextInteractionFlags(Qt::TextSelectableByMouse);
        layout->addWidget(body_);
        status_ = label({}, "messageStatus");
        layout->addWidget(status_);
        auto* actions = new QHBoxLayout;
        folder_ = new QPushButton(QStringLiteral("Показать в папке"));
        save_ = new QPushButton(QStringLiteral("Сохранить как…"));
        folder_->setProperty("role", "link"); save_->setProperty("role", "link");
        actions->addWidget(folder_); actions->addWidget(save_); actions->addStretch();
        layout->addLayout(actions);
        connect(folder_, &QPushButton::clicked, this, [this, folder] { folder(path_); });
        connect(save_, &QPushButton::clicked, this, [this, save] { save(path_); });
        apply(update);
    }
    void apply(const TransferUpdate& update) {
        finished = update.state == TransferState::complete || update.state == TransferState::failed;
        setProperty("failed", update.state == TransferState::failed);
        name_->setText(content_text(update.content) + QStringLiteral(" · ") + update.name + QStringLiteral(" · ") + size_text(update.total));
        name_->setVisible(update.content != ContentType::text);
        body_->setText(update.text.left(12000));
        body_->setVisible(update.content == ContentType::text);
        image_->setVisible(!update.preview.isNull());
        if (!update.preview.isNull()) image_->setPixmap(QPixmap::fromImage(update.preview).scaled(480, 150, Qt::KeepAspectRatio, Qt::SmoothTransformation));
        status_->setText(update.state == TransferState::failed ? QStringLiteral("Не завершено · ") + update.error : state_text(update.state, update.outgoing));
        path_ = update.path;
        const bool available = !path_.isEmpty() && QFileInfo::exists(path_);
        folder_->setVisible(available);
        save_->setVisible(available);
        repolish(this);
    }
private:
    QLabel *name_, *image_, *body_, *status_;
    QPushButton *folder_, *save_;
    QString path_;
};

MainWindow::MainWindow(bool station_b, bool persist_settings, QWidget* parent)
    : QMainWindow(parent), station_b_(station_b), persist_(persist_settings), worker_(new ConnectionWorker) {
    register_gui_types();
    setObjectName(QStringLiteral("mainWindow"));
    resize(1360, 960);
    setMinimumSize(1110, 820);
    buildUi();
    if (persist_) preferences_ = new QSettings(QSettings::IniFormat, QSettings::UserScope, QStringLiteral("OpticalLink"), QStringLiteral("Desktop"), this);
    profile_->setCurrentIndex(station_b_ ? 1 : 0);
    loadPreferences();
    worker_->moveToThread(&worker_thread_);
    connect(&worker_thread_, &QThread::finished, worker_, &QObject::deleteLater);
    connect(this, &MainWindow::connectionRequested, worker_, &ConnectionWorker::openConnection);
    connect(this, &MainWindow::disconnectRequested, worker_, &ConnectionWorker::closeConnection);
    connect(this, &MainWindow::textSubmitted, worker_, &ConnectionWorker::sendText);
    connect(this, &MainWindow::fileSubmitted, worker_, &ConnectionWorker::sendFile);
    connect(this, &MainWindow::copyRequested, worker_, &ConnectionWorker::saveCopy);
    connect(worker_, &ConnectionWorker::connectionChanged, this, &MainWindow::onConnection);
    connect(worker_, &ConnectionWorker::transferChanged, this, &MainWindow::onTransfer);
    connect(worker_, &ConnectionWorker::statisticsChanged, this, &MainWindow::onStatistics);
    connect(worker_, &ConnectionWorker::logLine, this, &MainWindow::addLog);
    connect(worker_, &ConnectionWorker::errorOccurred, this, &MainWindow::showError);
    connect(worker_, &ConnectionWorker::fileSaved, this, [this](const QString& path) { statusBar()->showMessage(QStringLiteral("Сохранено: ") + path, 7000); });
    connect(worker_, &ConnectionWorker::submissionFinished, this, [this](quint64 request, bool accepted) {
        if (accepted) statusBar()->showMessage(QStringLiteral("Добавлено в очередь отправки"), 3000);
        if (request == pending_text_) {
            if (accepted && editor_->toPlainText() == submitted_draft_) editor_->clear();
            pending_text_ = 0;
            send_button_->setEnabled(connected_);
        }
    });
    connect(profile_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index) { updateProfile(index == 1); });
    worker_thread_.start();
    onConnection(false, {});
}
MainWindow::~MainWindow() {
    savePreferences();
    if (worker_thread_.isRunning()) {
        QMetaObject::invokeMethod(worker_, "closeConnection", Qt::BlockingQueuedConnection);
        worker_thread_.quit();
        worker_thread_.wait();
    }
}

void MainWindow::buildUi() {
    setStyleSheet(QStringLiteral(R"CSS(
        QMainWindow { background:#f3f5f8; }
        QWidget { font-family:'DejaVu Sans','Segoe UI',sans-serif; font-size:13px; color:#172b45; }
        QFrame#sidebar { background:#102238; border:none; }
        #sidebar QLabel { color:#c6d4e5; }
        #sidebar QLabel[role="brand"] { color:white; font-size:25px; font-weight:700; letter-spacing:3px; }
        #sidebar QLabel[role="section"] { color:#7f98b4; font-size:10px; font-weight:700; letter-spacing:1px; }
        #sidebar QLabel[role="aside"] { color:#8ea4bc; font-size:11px; }
        #sidebar QComboBox,#sidebar QLineEdit,#sidebar QSpinBox,#sidebar QDoubleSpinBox { background:#1b344e; color:#edf5ff; border:1px solid #334c67; border-radius:6px; padding:7px; min-height:18px; }
        #sidebar QComboBox QAbstractItemView { background:#1b344e; color:white; selection-background-color:#315e88; }
        #sidebar QPushButton { color:#dce9f7; background:#203c57; border:1px solid #3a536d; border-radius:6px; padding:8px; }
        #sidebar QPushButton:hover { background:#2d4d6c; }
        QLabel[role="title"] { font-size:25px; font-weight:700; color:#142a43; }
        QLabel[role="muted"] { color:#76869a; font-size:12px; }
        QLabel[role="sectionTitle"] { font-size:15px; font-weight:700; }
        QLabel#transportBadge { background:#e6edff; color:#3459ae; padding:7px 12px; border-radius:6px; font-size:10px; font-weight:700; }
        QLabel#peerStatus { background:#ebeff4; color:#63748a; padding:6px 10px; border-radius:5px; font-size:11px; }
        QLabel#peerStatus[alive="true"] { background:#e0f4eb; color:#177352; }
        QFrame[role="panel"],QFrame[role="metric"] { background:white; border:1px solid #e0e6ed; border-radius:10px; }
        QLabel[role="metricValue"] { font-size:23px; font-weight:700; color:#1d3c60; }
        QLabel[role="metricTitle"] { font-size:10px; color:#7d8a9b; letter-spacing:1px; }
        QPushButton { padding:8px 13px; background:white; border:1px solid #dbe2eb; border-radius:6px; color:#39516c; }
        QPushButton:hover { background:#edf3ff; border-color:#a4bce7; }
        QPushButton:disabled { color:#a1adbc; background:#f0f3f7; border-color:#e0e6ed; }
        QPushButton[role="primary"],#sidebar QPushButton[role="primary"] { background:#2864df; color:white; border:1px solid #2864df; font-weight:600; padding:10px 16px; }
        QPushButton[role="primary"]:hover { background:#2057c8; }
        QPushButton[role="primary"]:disabled { background:#acc0e6; border-color:#acc0e6; color:white; }
        QPushButton[role="link"] { color:#3267b2; padding:3px 0px; border:none; background:transparent; font-size:11px; }
        QPlainTextEdit { background:white; border:1px solid #e2e7ef; border-radius:7px; padding:7px; selection-background-color:#d4e3ff; }
        #messageEditor { background:#f7f9fc; border:none; }
        QScrollArea { border:none; background:white; }
        #chatContent { background:white; }
        QFrame#messageCard { background:#f0f4f9; border:1px solid #e5eaf1; border-radius:10px; }
        QFrame#messageCard[outgoing="true"] { background:#edf3ff; border-color:#d8e5ff; }
        QFrame#messageCard[failed="true"] { border-color:#e5b7b7; }
        QLabel[role="messageAuthor"] { color:#66809e; font-size:10px; font-weight:600; }
        QLabel[role="attachmentTitle"] { font-size:13px; font-weight:600; }
        QLabel[role="messageStatus"] { color:#70849c; font-size:10px; }
        QTabWidget::pane { border:1px solid #e0e6ed; background:white; border-radius:7px; }
        QTabBar::tab { background:transparent; color:#7c8ba0; padding:10px 18px; border-bottom:2px solid transparent; font-weight:600; }
        QTabBar::tab:selected { color:#2864df; border-bottom:2px solid #2864df; }
        QTableWidget { border:none; background:white; gridline-color:#edf0f5; selection-background-color:#e7effd; selection-color:#203e65; }
        QHeaderView::section { background:#f8fafc; color:#76869a; font-size:10px; font-weight:600; border:none; padding:9px; }
        QProgressBar { background:#eaf0f8; border:none; border-radius:4px; text-align:center; color:#3b587b; font-size:10px; min-height:16px; }
        QProgressBar::chunk { background:#80a7ed; border-radius:4px; }
        #sidebar QProgressBar { background:#243e58; color:#c7d9ee; }
        #sidebar QProgressBar::chunk { background:#3d75bd; }
        #errorBanner { background:#fff0ee; color:#a44438; border:1px solid #f1d3ce; border-radius:6px; padding:9px; }
        QStatusBar { background:#f3f5f8; color:#76869a; font-size:11px; }
    )CSS"));
    auto* root = new QWidget;
    auto* root_layout = new QHBoxLayout(root);
    root_layout->setContentsMargins(0, 0, 0, 0);
    root_layout->setSpacing(0);
    auto* side = new QFrame;
    side->setObjectName(QStringLiteral("sidebar"));
    side->setFixedWidth(270);
    auto* sidebar = new QVBoxLayout(side);
    sidebar->setContentsMargins(20, 26, 20, 20);
    sidebar->setSpacing(12);
    sidebar->addWidget(label(QStringLiteral("FSO"), "brand"));
    sidebar->addWidget(label(QStringLiteral("Оптическая станция"), "aside"));
    sidebar->addSpacing(10);
    sidebar->addWidget(label(QStringLiteral("РАБОЧЕЕ МЕСТО"), "section"));
    profile_ = new QComboBox;
    profile_->setObjectName(QStringLiteral("stationProfile"));
    profile_->addItems({QStringLiteral("Станция A"), QStringLiteral("Станция B")});
    sidebar->addWidget(profile_);
    sidebar->addWidget(label(QStringLiteral("ПОДКЛЮЧЕНИЕ"), "section"));
    mode_ = new QComboBox;
    mode_->setObjectName(QStringLiteral("transportMode"));
    mode_->addItems({QStringLiteral("UDP-эмулятор"), QStringLiteral("USB-UART")});
    sidebar->addWidget(mode_);
    transport_pages_ = new QStackedWidget;
    auto* udp = new QWidget;
    auto* udp_layout = new QVBoxLayout(udp);
    udp_layout->setContentsMargins(0, 0, 0, 0);
    udp_layout->setSpacing(8);
    udp_layout->addWidget(label(QStringLiteral("Локальный порт"), "aside"));
    local_port_ = new QSpinBox;
    local_port_->setObjectName(QStringLiteral("localPort"));
    local_port_->setRange(1, 65535);
    udp_layout->addWidget(local_port_);
    udp_layout->addWidget(label(QStringLiteral("Порт второй станции"), "aside"));
    peer_port_ = new QSpinBox;
    peer_port_->setObjectName(QStringLiteral("peerPort"));
    peer_port_->setRange(1, 65535);
    udp_layout->addWidget(peer_port_);
    auto* errors = new QFormLayout;
    errors->setContentsMargins(0, 5, 0, 0);
    loss_ = new QDoubleSpinBox;
    loss_->setRange(0, 100); loss_->setSuffix(QStringLiteral(" %")); loss_->setDecimals(1);
    loss_->setObjectName(QStringLiteral("lossPercent"));
    corruption_ = new QDoubleSpinBox;
    corruption_->setRange(0, 100); corruption_->setSuffix(QStringLiteral(" %")); corruption_->setDecimals(1);
    corruption_->setObjectName(QStringLiteral("corruptionPercent"));
    error_bytes_ = new QSpinBox;
    error_bytes_->setRange(1, 255); error_bytes_->setValue(10);
    error_bytes_->setObjectName(QStringLiteral("errorBytes"));
    errors->addRow(label(QStringLiteral("Потери"), "aside"), loss_);
    errors->addRow(label(QStringLiteral("Порча"), "aside"), corruption_);
    errors->addRow(label(QStringLiteral("Байт / пакет"), "aside"), error_bytes_);
    udp_layout->addLayout(errors);
    auto* udp_hint = label(QStringLiteral("Два окна на одном ПК.\nАдрес: 127.0.0.1"), "aside");
    udp_layout->addWidget(udp_hint);
    udp_layout->addStretch();
    transport_pages_->addWidget(udp);
    auto* serial = new QWidget;
    auto* serial_layout = new QVBoxLayout(serial);
    serial_layout->setContentsMargins(0, 0, 0, 0);
    serial_layout->addWidget(label(QStringLiteral("Последовательный порт"), "aside"));
    serial_port_ = new QComboBox;
    serial_port_->setObjectName(QStringLiteral("serialPort"));
    serial_port_->setEditable(true);
    serial_port_->lineEdit()->setPlaceholderText(QStringLiteral("COM14 / /dev/ttyUSB0"));
    serial_layout->addWidget(serial_port_);
    refresh_ = new QPushButton(QStringLiteral("Обновить список"));
    serial_layout->addWidget(refresh_);
    serial_layout->addWidget(label(QStringLiteral("921600 бод · 8N1\nБез управления потоком\nCH343 · 1a86:55d3"), "aside"));
    serial_layout->addStretch();
    transport_pages_->addWidget(serial);
    sidebar->addWidget(transport_pages_);
    connect(mode_, qOverload<int>(&QComboBox::currentIndexChanged), transport_pages_, &QStackedWidget::setCurrentIndex);
    connect(mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index) {
        transport_badge_->setText(index == 0 ? QStringLiteral("UDP · ЭМУЛЯТОР") : QStringLiteral("USB-UART"));
    });
    connect(refresh_, &QPushButton::clicked, this, &MainWindow::refreshPorts);
    refreshPorts();
    sidebar->addWidget(label(QStringLiteral("ПАПКА ПРИЁМА"), "section"));
    directory_ = new QLineEdit;
    directory_->setObjectName(QStringLiteral("receiveDirectory"));
    sidebar->addWidget(directory_);
    directory_button_ = new QPushButton(QStringLiteral("Выбрать папку…"));
    sidebar->addWidget(directory_button_);
    connect(directory_button_, &QPushButton::clicked, this, [this] {
        const auto selected = QFileDialog::getExistingDirectory(this, QStringLiteral("Папка для принятых файлов"), directory_->text());
        if (!selected.isEmpty()) directory_->setText(selected);
    });
    connect_button_ = new QPushButton(QStringLiteral("Подключить"));
    connect_button_->setObjectName(QStringLiteral("connectButton"));
    connect_button_->setProperty("role", "primary");
    sidebar->addWidget(connect_button_);
    connect(connect_button_, &QPushButton::clicked, this, &MainWindow::connectClicked);
    sidebar->addSpacing(8);
    sidebar->addWidget(label(QStringLiteral("ЛОКАЛЬНЫЙ КОНТРОЛЛЕР"), "section"));
    controller_status_ = label(QStringLiteral("Нет соединения"), "aside");
    controller_status_->setObjectName(QStringLiteral("controllerStatus"));
    sidebar->addWidget(controller_status_);
    slots_ = new QProgressBar;
    slots_->setRange(0, 4); slots_->setValue(0); slots_->setFormat(QStringLiteral("Буфер: — / 4"));
    sidebar->addWidget(slots_);
    auto* slot_hint = label(QStringLiteral("Последний статус занятых слотов"), "aside");
    slot_hint->setWordWrap(true);
    sidebar->addWidget(slot_hint);
    sidebar->addStretch();
    auto* footer = label(QStringLiteral("133.3 кГц · RS(255, 223)\n217 байт данных в пакете"), "aside");
    sidebar->addWidget(footer);
    root_layout->addWidget(side);

    auto* main = new QWidget;
    auto* layout = new QVBoxLayout(main);
    layout->setContentsMargins(24, 22, 24, 8);
    layout->setSpacing(15);
    auto* heading = new QHBoxLayout;
    auto* headings = new QVBoxLayout;
    headings->addWidget(label(QStringLiteral("Канал связи"), "title"));
    connection_detail_ = label(QStringLiteral("Выберите транспорт и откройте соединение"), "muted");
    headings->addWidget(connection_detail_);
    heading->addLayout(headings); heading->addStretch();
    transport_badge_ = label(QStringLiteral("UDP · ЭМУЛЯТОР"));
    transport_badge_->setObjectName(QStringLiteral("transportBadge"));
    heading->addWidget(transport_badge_);
    layout->addLayout(heading);
    error_banner_ = label({});
    error_banner_->setObjectName(QStringLiteral("errorBanner"));
    error_banner_->setWordWrap(true); error_banner_->hide();
    layout->addWidget(error_banner_);
    auto* metrics = new QHBoxLayout;
    metrics->setSpacing(12);
    const auto metric = [&](const QString& title, const QString& name, QLabel*& value) {
        auto* panel = new QFrame;
        panel->setProperty("role", "metric");
        auto* box = new QVBoxLayout(panel);
        box->setContentsMargins(16, 12, 16, 12);
        box->addWidget(label(title, "metricTitle"));
        value = label(QStringLiteral("0"), "metricValue"); value->setObjectName(name);
        box->addWidget(value);
        metrics->addWidget(panel, 1);
    };
    metric(QStringLiteral("ПАКЕТЫ · TX / RX"), QStringLiteral("statsPackets"), stats_packets_);
    metric(QStringLiteral("ПОВТОРНЫЕ ОТПРАВКИ"), QStringLiteral("statsRetries"), stats_retries_);
    metric(QStringLiteral("ИСПРАВЛЕНО БАЙТ RS"), QStringLiteral("statsCorrected"), stats_corrected_);
    metric(QStringLiteral("ОШИБКИ ДЕКОДИРОВАНИЯ"), QStringLiteral("statsErrors"), stats_errors_);
    layout->addLayout(metrics);
    auto* chat = new QFrame;
    chat->setProperty("role", "panel");
    auto* chat_box = new QVBoxLayout(chat);
    chat_box->setContentsMargins(16, 12, 16, 12);
    auto* chat_heading = new QHBoxLayout;
    chat_heading->addWidget(label(QStringLiteral("Сообщения"), "sectionTitle"));
    chat_heading->addStretch();
    peer_status_ = label(QStringLiteral("Нет соединения"));
    peer_status_->setObjectName(QStringLiteral("peerStatus"));
    chat_heading->addWidget(peer_status_);
    chat_box->addLayout(chat_heading);
    chat_scroll_ = new QScrollArea;
    chat_scroll_->setWidgetResizable(true);
    auto* chat_content = new QWidget;
    chat_content->setObjectName(QStringLiteral("chatContent"));
    chat_layout_ = new QVBoxLayout(chat_content);
    chat_layout_->setContentsMargins(4, 8, 4, 8);
    chat_layout_->setSpacing(12);
    empty_chat_ = new QWidget;
    auto* empty_layout = new QVBoxLayout(empty_chat_);
    empty_layout->addStretch();
    auto* empty_title = label(QStringLiteral("Готовы к обмену"), "sectionTitle");
    empty_title->setAlignment(Qt::AlignCenter);
    empty_layout->addWidget(empty_title);
    auto* empty_sub = label(QStringLiteral("Подключите вторую станцию, чтобы отправить\nсообщение, изображение или файл."), "muted");
    empty_sub->setAlignment(Qt::AlignCenter);
    empty_layout->addWidget(empty_sub); empty_layout->addStretch();
    chat_layout_->addWidget(empty_chat_, 1);
    chat_layout_->addStretch();
    chat_scroll_->setWidget(chat_content);
    connect(chat_scroll_->verticalScrollBar(), &QScrollBar::rangeChanged, this, [this](int, int maximum) {
        if (follow_chat_) chat_scroll_->verticalScrollBar()->setValue(maximum);
    });
    connect(chat_scroll_->verticalScrollBar(), &QScrollBar::actionTriggered, this, [this](int) {
        QTimer::singleShot(0, this, [this] {
            auto* bar = chat_scroll_->verticalScrollBar();
            follow_chat_ = bar->value() >= bar->maximum() - 24;
        });
    });
    chat_box->addWidget(chat_scroll_, 1);
    editor_ = new QPlainTextEdit;
    editor_->setObjectName(QStringLiteral("messageEditor"));
    editor_->setPlaceholderText(QStringLiteral("Напишите сообщение…   Ctrl+Enter — отправить"));
    editor_->setFixedHeight(68);
    chat_box->addWidget(editor_);
    auto* actions = new QHBoxLayout;
    file_button_ = new QPushButton(QStringLiteral("Прикрепить файл"));
    file_button_->setObjectName(QStringLiteral("attachFileButton"));
    image_button_ = new QPushButton(QStringLiteral("Изображение"));
    image_button_->setObjectName(QStringLiteral("attachImageButton"));
    actions->addWidget(file_button_); actions->addWidget(image_button_); actions->addStretch();
    send_button_ = new QPushButton(QStringLiteral("Отправить  →"));
    send_button_->setObjectName(QStringLiteral("sendButton")); send_button_->setProperty("role", "primary");
    actions->addWidget(send_button_);
    chat_box->addLayout(actions);
    layout->addWidget(chat, 1);
    connect(send_button_, &QPushButton::clicked, this, &MainWindow::sendClicked);
    connect(new QShortcut(QKeySequence(QStringLiteral("Ctrl+Return")), editor_), &QShortcut::activated, this, &MainWindow::sendClicked);
    connect(new QShortcut(QKeySequence(QStringLiteral("Ctrl+Enter")), editor_), &QShortcut::activated, this, &MainWindow::sendClicked);
    connect(file_button_, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("Отправить файл"));
        if (!path.isEmpty()) queueFile(path, false);
    });
    connect(image_button_, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("Отправить изображение"), {}, QStringLiteral("Изображения (*.png *.jpg *.jpeg *.webp *.bmp *.gif);;Все файлы (*)"));
        if (!path.isEmpty()) queueFile(path, true);
    });
    tabs_ = new QTabWidget;
    tabs_->setObjectName(QStringLiteral("detailsTabs"));
    transfers_ = new QTableWidget(0, 5);
    transfers_->setObjectName(QStringLiteral("transferTable"));
    transfers_->setHorizontalHeaderLabels({QStringLiteral("НАПРАВЛЕНИЕ"), QStringLiteral("ОБЪЕКТ"), QStringLiteral("ОБЪЁМ"), QStringLiteral("ПРОГРЕСС"), QStringLiteral("СОСТОЯНИЕ")});
    transfers_->verticalHeader()->hide();
    transfers_->setSelectionBehavior(QAbstractItemView::SelectRows);
    transfers_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    transfers_->setShowGrid(false);
    transfers_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    transfers_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    transfers_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    transfers_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Fixed);
    transfers_->setColumnWidth(3, 125);
    transfers_->horizontalHeader()->setSectionResizeMode(4, QHeaderView::ResizeToContents);
    tabs_->addTab(transfers_, QStringLiteral("Передачи"));
    log_ = new QPlainTextEdit;
    log_->setObjectName(QStringLiteral("eventLog"));
    log_->setReadOnly(true); log_->setMaximumBlockCount(1000);
    tabs_->addTab(log_, QStringLiteral("Журнал"));
    tabs_->setMinimumHeight(175); tabs_->setMaximumHeight(225);
    layout->addWidget(tabs_);
    rates_ = label(QStringLiteral("TX 0 Б/с    ·    RX 0 Б/с"), "muted");
    layout->addWidget(rates_);
    root_layout->addWidget(main, 1);
    setCentralWidget(root);
    statusBar()->showMessage(QStringLiteral("Готово. Данные передаются с подтверждением и проверкой целостности."));
}

ConnectionSettings MainWindow::currentSettings() const {
    ConnectionSettings settings;
    settings.mode = mode_->currentIndex() == 0 ? TransportMode::udp : TransportMode::serial;
    settings.local_port = static_cast<quint16>(local_port_->value());
    settings.peer_port = static_cast<quint16>(peer_port_->value());
    const auto index = serial_port_->currentIndex();
    settings.serial_port = index >= 0 && serial_port_->currentText() == serial_port_->itemText(index)
        ? serial_port_->itemData(index).toString() : serial_port_->currentText().trimmed();
    settings.loss = loss_->value(); settings.corruption = corruption_->value(); settings.corrupted_bytes = error_bytes_->value();
    settings.receive_directory = directory_->text().trimmed();
    return settings;
}
void MainWindow::applySettings(const ConnectionSettings& settings) {
    if (connected_ || opening_) return;
    mode_->setCurrentIndex(settings.mode == TransportMode::udp ? 0 : 1);
    local_port_->setValue(settings.local_port); peer_port_->setValue(settings.peer_port);
    if (!settings.serial_port.isEmpty()) serial_port_->setEditText(settings.serial_port);
    loss_->setValue(settings.loss); corruption_->setValue(settings.corruption); error_bytes_->setValue(settings.corrupted_bytes);
    directory_->setText(settings.receive_directory);
}
void MainWindow::loadPreferences() {
    ConnectionSettings defaults;
    defaults.local_port = station_b_ ? 9001 : 9000;
    defaults.peer_port = station_b_ ? 9000 : 9001;
    auto downloads = QStandardPaths::writableLocation(QStandardPaths::DownloadLocation);
    if (downloads.isEmpty()) downloads = QDir::homePath();
    defaults.receive_directory = QDir(downloads).filePath(station_b_ ? QStringLiteral("OpticalLink/Station-B") : QStringLiteral("OpticalLink/Station-A"));
    if (preferences_) {
        preferences_->beginGroup(station_b_ ? QStringLiteral("station-b") : QStringLiteral("station-a"));
        defaults.mode = preferences_->value(QStringLiteral("mode"), 0).toInt() == 0 ? TransportMode::udp : TransportMode::serial;
        defaults.serial_port = preferences_->value(QStringLiteral("serial")).toString();
        defaults.local_port = static_cast<quint16>(preferences_->value(QStringLiteral("local"), defaults.local_port).toUInt());
        defaults.peer_port = static_cast<quint16>(preferences_->value(QStringLiteral("peer"), defaults.peer_port).toUInt());
        defaults.loss = preferences_->value(QStringLiteral("loss"), 0).toDouble();
        defaults.corruption = preferences_->value(QStringLiteral("corrupt"), 0).toDouble();
        defaults.corrupted_bytes = preferences_->value(QStringLiteral("error-bytes"), 10).toInt();
        defaults.receive_directory = preferences_->value(QStringLiteral("directory"), defaults.receive_directory).toString();
        const auto geometry = preferences_->value(QStringLiteral("geometry")).toByteArray();
        if (!geometry.isEmpty()) restoreGeometry(geometry);
        preferences_->endGroup();
    }
    applySettings(defaults);
    setWindowTitle(station_b_ ? QStringLiteral("Optical Link · Станция B") : QStringLiteral("Optical Link · Станция A"));
}
void MainWindow::savePreferences() {
    if (!preferences_) return;
    const auto settings = currentSettings();
    preferences_->beginGroup(station_b_ ? QStringLiteral("station-b") : QStringLiteral("station-a"));
    preferences_->setValue(QStringLiteral("mode"), settings.mode == TransportMode::udp ? 0 : 1);
    preferences_->setValue(QStringLiteral("serial"), settings.serial_port);
    preferences_->setValue(QStringLiteral("local"), settings.local_port); preferences_->setValue(QStringLiteral("peer"), settings.peer_port);
    preferences_->setValue(QStringLiteral("loss"), settings.loss); preferences_->setValue(QStringLiteral("corrupt"), settings.corruption);
    preferences_->setValue(QStringLiteral("error-bytes"), settings.corrupted_bytes);
    preferences_->setValue(QStringLiteral("directory"), settings.receive_directory); preferences_->setValue(QStringLiteral("geometry"), saveGeometry());
    preferences_->endGroup(); preferences_->sync();
}
void MainWindow::updateProfile(bool station_b) {
    if (connected_ || opening_ || station_b == station_b_) return;
    savePreferences(); station_b_ = station_b; loadPreferences();
}
void MainWindow::refreshPorts() {
    const auto index = serial_port_->currentIndex();
    const auto previous = index >= 0 && serial_port_->currentText() == serial_port_->itemText(index)
        ? serial_port_->itemData(index).toString() : serial_port_->currentText();
    serial_port_->clear();
    auto available = QSerialPortInfo::availablePorts();
    const auto ch343 = [](const QSerialPortInfo& port) { return port.hasVendorIdentifier() && port.hasProductIdentifier() && port.vendorIdentifier() == 0x1a86 && port.productIdentifier() == 0x55d3; };
    std::stable_sort(available.begin(), available.end(), [&](const auto& a, const auto& b) { return ch343(a) && !ch343(b); });
    for (const auto& port : available) {
        QString text = port.portName();
        if (!port.description().isEmpty()) text += QStringLiteral(" · ") + port.description();
        if (port.hasVendorIdentifier() && port.hasProductIdentifier() && port.vendorIdentifier() == 0x1a86 && port.productIdentifier() == 0x55d3) text += QStringLiteral(" · CH343");
        serial_port_->addItem(text, port.systemLocation());
    }
    if (!previous.isEmpty()) {
        const auto matching = serial_port_->findData(previous);
        if (matching >= 0) serial_port_->setCurrentIndex(matching); else serial_port_->setEditText(previous);
    }
    else if (serial_port_->count() == 0) serial_port_->setCurrentIndex(-1);
}
void MainWindow::connectClicked() {
    error_banner_->hide();
    if (connected_) { connect_button_->setEnabled(false); emit disconnectRequested(); return; }
    if (opening_) return;
    savePreferences();
    opening_ = true;
    connect_button_->setEnabled(false);
    connect_button_->setText(QStringLiteral("Подключение…"));
    emit connectionRequested(currentSettings());
}
void MainWindow::onConnection(bool open, const QString& detail) {
    connected_ = open; opening_ = false;
    connect_button_->setEnabled(true);
    connect_button_->setText(open ? QStringLiteral("Отключить") : QStringLiteral("Подключить"));
    for (auto* widget : std::array<QWidget*, 6>{profile_, mode_, transport_pages_, directory_, directory_button_, refresh_}) widget->setEnabled(!open);
    send_button_->setEnabled(open && pending_text_ == 0);
    file_button_->setEnabled(open); image_button_->setEnabled(open);
    connection_detail_->setText(open ? detail : QStringLiteral("Выберите транспорт и откройте соединение"));
    peer_status_->setText(open ? QStringLiteral("Ожидаем собеседника") : QStringLiteral("Нет соединения"));
    peer_status_->setProperty("alive", false); repolish(peer_status_);
    controller_status_->setText(open ? QStringLiteral("Ожидание ответа…") : QStringLiteral("Нет соединения"));
    if (!open) { slots_->setValue(0); slots_->setFormat(QStringLiteral("Буфер: — / 4")); rates_->setText(QStringLiteral("TX 0 Б/с    ·    RX 0 Б/с")); }
}
void MainWindow::sendClicked() {
    if (!connected_ || pending_text_ != 0 || editor_->toPlainText().trimmed().isEmpty()) return;
    pending_text_ = ++request_id_;
    submitted_draft_ = editor_->toPlainText();
    send_button_->setEnabled(false);
    emit textSubmitted(pending_text_, submitted_draft_);
}
void MainWindow::queueFile(QString path, bool image) {
    if (!connected_ || path.isEmpty()) return;
    statusBar()->showMessage(QStringLiteral("Чтение файла: ") + QFileInfo(path).fileName());
    emit fileSubmitted(++request_id_, std::move(path), image);
}
int MainWindow::ensureRow(const TransferUpdate& update) {
    if (rows_.contains(update.key)) return rows_.value(update.key);
    if (transfers_->rowCount() >= 500) {
        for (int row = 0; row < transfers_->rowCount(); ++row) {
            if (!transfers_->item(row, 4)->data(Qt::UserRole).toBool()) continue;
            rows_.remove(transfers_->item(row, 0)->data(Qt::UserRole).toString());
            transfers_->removeRow(row);
            for (auto it = rows_.begin(); it != rows_.end(); ++it) if (it.value() > row) --it.value();
            break;
        }
    }
    const auto row = transfers_->rowCount();
    transfers_->insertRow(row);
    transfers_->setRowHeight(row, 38);
    auto* direction = new QTableWidgetItem(update.outgoing ? QStringLiteral("↑  Отправка") : QStringLiteral("↓  Приём"));
    direction->setData(Qt::UserRole, update.key);
    transfers_->setItem(row, 0, direction);
    for (int col : {1, 2, 4}) transfers_->setItem(row, col, new QTableWidgetItem);
    auto* container = new QWidget;
    auto* progress_layout = new QHBoxLayout(container);
    progress_layout->setContentsMargins(6, 7, 6, 7);
    auto* progress = new QProgressBar;
    progress->setObjectName(QStringLiteral("transferProgress"));
    progress->setFixedHeight(18);
    progress->setRange(0, 100); progress->setValue(0);
    progress_layout->addWidget(progress);
    transfers_->setCellWidget(row, 3, container);
    rows_.insert(update.key, row);
    return row;
}
void MainWindow::onTransfer(const TransferUpdate& update) {
    const auto row = ensureRow(update);
    transfers_->item(row, 1)->setText(update.name);
    transfers_->item(row, 1)->setToolTip(content_text(update.content) + QStringLiteral(" · ID ") + QString::number(update.id));
    transfers_->item(row, 2)->setText(size_text(update.bytes) + QStringLiteral(" / ") + size_text(update.total));
    transfers_->item(row, 4)->setText(state_text(update.state, update.outgoing));
    transfers_->item(row, 4)->setToolTip(update.error);
    const bool finished = update.state == TransferState::complete || update.state == TransferState::failed;
    transfers_->item(row, 4)->setData(Qt::UserRole, finished);
    auto* progress = transfers_->cellWidget(row, 3)->findChild<QProgressBar*>(QStringLiteral("transferProgress"));
    const auto percent = update.total != 0 ? static_cast<int>(std::min<quint64>(100, update.bytes * 100 / update.total)) : (update.state == TransferState::complete ? 100 : 0);
    progress->setValue(percent);
    if (update.state == TransferState::failed) progress->setStyleSheet(QStringLiteral("QProgressBar::chunk { background:#db8a83; }"));
    if (update.outgoing || update.state == TransferState::complete) {
        empty_chat_->hide();
        auto* card = cards_.value(update.key, nullptr);
        if (!card) {
            card = new MessageCard(update, [this](const QString& path) { openFolder(path); }, [this](const QString& path) { saveAs(path); });
            auto* row_widget = new QWidget;
            auto* box = new QHBoxLayout(row_widget);
            box->setContentsMargins(0, 0, 0, 0);
            if (update.outgoing) box->addStretch();
            box->addWidget(card);
            if (!update.outgoing) box->addStretch();
            card->row = row_widget;
            cards_.insert(update.key, card); card_order_.push_back(update.key);
            chat_layout_->insertWidget(chat_layout_->count() - 1, row_widget);
            if (card_order_.size() > 200) {
                for (const auto& key : card_order_) {
                    auto* oldest = cards_.value(key);
                    if (!oldest->finished) continue;
                    cards_.remove(key); card_order_.removeOne(key); oldest->row->deleteLater(); break;
                }
            }
            if (follow_chat_) QTimer::singleShot(30, this, [this] {
                if (follow_chat_) chat_scroll_->verticalScrollBar()->setValue(chat_scroll_->verticalScrollBar()->maximum());
            });
        } else card->apply(update);
    }
    if (update.state == TransferState::failed && !update.error.isEmpty()) showError(update.error);
    if (update.state == TransferState::complete) statusBar()->showMessage((update.outgoing ? QStringLiteral("Доставлено: ") : QStringLiteral("Получено: ")) + update.name, 5000);
}
void MainWindow::onStatistics(const GuiStatistics& stats) {
    if (!connected_) return;
    stats_packets_->setText(QStringLiteral("%1 / %2").arg(stats.session.submitted_packets).arg(stats.session.received_packets));
    stats_retries_->setText(QString::number(stats.session.retransmissions));
    stats_corrected_->setText(QString::number(stats.session.corrected_symbols));
    stats_errors_->setText(QString::number(stats.session.decode_failures));
    stats_errors_->setToolTip(QStringLiteral("Ошибки протокола: %1\nUART CRC: %2\nUART COBS: %3\nДубликаты: %4\nПотери эмулятора: %5\nПорча эмулятора: %6")
        .arg(stats.session.protocol_errors).arg(stats.parser.invalid_crc).arg(stats.parser.invalid_cobs).arg(stats.session.duplicate_fragments)
        .arg(stats.transport.simulated_drops).arg(stats.transport.simulated_corruptions));
    const bool aligning = stats.optical_state == OpticalState::searching;
    peer_status_->setText(aligning ? QStringLiteral("Наведение луча")
        : stats.peer_alive ? QStringLiteral("●  Собеседник на связи") : QStringLiteral("Ожидаем собеседника"));
    peer_status_->setProperty("alive", stats.peer_alive); repolish(peer_status_);
    controller_status_->setText(stats.controller_responding ? (mode_->currentIndex() == 0 ? QStringLiteral("Эмулятор отвечает") : QStringLiteral("ESP отвечает по UART")) : QStringLiteral("Нет ответа на локальный PING"));
    if (aligning) { slots_->setValue(0); slots_->setFormat(QStringLiteral("Передача приостановлена")); }
    else if (stats.free_slots >= 0) { slots_->setValue(4 - stats.free_slots); slots_->setFormat(QStringLiteral("Буфер: %v / 4")); }
    rates_->setText(QStringLiteral("TX %1/с    ·    RX %2/с").arg(size_text(static_cast<quint64>(stats.tx_bytes_per_second))).arg(size_text(static_cast<quint64>(stats.rx_bytes_per_second))));
    rates_->setToolTip(QStringLiteral("TX учитывает байты, подтверждённые ACK за последний интервал обновления.\n"
        "Очередь ПК: %1 пакетов\nОжидание ACK окна: %2\nACK отправлено / получено: %3 / %4\n"
        "Таймауты BUFFER_STATUS: %5\nСообщения о пустом буфере при непустой очереди ПК: %6")
        .arg(stats.tx.pending_packets).arg(stats.tx.waiting_for_window_ack ? QStringLiteral("да") : QStringLiteral("нет"))
        .arg(stats.session.acks_sent).arg(stats.session.acks_received).arg(stats.tx.queue.status_timeouts)
        .arg(stats.tx.queue.empty_buffer_reports));
}
void MainWindow::addLog(const QString& level, const QString& message) {
    log_->appendPlainText(QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss")) + QStringLiteral("  [") + level + QStringLiteral("]  ") + message.left(4096));
}
void MainWindow::showError(const QString& message) { error_banner_->setText(message); error_banner_->show(); statusBar()->showMessage(message, 10000); }
void MainWindow::openFolder(const QString& path) { if (!path.isEmpty()) QDesktopServices::openUrl(QUrl::fromLocalFile(QFileInfo(path).absolutePath())); }
void MainWindow::saveAs(const QString& path) {
    const auto destination = QFileDialog::getSaveFileName(this, QStringLiteral("Сохранить файл как"), QFileInfo(path).fileName());
    if (!destination.isEmpty()) emit copyRequested(path, destination);
}
} // namespace optical_link::gui
