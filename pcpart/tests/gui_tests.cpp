#include "main_window.hpp"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalSpy>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTest>
#include <QTimer>
#include <QUdpSocket>

using namespace optical_link;
using namespace optical_link::gui;

namespace {
QPushButton* button(MainWindow& window, const char* name) { return window.findChild<QPushButton*>(QString::fromLatin1(name)); }
QByteArray read(const QString& path) { QFile file(path); if (!file.open(QIODevice::ReadOnly)) return {}; return file.readAll(); }
bool write(const QString& path, const QByteArray& bytes) { QFile file(path); return file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size(); }
QString received_path(const QString& folder, const QString& suffix) {
    for (const auto& file : QDir(folder).entryInfoList(QDir::Files)) if (file.fileName().endsWith(suffix)) return file.absoluteFilePath();
    return {};
}
bool has_body(MainWindow& window, const QString& text) {
    for (auto* label : window.findChildren<QLabel*>()) {
        if (label->property("messageBody").toBool() && label->text().contains(text) && label->textFormat() == Qt::PlainText) return true;
    }
    return false;
}
void screenshot(MainWindow& window, const QString& name) {
    const auto directory = qEnvironmentVariable("OPTICAL_GUI_SCREENSHOTS");
    if (directory.isEmpty()) return;
    QDir().mkpath(directory);
    QApplication::processEvents();
    window.grab().save(QDir(directory).filePath(name));
}
std::pair<quint16, quint16> ports() {
    QUdpSocket a, b;
    if (!a.bind(QHostAddress(QHostAddress::LocalHost), quint16(0)) || !b.bind(QHostAddress(QHostAddress::LocalHost), quint16(0))) return {};
    return {a.localPort(), b.localPort()};
}
bool rows_complete(MainWindow& window, int expected) {
    auto* table = window.findChild<QTableWidget*>(QStringLiteral("transferTable"));
    if (table->rowCount() != expected) return false;
    for (int row = 0; row < expected; ++row) {
        const auto state = table->item(row, 4)->text();
        if (state != QStringLiteral("Доставлено") && state != QStringLiteral("Получено и проверено")) return false;
    }
    return true;
}
}

class GuiTests final : public QObject {
    Q_OBJECT
private slots:
    void initTestCase() { QApplication::setStyle(QStringLiteral("Fusion")); register_gui_types(); }
    void defaultsAndErrorRecovery() {
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        MainWindow window(false, false);
        window.show();
        QVERIFY(!button(window, "sendButton")->isEnabled());
        QCOMPARE(window.currentSettings().local_port, quint16(9000));
        QCOMPARE(window.currentSettings().peer_port, quint16(9001));
        screenshot(window, QStringLiteral("empty.png"));
        auto settings = window.currentSettings();
        settings.mode = TransportMode::serial;
        settings.serial_port = temp.filePath(QStringLiteral("несуществующий-порт"));
        settings.receive_directory = temp.path();
        window.applySettings(settings);
        window.findChild<QPlainTextEdit*>(QStringLiteral("messageEditor"))->setPlainText(QStringLiteral("Черновик сохраняется"));
        QTest::mouseClick(button(window, "connectButton"), Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QLabel*>(QStringLiteral("errorBanner"))->isVisible(), 3000);
        QVERIFY(!window.isConnected());
        QVERIFY(button(window, "connectButton")->isEnabled());
        QCOMPARE(window.findChild<QPlainTextEdit*>(QStringLiteral("messageEditor"))->toPlainText(), QStringLiteral("Черновик сохраняется"));
    }
    void duplexTextFilesAndImages() {
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        const auto port = ports();
        QVERIFY(port.first != 0 && port.second != 0 && port.first != port.second);
        MainWindow a(false, false), b(true, false);
        auto ca = a.currentSettings();
        ca.local_port = port.first; ca.peer_port = port.second;
        ca.receive_directory = temp.filePath(QStringLiteral("received-A"));
        ca.loss = 10; ca.corruption = 100; ca.corrupted_bytes = 16;
        auto cb = ca;
        cb.local_port = port.second; cb.peer_port = port.first;
        cb.receive_directory = temp.filePath(QStringLiteral("received-B"));
        a.applySettings(ca); b.applySettings(cb);
        a.show(); b.show();
        QTest::mouseClick(button(a, "connectButton"), Qt::LeftButton);
        QTest::mouseClick(button(b, "connectButton"), Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(a.isConnected() && b.isConnected(), 3000);
        int heartbeats = 0;
        QTimer heartbeat;
        connect(&heartbeat, &QTimer::timeout, this, [&] { ++heartbeats; });
        heartbeat.start(5);
        const QString text_a = QStringLiteral("Привет со станции A. <b>Это обычный текст</b>.");
        const QString text_b = QStringLiteral("Станция B отвечает: данные проходят проверку целостности.");
        a.findChild<QPlainTextEdit*>(QStringLiteral("messageEditor"))->setPlainText(text_a);
        b.findChild<QPlainTextEdit*>(QStringLiteral("messageEditor"))->setPlainText(text_b);
        QTest::mouseClick(button(a, "sendButton"), Qt::LeftButton);
        QTest::mouseClick(button(b, "sendButton"), Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(has_body(a, text_b) && has_body(b, text_a), 15000);
        QVERIFY(a.findChild<QPlainTextEdit*>(QStringLiteral("messageEditor"))->toPlainText().isEmpty());
        QByteArray binary(8193, '\0');
        for (int i = 0; i < binary.size(); ++i) binary[i] = static_cast<char>((i * 73 + i / 257) & 255);
        const auto file_a = temp.filePath(QStringLiteral("данные-станции-A.bin"));
        const auto file_b = temp.filePath(QStringLiteral("файл B.bin"));
        QVERIFY(write(file_a, binary));
        QVERIFY(write(file_b, binary.repeated(2)));
        QImage image(240, 120, QImage::Format_RGB32);
        for (int y = 0; y < image.height(); ++y) for (int x = 0; x < image.width(); ++x) image.setPixelColor(x, y, QColor(30 + x / 2, 70 + y, 180));
        const auto image_path = temp.filePath(QStringLiteral("изображение.png"));
        QVERIFY(image.save(image_path));
        const auto empty_path = temp.filePath(QStringLiteral("пустой.bin"));
        QVERIFY(write(empty_path, {}));
        a.queueFile(file_a, false);
        b.queueFile(file_b, false);
        a.queueFile(empty_path, false);
        a.queueFile(image_path, true);
        QTRY_VERIFY_WITH_TIMEOUT(!received_path(cb.receive_directory, QStringLiteral("данные-станции-A.bin")).isEmpty(), 30000);
        QTRY_VERIFY_WITH_TIMEOUT(!received_path(ca.receive_directory, QStringLiteral("файл B.bin")).isEmpty(), 30000);
        QTRY_VERIFY_WITH_TIMEOUT(!received_path(cb.receive_directory, QStringLiteral("изображение.png")).isEmpty(), 20000);
        QVERIFY(!received_path(cb.receive_directory, QStringLiteral("пустой.bin")).isEmpty());
        QCOMPARE(QFileInfo(received_path(cb.receive_directory, QStringLiteral("пустой.bin"))).size(), qint64(0));
        QCOMPARE(read(received_path(cb.receive_directory, QStringLiteral("данные-станции-A.bin"))), binary);
        QCOMPARE(read(received_path(ca.receive_directory, QStringLiteral("файл B.bin"))), binary.repeated(2));
        QCOMPARE(read(received_path(cb.receive_directory, QStringLiteral("изображение.png"))), read(image_path));
        const auto copy_path = temp.filePath(QStringLiteral("сохранённая копия.bin"));
        a.copyRequested(received_path(ca.receive_directory, QStringLiteral("файл B.bin")), copy_path);
        QTRY_VERIFY_WITH_TIMEOUT(QFileInfo::exists(copy_path), 3000);
        QCOMPARE(read(copy_path), binary.repeated(2));
        QTRY_VERIFY_WITH_TIMEOUT(rows_complete(a, 6) && rows_complete(b, 6), 15000);
        bool preview_found = false;
        for (auto* label : b.findChildren<QLabel*>(QStringLiteral("imagePreview"))) preview_found |= !label->property("pixmap").value<QPixmap>().isNull();
        QVERIFY(preview_found);
        QVERIFY(heartbeats > 50);
        QTRY_VERIFY_WITH_TIMEOUT(a.findChild<QLabel*>(QStringLiteral("statsCorrected"))->text().toULongLong() > 0, 2000);
        QVERIFY(a.findChild<QLabel*>(QStringLiteral("peerStatus"))->property("alive").toBool());
        QVERIFY(!a.findChild<QPlainTextEdit*>(QStringLiteral("eventLog"))->toPlainText().isEmpty());
        QTest::qWait(50); // Allow thumbnail/layout geometry to settle before checking follow-to-bottom.
        auto* scroll = b.findChild<QScrollArea*>()->verticalScrollBar();
        QTRY_COMPARE_WITH_TIMEOUT(scroll->value(), scroll->maximum(), 2000);
        screenshot(a, QStringLiteral("station-a.png"));
        screenshot(b, QStringLiteral("station-b.png"));
        QTest::mouseClick(button(a, "connectButton"), Qt::LeftButton);
        QTest::mouseClick(button(b, "connectButton"), Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(!a.isConnected() && !b.isConnected(), 3000);
        QVERIFY(!button(a, "sendButton")->isEnabled());
    }
    void disconnectMarksPendingTransferFailed() {
        QTemporaryDir temp;
        const auto port = ports();
        QVERIFY(port.first != 0 && port.second != 0);
        MainWindow window(false, false);
        auto settings = window.currentSettings();
        settings.local_port = port.first; settings.peer_port = port.second;
        settings.loss = 100; settings.receive_directory = temp.path();
        window.applySettings(settings);
        window.show();
        QTest::mouseClick(button(window, "connectButton"), Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(window.isConnected(), 2000);
        window.findChild<QPlainTextEdit*>(QStringLiteral("messageEditor"))->setPlainText(QStringLiteral("Передача будет прервана"));
        QTest::mouseClick(button(window, "sendButton"), Qt::LeftButton);
        auto* table = window.findChild<QTableWidget*>(QStringLiteral("transferTable"));
        QTRY_COMPARE_WITH_TIMEOUT(table->rowCount(), 1, 2000);
        QTest::mouseClick(button(window, "connectButton"), Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(!window.isConnected(), 2000);
        QTRY_COMPARE_WITH_TIMEOUT(table->item(0, 4)->text(), QStringLiteral("Ошибка"), 2000);
    }
};

QTEST_MAIN(GuiTests)
#include "gui_tests.moc"
