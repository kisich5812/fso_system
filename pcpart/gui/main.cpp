#include "main_window.hpp"
#include <QApplication>
#include <QCommandLineParser>
#include <QLocale>
#include <QLibraryInfo>
#include <QTranslator>

int main(int argc, char** argv) {
    QApplication application(argc, argv);
    application.setApplicationName(QStringLiteral("Optical Link"));
    application.setOrganizationName(QStringLiteral("OpticalLink"));
    application.setApplicationVersion(QStringLiteral("0.5.0"));
    application.setStyle(QStringLiteral("Fusion"));
    QLocale::setDefault(QLocale(QLocale::Russian, QLocale::Russia));
    QTranslator qt_translator;
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    const auto translations = QLibraryInfo::path(QLibraryInfo::TranslationsPath);
#else
    const auto translations = QLibraryInfo::location(QLibraryInfo::TranslationsPath);
#endif
    if (qt_translator.load(QLocale(), QStringLiteral("qtbase"), QStringLiteral("_"), translations)) application.installTranslator(&qt_translator);
    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Обмен текстом, изображениями и файлами через оптические станции или UDP-эмулятор."));
    parser.addHelpOption(); parser.addVersionOption();
    parser.addOption({QStringLiteral("station"), QStringLiteral("Профиль станции A или B"), QStringLiteral("A|B"), QStringLiteral("A")});
    parser.process(application);
    const auto station = parser.value(QStringLiteral("station")).toUpper();
    if (station != "A" && station != "B") parser.showHelp(1);
    optical_link::gui::MainWindow window(station == "B");
    window.show();
    return application.exec();
}
