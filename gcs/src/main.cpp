// SwarmNet Ground Control: a Qt 6 desktop app to run and command the SwarmNet swarm,
// push signed drone software, edit SwarmNet's code, and update itself.

#include "MainWindow.h"
#include "Theme.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QPalette>
#include <QStyleFactory>
#include <cstdio>
#include <cstring>

int main(int argc, char *argv[]) {
    for (int i = 1; i < argc; ++i) {  // answered without a display: the self-updater asks builds for this
        if (std::strcmp(argv[i], "--version") == 0) {
            std::printf("swarmnet-gcs %s\n", GCS_VERSION);
            return 0;
        }
    }
    QApplication app(argc, argv);
    QCoreApplication::setOrganizationName(QStringLiteral("SwarmNet"));
    QCoreApplication::setApplicationName(QStringLiteral("swarmnet-gcs"));
    QCoreApplication::setApplicationVersion(QStringLiteral(GCS_VERSION));

    app.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));
    QPalette pal;
    pal.setColor(QPalette::Window, theme::kDeep);
    pal.setColor(QPalette::WindowText, theme::kBone);
    pal.setColor(QPalette::Base, theme::kPanel);
    pal.setColor(QPalette::AlternateBase, QColor(0x10, 0x10, 0x10));
    pal.setColor(QPalette::Text, theme::kBone);
    pal.setColor(QPalette::Button, theme::kPanel);
    pal.setColor(QPalette::ButtonText, theme::kBone);
    pal.setColor(QPalette::Highlight, theme::kAcid);
    pal.setColor(QPalette::HighlightedText, theme::kVoid);
    pal.setColor(QPalette::ToolTipBase, theme::kPanel);
    pal.setColor(QPalette::ToolTipText, theme::kBone);
    pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(0x3A, 0x3A, 0x36));
    pal.setColor(QPalette::Disabled, QPalette::Text, QColor(0x3A, 0x3A, 0x36));
    app.setPalette(pal);
    theme::loadFonts();
    app.setFont(theme::ui(11.5));
    app.setStyleSheet(theme::styleSheet());

    QCommandLineParser cli;
    cli.setApplicationDescription(QStringLiteral("SwarmNet Ground Control"));
    cli.addHelpOption();
    QCommandLineOption connectOpt(QStringLiteral("connect"), QStringLiteral("Server URL"), QStringLiteral("url"));
    QCommandLineOption demoOpt(QStringLiteral("demo-login"), QStringLiteral("Log in from a demo-users file"), QStringLiteral("file"));
    QCommandLineOption roleOpt(QStringLiteral("role"), QStringLiteral("Demo role (commander, operator, viewer)"),
                               QStringLiteral("role"), QStringLiteral("commander"));
    QCommandLineOption tabOpt(QStringLiteral("tab"), QStringLiteral("Open this tab (0-4)"), QStringLiteral("n"), QStringLiteral("0"));
    QCommandLineOption shotOpt(QStringLiteral("screenshot"), QStringLiteral("Save a screenshot and quit"), QStringLiteral("png"));
    QCommandLineOption afterOpt(QStringLiteral("after"), QStringLiteral("Seconds before the screenshot"), QStringLiteral("s"), QStringLiteral("6"));
    QCommandLineOption truthOpt(QStringLiteral("truth"), QStringLiteral("Start in the simulation-truth view"));
    QCommandLineOption selectOpt(QStringLiteral("select"), QStringLiteral("Select these drones (comma-separated ids)"), QStringLiteral("ids"));
    QCommandLineOption imageryOpt(QStringLiteral("imagery"), QStringLiteral("Map imagery: none, sim or satellite"), QStringLiteral("layer"));
    cli.addOptions({connectOpt, demoOpt, roleOpt, tabOpt, shotOpt, afterOpt, truthOpt, selectOpt, imageryOpt});
    cli.process(app);

    MainWindow w;
    w.show();
    if (cli.isSet(demoOpt))
        w.autoDemoLogin(QUrl(cli.value(connectOpt).isEmpty() ? QStringLiteral("http://127.0.0.1:8766/") : cli.value(connectOpt)),
                        cli.value(demoOpt), cli.value(roleOpt));
    w.showTab(cli.value(tabOpt).toInt());
    if (cli.isSet(truthOpt)) w.setTruthView(true);
    if (cli.isSet(selectOpt)) {
        QSet<int> ids;
        for (const QString &id : cli.value(selectOpt).split(QLatin1Char(','), Qt::SkipEmptyParts)) ids.insert(id.toInt());
        w.selectDrones(ids);
    }
    if (cli.isSet(imageryOpt)) w.setImagery(cli.value(imageryOpt));
    if (cli.isSet(shotOpt)) w.screenshotLater(cli.value(shotOpt), int(cli.value(afterOpt).toDouble() * 1000));
    return app.exec();
}
