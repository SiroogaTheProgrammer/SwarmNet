// SwarmNet Ground Control: a Qt 6 desktop app to run and command the SwarmNet swarm,
// push signed drone software, edit SwarmNet's code, and update itself.

#include "MainWindow.h"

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
    pal.setColor(QPalette::Window, QColor(22, 30, 40));
    pal.setColor(QPalette::WindowText, QColor(210, 220, 230));
    pal.setColor(QPalette::Base, QColor(16, 23, 31));
    pal.setColor(QPalette::AlternateBase, QColor(26, 35, 46));
    pal.setColor(QPalette::Text, QColor(210, 220, 230));
    pal.setColor(QPalette::Button, QColor(34, 46, 60));
    pal.setColor(QPalette::ButtonText, QColor(210, 220, 230));
    pal.setColor(QPalette::Highlight, QColor(46, 88, 115));
    pal.setColor(QPalette::HighlightedText, Qt::white);
    pal.setColor(QPalette::ToolTipBase, QColor(34, 46, 60));
    pal.setColor(QPalette::ToolTipText, QColor(210, 220, 230));
    pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(100, 110, 120));
    pal.setColor(QPalette::Disabled, QPalette::Text, QColor(100, 110, 120));
    app.setPalette(pal);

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
    cli.addOptions({connectOpt, demoOpt, roleOpt, tabOpt, shotOpt, afterOpt, truthOpt});
    cli.process(app);

    MainWindow w;
    w.show();
    if (cli.isSet(demoOpt))
        w.autoDemoLogin(QUrl(cli.value(connectOpt).isEmpty() ? QStringLiteral("http://127.0.0.1:8766/") : cli.value(connectOpt)),
                        cli.value(demoOpt), cli.value(roleOpt));
    w.showTab(cli.value(tabOpt).toInt());
    if (cli.isSet(truthOpt)) w.setTruthView(true);
    if (cli.isSet(shotOpt)) w.screenshotLater(cli.value(shotOpt), int(cli.value(afterOpt).toDouble() * 1000));
    return app.exec();
}
