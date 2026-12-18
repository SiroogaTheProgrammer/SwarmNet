// SwarmNet Ground Control: a Qt 6 desktop app to run and command the SwarmNet swarm,
// push signed drone software, edit SwarmNet's code, and update itself.

#include "MainWindow.h"
#include "Theme.h"

#include <QFileInfo>
#include <QApplication>
#include <QTimer>
#include <cstdio>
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
    // The Python tools the app starts read and print UTF-8 (σ, °, ·). On Windows Python would
    // otherwise use the ANSI code page for files and pipes, and the app reads pipes as UTF-8.
    if (!qEnvironmentVariableIsSet("PYTHONUTF8")) qputenv("PYTHONUTF8", "1");
    if (!qEnvironmentVariableIsSet("PYTHONIOENCODING")) qputenv("PYTHONIOENCODING", "utf-8");
    QApplication app(argc, argv);
    QCoreApplication::setOrganizationName(QStringLiteral("SwarmNet"));
    QCoreApplication::setApplicationName(QStringLiteral("swarmnet-gcs"));
    QCoreApplication::setApplicationVersion(QStringLiteral(GCS_VERSION));

    app.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));
    QPalette pal;
    pal.setColor(QPalette::Window, theme::kDeep);
    pal.setColor(QPalette::WindowText, theme::kBone);
    pal.setColor(QPalette::Base, theme::kPanel);
    pal.setColor(QPalette::AlternateBase, QColor(0x1C, 0x1F, 0x22));
    pal.setColor(QPalette::Text, theme::kBone);
    pal.setColor(QPalette::Button, theme::kPanel);
    pal.setColor(QPalette::ButtonText, theme::kBone);
    pal.setColor(QPalette::Highlight, QColor(255, 255, 255, 32));
    pal.setColor(QPalette::HighlightedText, theme::kBone);
    pal.setColor(QPalette::ToolTipBase, theme::kPanel);
    pal.setColor(QPalette::ToolTipText, theme::kBone);
    pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(0x4A, 0x50, 0x56));
    pal.setColor(QPalette::Disabled, QPalette::Text, QColor(0x4A, 0x50, 0x56));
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
    QCommandLineOption tabOpt(QStringLiteral("tab"), QStringLiteral("Open this area: 0 home, 1 design, 2 code & tests, 3 operations (simulated or real)"), QStringLiteral("n"), QStringLiteral("0"));
    QCommandLineOption shotOpt(QStringLiteral("screenshot"), QStringLiteral("Save a screenshot and quit"), QStringLiteral("png"));
    QCommandLineOption afterOpt(QStringLiteral("after"), QStringLiteral("Seconds before the screenshot"), QStringLiteral("s"), QStringLiteral("6"));
    QCommandLineOption truthOpt(QStringLiteral("truth"), QStringLiteral("Start in the simulation-truth view"));
    QCommandLineOption selectOpt(QStringLiteral("select"), QStringLiteral("Select these drones (comma-separated ids)"), QStringLiteral("ids"));
    QCommandLineOption imageryOpt(QStringLiteral("imagery"), QStringLiteral("Map imagery: none, sim or satellite"), QStringLiteral("layer"));
    QCommandLineOption analyseOpt(QStringLiteral("analyse"), QStringLiteral("Open Design → Aerodynamics and analyse this model"), QStringLiteral("code"));
    QCommandLineOption synthOpt(QStringLiteral("synth"), QStringLiteral("Open Design → Synthesize and run with these CLI args"), QStringLiteral("args"));
    QCommandLineOption cadOpt(QStringLiteral("cad"), QStringLiteral("Open Design → 3D · CAD for this model"), QStringLiteral("code"));
    QCommandLineOption designTabOpt(QStringLiteral("design-tab"), QStringLiteral("Open Design on this tab: 0 models, 1 units, 2 aerodynamics, 3 history, 4 synthesize, 5 cad, 6 balance, 7 electronics, 8 airfoils, 9 flight test"), QStringLiteral("n"));
    QCommandLineOption airfoilOpt(QStringLiteral("airfoil"), QStringLiteral("Open Design → Airfoils with this .dat file"), QStringLiteral("file"));
    QCommandLineOption reduceMotionOpt(QStringLiteral("reduce-motion"), QStringLiteral("Disable background liquid and UI transition animations"));
    QCommandLineOption sizeOpt(QStringLiteral("size"), QStringLiteral("Window size, e.g. 1280x720 (also prints the minimum size)"), QStringLiteral("WxH"));
    QCommandLineOption termOpt(QStringLiteral("terminal"), QStringLiteral("Run these terminal commands at start (; separates)"), QStringLiteral("commands"));
    QCommandLineOption agentUrlOpt(QStringLiteral("agent-url"), QStringLiteral("Local model server (OpenAI-compatible), e.g. http://127.0.0.1:11434"), QStringLiteral("url"));
    QCommandLineOption agentModelOpt(QStringLiteral("agent-model"), QStringLiteral("Model name on that server"), QStringLiteral("name"));
    QCommandLineOption askOpt(QStringLiteral("ask"), QStringLiteral("Switch the terminal to agent mode and ask this"), QStringLiteral("text"));
    QCommandLineOption typeOpt(QStringLiteral("type"), QStringLiteral("Put this in the console's input line (not run)"), QStringLiteral("text"));
    cli.addOptions({connectOpt, demoOpt, roleOpt, tabOpt, shotOpt, afterOpt, truthOpt, selectOpt, imageryOpt, analyseOpt, synthOpt, cadOpt,
                    designTabOpt, airfoilOpt, reduceMotionOpt, sizeOpt, termOpt, agentUrlOpt, agentModelOpt, askOpt, typeOpt});
    cli.process(app);

    if (cli.isSet(reduceMotionOpt)) theme::setReducedMotion(true);
    MainWindow w;
    w.show();
    if (cli.isSet(reduceMotionOpt)) w.setReducedMotion(true, false);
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
    if (cli.isSet(sizeOpt)) {
        const QStringList wh = cli.value(sizeOpt).split(QLatin1Char('x'));
        w.resize(wh.value(0).toInt(), wh.value(1).toInt());
        QTimer::singleShot(2500, &w, [&w]() {
            const QSize m = w.minimumSizeHint().expandedTo(w.minimumSize());
            fprintf(stderr, "window %dx%d, minimum %dx%d\n%s\n", w.width(), w.height(), m.width(), m.height(), qPrintable(w.layoutReport()));
        });
    }
    if (cli.isSet(designTabOpt)) w.showDesignTab(cli.value(designTabOpt).toInt());
    if (cli.isSet(termOpt) || cli.isSet(askOpt) || cli.isSet(agentUrlOpt) || cli.isSet(agentModelOpt) || cli.isSet(typeOpt))
        w.runStartup(cli.value(termOpt), QUrl(cli.value(agentUrlOpt)), cli.value(agentModelOpt), cli.value(askOpt), cli.value(typeOpt));
    if (cli.isSet(analyseOpt)) w.analyse(cli.value(analyseOpt));
    if (cli.isSet(synthOpt)) w.synthesize(cli.value(synthOpt));
    if (cli.isSet(cadOpt)) w.openCad(cli.value(cadOpt));
    if (cli.isSet(airfoilOpt)) w.openAirfoil(QFileInfo(cli.value(airfoilOpt)).absoluteFilePath());
    if (cli.isSet(shotOpt)) w.screenshotLater(cli.value(shotOpt), int(cli.value(afterOpt).toDouble() * 1000));
    return app.exec();
}
