#include "BackendProcess.h"

#include "Paths.h"

#include <QFile>
#include <QFileInfo>
#include <QUrl>

BackendProcess::BackendProcess(QObject *parent) : QObject(parent) {
    proc_.setProcessChannelMode(QProcess::MergedChannels);
    connect(&proc_, &QProcess::readyRead, this, [this]() {
        while (proc_.canReadLine()) {
            const QString line = QString::fromUtf8(proc_.readLine()).trimmed();
            // never echo throw-away passwords or authenticator secrets into the app's log
            if (line.contains(QStringLiteral("password:")) || line.contains(QStringLiteral("secret:")) ||
                line.contains(QStringLiteral("otpauth://")) || line.contains(QStringLiteral("auth code ")))
                continue;
            emit output(line);
            if (line.startsWith(QStringLiteral("SwarmNet live on")))
                emit ready(QUrl(QStringLiteral("http://127.0.0.1:%1/").arg(port_)));
        }
    });
    connect(&proc_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus) { emit stopped(code); });
}

BackendProcess::~BackendProcess() { stop(); }

QString BackendProcess::demoUsersFile() const { return paths::configDir() + QStringLiteral("/demo-users.json"); }

void BackendProcess::start(const QString &scenario, int port, double speed) {
    stop();
    port_ = port;
    QFile::remove(demoUsersFile());
    QStringList args{QStringLiteral("-u"), QStringLiteral("-m"), QStringLiteral("swarmnet.sim.swarm.live"), scenario,
                     QStringLiteral("--speed"), QString::number(speed), QStringLiteral("--port"),
                     QString::number(port), QStringLiteral("--no-browser"), QStringLiteral("--demo-users"),
                     QStringLiteral("--demo-users-file"), demoUsersFile()};
    if (QFileInfo::exists(paths::releasePub()))
        args << QStringLiteral("--release-pub") << paths::releasePub();  // drones trust our release key
    proc_.setWorkingDirectory(paths::repoRoot());
    emit output(QStringLiteral("$ %1 %2").arg(paths::python(), args.join(QLatin1Char(' '))));
    proc_.start(paths::python(), args);
}

void BackendProcess::stop() {
    if (proc_.state() == QProcess::NotRunning) return;
    proc_.terminate();
    if (!proc_.waitForFinished(3000)) proc_.kill();
    proc_.waitForFinished(2000);
}
