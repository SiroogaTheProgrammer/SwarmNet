#include "Paths.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QSettings>
#include <QStandardPaths>

namespace paths {

static bool isRepo(const QString &dir) {
    return QFileInfo::exists(dir + QStringLiteral("/pyproject.toml")) &&
           QFileInfo::exists(dir + QStringLiteral("/src/swarmnet"));
}

QString repoRoot() {
    const QString saved = QSettings().value(QStringLiteral("repoRoot")).toString();
    if (!saved.isEmpty() && isRepo(saved)) return saved;
    QDir d(QCoreApplication::applicationDirPath());
    for (int i = 0; i < 6; ++i) {
        if (isRepo(d.absolutePath())) return d.absolutePath();
        if (!d.cdUp()) break;
    }
    return QDir::currentPath();
}

void setRepoRoot(const QString &dir) { QSettings().setValue(QStringLiteral("repoRoot"), dir); }

QString python() {
#ifdef Q_OS_WIN
    // a Windows venv keeps its interpreter in Scripts\; the python.org installer puts `python` on
    // PATH (there is no `python3` there, only the Microsoft Store alias that opens the Store)
    const QString venv = repoRoot() + QStringLiteral("/.venv/Scripts/python.exe");
    return QFileInfo::exists(venv) ? venv : QStringLiteral("python");
#else
    const QString venv = repoRoot() + QStringLiteral("/.venv/bin/python");
    return QFileInfo::exists(venv) ? venv : QStringLiteral("python3");
#endif
}

QString configDir() {
    const QString dir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
    QDir().mkpath(dir);
    return dir;
}

QString releaseKey() { return configDir() + QStringLiteral("/release.key"); }
QString releasePub() { return configDir() + QStringLiteral("/release.pub"); }

}  // namespace paths
