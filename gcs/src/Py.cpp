#include "Py.h"

#include "Paths.h"

#include <QPointer>
#include <QProcess>
#include <utility>

namespace py {

void json(QObject *owner, const QString &module, const QStringList &args,
          std::function<void(const QJsonDocument &, const QString &)> done) {
    jsonInput(owner, module, args, QByteArray(), std::move(done));
}

QObject *jsonInput(QObject *owner, const QString &module, const QStringList &args, const QByteArray &input,
                   std::function<void(const QJsonDocument &, const QString &)> done) {
    auto *proc = new QProcess(owner);
    proc->setWorkingDirectory(paths::repoRoot());
    QPointer<QObject> guard(owner);
    QObject::connect(proc, &QProcess::finished, owner, [proc, done, guard](int code, QProcess::ExitStatus) {
        proc->deleteLater();
        if (!guard) return;
        const QByteArray out = proc->readAllStandardOutput();
        QJsonParseError err;
        const QJsonDocument doc = QJsonDocument::fromJson(out, &err);
        // "check" exits 1 when it finds errors but still prints valid JSON
        if (err.error == QJsonParseError::NoError && !doc.isNull()) {
            done(doc, QString());
            return;
        }
        QString why = QString::fromUtf8(proc->readAllStandardError()).trimmed();
        if (why.isEmpty()) why = QStringLiteral("exit code %1").arg(code);
        done({}, why.section(QLatin1Char('\n'), -3));
    });
    QObject::connect(proc, &QProcess::errorOccurred, owner, [proc, done](QProcess::ProcessError e) {
        if (e != QProcess::FailedToStart) return;
        proc->deleteLater();
        done({}, QStringLiteral("cannot start %1").arg(paths::python()));
    });
    proc->start(paths::python(), QStringList{QStringLiteral("-m"), module} + args + QStringList{QStringLiteral("--json")});
    if (!input.isEmpty()) proc->write(input);
    proc->closeWriteChannel();
    return proc;
}

}  // namespace py
