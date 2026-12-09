#include "SelfUpdatePanel.h"

#include "Paths.h"
#include "Plate.h"
#include "Theme.h"
#include "UpdateVerifier.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QNetworkReply>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QSettings>
#include <QVBoxLayout>

SelfUpdatePanel::SelfUpdatePanel(QWidget *parent) : QWidget(parent) {
    QSettings s;
    source_ = new QLineEdit(s.value(QStringLiteral("updateSource"), paths::repoRoot() + QStringLiteral("/gcs/dist")).toString());
    source_->setToolTip(tr("A folder or an http(s) URL that holds manifest.json and the signed binary"));
    auto *browse = new QPushButton(tr("…"));
    connect(browse, &QPushButton::clicked, this, [this]() {
        const QString d = QFileDialog::getExistingDirectory(this, tr("Update folder"), source_->text());
        if (!d.isEmpty()) source_->setText(d);
    });
    auto *checkBtn = new QPushButton(tr("Check for updates"));
    installBtn_ = new QPushButton(tr("Install and restart"));
    installBtn_->setEnabled(false);
    auto *publishBtn = new QPushButton(tr("Publish a new build to the folder…"));
    publishBtn->setToolTip(tr("Sign a newer build (cmake -DGCS_VERSION=...) for the updater (needs the release key)"));
    connect(checkBtn, &QPushButton::clicked, this, &SelfUpdatePanel::check);
    connect(installBtn_, &QPushButton::clicked, this, &SelfUpdatePanel::install);
    connect(publishBtn, &QPushButton::clicked, this, &SelfUpdatePanel::publish);
    status_ = new QLabel(tr("This is SwarmNet Ground Control %1. Updates must be signed by the release key (%2).")
                             .arg(QStringLiteral(GCS_VERSION), paths::releasePub()));
    status_->setWordWrap(true);
    log_ = new QPlainTextEdit;
    log_->setReadOnly(true);

    auto *srcRow = new QHBoxLayout;
    srcRow->addWidget(source_, 1);
    srcRow->addWidget(browse);
    auto *box = new Plate(tr("Update this app"));
    auto *form = new QFormLayout;
    box->body()->addLayout(form);
    installBtn_->setProperty("kind", "primary");
    form->addRow(tr("Source"), srcRow);
    auto *btns = new QHBoxLayout;
    btns->addWidget(checkBtn);
    btns->addWidget(installBtn_);
    btns->addStretch(1);
    btns->addWidget(publishBtn);
    form->addRow(QString(), btns);
    auto *history = new Plate(tr("Activity"));
    history->body()->addWidget(log_);
    status_->setObjectName(QStringLiteral("dim"));
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(10);
    lay->addWidget(status_);
    lay->addWidget(box);
    lay->addWidget(history, 1);
}

void SelfUpdatePanel::log(const QString &s) { log_->appendPlainText(s); }

void SelfUpdatePanel::fetch(const QString &name, std::function<void(QByteArray, QString)> done) {
    const QString src = source_->text().trimmed();
    if (src.startsWith(QStringLiteral("http://")) || src.startsWith(QStringLiteral("https://"))) {
        QUrl url(src.endsWith(QLatin1Char('/')) ? src : src + QLatin1Char('/'));
        QNetworkReply *r = net_.get(QNetworkRequest(url.resolved(QUrl(name))));
        connect(r, &QNetworkReply::finished, this, [r, done]() {
            r->deleteLater();
            if (r->error() != QNetworkReply::NoError) done({}, r->errorString());
            else done(r->readAll(), {});
        });
        return;
    }
    QFile f(QDir(src).filePath(name));
    if (!f.open(QIODevice::ReadOnly)) done({}, tr("cannot read %1").arg(f.fileName()));
    else done(f.readAll(), {});
}

void SelfUpdatePanel::check() {
    QSettings().setValue(QStringLiteral("updateSource"), source_->text());
    installBtn_->setEnabled(false);
    QFile pubFile(paths::releasePub());
    if (!pubFile.open(QIODevice::ReadOnly)) {
        log(tr("No release public key at %1: cannot verify updates.").arg(paths::releasePub()));
        return;
    }
    const QByteArray pub = pubFile.readAll();
    fetch(QStringLiteral("manifest.json"), [this, pub](QByteArray data, QString err) {
        if (!err.isEmpty()) {
            log(tr("No update found: %1").arg(err));
            return;
        }
        manifest_ = QJsonDocument::fromJson(data).object();
        const UpdateCheck c = update::checkManifest(manifest_, pub, QStringLiteral(GCS_VERSION));
        if (!c.ok) {
            log(tr("Update %1 refused: %2").arg(c.version, c.reason));
            return;
        }
        log(tr("Signed update %1 available (%2).").arg(c.version, c.file));
        installBtn_->setEnabled(true);
    });
}

void SelfUpdatePanel::install() {
    const QString file = manifest_.value(QStringLiteral("file")).toString();
    const QString version = manifest_.value(QStringLiteral("version")).toString();
    fetch(file, [this, version](QByteArray bin, QString err) {
        if (!err.isEmpty() || !update::verifyBinary(bin, manifest_)) {
            log(err.isEmpty() ? tr("Downloaded binary does not match the signed hash: refused.") : err);
            return;
        }
        const QString self = QCoreApplication::applicationFilePath();
        const QString next = self + QStringLiteral(".new"), backup = self + QStringLiteral(".previous");
        QFile out(next);
        if (!out.open(QIODevice::WriteOnly) || out.write(bin) != bin.size()) {
            log(tr("Cannot write %1").arg(next));
            return;
        }
        out.close();
        out.setPermissions(QFile::ReadOwner | QFile::WriteOwner | QFile::ExeOwner | QFile::ReadGroup |
                           QFile::ExeGroup | QFile::ReadOther | QFile::ExeOther);
        QFile::remove(backup);
        // Linux lets a running binary be renamed; the old one is kept for a manual rollback
        if (!QFile::rename(self, backup) || !QFile::rename(next, self)) {
            QFile::rename(backup, self);
            log(tr("Could not swap the binary (permissions?). Nothing changed."));
            return;
        }
        log(tr("Installed %1 (previous build kept as %2). Restarting…").arg(version, backup));
        emit aboutToRestart();
        QProcess::startDetached(self, QCoreApplication::arguments().mid(1));
        QCoreApplication::quit();
    });
}

void SelfUpdatePanel::publish() {
    // Publish a *newly built* binary (its version is compiled in: cmake -DGCS_VERSION=0.2.0).
    const QString bin = QFileDialog::getOpenFileName(this, tr("Built binary to publish"),
                                                     paths::repoRoot() + QStringLiteral("/gcs/build/swarmnet-gcs"));
    if (bin.isEmpty()) return;
    QProcess ask;
    ask.start(bin, {QStringLiteral("--version")});
    ask.waitForFinished(10000);
    const QString version = QString::fromUtf8(ask.readAllStandardOutput()).trimmed().split(QLatin1Char(' ')).last();
    if (version.isEmpty() || update::compareVersions(version, QStringLiteral(GCS_VERSION)) <= 0) {
        log(tr("That build reports version '%1', not newer than this app (%2). Rebuild with "
               "cmake -DGCS_VERSION=<newer>.").arg(version, QStringLiteral(GCS_VERSION)));
        return;
    }
    QProcess p;
    p.setWorkingDirectory(paths::repoRoot());
    p.setProcessChannelMode(QProcess::MergedChannels);
    p.start(paths::python(), {QStringLiteral("tools/gcs_publish.py"), bin, QStringLiteral("--version"), version,
                              QStringLiteral("--out"), source_->text(), QStringLiteral("--key"), paths::releaseKey()});
    p.waitForFinished(60000);
    log(QString::fromUtf8(p.readAll()).trimmed());
}
