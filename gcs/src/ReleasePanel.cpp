#include "ReleasePanel.h"

#include "ApiClient.h"
#include "Paths.h"
#include "Plate.h"
#include "Theme.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QVBoxLayout>

ReleasePanel::ReleasePanel(ApiClient *api, QWidget *parent) : QWidget(parent), api_(api) {
    keyStatus_ = new QLabel;
    keyStatus_->setWordWrap(true);
    keyBtn_ = new QPushButton(tr("Generate release key…"));
    connect(keyBtn_, &QPushButton::clicked, this, &ReleasePanel::generateKey);
    version_ = new QLineEdit(QStringLiteral("1.1.0"));
    pushBtn_ = new QPushButton(tr("Package, sign and push to the fleet"));
    pushBtn_->setProperty("kind", "primary");
    pushBtn_->setToolTip(tr("Commander only. Drones verify the signature, refuse older versions, install at home, "
                            "health-check and roll back on failure. One canary first."));
    connect(pushBtn_, &QPushButton::clicked, this, &ReleasePanel::buildSignPush);

    auto *keyBox = new Plate(tr("Release key"));
    auto *kl = new QHBoxLayout;
    kl->addWidget(keyStatus_, 1);
    kl->addWidget(keyBtn_);
    keyBox->body()->addLayout(kl);

    auto *relBox = new Plate(tr("New release from the current code"));
    relBox->setAccent(theme::kUnknown);
    auto *form = new QFormLayout;
    version_->setFont(theme::mono(10));
    form->addRow(tr("Version"), version_);
    form->addRow(QString(), pushBtn_);
    relBox->body()->addLayout(form);

    table_ = new QTableWidget(0, 5);
    table_->setHorizontalHeaderLabels({tr("Campaign"), tr("Version"), tr("Stage"), tr("Drones"), tr("Detail")});
    table_->horizontalHeader()->setStretchLastSection(true);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    log_ = new QPlainTextEdit;
    log_->setReadOnly(true);
    log_->setMaximumBlockCount(500);
    log_->setPlaceholderText(tr("No campaigns yet. Generate a release key once, then push a release: the first "
                                "drone installs it as a canary, the rest follow one at a time."));

    auto *campaigns = new Plate(tr("Campaigns"));
    campaigns->body()->addWidget(table_, 2);
    campaigns->body()->addWidget(log_, 1);
    table_->setShowGrid(false);
    table_->verticalHeader()->hide();
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(10);
    auto *top = new QHBoxLayout;
    top->setSpacing(10);
    top->addWidget(keyBox, 1);
    top->addWidget(relBox, 1);
    lay->addLayout(top);
    lay->addWidget(campaigns, 1);
    refreshKeyStatus();
}

void ReleasePanel::log(const QString &s) { log_->appendPlainText(s); }

void ReleasePanel::refreshKeyStatus() {
    const bool have = QFileInfo::exists(paths::releaseKey()) && QFileInfo::exists(paths::releasePub());
    keyStatus_->setText(have ? tr("Release key: %1 (private, keep it safe). Backends started from this app make the "
                                  "drones trust it.").arg(paths::releaseKey())
                             : tr("No release key yet. Generate one; drones only install software it signed."));
    keyBtn_->setEnabled(!have);
    pushBtn_->setEnabled(have);
}

bool ReleasePanel::run(const QStringList &args, QString *out) {
    QProcess p;
    p.setWorkingDirectory(paths::repoRoot());
    p.setProcessChannelMode(QProcess::MergedChannels);
    p.start(paths::python(), args);
    p.waitForFinished(120000);
    const QString text = QString::fromUtf8(p.readAll()).trimmed();
    if (out) *out = text;
    if (!text.isEmpty()) log(text);
    return p.exitStatus() == QProcess::NormalExit && p.exitCode() == 0;
}

void ReleasePanel::generateKey() {
    QString out;
    const QString prefix = paths::configDir() + QStringLiteral("/release");
    if (!run({QStringLiteral("tools/sign_release.py"), QStringLiteral("keygen"), QStringLiteral("--out"), prefix}, &out)) {
        QMessageBox::warning(this, tr("Release key"), tr("Key generation failed:\n%1").arg(out));
        return;
    }
    refreshKeyStatus();
    emit keyCreated();
    QMessageBox::information(this, tr("Release key"),
                             tr("Created %1.\nRestart the backend so the drones trust the new key.").arg(paths::releaseKey()));
}

void ReleasePanel::buildSignPush() {
    if (!api_->loggedIn()) {
        QMessageBox::warning(this, tr("Release"), tr("Log in first (as a commander)."));
        return;
    }
    const QString version = version_->text().trimmed();
    QTemporaryDir tmp;
    const QString image = tmp.path() + QStringLiteral("/swarmnet-") + version + QStringLiteral(".tar.gz");
    const int campaign = campaignCount_ + 1;  // the signature binds the campaign number
    log(tr("Packaging %1 as campaign #%2…").arg(version).arg(campaign));
    if (!run({QStringLiteral("tools/build_release.py"), image, QStringLiteral("--version"), version}, nullptr) ||
        !run({QStringLiteral("tools/sign_release.py"), QStringLiteral("sign"), image, QStringLiteral("--version"), version,
              QStringLiteral("--campaign"), QString::number(campaign), QStringLiteral("--key"), paths::releaseKey()},
             nullptr)) {
        QMessageBox::warning(this, tr("Release"), tr("Packaging or signing failed; see the log."));
        return;
    }
    QFile img(image), sig(image + QStringLiteral(".sig"));
    if (!img.open(QIODevice::ReadOnly) || !sig.open(QIODevice::ReadOnly)) return;
    const QByteArray data = img.readAll(), signature = sig.readAll();
    log(tr("Pushing %1 KB, signed…").arg(data.size() / 1024));
    api_->pushRelease(version, data, signature, [this](int status, const QJsonObject &r) {
        if (status == 200)
            log(tr("Campaign #%1 started for %2 drones.").arg(r.value(QStringLiteral("campaign")).toInt())
                    .arg(r.value(QStringLiteral("targets")).toArray().size()));
        else
            log(tr("Refused (%1): %2").arg(status).arg(r.value(QStringLiteral("error")).toString()));
    });
}

void ReleasePanel::setCampaigns(const QJsonArray &campaigns) {
    campaignCount_ = campaigns.size();
    table_->setRowCount(campaigns.size());
    for (int i = 0; i < campaigns.size(); ++i) {
        const QJsonObject c = campaigns[campaigns.size() - 1 - i].toObject();  // newest first
        QStringList drones;
        const QJsonObject st = c.value(QStringLiteral("states")).toObject();
        for (auto it = st.begin(); it != st.end(); ++it) drones << QStringLiteral("D%1 %2").arg(it.key(), it.value().toString());
        const QString stage = c.value(QStringLiteral("stage")).toString();
        const QStringList cells{QStringLiteral("#%1").arg(c.value(QStringLiteral("id")).toInt()),
                                c.value(QStringLiteral("version")).toString(), stage, drones.join(QStringLiteral(", ")),
                                c.value(QStringLiteral("detail")).toString()};
        for (int k = 0; k < cells.size(); ++k) {
            auto *item = new QTableWidgetItem(cells[k]);
            if (stage == QStringLiteral("halted")) item->setForeground(theme::kHostile);
            else if (stage == QStringLiteral("done")) item->setForeground(theme::kNeutral);
            table_->setItem(i, k, item);
        }
    }
}
