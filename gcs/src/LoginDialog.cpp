#include "LoginDialog.h"

#include "ApiClient.h"
#include "Totp.h"

#include <QComboBox>
#include <QDateTime>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QSslCertificate>
#include <QVBoxLayout>

LoginDialog::LoginDialog(ApiClient *api, const QString &demoFile, QWidget *parent)
    : QDialog(parent), api_(api), demoFile_(demoFile) {
    setWindowTitle(tr("Log in to SwarmNet ground station"));
    QSettings s;
    url_ = new QLineEdit(api->baseUrl().toString());
    user_ = new QLineEdit(s.value(QStringLiteral("lastUser")).toString());
    password_ = new QLineEdit;
    password_->setEchoMode(QLineEdit::Password);
    code_ = new QLineEdit;
    code_->setPlaceholderText(tr("6-digit authenticator code (operators, commanders)"));
    code_->setMaxLength(6);
    cert_ = new QLineEdit(s.value(QStringLiteral("pinnedCert")).toString());
    cert_->setPlaceholderText(tr("HTTPS only: server certificate to trust (PEM)"));
    auto *browse = new QPushButton(tr("…"));
    connect(browse, &QPushButton::clicked, this, [this]() {
        const QString f = QFileDialog::getOpenFileName(this, tr("Server certificate"), {}, tr("PEM (*.pem *.crt)"));
        if (!f.isEmpty()) cert_->setText(f);
    });
    auto *certRow = new QHBoxLayout;
    certRow->addWidget(cert_);
    certRow->addWidget(browse);

    demoRole_ = new QComboBox;
    demoRole_->addItems({QStringLiteral("commander"), QStringLiteral("operator"), QStringLiteral("viewer")});
    auto *demoBtn = new QPushButton(tr("Use demo account"));
    demoBtn->setToolTip(tr("Fill in the throw-away account the app's own backend created"));
    demoBtn->setEnabled(QFile::exists(demoFile_));
    connect(demoBtn, &QPushButton::clicked, this, &LoginDialog::fillDemo);
    auto *demoRow = new QHBoxLayout;
    demoRow->addWidget(demoRole_);
    demoRow->addWidget(demoBtn);

    auto *form = new QFormLayout;
    form->addRow(tr("Server"), url_);
    form->addRow(tr("User"), user_);
    form->addRow(tr("Password"), password_);
    form->addRow(tr("Code"), code_);
    form->addRow(tr("Certificate"), certRow);
    form->addRow(tr("Demo"), demoRow);

    message_ = new QLabel;
    message_->setWordWrap(true);
    message_->setStyleSheet(QStringLiteral("color: #ff6b6b"));
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("Log in"));
    connect(buttons, &QDialogButtonBox::accepted, this, &LoginDialog::submit);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

    auto *lay = new QVBoxLayout(this);
    lay->addLayout(form);
    lay->addWidget(message_);
    lay->addWidget(buttons);
    resize(460, sizeHint().height());
}

void LoginDialog::fillDemo() {
    QFile f(demoFile_);
    if (!f.open(QIODevice::ReadOnly)) return;
    const QJsonObject all = QJsonDocument::fromJson(f.readAll()).object();
    const QJsonObject acc = all.value(demoRole_->currentText()).toObject();
    user_->setText(demoRole_->currentText());
    password_->setText(acc.value(QStringLiteral("password")).toString());
    demoSecret_ = acc.value(QStringLiteral("totp")).toString();
    code_->setText(demoSecret_.isEmpty() ? QString() : totp::code(demoSecret_, QDateTime::currentSecsSinceEpoch()));
}

void LoginDialog::submit() {
    message_->clear();
    api_->setBaseUrl(QUrl(url_->text().trimmed()));
    QList<QSslCertificate> certs;
    if (!cert_->text().isEmpty()) {
        certs = QSslCertificate::fromPath(cert_->text());
        if (certs.isEmpty()) {
            message_->setText(tr("Could not read the certificate file."));
            return;
        }
    }
    api_->setPinnedCertificate(certs);
    if (!demoSecret_.isEmpty() && user_->text() == demoRole_->currentText())
        code_->setText(totp::code(demoSecret_, QDateTime::currentSecsSinceEpoch()));  // fresh code for the demo
    api_->login(user_->text(), password_->text(), code_->text(), [this](int status, const QJsonObject &r) {
        if (status == 200) {
            QSettings s;
            s.setValue(QStringLiteral("lastUser"), user_->text());
            s.setValue(QStringLiteral("pinnedCert"), cert_->text());
            s.setValue(QStringLiteral("serverUrl"), url_->text());
            accept();
            return;
        }
        password_->clear();
        message_->setText(r.value(QStringLiteral("error")).toString(tr("login failed")));
    });
}
