#pragma once
// Self-update: look for a newer *signed* build of this app (a folder, or an http(s) URL to a
// manifest.json), verify signature, hash and version, swap the binary atomically, restart.

#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QWidget>

class QLineEdit;
class QLabel;
class QPushButton;
class QPlainTextEdit;

class SelfUpdatePanel : public QWidget {
    Q_OBJECT
public:
    explicit SelfUpdatePanel(QWidget *parent = nullptr);

signals:
    void aboutToRestart();

private:
    void check();
    void install();
    void publish();
    void fetch(const QString &name, std::function<void(QByteArray, QString)> done);
    void log(const QString &s);

    QLineEdit *source_;
    QLabel *status_;
    QPushButton *installBtn_;
    QPlainTextEdit *log_;
    QNetworkAccessManager net_;
    QJsonObject manifest_;
};
