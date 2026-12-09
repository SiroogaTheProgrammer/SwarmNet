#pragma once
// HTTP(S) client for the SwarmNet live server API (sim/swarm/live.py).
// Every call except login carries the session token; the server enforces roles.

#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QObject>
#include <QSslCertificate>
#include <QUrl>
#include <functional>

class ApiClient : public QObject {
    Q_OBJECT
public:
    using Reply = std::function<void(int status, const QJsonObject &body)>;

    explicit ApiClient(QObject *parent = nullptr);

    void setBaseUrl(const QUrl &url) { base_ = url; }
    QUrl baseUrl() const { return base_; }
    // Trust exactly this certificate (self-signed server); empty = system CAs only.
    void setPinnedCertificate(const QList<QSslCertificate> &certs) { pinned_ = certs; }

    bool loggedIn() const { return !token_.isEmpty(); }
    QString user() const { return user_; }
    QString role() const { return role_; }

    void login(const QString &user, const QString &password, const QString &code, Reply done);
    void logout();
    void state(int since, Reply done);
    void command(const QString &cmd, int target, const QJsonObject &extra, Reply done);
    void decideTask(int taskId, bool approve, Reply done);
    void pause(bool paused, Reply done);
    void terrain(Reply done);  // the simulator's overhead terrain image (sim only)
    void pushRelease(const QString &version, const QByteArray &image, const QByteArray &signature, Reply done);

signals:
    void sessionExpired();

private:
    void post(const QString &path, const QJsonObject &body, Reply done);
    void get(const QString &path, Reply done);
    void finish(class QNetworkReply *reply, Reply done);
    QNetworkRequest request(const QString &path) const;

    QNetworkAccessManager net_;
    QUrl base_{QStringLiteral("http://127.0.0.1:8766/")};
    QString token_, user_, role_;
    QList<QSslCertificate> pinned_;
};
