#include "ApiClient.h"

#include <QJsonDocument>
#include <QNetworkReply>
#include <QSslConfiguration>

ApiClient::ApiClient(QObject *parent) : QObject(parent) {}

QNetworkRequest ApiClient::request(const QString &path) const {
    QNetworkRequest req(base_.resolved(QUrl(path)));
    req.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/json"));
    req.setTransferTimeout(30000);
    if (!token_.isEmpty()) req.setRawHeader("Authorization", "Bearer " + token_.toUtf8());
    if (!pinned_.isEmpty()) {
        QSslConfiguration ssl = QSslConfiguration::defaultConfiguration();
        ssl.setCaCertificates(pinned_);  // trust only the pinned certificate(s)
        req.setSslConfiguration(ssl);
    }
    return req;
}

void ApiClient::finish(QNetworkReply *reply, Reply done) {
    connect(reply, &QNetworkReply::finished, this, [this, reply, done]() {
        reply->deleteLater();
        const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
        QJsonObject body = QJsonDocument::fromJson(reply->readAll()).object();
        if (status == 0) body.insert(QStringLiteral("error"), reply->errorString());
        if (status == 401 && !token_.isEmpty() && !reply->url().path().endsWith(QStringLiteral("/api/login"))) {
            token_.clear();
            emit sessionExpired();
        }
        if (done) done(status, body);
    });
}

void ApiClient::post(const QString &path, const QJsonObject &body, Reply done) {
    finish(net_.post(request(path), QJsonDocument(body).toJson(QJsonDocument::Compact)), done);
}

void ApiClient::get(const QString &path, Reply done) { finish(net_.get(request(path)), done); }

void ApiClient::login(const QString &user, const QString &password, const QString &code, Reply done) {
    QJsonObject body{{"user", user}, {"password", password}};
    if (!code.isEmpty()) body.insert(QStringLiteral("code"), code);
    post(QStringLiteral("api/login"), body, [this, done](int status, const QJsonObject &r) {
        if (status == 200) {
            token_ = r.value(QStringLiteral("token")).toString();
            user_ = r.value(QStringLiteral("user")).toString();
            role_ = r.value(QStringLiteral("role")).toString();
        }
        done(status, r);
    });
}

void ApiClient::logout() {
    if (token_.isEmpty()) return;
    post(QStringLiteral("api/logout"), QJsonObject{{"bye", true}}, nullptr);
    token_.clear();
}

void ApiClient::state(int since, Reply done) { get(QStringLiteral("api/state?since=%1").arg(since), done); }

void ApiClient::command(const QString &cmd, int target, const QJsonObject &extra, Reply done) {
    QJsonObject body = extra;
    body.insert(QStringLiteral("command"), cmd);
    body.insert(QStringLiteral("target"), target);
    post(QStringLiteral("api/command"), body, done);
}

void ApiClient::decideTask(int taskId, bool approve, Reply done) {
    post(QStringLiteral("api/task"), QJsonObject{{"task_id", taskId}, {"approve", approve}}, done);
}

void ApiClient::terrain(Reply done) { get(QStringLiteral("api/terrain"), done); }

void ApiClient::pause(bool paused, Reply done) {
    post(QStringLiteral("api/pause"), QJsonObject{{"paused", paused}}, done);
}

void ApiClient::pushRelease(const QString &version, const QByteArray &image, const QByteArray &signature,
                            Reply done) {
    post(QStringLiteral("api/update"),
         QJsonObject{{"version", version},
                     {"image_b64", QString::fromLatin1(image.toBase64())},
                     {"signature_b64", QString::fromLatin1(signature.toBase64())}},
         done);
}
