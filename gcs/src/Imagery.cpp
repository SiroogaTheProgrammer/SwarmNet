#include "Imagery.h"

#include <QNetworkDiskCache>
#include <QNetworkReply>
#include <QStandardPaths>
#include <cmath>

namespace {
constexpr double kMetresPerDegLat = 111320.0;
constexpr int kMaxMemoryTiles = 400;
}

SatelliteTiles::SatelliteTiles(QObject *parent) : QObject(parent) {
    auto *disk = new QNetworkDiskCache(this);
    disk->setCacheDirectory(QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/tiles"));
    disk->setMaximumCacheSize(qint64(300) * 1024 * 1024);
    net_.setCache(disk);
}

QPointF SatelliteTiles::toLatLon(double dx, double dy) const {
    const double lat = lat0_ + dy / kMetresPerDegLat;
    const double lon = lon0_ + dx / (kMetresPerDegLat * std::cos(lat0_ * M_PI / 180.0));
    return {lat, lon};
}

QPointF SatelliteTiles::toLocal(double lat, double lon) const {
    return {(lon - lon0_) * kMetresPerDegLat * std::cos(lat0_ * M_PI / 180.0), (lat - lat0_) * kMetresPerDegLat};
}

QImage SatelliteTiles::tile(int z, int x, int y) {
    const QString key = QStringLiteral("%1/%2/%3").arg(z).arg(y).arg(x);
    if (auto it = cache_.constFind(key); it != cache_.constEnd()) return *it;
    if (pending_.contains(key) || failed_.contains(key)) return {};
    pending_.insert(key);
    QNetworkRequest req(QUrl(QStringLiteral("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/") + key));
    req.setHeader(QNetworkRequest::UserAgentHeader, QStringLiteral("SwarmNet-GCS"));
    req.setAttribute(QNetworkRequest::CacheLoadControlAttribute, QNetworkRequest::PreferCache);
    QNetworkReply *reply = net_.get(req);
    connect(reply, &QNetworkReply::finished, this, [this, reply, key]() {
        reply->deleteLater();
        pending_.remove(key);
        QImage img;
        if (reply->error() != QNetworkReply::NoError || !img.loadFromData(reply->readAll())) {
            failed_.insert(key);  // offline or no tile there: do not retry every frame
            return;
        }
        if (cache_.size() > kMaxMemoryTiles) cache_.clear();  // the disk cache keeps them
        cache_.insert(key, img);
        emit tileReady();
    });
    return {};
}

QString SatelliteTiles::attribution() { return QStringLiteral("IMAGERY: ESRI, MAXAR, EARTHSTAR GEOGRAPHICS"); }
